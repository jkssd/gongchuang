#include "app_stationary_transfer.h"
#include "bsp_vision.h"
#include "tower_lite.h"
#include "tower_axis.h"
#include "X_V2_TLL.h"
#include "servo.h"
#include "bsp_claw.h"
#include "cmsis_os2.h"
#include <math.h>

#if APP_STAGE4_TRANSFER_ENABLE
#define TRANSFER_AXIS_WAIT_MS 5000U
#define TRANSFER_VISION_MS   30000U
#define TRANSFER_SETTLE_MS    100U
#define TRANSFER_FRAME_MS     350U
#define TRANSFER_WINDOW_PX   13.0f
#define TRANSFER_PLACE_WINDOW_PX 20.0f
#define TRANSFER_PLACE_MAX_JUMP_PX 14.0f
#define TRANSFER_PLACE_DROPOUT_MS 2200U
#define TRANSFER_PICK_HISTORY_MS 1500U
#define TRANSFER_PICK_HISTORY_JUMP_PX 12.0f
#define TRANSFER_PLANAR_CMD_GAP_MS 25U
#define TRANSFER_TRAY_SETTLE_MS 800U
#define TRANSFER_INITIAL_POSE_READ_MS 1200U
#define TRANSFER_RING3_VIEW_PUSH_DEG 8.0f

typedef struct {
    float d;
    float s;
    float q;
} transfer_pose_t;

static const transfer_pose_t pick = {
    TL_PICK_BASE_DEG, TL_PICK_LIFT_DEG, TL_PICK_PUSH_DEG
};
static const transfer_pose_t rings_pose[3] = {
    { 45.2f, 1512.0f, 149.6f },
    {  0.0f, 1486.9f, 320.0f },
    {-41.7f, 1512.0f, 216.7f }
};

volatile uint8_t app_dbg_transfer_cycle, app_dbg_transfer_step;
/* 1..3 axis, 4 no target, 5 correction limit, 6 claw, 7 UART,
   8 alignment timeout, 10 tray PWM, 11 initial pose read. */
volatile uint8_t app_dbg_transfer_fault;
volatile float app_dbg_transfer_axis_target, app_dbg_transfer_axis_actual;
volatile float app_dbg_transfer_lift_target;
volatile uint8_t app_dbg_transfer_vision_target, app_dbg_transfer_vision_found;
volatile uint8_t app_dbg_transfer_ring_reply;

extern volatile uint8_t ttl_mmcl_tx_status;

static float limit(float value, float min, float max)
{
    return fminf(max, fmaxf(min, value));
}

static float median3(const float samples[3])
{
    return fmaxf(fminf(samples[0], samples[1]),
                 fminf(fmaxf(samples[0], samples[1]), samples[2]));
}

static uint8_t move_lift(float degrees)
{
    app_dbg_transfer_axis_target = degrees;
    if (tower_lift_move_calibrated(degrees)) return 1U;
    app_dbg_transfer_fault = TOWER_AXIS_ADDR_SHENG;
    app_dbg_transfer_axis_actual = tower_axis_read_deg(TOWER_AXIS_ADDR_SHENG);
    return 0U;
}

static float read_initial_axis(uint8_t addr)
{
    const uint32_t started = HAL_GetTick();
    do
    {
        const float degrees = tower_axis_read_deg(addr);
        if (isfinite(degrees)) return degrees;
        osDelay(20U);
    } while (HAL_GetTick() - started < TRANSFER_INITIAL_POSE_READ_MS);
    return NAN;
}

static uint8_t wait_axis(uint8_t addr, float target, float tolerance)
{
    uint32_t start = HAL_GetTick();
    uint8_t stable = 0U;
    float previous = NAN;
    app_dbg_transfer_axis_target = target;
    osDelay(55U);
    while (HAL_GetTick() - start < TRANSFER_AXIS_WAIT_MS)
    {
        float actual = tower_axis_read_deg(addr);
        app_dbg_transfer_axis_actual = actual;
        if (isfinite(actual) && fabsf(actual - target) <= tolerance &&
            isfinite(previous) && fabsf(actual - previous) <= 0.30f)
        {
            if (++stable >= 2U) return 1U;
        }
        else
        {
            stable = 0U;
        }
        previous = actual;
        osDelay(25U);
    }
    app_dbg_transfer_fault = addr;
    return 0U;
}

static uint8_t move_planar(float d, float q)
{
    ttl_mmcl_len = 0U;
    /* Motor direction and 5x rotation scale match tower_dizuo_tongshi(). */
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TOWER_AXIS_ADDR_DIZUO, d >= 0.0f,
                                     350U, 200U, 5.0f * fabsf(d), true, false);
    TTL_Emm_V5_Multi_Motor_Cmd(0U);
    if (ttl_mmcl_tx_status != HAL_OK)
    {
        app_dbg_transfer_fault = 7U;
        return 0U;
    }
    osDelay(TRANSFER_PLANAR_CMD_GAP_MS);
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TOWER_AXIS_ADDR_QIANHOU, 0U,
                                     230U, 200U, q, true, false);
    TTL_Emm_V5_Multi_Motor_Cmd(0U);
    if (ttl_mmcl_tx_status != HAL_OK)
    {
        app_dbg_transfer_fault = 7U;
        return 0U;
    }
    return wait_axis(TOWER_AXIS_ADDR_DIZUO, d, 5.0f) &&
           wait_axis(TOWER_AXIS_ADDR_QIANHOU, q, 8.0f);
}

static uint8_t align_at_height(const transfer_pose_t *nominal, uint8_t target,
                               uint8_t placing, uint8_t retain_pick_history)
{
    float d = nominal->d, q = nominal->q;
    uint8_t stable = 0U;
    float ring_x[3], ring_y[3];
    uint32_t sample_ms[3];
    uint8_t ring_count = 0U, ring_next = 0U, outside = 0U;
    uint32_t started = HAL_GetTick();
    uint32_t request = started - 500U;
    uint32_t last_found = started;
    uint8_t search_step = 0U;

    if (!placing) BSP_VISION_ExpectRawColor(target);
    app_dbg_transfer_vision_target = target;
    app_dbg_transfer_vision_found = 0U;
    app_dbg_transfer_ring_reply = 0U;
    app_dbg_transfer_lift_target = nominal->s;
    vision_ring_new = vision_raw_new = 0U;
    while (HAL_GetTick() - started < TRANSFER_VISION_MS)
    {
        const uint32_t now = HAL_GetTick();
        if (now - request >= 500U)
        {
            /* 放料：只对中离手眼标定中心最近的圆环，不再要求圆环编号。 */
            if (placing) BSP_VISION_RequestRingNearest();
            else BSP_VISION_RawWatchV(target);
            request = now;
        }
        BSP_VISION_Poll();
        const uint32_t sampled_at = HAL_GetTick();
        const uint8_t fresh = placing ? vision_ring_new : vision_raw_new;
        const uint8_t found = placing ? vision_ring_found : vision_raw_found;
        const uint32_t rx = placing ? vision_ring_rx_ms : vision_raw_rx_ms;
        vision_ring_new = vision_raw_new = 0U;
        if (placing && fresh)
        {
            app_dbg_transfer_ring_reply = vision_ring_id;
        }
        if (retain_pick_history && sampled_at - last_found >= TRANSFER_PICK_HISTORY_MS)
            stable = ring_count = ring_next = outside = 0U;
        while (retain_pick_history && ring_count > 0U &&
               sampled_at - sample_ms[(ring_next + 3U - ring_count) % 3U] >= TRANSFER_PICK_HISTORY_MS)
            --ring_count;
        if (!found || sampled_at - rx >= TRANSFER_FRAME_MS)
        {
            /* Keep the median window across brief detection gaps, but never
               complete alignment until a fresh target sample is processed. */
            if ((!placing && !retain_pick_history) ||
                (placing && now - last_found >= TRANSFER_PLACE_DROPOUT_MS))
                stable = ring_count = ring_next = outside = 0U;
            if (placing && fresh && vision_ring_id == 0U && search_step < 4U &&
                now - last_found >= 1500U)
            {
                /* Small changes of viewpoint stay inside the existing
                   correction envelope and require fresh alignment afterward. */
                static const float scan_d[] = {1.5f, -1.5f, 0.0f, 0.0f};
                static const float scan_q[] = {0.0f, 0.0f, 8.0f, 0.0f};
                d = nominal->d + scan_d[search_step];
                q = fminf(TL_QIANHOU_STOW_DEG, nominal->q + scan_q[search_step]);
                ++search_step;
                if (!move_planar(d, q)) return 0U;
                stable = ring_count = ring_next = outside = 0U;
                osDelay(TRANSFER_SETTLE_MS);
                BSP_VISION_Poll();
                vision_ring_new = 0U;
                last_found = HAL_GetTick();
            }
        }
        else if (fresh)
        {
            app_dbg_transfer_vision_found = 1U;
            last_found = sampled_at;
            /* Ring packets use half-resolution offsets. Raw packets use 640px coordinates. */
            float x = placing ? 2.0f * vision_ring_dx : vision_raw_dx;
            float y = placing ? 2.0f * vision_ring_dy : vision_raw_dy;
            const float raw_x = x, raw_y = y;
            /* At a fixed pose, two consistent in-window observations suffice
               even if the claw intermittently occludes the ring. */
            if (placing && ring_count > 0U)
            {
                const uint8_t previous = (ring_next + 2U) % 3U;
                if (fabsf(x) <= TRANSFER_PLACE_WINDOW_PX && fabsf(y) <= TRANSFER_PLACE_WINDOW_PX &&
                    fabsf(ring_x[previous]) <= TRANSFER_PLACE_WINDOW_PX &&
                    fabsf(ring_y[previous]) <= TRANSFER_PLACE_WINDOW_PX &&
                    fabsf(x - ring_x[previous]) <= TRANSFER_PLACE_MAX_JUMP_PX &&
                    fabsf(y - ring_y[previous]) <= TRANSFER_PLACE_MAX_JUMP_PX)
                    return 1U;
            }
            {
                ring_x[ring_next] = raw_x;
                ring_y[ring_next] = raw_y;
                sample_ms[ring_next] = sampled_at;
                ring_next = (ring_next + 1U) % 3U;
                if (ring_count < 3U) ring_count++;
                if (ring_count < 3U) continue;
                x = median3(ring_x);
                y = median3(ring_y);
            }
            if (retain_pick_history && (fabsf(raw_x - x) > TRANSFER_PICK_HISTORY_JUMP_PX ||
                                        fabsf(raw_y - y) > TRANSFER_PICK_HISTORY_JUMP_PX))
                continue;
            uint8_t slow = placing || (vision_raw_has_uv &&
                           fabsf((float)vision_raw_du) <= 4.0f &&
                           fabsf((float)vision_raw_dv) <= 4.0f);
            const float window = placing ? TRANSFER_PLACE_WINDOW_PX : TRANSFER_WINDOW_PX;
            /* A partially hidden ring can jump even though its ID stays valid.
               Keep it in the median window so a persistent change can recover. */
            if (placing && (fabsf(raw_x - x) > TRANSFER_PLACE_MAX_JUMP_PX ||
                            fabsf(raw_y - y) > TRANSFER_PLACE_MAX_JUMP_PX))
                continue;
            if (fabsf(x) > window || fabsf(y) > window)
            {
                stable = 0U;
                if (++outside < 2U && !retain_pick_history) continue;
                /* Negative feedback using the inverse hand-eye Jacobian.
                   Bound both the next step and travel around the measured pose. */
                float next_d = limit(d + limit(-0.07066f * x + 0.00106f * y, -1.0f, 1.0f),
                                     nominal->d - 6.0f, nominal->d + 6.0f);
                float next_q = limit(q + limit(-0.17027f * x + 0.75558f * y, -8.0f, 8.0f),
                                     fmaxf(0.0f, nominal->q - 36.0f),
                                     fminf(TL_QIANHOU_STOW_DEG, nominal->q + 36.0f));
                if (fabsf(next_d - d) < 0.1f && fabsf(next_q - q) < 0.5f)
                {
                    app_dbg_transfer_fault = 5U;
                    return 0U;
                }
                if (!move_planar(next_d, next_q)) return 0U;
                d = next_d;
                q = next_q;
                ring_count = ring_next = outside = 0U;
            }
            else
            {
                outside = 0U;
                if (!slow || ((placing || retain_pick_history) &&
                              (fabsf(raw_x) > window || fabsf(raw_y) > window)))
                    stable = 0U;
                else if (retain_pick_history || ++stable >= 2U)
                    return 1U;
                osDelay(10U);
                continue;
            }
            /* Consume the last packet from before the arm stopped. */
            osDelay(TRANSFER_SETTLE_MS);
            BSP_VISION_Poll();
            vision_ring_new = vision_raw_new = 0U;
        }
        osDelay(10U);
    }
    app_dbg_transfer_fault = app_dbg_transfer_vision_found ? 8U : 4U;
    return 0U;
}

static uint8_t select_tray(uint8_t ring)
{
    if (servo_tray_index(ring - 1U)) return 1U;
    app_dbg_transfer_fault = 10U;
    return 0U;
}

static void wait_tray(uint32_t started)
{
    const uint32_t elapsed = HAL_GetTick() - started;
    if (elapsed < TRANSFER_TRAY_SETTLE_MS) osDelay(TRANSFER_TRAY_SETTLE_MS - elapsed);
}

static transfer_pose_t ring_approach(uint8_t ring)
{
    transfer_pose_t pose = rings_pose[ring - 1U];
    if (ring == 3U) pose.q += TRANSFER_RING3_VIEW_PUSH_DEG;
    return pose;
}

static uint8_t pick_material(uint8_t color, uint8_t retain_history, uint32_t tray_started)
{
    if (!move_lift(0.0f) || !move_planar(pick.d, pick.q)) return 0U;
    wait_tray(tray_started);
    app_dbg_transfer_lift_target = pick.s;
    if (!move_lift(pick.s)) return 0U;
    osDelay(TRANSFER_SETTLE_MS);
    BSP_VISION_Poll();
    if (!align_at_height(&pick, color, 0U, retain_history)) return 0U;
#if APP_TRANSFER_CLAW_ENABLE
    claw_start_close();
    osDelay(400U);
    if (!claw_close_confirmed())
    {
        app_dbg_transfer_fault = 6U;
        return 0U;
    }
#endif
    return move_lift(0.0f);
}

uint8_t APP_StationaryPickup_Run(const uint8_t colors[3], const uint8_t rings[3])
{
    app_dbg_transfer_fault = 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (colors[i] < 1U || colors[i] > 6U || rings[i] < 1U || rings[i] > 3U)
            return 0U;
    }
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 1U;
        if (!move_lift(0.0f) || !select_tray(rings[i])) goto failed;
        if (!pick_material(colors[i], i == 2U, HAL_GetTick())) goto failed;
        app_dbg_transfer_step = 6U;
        if (!tower_place_turn_and_retract())
        {
            app_dbg_transfer_fault = 7U;
            goto failed;
        }
        if (!move_lift(-TL_PLACE_LIFT_DEG)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_release_small();
        osDelay(400U);
#endif
        if (!move_lift(0.0f)) goto failed;
    }
    app_dbg_transfer_step = 3U;
    return 1U;

failed:
    tower_lite_stop();
    return 0U;
}

uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3])
{
    app_dbg_transfer_fault = 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (colors[i] < 1U || colors[i] > 6U || rings[i] < 1U || rings[i] > 3U)
            return 0U;
    }
    const transfer_pose_t initial = {
        read_initial_axis(TOWER_AXIS_ADDR_DIZUO),
        read_initial_axis(TOWER_AXIS_ADDR_SHENG),
        read_initial_axis(TOWER_AXIS_ADDR_QIANHOU)
    };
    if (!isfinite(initial.d) || !isfinite(initial.s) || !isfinite(initial.q))
    {
        app_dbg_transfer_fault = 11U;
        return 0U;
    }
    app_dbg_transfer_step = 1U;
    if (!move_lift(0.0f) || !select_tray(rings[0])) goto failed;
    uint32_t tray_started = HAL_GetTick();
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 1U;
        if (!pick_material(colors[i], i == 2U, tray_started)) goto failed;
        if (i + 1U < 3U)
        {
            if (!select_tray(rings[i + 1U])) goto failed;
            tray_started = HAL_GetTick();
        }

        app_dbg_transfer_step = 2U;
        const transfer_pose_t place = ring_approach(rings[i]);
        if (!move_planar(place.d, place.q)) goto failed;
        app_dbg_transfer_lift_target = place.s;
        if (!move_lift(place.s)) goto failed;
        osDelay(TRANSFER_SETTLE_MS);
        BSP_VISION_Poll();
        if (!align_at_height(&place, rings[i], 1U, 0U))
            goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_release_small();
        osDelay(400U);
#endif
        if (!move_lift(0.0f)) goto failed;
    }
    /* The rules require retrieval in the original task order. */
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 5U;
        const transfer_pose_t source = ring_approach(rings[i]);
        if (!select_tray(rings[i])) goto failed;
        tray_started = HAL_GetTick();
        if (!move_planar(source.d, source.q)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_set_open();
#endif
        osDelay(TRANSFER_SETTLE_MS);
        const transfer_pose_t scan = {source.d, 0.0f, source.q};
        if (!align_at_height(&scan, colors[i], 0U, 1U)) goto failed;
        if (!move_lift(source.s)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_start_close();
        osDelay(400U);
        if (!claw_close_confirmed())
        {
            app_dbg_transfer_fault = 6U;
            goto failed;
        }
#endif
        if (!move_lift(0.0f)) goto failed;
        app_dbg_transfer_step = 6U;
        if (!move_planar(pick.d, pick.q)) goto failed;
        wait_tray(tray_started);
        if (!move_lift(pick.s)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_release_small();
        osDelay(400U);
#endif
        if (!move_lift(0.0f)) goto failed;
    }
    app_dbg_transfer_step = 4U;
    BSP_VISION_Idle();
    if (!move_planar(initial.d, limit(initial.q, 0.0f, TL_QIANHOU_STOW_DEG)) ||
        !move_lift(fmaxf(0.0f, initial.s)))
        goto failed;
    app_dbg_transfer_step = 3U;
    return 1U;

failed:
    tower_lite_stop();
    return 0U;
}
#endif
