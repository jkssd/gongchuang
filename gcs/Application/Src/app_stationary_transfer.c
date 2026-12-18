#include "app_stationary_transfer.h"
#include "bsp_vision.h"
#include "tower_lite.h"
#include "tower_axis.h"
#include "X_V2_TLL.h"
#include "servo.h"
#include "bsp_claw.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdlib.h>

#if APP_STAGE4_TRANSFER_ENABLE
#define TRANSFER_AXIS_WAIT_MS 5000U
#define TRANSFER_VISION_MS   30000U
#define TRANSFER_SETTLE_MS    100U
#define TRANSFER_FRAME_MS     350U
#define TRANSFER_WINDOW_PX   13.0f
#define TRANSFER_PLACE_WINDOW_PX 20.0f
#define TRANSFER_PLACE_MAX_JUMP_PX 14.0f
#define TRANSFER_PLACE_DROPOUT_MS 2200U
#define TRANSFER_PLACE_HISTORY_LEN 24U
/* Only use descent samples near the working height (300 encoder degrees). */
#define TRANSFER_PLACE_HEIGHT_BAND 54613
#define TRANSFER_PLACE_TARGET_JUMP_PX 48.0f
#define TRANSFER_PLACE_REACQUIRE_MS 1500U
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
    {  0.0f, 1486.9f, TL_QIANHOU_STOW_DEG },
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

static uint8_t correct_planar(const transfer_pose_t *nominal, float *d, float *q,
                              float x, float y)
{
    /* Inverse hand-eye Jacobian, with per-move and overall travel limits. */
    const float next_d = limit(*d + limit(-0.07066f * x + 0.00106f * y, -1.0f, 1.0f),
                               nominal->d - 6.0f, nominal->d + 6.0f);
    const float next_q = limit(*q + limit(-0.17027f * x + 0.75558f * y, -8.0f, 8.0f),
                               fmaxf(0.0f, nominal->q - 36.0f),
                               fminf(TL_QIANHOU_STOW_DEG, nominal->q + 36.0f));
    if (fabsf(next_d - *d) < 0.1f && fabsf(next_q - *q) < 0.5f)
    {
        app_dbg_transfer_fault = 5U;
        return 0U;
    }
    if (!move_planar(next_d, next_q)) return 0U;
    *d = next_d;
    *q = next_q;
    return 1U;
}

#if APP_TRANSFER_PLACE_VISION_ENABLE
typedef struct {
    int16_t x, y;
    int32_t lift;
    uint32_t received;
    uint8_t settled;
} place_sample_t;

typedef struct {
    place_sample_t samples[TRANSFER_PLACE_HISTORY_LEN];
    uint8_t count, next, settled, fresh;
    uint32_t request, last_packet, last_target;
    int32_t target_lift;
} place_history_t;

static void collect_place_frame(int32_t lift, void *context)
{
    place_history_t *history = context;
    const uint32_t now = HAL_GetTick();
    if (now - history->request >= 500U)
    {
        BSP_VISION_RequestRingNearest();
        history->request = now;
    }
    BSP_VISION_Poll();
    history->fresh = 0U;
    if (!vision_ring_new) return;
    vision_ring_new = 0U;
    history->last_packet = vision_ring_rx_ms;
    app_dbg_transfer_ring_reply = vision_ring_id;
    if (!vision_ring_found || HAL_GetTick() - vision_ring_rx_ms >= TRANSFER_FRAME_MS)
        return;

    const int16_t x = 2 * vision_ring_dx;
    const int16_t y = 2 * vision_ring_dy;
    if (history->count)
    {
        const place_sample_t *last = &history->samples[
            (history->next + TRANSFER_PLACE_HISTORY_LEN - 1U) % TRANSFER_PLACE_HISTORY_LEN];
        if (abs(x - last->x) > TRANSFER_PLACE_TARGET_JUMP_PX ||
            abs(y - last->y) > TRANSFER_PLACE_TARGET_JUMP_PX)
        {
            /* A neighboring ring can become the nearest when the claw masks the target. */
            if (now - history->last_target < TRANSFER_PLACE_REACQUIRE_MS) return;
            history->count = history->next = 0U;
        }
    }
    history->samples[history->next] = (place_sample_t){
        x, y, lift, vision_ring_rx_ms, history->settled
    };
    history->next = (history->next + 1U) % TRANSFER_PLACE_HISTORY_LEN;
    if (history->count < TRANSFER_PLACE_HISTORY_LEN) ++history->count;
    history->last_target = vision_ring_rx_ms;
    history->fresh = 1U;
    app_dbg_transfer_vision_found = 1U;
}

static void insert_place_coordinate(int16_t *values, uint8_t count, int16_t value)
{
    while (count > 0U && values[count - 1U] > value)
    {
        values[count] = values[count - 1U];
        --count;
    }
    values[count] = value;
}

static uint8_t estimate_place_center(const place_history_t *history, uint32_t now,
                                     float *x, float *y, uint8_t *confirmed)
{
    int16_t xs[TRANSFER_PLACE_HISTORY_LEN], ys[TRANSFER_PLACE_HISTORY_LEN];
    const place_sample_t *usable[TRANSFER_PLACE_HISTORY_LEN];
    uint8_t count = 0U, settled_count = 0U;
    for (uint8_t i = 0U; i < history->count; ++i)
    {
        const place_sample_t *s = &history->samples[i];
        if (now - s->received >= TRANSFER_PLACE_DROPOUT_MS ||
            s->lift < history->target_lift - TRANSFER_PLACE_HEIGHT_BAND ||
            s->lift > history->target_lift + TRANSFER_PLACE_HEIGHT_BAND)
            continue;
        usable[count++] = s;
        settled_count += s->settled;
    }
    /* Once the working height has its own observations, use that viewpoint. */
    if (settled_count >= 2U)
    {
        uint8_t retained = 0U;
        for (uint8_t i = 0U; i < count; ++i)
            if (usable[i]->settled) usable[retained++] = usable[i];
        count = retained;
    }
    if (count < 2U) return 0U;
    for (uint8_t i = 0U; i < count; ++i)
    {
        insert_place_coordinate(xs, i, usable[i]->x);
        insert_place_coordinate(ys, i, usable[i]->y);
    }
    const float mx = 0.5f * (xs[(count - 1U) / 2U] + xs[count / 2U]);
    const float my = 0.5f * (ys[(count - 1U) / 2U] + ys[count / 2U]);
    float sum_x = 0.0f, sum_y = 0.0f, total_weight = 0.0f;
    uint8_t inliers = 0U;
    *confirmed = 0U;
    for (uint8_t i = 0U; i < count; ++i)
    {
        const place_sample_t *s = usable[i];
        if (fabsf(s->x - mx) > TRANSFER_PLACE_MAX_JUMP_PX ||
            fabsf(s->y - my) > TRANSFER_PLACE_MAX_JUMP_PX)
            continue;
        ++inliers;
        const float age = (float)(now - s->received);
        const float lift_error = fabsf((float)(s->lift - history->target_lift));
        const float weight = 1.0f / (1.0f + age / 250.0f + lift_error / 10923.0f);
        sum_x += weight * s->x;
        sum_y += weight * s->y;
        total_weight += weight;
        if (s->settled && abs(s->x) <= TRANSFER_PLACE_WINDOW_PX &&
            abs(s->y) <= TRANSFER_PLACE_WINDOW_PX)
            ++*confirmed;
    }
    if (inliers < 2U || (count == 2U &&
        (xs[1] - xs[0] > TRANSFER_PLACE_MAX_JUMP_PX ||
         ys[1] - ys[0] > TRANSFER_PLACE_MAX_JUMP_PX)))
        return 0U;
    *x = sum_x / total_weight;
    *y = sum_y / total_weight;
    return 1U;
}

static uint8_t lower_and_align_place(const transfer_pose_t *nominal, uint8_t ring)
{
    const uint32_t began = HAL_GetTick();
    place_history_t history = {0};
    history.request = began - 500U;
    history.last_target = began;
    history.target_lift = (int32_t)lroundf(-nominal->s * (65536.0f / 360.0f));
    app_dbg_transfer_vision_target = ring;
    app_dbg_transfer_vision_found = app_dbg_transfer_ring_reply = 0U;
    app_dbg_transfer_lift_target = app_dbg_transfer_axis_target = nominal->s;

    BSP_VISION_Poll();
    vision_ring_new = 0U;
    collect_place_frame(-999999, &history);
    if (!tower_lift_move_calibrated_with_poll(nominal->s, collect_place_frame, &history))
    {
        app_dbg_transfer_fault = TOWER_AXIS_ADDR_SHENG;
        app_dbg_transfer_axis_actual = tower_axis_read_deg(TOWER_AXIS_ADDR_SHENG);
        return 0U;
    }
    /* Keep taking samples during the original mechanical settling delay. */
    for (uint32_t ms = 0U; ms < TRANSFER_SETTLE_MS; ms += 10U)
    {
        collect_place_frame(history.target_lift, &history);
        osDelay(10U);
    }
    history.settled = 1U;

    float d = nominal->d, q = nominal->q;
    uint8_t search_step = 0U;
    const uint32_t started = HAL_GetTick();
    while (HAL_GetTick() - started < TRANSFER_VISION_MS)
    {
        collect_place_frame(history.target_lift, &history);
        const uint32_t now = HAL_GetTick();
        float x, y;
        uint8_t confirmed;
        if (estimate_place_center(&history, now, &x, &y, &confirmed))
        {
            if (fabsf(x) <= TRANSFER_PLACE_WINDOW_PX && fabsf(y) <= TRANSFER_PLACE_WINDOW_PX)
            {
                /* Descent history can guide correction. Release needs two agreeing
                   observations at the final height and the current arm pose. */
                if (confirmed >= 2U) return 1U;
                if (now - history.last_target < TRANSFER_PLACE_REACQUIRE_MS)
                {
                    osDelay(10U);
                    continue;
                }
            }
            else if ((history.fresh &&
                      fabsf(2.0f * vision_ring_dx - x) <= TRANSFER_PLACE_MAX_JUMP_PX &&
                      fabsf(2.0f * vision_ring_dy - y) <= TRANSFER_PLACE_MAX_JUMP_PX) ||
                     now - history.last_target >= 180U)
            {
                if (!correct_planar(nominal, &d, &q, x, y)) return 0U;
                goto pose_changed;
            }
        }
        if (search_step < 4U && now - history.last_target >= TRANSFER_PLACE_REACQUIRE_MS &&
            now - history.last_packet < TRANSFER_FRAME_MS)
        {
            static const float scan_d[] = {1.5f, -1.5f, 0.0f, 0.0f};
            static const float scan_q[] = {0.0f, 0.0f, 8.0f, 0.0f};
            d = nominal->d + scan_d[search_step];
            q = fminf(TL_QIANHOU_STOW_DEG, nominal->q + scan_q[search_step]);
            ++search_step;
            if (!move_planar(d, q)) return 0U;
            goto pose_changed;
        }
        osDelay(10U);
        continue;

pose_changed:
        /* The old offsets belong to the previous viewpoint. */
        history.count = history.next = 0U;
        osDelay(TRANSFER_SETTLE_MS);
        BSP_VISION_Poll();
        vision_ring_new = 0U;
        history.last_target = HAL_GetTick();
    }
    app_dbg_transfer_fault = app_dbg_transfer_vision_found ? 8U : 4U;
    return 0U;
}
#endif

static uint8_t align_pick(const transfer_pose_t *nominal, uint8_t target,
                          uint8_t retain_history)
{
    float d = nominal->d, q = nominal->q;
    uint8_t stable = 0U, count = 0U, next = 0U, outside = 0U;
    float xs[3], ys[3];
    uint32_t sample_ms[3];
    const uint32_t started = HAL_GetTick();
    uint32_t request = started - 500U;
    uint32_t last_found = started;

    BSP_VISION_ExpectRawColor(target);
    app_dbg_transfer_vision_target = target;
    app_dbg_transfer_vision_found = app_dbg_transfer_ring_reply = 0U;
    app_dbg_transfer_lift_target = nominal->s;
    vision_raw_new = 0U;
    while (HAL_GetTick() - started < TRANSFER_VISION_MS)
    {
        const uint32_t now = HAL_GetTick();
        if (now - request >= 500U)
        {
            BSP_VISION_RawWatchV(target);
            request = now;
        }
        BSP_VISION_Poll();
        const uint32_t sampled_at = HAL_GetTick();
        const uint8_t fresh = vision_raw_new;
        vision_raw_new = 0U;
        if (retain_history && sampled_at - last_found >= TRANSFER_PICK_HISTORY_MS)
            stable = count = next = outside = 0U;
        while (retain_history && count > 0U &&
               sampled_at - sample_ms[(next + 3U - count) % 3U] >= TRANSFER_PICK_HISTORY_MS)
            --count;
        if (!vision_raw_found || sampled_at - vision_raw_rx_ms >= TRANSFER_FRAME_MS)
        {
            if (!retain_history) stable = count = next = outside = 0U;
        }
        else if (fresh)
        {
            app_dbg_transfer_vision_found = 1U;
            last_found = sampled_at;
            const float raw_x = vision_raw_dx, raw_y = vision_raw_dy;
            xs[next] = raw_x;
            ys[next] = raw_y;
            sample_ms[next] = sampled_at;
            next = (next + 1U) % 3U;
            if (count < 3U) ++count;
            if (count < 3U) continue;
            const float x = median3(xs), y = median3(ys);
            if (retain_history && (fabsf(raw_x - x) > TRANSFER_PICK_HISTORY_JUMP_PX ||
                                   fabsf(raw_y - y) > TRANSFER_PICK_HISTORY_JUMP_PX))
                continue;
            if (fabsf(x) > TRANSFER_WINDOW_PX || fabsf(y) > TRANSFER_WINDOW_PX)
            {
                stable = 0U;
                if (++outside < 2U && !retain_history) continue;
                if (!correct_planar(nominal, &d, &q, x, y)) return 0U;
                count = next = outside = 0U;
                osDelay(TRANSFER_SETTLE_MS);
                BSP_VISION_Poll();
                vision_raw_new = 0U;
            }
            else
            {
                outside = 0U;
                const uint8_t slow = vision_raw_has_uv && fabsf((float)vision_raw_du) <= 4.0f &&
                                     fabsf((float)vision_raw_dv) <= 4.0f;
                if (!slow || (retain_history &&
                              (fabsf(raw_x) > TRANSFER_WINDOW_PX || fabsf(raw_y) > TRANSFER_WINDOW_PX)))
                    stable = 0U;
                else if (retain_history || ++stable >= 2U)
                    return 1U;
            }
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
#if APP_TRANSFER_CLAW_ENABLE
    claw_set_open();
#endif
    osDelay(TRANSFER_SETTLE_MS);
    BSP_VISION_Poll();
    const transfer_pose_t scan = {pick.d, 0.0f, pick.q};
    if (!align_pick(&scan, BSP_VISION_RAW_NEAREST, retain_history)) return 0U;
    app_dbg_transfer_vision_target = color;
    app_dbg_transfer_lift_target = pick.s;
    if (!move_lift(pick.s)) return 0U;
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

uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3],
                                  uint8_t retrieve)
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
#if APP_TRANSFER_PLACE_VISION_ENABLE
        if (!lower_and_align_place(&place, rings[i])) goto failed;
#else
        app_dbg_transfer_lift_target = place.s;
        if (!move_lift(place.s)) goto failed;
#endif
#if APP_TRANSFER_CLAW_ENABLE
        claw_release_small();
        osDelay(400U);
#endif
        if (!move_lift(0.0f)) goto failed;
    }
    /* Only the processing area requires retrieval in task order. */
    for (uint8_t i = 0U; retrieve && i < 3U; ++i)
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
        if (!align_pick(&scan, BSP_VISION_RAW_NEAREST, 1U)) goto failed;
        app_dbg_transfer_lift_target = source.s;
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
