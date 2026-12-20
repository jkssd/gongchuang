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
#define TRANSFER_AXIS_FEEDBACK_GAP_MS 150U  /* warn on a feedback gap */
#define TRANSFER_AXIS_LINK_LOST_MS   1100U  /* neither read path works */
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
#define TRANSFER_TRAY_SETTLE_MS 800U
#define TRAY_PICK_WINDOW_PX       8.0f
#define TRAY_PICK_FRAME_AGREE_PX  4.0f
#define TRAY_PICK_OBSERVE_MS   1000U
#define TRAY_PICK_TOTAL_MS     5000U
#define TRAY_PICK_BASE_PROBE_DEG  1.5f
#define TRAY_PICK_PUSH_PROBE_DEG  8.0f
#define TRAY_PICK_BASE_RANGE_DEG  4.0f
#define TRAY_PICK_PUSH_RANGE_DEG 18.0f
#define TRAY_PICK_MAX_CORRECTIONS 8U
/* Use the existing raised position until an intermediate clearance is measured. */
#define TRANSFER_TRAY_CLEARANCE_LIFT_DEG 0.0f
#define TRANSFER_INITIAL_POSE_READ_MS 1200U
#define PLACE_COARSE_D_DEG     5.0f
#define PLACE_COARSE_Q_DEG     8.0f
#define PLACE_COARSE_STABLE_DEG 0.30f
typedef struct {
    float d;
    float s;
    float q;
} transfer_pose_t;

typedef struct {
    uint16_t rotation_rpm, tray_rotation_rpm, push_rpm, lift_rpm;
    uint8_t acceleration;
    uint8_t timed_planar;
} transfer_motion_t;

static const transfer_pose_t pick = {
    TL_PICK_BASE_DEG, TL_PICK_LIFT_DEG, TL_PICK_PUSH_DEG
};
static const transfer_pose_t rings_pose[3] = {
    { 42.00f, 1560.00f, 130.00f },
    {  1.00f, 1560.00f, 292.00f },
    {-42.0f, 1560.00f, 198.00f },
};

volatile uint8_t app_dbg_transfer_cycle, app_dbg_transfer_step;
/* 1..3 axis, 4 no target, 5 correction limit, 6 claw, 7 UART,
   8 alignment timeout, 10 tray PWM, 11 initial pose read.
   13 feedback. */
volatile uint8_t app_dbg_transfer_fault;
volatile uint8_t app_dbg_transfer_feedback_axis;
volatile uint8_t app_dbg_transfer_warning, app_dbg_transfer_wait;
volatile uint8_t app_dbg_transfer_warning_axis;
volatile uint32_t app_dbg_transfer_warning_mask, app_dbg_transfer_rechecks;

static void fixed_warning(uint8_t code, uint8_t axis, uint8_t waiting)
{
    /* Count failed actuator requests here. Encoder transactions count
       when completed, including a timeout, in transfer_position(). */
    if (waiting && !axis) ++app_dbg_transfer_rechecks;
    app_dbg_transfer_warning_mask |= 1UL << code;
    app_dbg_transfer_warning_axis = axis;
    app_dbg_transfer_warning = code;
    app_dbg_transfer_wait = waiting;
}

/* Keep the historical warning mask. Once real position checks succeed,
   clear the active feedback warning so the screen reflects recovery. */
static void fixed_feedback_confirmed(void)
{
    if ((app_dbg_transfer_warning >= 1U && app_dbg_transfer_warning <= 3U) ||
        app_dbg_transfer_warning == 7U || app_dbg_transfer_warning == 13U)
    {
        app_dbg_transfer_warning = 0U;
        app_dbg_transfer_warning_axis = 0U;
    }
    app_dbg_transfer_wait = 0U;
}
/* Mask bits 0..2 = base, lift, push. Keep the largest gap of this batch. */
volatile uint8_t app_dbg_transfer_warn13_mask, app_dbg_transfer_warn13_axis;
volatile uint32_t app_dbg_transfer_gap_ms;
volatile float app_dbg_transfer_axis_target, app_dbg_transfer_axis_actual;
volatile float app_dbg_transfer_lift_target;
volatile uint8_t app_dbg_transfer_vision_target, app_dbg_transfer_vision_found;
volatile uint8_t app_dbg_transfer_pick_fallback;
volatile uint8_t app_dbg_transfer_ring_reply;
static float limit(float value, float min, float max)
{
    return fminf(max, fmaxf(min, value));
}

static float median3(const float samples[3])
{
    return fmaxf(fminf(samples[0], samples[1]),
                 fminf(fmaxf(samples[0], samples[1]), samples[2]));
}

static void warn_feedback(uint8_t addr, uint32_t gap)
{
    if (!app_dbg_transfer_wait) fixed_warning(13U, addr, 0U);
    app_dbg_transfer_warn13_mask |= (uint8_t)(1U << (addr - 1U));
    if (gap > app_dbg_transfer_gap_ms || !app_dbg_transfer_warn13_axis)
    {
        app_dbg_transfer_warn13_axis = addr;
        app_dbg_transfer_gap_ms = gap;
    }
}

static int32_t transfer_position(uint8_t addr, uint32_t last_feedback)
{
    uint8_t from_status = 0U;
    const int32_t position = TTL_read_transfer_pos(addr, &from_status);
    const uint32_t gap = HAL_GetTick() - last_feedback;
    if (app_dbg_transfer_wait) ++app_dbg_transfer_rechecks;
    /* A validated 0x43 response is a fresh encoder sample as well.
       Its source is counted in the motor driver diagnostics. */
    if (gap > TRANSFER_AXIS_FEEDBACK_GAP_MS)
        warn_feedback(addr, gap);
    return position;
}

static uint8_t link_lost(uint8_t addr)
{
    app_dbg_transfer_feedback_axis = addr;
    app_dbg_transfer_fault = 7U;
    return 0U;
}

static uint8_t move_lift_poll(float degrees, const transfer_motion_t *motion,
                              void (*poll)(int32_t, void *), void *context)
{
    app_dbg_transfer_axis_target = degrees;
    if (tower_lift_move_calibrated_with_poll(degrees, motion->lift_rpm, poll, context))
        return 1U;
    app_dbg_transfer_fault = TOWER_AXIS_ADDR_SHENG;
    app_dbg_transfer_axis_actual = tower_axis_read_deg(TOWER_AXIS_ADDR_SHENG);
    return 0U;
}

static uint8_t move_lift(float degrees, const transfer_motion_t *motion)
{
    return move_lift_poll(degrees, motion, NULL, NULL);
}

static float read_initial_axis(uint8_t addr, uint8_t fixed_angles)
{
    const uint32_t started = HAL_GetTick();
    do
    {
        const float degrees = fixed_angles ?
            tower_axis_position_to_deg(addr, transfer_position(addr, started)) :
            tower_axis_read_deg(addr);
        if (isfinite(degrees))
        {
            if (fixed_angles) app_dbg_transfer_wait = 0U;
            return degrees;
        }
        if (fixed_angles && HAL_GetTick() - started >= TRANSFER_INITIAL_POSE_READ_MS)
            fixed_warning(11U, addr, 1U);
        osDelay(fixed_angles && app_dbg_transfer_wait ? 80U : 20U);
    } while (fixed_angles || HAL_GetTick() - started < TRANSFER_INITIAL_POSE_READ_MS);
    return NAN;
}

/* Original sequential checks for the other transfer modes. */
static uint8_t wait_axis(uint8_t addr, float target, float tolerance)
{
    uint32_t start = HAL_GetTick();
    uint32_t last_feedback = start;
    uint8_t stable = 0U;
    float previous = NAN;
    app_dbg_transfer_axis_target = target;
    app_dbg_transfer_axis_actual = NAN;
    osDelay(55U);
    while (HAL_GetTick() - start < TRANSFER_AXIS_WAIT_MS)
    {
        const uint32_t sample_started = HAL_GetTick();
        const int32_t position = addr == TOWER_AXIS_ADDR_QIANHOU
            ? tower_qianhou_read_position() : TTL_read_pos(addr);
        const float actual = tower_axis_position_to_deg(addr, position);
        const uint32_t now = HAL_GetTick();
        if (now - last_feedback > TRANSFER_AXIS_FEEDBACK_GAP_MS)
        {
            warn_feedback(addr, now - last_feedback);
            stable = 0U;
            previous = NAN;
        }
        if (isfinite(actual))
        {
            app_dbg_transfer_axis_actual = actual;
            last_feedback = now;
            if (fabsf(actual - target) <= tolerance && isfinite(previous) &&
                fabsf(actual - previous) <= PLACE_COARSE_STABLE_DEG)
            {
                if (++stable >= 2U) return 1U;
            }
            else
            {
                stable = 0U;
            }
            previous = actual;
        }
        const uint32_t elapsed = HAL_GetTick() - sample_started;
        if (elapsed < TL_AXIS_POSITION_POLL_MS)
            osDelay(TL_AXIS_POSITION_POLL_MS - elapsed);
    }
    if (HAL_GetTick() - last_feedback >= TRANSFER_AXIS_LINK_LOST_MS)
        return link_lost(addr);
    app_dbg_transfer_fault = addr;
    return 0U;
}

/* Use the same setpoint for the motor packet and the encoder check.
   Only explicit tray moves can exceed the ring/stow command limit. */
static float planar_push_target(float q, uint8_t to_tray)
{
    return limit(q, TL_QIANHOU_HOME_DEG,
                 to_tray ? TL_TRAY_PUSH_DEG : TL_QIANHOU_STOW_DEG);
}

static uint8_t send_planar(float d, float q, const transfer_motion_t *motion, uint8_t to_tray)
{
    q = planar_push_target(q, to_tray);
    /* Motor direction and 5x rotation scale match tower_dizuo_tongshi(). */
    const ttl_position_command_t commands[2] = {
        {TOWER_AXIS_ADDR_DIZUO, d >= 0.0f,
         to_tray ? motion->tray_rotation_rpm : motion->rotation_rpm,
         motion->acceleration, 5.0f * fabsf(d), true},
        {TOWER_AXIS_ADDR_QIANHOU, 0U, motion->push_rpm,
         motion->acceleration, q, true}
    };
    return TTL_EmmV5_SendPositionBatch(commands, 2U);
}

static uint8_t start_planar(float d, float q, const transfer_motion_t *motion, uint8_t to_tray)
{
    if (send_planar(d, q, motion, to_tray)) return 1U;
    app_dbg_transfer_fault = 7U;
    return 0U;
}

static const transfer_motion_t fixed_motion = {
    TL_VEL_DIZUO, TL_TRAY_RETURN_RPM, TL_VEL_QIANHOU, TL_VEL_SHENG, 240U, 1U
};

static uint8_t fixed_send(float d, float q, uint8_t tray)
{
    if (send_planar(d, q, &fixed_motion, tray)) return 1U;
    /* An absolute command can be resent once after a local TX failure. */
    fixed_warning(7U, 0U, 1U);
    osDelay(50U);
    if (send_planar(d, q, &fixed_motion, tray))
    {
        app_dbg_transfer_warning = app_dbg_transfer_warning_axis = app_dbg_transfer_wait = 0U;
        return 1U;
    }
    app_dbg_transfer_fault = 7U;
    fixed_warning(7U, 0U, 0U);
    return 0U;
}

static uint8_t wait_planar(float d, float q, uint8_t to_tray,
                           const transfer_motion_t *motion, uint32_t sent_at)
{
    if (motion->timed_planar)
    {
        tower_planar_wait_delay(sent_at);
        return 1U;
    }
    q = planar_push_target(q, to_tray);
    return wait_axis(TOWER_AXIS_ADDR_DIZUO, d, PLACE_COARSE_D_DEG) &&
           wait_axis(TOWER_AXIS_ADDR_QIANHOU, q, PLACE_COARSE_Q_DEG);
}

static uint8_t move_planar(float d, float q, const transfer_motion_t *motion, uint8_t to_tray)
{
    if (!start_planar(d, q, motion, to_tray)) return 0U;
    return wait_planar(d, q, to_tray, motion, HAL_GetTick());
}

static uint8_t correct_planar(const transfer_pose_t *nominal, float *d, float *q,
                              float x, float y, const transfer_motion_t *motion)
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
    if (!move_planar(next_d, next_q, motion, 0U)) return 0U;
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

static uint8_t lower_and_align_place(const transfer_pose_t *nominal, uint8_t ring,
                                     const transfer_motion_t *motion)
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
    if (!tower_lift_move_calibrated_with_poll(nominal->s, motion->lift_rpm, collect_place_frame, &history))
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
                if (!correct_planar(nominal, &d, &q, x, y, motion)) return 0U;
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
            if (!move_planar(d, q, motion, 0U)) return 0U;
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
                          uint8_t retain_history, const transfer_motion_t *motion)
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
                if (!correct_planar(nominal, &d, &q, x, y, motion)) return 0U;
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

typedef struct {
    float x, y;
    uint8_t centered;
} tray_pick_observation_t;

typedef struct {
    float d, q, error;
} tray_pick_history_t;

/* 同一姿态下保留有效观测，漏帧或未识别帧不会清除历史。
   优先取三帧中值，连续丢帧时可使用已取得的一到两帧。 */
static uint8_t observe_tray_pick(uint32_t align_started, tray_pick_observation_t *out)
{
    float xs[3], ys[3];
    uint8_t count = 0U;
    BSP_VISION_Poll();
    BSP_VISION_ExpectRawColor(BSP_VISION_RAW_NEAREST);
    const uint32_t start = HAL_GetTick();
    uint32_t request = start - 500U, last = start;
    while (HAL_GetTick() - start < TRAY_PICK_OBSERVE_MS &&
           HAL_GetTick() - align_started < TRAY_PICK_TOTAL_MS)
    {
        const uint32_t now = HAL_GetTick();
        if (now - request >= 500U)
        {
            BSP_VISION_RawWatchV(BSP_VISION_RAW_NEAREST);
            request = now;
        }
        BSP_VISION_Poll();
        if (vision_raw_new)
        {
            vision_raw_new = 0U;
            if (vision_raw_found && vision_raw_has_uv && !vision_raw_aux_prediction &&
                (int32_t)(vision_raw_rx_ms - start) >= 0 &&
                HAL_GetTick() - vision_raw_rx_ms < TRANSFER_FRAME_MS &&
                abs(vision_raw_du) <= 4 && abs(vision_raw_dv) <= 4)
            {
                app_dbg_transfer_vision_found = 1U;
                const float x = vision_raw_dx, y = vision_raw_dy;
                const uint8_t agrees = !count ||
                    (fabsf(x-xs[0]) <= TRAY_PICK_FRAME_AGREE_PX &&
                     fabsf(y-ys[0]) <= TRAY_PICK_FRAME_AGREE_PX);
                if (agrees || count == 1U)
                {
                    if (!agrees) count = 0U;
                    xs[count] = x;
                    ys[count++] = y;
                    last = now;
                    if (count == 3U) break;
                }
            }
        }
        if (count && now-last >= TRANSFER_FRAME_MS) break;
        osDelay(10U);
    }
    if (!count) return 0U;
    out->x = count == 3U ? median3(xs) : xs[0];
    out->y = count == 3U ? median3(ys) : ys[0];
    if (count == 2U)
    {
        out->x = .5f*(xs[0]+xs[1]);
        out->y = .5f*(ys[0]+ys[1]);
    }
    out->centered = 1U;
    for (uint8_t i = 0U; i < count; ++i)
    {
        if (fabsf(xs[i]) > TRAY_PICK_WINDOW_PX || fabsf(ys[i]) > TRAY_PICK_WINDOW_PX)
            out->centered = 0U;
    }
    if (count < 3U) app_dbg_transfer_pick_fallback = 1U;
    return count;
}

static uint8_t tray_pick_move(float d, float q, const transfer_motion_t *motion)
{
    if (motion == &fixed_motion)
    {
        if (!fixed_send(d, q, 1U)) return 0U;
    }
    else if (!start_planar(d, q, motion, 1U)) return 0U;
    tower_planar_wait_delay(HAL_GetTick());
    return 1U;
}

static void remember_tray_pick(tray_pick_history_t *best, float d, float q,
                               const tray_pick_observation_t *observation)
{
    const float error = hypotf(observation->x, observation->y);
    if (error < best->error)
    {
        best->d = d;
        best->q = q;
        best->error = error;
    }
}

/* 圆心历史与观测时的平面姿态绑定。探测动作后完全失去目标时，
   回到本次取料中实测误差最小的位置，再继续下降取料。 */
static uint8_t tray_pick_time_for_move(uint32_t started)
{
    if (HAL_GetTick()-started < TRAY_PICK_TOTAL_MS-TL_PLANAR_DELAY_MS) return 1U;
    app_dbg_transfer_pick_fallback = 5U;
    return 0U;
}

static uint8_t resume_tray_pick(float d, float q, const tray_pick_history_t *best,
                               const transfer_motion_t *motion, uint32_t started)
{
    if (HAL_GetTick()-started >= TRAY_PICK_TOTAL_MS)
    {
        app_dbg_transfer_pick_fallback = 5U;
        return 1U;
    }
    app_dbg_transfer_pick_fallback = 2U;
    if (fabsf(d-best->d) < .1f && fabsf(q-best->q) < .5f) return 1U;
    if (!tray_pick_time_for_move(started)) return 1U;
    return tray_pick_move(best->d, best->q, motion);
}

/* 料盘姿态与地面手眼标定姿态不同。只在需要修正时，用两次小幅
   实测位移求出当前姿态的像素/角度雅可比矩阵，再闭环校正。 */
static uint8_t align_tray_pick(const transfer_motion_t *motion)
{
    tray_pick_observation_t initial, base_probe, current;
    float d = pick.d, q = pick.q;
    const uint32_t started = HAL_GetTick();
    app_dbg_transfer_step = 7U;
    app_dbg_transfer_vision_target = BSP_VISION_RAW_NEAREST;
    app_dbg_transfer_vision_found = 0U;
    app_dbg_transfer_pick_fallback = 0U;
    app_dbg_transfer_lift_target = 0.0f;
    if (!observe_tray_pick(started, &initial))
    {
        /* 本次尚无任何历史，沿用原先的料盘标定角取料。 */
        app_dbg_transfer_pick_fallback = 3U;
        return 1U;
    }
    if (initial.centered) return 1U;
    tray_pick_history_t best = {d, q, hypotf(initial.x, initial.y)};

    if (!tray_pick_time_for_move(started)) return 1U;
    d += TRAY_PICK_BASE_PROBE_DEG;
    if (!tray_pick_move(d, q, motion)) return 0U;
    if (!observe_tray_pick(started, &base_probe)) return resume_tray_pick(d, q, &best, motion, started);
    if (base_probe.centered) return 1U;
    remember_tray_pick(&best, d, q, &base_probe);

    /* 从料盘标定角向伸出方向探测，始终保留现有收缩上限。 */
    if (!tray_pick_time_for_move(started)) return 1U;
    q -= TRAY_PICK_PUSH_PROBE_DEG;
    if (!tray_pick_move(d, q, motion)) return 0U;
    if (!observe_tray_pick(started, &current)) return resume_tray_pick(d, q, &best, motion, started);
    if (current.centered) return 1U;
    remember_tray_pick(&best, d, q, &current);

    const float jdx = (base_probe.x-initial.x)/TRAY_PICK_BASE_PROBE_DEG;
    const float jdy = (base_probe.y-initial.y)/TRAY_PICK_BASE_PROBE_DEG;
    const float jqx = (base_probe.x-current.x)/TRAY_PICK_PUSH_PROBE_DEG;
    const float jqy = (base_probe.y-current.y)/TRAY_PICK_PUSH_PROBE_DEG;
    const float det = jdx*jqy-jqx*jdy;
    const float d_norm = hypotf(jdx,jdy), q_norm = hypotf(jqx,jqy);
    if (d_norm < 1.0f || q_norm < .25f || fabsf(det) < .2f*d_norm*q_norm)
        return resume_tray_pick(d, q, &best, motion, started);

    for (uint8_t i = 0U; i < TRAY_PICK_MAX_CORRECTIONS; ++i)
    {
        if (!tray_pick_time_for_move(started)) return 1U;
        const float next_d = limit(d + limit((-current.x*jqy+current.y*jqx)/det, -1.0f, 1.0f),
                                   pick.d-TRAY_PICK_BASE_RANGE_DEG, pick.d+TRAY_PICK_BASE_RANGE_DEG);
        const float next_q = limit(q + limit((current.x*jdy-current.y*jdx)/det, -8.0f, 8.0f),
                                   pick.q-TRAY_PICK_PUSH_RANGE_DEG, pick.q);
        if (fabsf(next_d-d) < .1f && fabsf(next_q-q) < .5f) break;
        if (!tray_pick_move(next_d, next_q, motion)) return 0U;
        tray_pick_observation_t observed;
        if (!observe_tray_pick(started, &observed))
        {
            /* 本次指令的预测圆心已由实测历史算出，丢帧时允许按该结果取料。 */
            const float px = current.x+jdx*(next_d-d)+jqx*(next_q-q);
            const float py = current.y+jdy*(next_d-d)+jqy*(next_q-q);
            if (fabsf(px) <= TRAY_PICK_WINDOW_PX && fabsf(py) <= TRAY_PICK_WINDOW_PX)
            {
                app_dbg_transfer_pick_fallback = 4U;
                return 1U;
            }
            return resume_tray_pick(next_d, next_q, &best, motion, started);
        }
        current = observed;
        if (current.centered) return 1U;
        d = next_d;
        q = next_q;
        remember_tray_pick(&best, d, q, &current);
    }
    return resume_tray_pick(d, q, &best, motion, started);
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

typedef struct {
    uint8_t ring;
    uint8_t attempted;
    uint8_t ok;
    uint32_t started;
} tray_index_on_lift_t;

static void index_tray_above_clearance(int32_t position, void *context)
{
    tray_index_on_lift_t *index = context;
    const int32_t clearance = (int32_t)lroundf(
        -TRANSFER_TRAY_CLEARANCE_LIFT_DEG * (65536.0f / 360.0f));
    if (index->attempted || position == -999999 || position < clearance) return;
    index->attempted = 1U;
    index->ok = select_tray(index->ring);
    index->started = HAL_GetTick();
}

static uint8_t pick_material(uint32_t tray_started, uint8_t tray_ring,
                             const transfer_motion_t *motion)
{
    app_dbg_transfer_pick_fallback = 0U;
    if (!move_lift(0.0f, motion) || !start_planar(pick.d, pick.q, motion, 1U)) return 0U;
    const uint32_t sent_at = HAL_GetTick();
    if (tray_ring)
    {
        if (!select_tray(tray_ring)) return 0U;
        tray_started = HAL_GetTick();
    }
    if (!wait_planar(pick.d, pick.q, 1U, motion, sent_at)) return 0U;
    wait_tray(tray_started);
#if APP_TRANSFER_CLAW_ENABLE
    claw_set_open();
#endif
    osDelay(TRANSFER_SETTLE_MS);
    if (!align_tray_pick(motion)) return 0U;
    BSP_VISION_Idle();
    app_dbg_transfer_step = 1U;
    app_dbg_transfer_lift_target = pick.s;
    if (!move_lift(pick.s, motion)) return 0U;
#if APP_TRANSFER_CLAW_ENABLE
    claw_start_close();
    osDelay(400U);
    if (!claw_close_confirmed())
    {
        app_dbg_transfer_fault = 6U;
        return 0U;
    }
#endif
    return move_lift(0.0f, motion);
}

static uint8_t run_transfer(const uint8_t colors[3], const uint8_t rings[3],
                            uint8_t retrieve)
{
    app_dbg_transfer_fault = 0U;
    app_dbg_transfer_feedback_axis = 0U;
    app_dbg_transfer_warn13_mask = app_dbg_transfer_warn13_axis = 0U;
    app_dbg_transfer_gap_ms = 0U;
    const transfer_motion_t profile = {
        TL_VEL_DIZUO, TL_TRAY_RETURN_RPM, TL_VEL_QIANHOU, TL_VEL_SHENG,
        retrieve ? 240U : 200U, retrieve != 0U
    };
    const transfer_motion_t *motion = &profile;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (colors[i] < 1U || colors[i] > 6U || rings[i] < 1U || rings[i] > 3U)
            return 0U;
    }
    const transfer_pose_t initial = {
        motion->timed_planar ? TL_BASE_HOME_DEG : read_initial_axis(TOWER_AXIS_ADDR_DIZUO, 0U),
        read_initial_axis(TOWER_AXIS_ADDR_SHENG, 0U),
        motion->timed_planar ? TL_QIANHOU_STOW_DEG : read_initial_axis(TOWER_AXIS_ADDR_QIANHOU, 0U)
    };
    if (!isfinite(initial.d) || !isfinite(initial.s) || !isfinite(initial.q))
    {
        app_dbg_transfer_fault = 11U;
        return 0U;
    }
    app_dbg_transfer_step = 1U;
    if (!move_lift(0.0f, motion) || !select_tray(rings[0])) goto failed;
    uint32_t tray_started = HAL_GetTick();
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 1U;
        /* In processing, index the next slot during the raised return to the tray. */
        const uint8_t tray_ring = retrieve && i > 0U ? rings[i] : 0U;
        if (!pick_material(tray_started, tray_ring, motion)) goto failed;

        app_dbg_transfer_step = 2U;
        const transfer_pose_t place = rings_pose[rings[i] - 1U];
        if (!move_planar(place.d, place.q, motion, 0U)) goto failed;
#if APP_TRANSFER_PLACE_VISION_ENABLE
        if (!lower_and_align_place(&place, rings[i], motion)) goto failed;
#else
        app_dbg_transfer_lift_target = place.s;
        if (!move_lift(place.s, motion)) goto failed;
#endif
        if (!retrieve && i + 1U < 3U)
        {
            if (!select_tray(rings[i + 1U])) goto failed;
            tray_started = HAL_GetTick();
        }
#if APP_TRANSFER_CLAW_ENABLE
        claw_release_small();
        osDelay(400U);
#endif
        if (!move_lift(0.0f, motion)) goto failed;
    }
    /* Only the processing area requires retrieval in task order. */
    if (retrieve)
    {
        if (!select_tray(rings[0])) goto failed;
        tray_started = HAL_GetTick();
    }
    for (uint8_t i = 0U; retrieve && i < 3U; ++i)
    {
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 5U;
        const transfer_pose_t source = rings_pose[rings[i] - 1U];
        if (!move_planar(source.d, source.q, motion, 0U)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_set_open();
#endif
        osDelay(TRANSFER_SETTLE_MS);
        {
            const transfer_pose_t scan = {source.d, 0.0f, source.q};
            if (!align_pick(&scan, BSP_VISION_RAW_NEAREST, 1U, motion)) goto failed;
        }
        app_dbg_transfer_lift_target = source.s;
        if (!move_lift(source.s, motion)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_start_close();
        osDelay(400U);
        if (!claw_close_confirmed())
        {
            app_dbg_transfer_fault = 6U;
            goto failed;
        }
#endif
        if (!move_lift(0.0f, motion)) goto failed;
        app_dbg_transfer_step = 6U;
        if (!move_planar(pick.d, pick.q, motion, 1U)) goto failed;
        wait_tray(tray_started);
        if (!move_lift(pick.s, motion)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        claw_release_small();
        osDelay(400U);
#endif
        if (i + 1U < 3U)
        {
            tray_index_on_lift_t next = {rings[i + 1U], 0U, 0U, 0U};
            app_dbg_transfer_axis_target = 0.0f;
            if (!move_lift_poll(0.0f, motion, index_tray_above_clearance, &next))
                goto failed;
            /* Arrival may be reported before the final encoder sample reaches zero. */
            if (!next.attempted)
            {
                if (!select_tray(next.ring)) goto failed;
                next.ok = 1U;
                next.started = HAL_GetTick();
            }
            if (!next.ok) goto failed;
            tray_started = next.started;
        }
        else if (!move_lift(0.0f, motion)) goto failed;
    }
    app_dbg_transfer_step = 4U;
    BSP_VISION_Idle();
    if (!move_planar(initial.d, limit(initial.q, 0.0f, TL_QIANHOU_STOW_DEG), motion, 0U) ||
        !move_lift(fmaxf(0.0f, initial.s), motion))
        goto failed;
    app_dbg_transfer_step = 3U;
    return 1U;

failed:
    tower_lite_stop();
    BSP_VISION_Idle();
    return 0U;
}

uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3],
                                  uint8_t retrieve)
{
    return run_transfer(colors, rings, retrieve);
}

/* Lift moves retain their own feedback and recovery. Planar moves in
   stage 4 advance on the fixed delay after a successful send. */
static void fixed_lift_check(float degrees, void (*poll)(int32_t, void *), void *context,
                             uint8_t recovering)
{
    const uint8_t addr = TOWER_AXIS_ADDR_SHENG;
    const int32_t target = (int32_t)lroundf(-degrees * (65536.0f / 360.0f));
    uint8_t retried = 0U;
    app_dbg_transfer_axis_target = degrees;
    while (recovering || !tower_lift_move_monitored(degrees, fixed_motion.lift_rpm, poll, context,
                                                    transfer_position))
    {
        recovering = 0U;
        const uint8_t cause = tower_lift_fault;
        const uint8_t comm = cause == 1U || cause == 2U;
        if (cause == 2U) warn_feedback(addr, 0U);
        fixed_warning(comm ? 7U : 2U, addr, 1U);
        uint32_t last = HAL_GetTick();
        int32_t first = -999999;
        uint8_t stable = 0U;
        for (;;)
        {
            osDelay(60U);
            const int32_t pos = transfer_position(addr, last);
            const uint32_t now = HAL_GetTick();
            if (pos == -999999)
            {
                if (now - last >= TRANSFER_AXIS_LINK_LOST_MS) fixed_warning(7U, addr, 1U);
                app_dbg_transfer_axis_actual = NAN;
                stable = 0U;
                continue;
            }
            if (now - last > TRANSFER_AXIS_FEEDBACK_GAP_MS) stable = 0U;
            last = now;
            if (app_dbg_transfer_warning == 7U) fixed_warning(2U, addr, 1U);
            app_dbg_transfer_axis_actual = tower_axis_position_to_deg(addr, pos);
            if (!stable || pos < first - 64 || pos > first + 64)
            {
                first = pos;
                stable = 1U;
                continue;
            }
            if (++stable < 4U) continue;
            stable = 0U;
            if (pos >= target - 2185 && pos <= target + 2185)
            {
                if (poll) poll(pos, context);
                fixed_feedback_confirmed();
                return;
            }
            /* A lost command may have stopped the lift part-way. Never
               continuously drive a blocked axis or a drive reporting stall. */
            if ((comm || cause == 4U) && !retried && TTL_EmmV5_DriveHealthy(addr))
            {
                retried = 1U;
                break;
            }
        }
    }
    fixed_feedback_confirmed();
}

static void fixed_lift(float degrees, void (*poll)(int32_t, void *), void *context)
{
    fixed_lift_check(degrees, poll, context, 0U);
}

void APP_StationaryTransfer_VerifyTop(void)
{
    fixed_lift_check(0.0f, NULL, NULL, 1U);
}

static uint8_t fixed_planar(float d, float q, uint8_t tray)
{
    if (!fixed_send(d, q, tray)) return 0U;
    tower_planar_wait_delay(HAL_GetTick());
    return 1U;
}

static uint32_t fixed_tray(uint8_t ring)
{
    while (!servo_tray_index(ring - 1U))
    {
        fixed_warning(10U, 0U, 1U);
        osDelay(100U);
    }
    app_dbg_transfer_wait = 0U;
    return HAL_GetTick();
}

/* A tray retry must not block lift feedback inside its clearance callback. */
static void fixed_index_at_top(int32_t position, void *context)
{
    tray_index_on_lift_t *next = context;
    if (next->attempted || position < 0) return;
    next->attempted = 1U;
    next->ok = servo_tray_index(next->ring - 1U);
    next->started = HAL_GetTick();
    if (!next->ok) fixed_warning(10U, 0U, 0U);
}

#if APP_TRANSFER_CLAW_ENABLE
static void fixed_open(void)
{
    while (!claw_try_open())
    {
        fixed_warning(6U, 0U, 1U);
        osDelay(150U);
    }
    app_dbg_transfer_wait = 0U;
}

static void fixed_close(void)
{
    if (!claw_start_close()) fixed_warning(6U, 0U, 0U);
    osDelay(400U);
    while (!claw_close_confirmed())
    {
        /* Retry the same absolute close. Do not raise or pick again. */
        fixed_warning(6U, 0U, 1U);
        osDelay(250U);
    }
    app_dbg_transfer_wait = 0U;
}
#endif

static uint8_t fixed_order_ok(const uint8_t *colors, const uint8_t *rings)
{
    if (!colors || !rings) return 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
        if (colors[i] < 1U || colors[i] > 6U || rings[i] < 1U || rings[i] > 3U)
            return 0U;
    return rings[0] != rings[1] && rings[0] != rings[2] && rings[1] != rings[2];
}

uint8_t APP_StationaryTransfer_RunFixed(const uint8_t colors[3], const uint8_t rings[3])
{
    uint8_t defaults[3], slots[3];
    app_dbg_transfer_fault = app_dbg_transfer_feedback_axis = 0U;
    app_dbg_transfer_warning = app_dbg_transfer_wait = app_dbg_transfer_warning_axis = 0U;
    app_dbg_transfer_warning_mask = app_dbg_transfer_rechecks = 0U;
    app_dbg_transfer_warn13_mask = app_dbg_transfer_warn13_axis = 0U;
    app_dbg_transfer_gap_ms = 0U;
    app_dbg_transfer_cycle = 1U;
    app_dbg_transfer_step = 0U;
    if (!fixed_order_ok(colors, rings))
    {
        fixed_warning(29U, 0U, 1U);
        BSP_VISION_LoadDefaultTask();
        while (!BSP_VISION_GetTaskBatch(0U, defaults, slots) || !fixed_order_ok(defaults, slots))
        {
            BSP_VISION_Poll();
            osDelay(50U);
        }
        colors = defaults;
        rings = slots;
        app_dbg_transfer_wait = 0U;
    }
    const transfer_pose_t initial = {
        TL_BASE_HOME_DEG,
        read_initial_axis(TOWER_AXIS_ADDR_SHENG, 1U),
        TL_QIANHOU_STOW_DEG
    };

    app_dbg_transfer_step = 1U;
    fixed_lift(0.0f, NULL, NULL);
    uint32_t tray_started = fixed_tray(rings[0]);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const uint8_t ring = rings[i];
        const transfer_pose_t *place = &rings_pose[ring - 1U];
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 1U;
        app_dbg_transfer_pick_fallback = 0U;
        fixed_lift(0.0f, NULL, NULL);
        if (!fixed_send(pick.d, pick.q, 1U)) goto failed;
        const uint32_t sent_at = HAL_GetTick();
        if (i) tray_started = fixed_tray(ring);
        tower_planar_wait_delay(sent_at);
        wait_tray(tray_started);
#if APP_TRANSFER_CLAW_ENABLE
        fixed_open();
#endif
        osDelay(TRANSFER_SETTLE_MS);
        if (!align_tray_pick(&fixed_motion))
        {
            fixed_warning(app_dbg_transfer_fault, 0U, 0U);
            goto failed;
        }
        BSP_VISION_Idle();
        app_dbg_transfer_step = 1U;
        app_dbg_transfer_lift_target = pick.s;
        fixed_lift(pick.s, NULL, NULL);
#if APP_TRANSFER_CLAW_ENABLE
        fixed_close();
#endif
        fixed_lift(0.0f, NULL, NULL);

        app_dbg_transfer_step = 2U;
        if (!fixed_planar(place->d, place->q, 0U)) goto failed;
        app_dbg_transfer_lift_target = place->s;
        fixed_lift(place->s, NULL, NULL);
#if APP_TRANSFER_CLAW_ENABLE
        fixed_open();
        osDelay(400U);
#endif
        fixed_lift(0.0f, NULL, NULL);
    }

    app_dbg_transfer_cycle = 1U;
    app_dbg_transfer_step = 5U;
    tray_started = fixed_tray(rings[0]);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const transfer_pose_t *source = &rings_pose[rings[i] - 1U];
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 5U;
        if (!fixed_planar(source->d, source->q, 0U)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        fixed_open();
#endif
        osDelay(TRANSFER_SETTLE_MS);
        app_dbg_transfer_lift_target = source->s;
        fixed_lift(source->s, NULL, NULL);
#if APP_TRANSFER_CLAW_ENABLE
        fixed_close();
#endif
        fixed_lift(0.0f, NULL, NULL);
        app_dbg_transfer_step = 6U;
        if (!fixed_planar(pick.d, pick.q, 1U)) goto failed;
        wait_tray(tray_started);
        fixed_lift(pick.s, NULL, NULL);
#if APP_TRANSFER_CLAW_ENABLE
        fixed_open();
        osDelay(400U);
#endif
        if (i < 2U)
        {
            tray_index_on_lift_t next = {rings[i + 1U], 0U, 0U, 0U};
            fixed_lift(0.0f, fixed_index_at_top, &next);
            tray_started = next.ok ? next.started : fixed_tray(next.ring);
        }
        else fixed_lift(0.0f, NULL, NULL);
    }
    app_dbg_transfer_step = 4U;
    BSP_VISION_Idle();
    if (!fixed_planar(initial.d, initial.q, 0U)) goto failed;
    fixed_lift(fmaxf(0.0f, initial.s), NULL, NULL);
    app_dbg_transfer_step = 3U;
    return 1U;

failed:
    tower_lite_stop();
    BSP_VISION_Idle();
    return 0U;
}
#endif
