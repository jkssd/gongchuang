#include "app_stationary_transfer.h"
#include "bsp_vision.h"
#include "tower_lite.h"
#include "v7_config.h"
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
/* Use the existing raised position until an intermediate clearance is measured. */
#define TRANSFER_TRAY_CLEARANCE_LIFT_DEG 0.0f
#define TRANSFER_INITIAL_POSE_READ_MS 1200U
#define PLACE_COARSE_D_DEG     5.0f
#define PLACE_COARSE_Q_DEG     TL_DROP_PUSH_TOL_DEG
#define PLACE_COARSE_STABLE_DEG 0.30f
typedef struct {
    float d;
    float s;
    float q;
} transfer_pose_t;

typedef struct {
    v7_tower_profile_t tower;
    uint8_t timed_planar;
} transfer_motion_t;

static const transfer_pose_t pick = {
    TL_TRAY_BASE_MOTOR_DEG / TL_DIZUO_CHILUN, TL_TRAY_LIFT_DEG, TL_TRAY_PUSH_DEG
};
/* Only the second layer changes lift. Keep all planar targets and tray poses. */
#define STACK_PLACE_LIFT_DEG 1050.0f
static const transfer_pose_t rings_pose[3] = {
	
    { 40.50f, 1560.00f, 110.00f },
    {  1.00f, 1560.00f, 285.00f },
    {-41.7f, 1560.00f, 200.00f },
};

volatile uint8_t v6_retrieved, v6_placed;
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
    if (tower_lift_move_calibrated_with_poll(degrees, motion->tower.lift.rpm, poll, context))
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
    } while (HAL_GetTick() - started < (fixed_angles ? 2200U : TRANSFER_INITIAL_POSE_READ_MS));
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
    return to_tray ? TL_TRAY_PUSH_DEG : limit(q, V7_PUSH_WORK_MIN_DEG, TL_QIANHOU_STOW_DEG);
}

static uint8_t send_planar(float d, float q, const transfer_motion_t *motion, uint8_t to_tray)
{
    q = planar_push_target(q, to_tray);
    /* Motor direction and 5x rotation scale match tower_dizuo_tongshi(). */
    const ttl_position_command_t commands[2] = {
        {TOWER_AXIS_ADDR_DIZUO, d >= 0.0f,
         motion->tower.rotate.rpm,
         motion->tower.rotate.acceleration, TL_DIZUO_FEN * TL_DIZUO_CHILUN * fabsf(d), true},
        {TOWER_AXIS_ADDR_QIANHOU, 0U, motion->tower.push.rpm,
         motion->tower.push.acceleration, q, true}
    };
    return TTL_EmmV5_SendPositionBatch(commands, 2U);
}

static uint8_t start_planar(float d, float q, const transfer_motion_t *motion, uint8_t to_tray)
{
    if (send_planar(d, q, motion, to_tray)) return 1U;
    app_dbg_transfer_fault = 7U;
    return 0U;
}

/* Same drive parameters for empty returns and loaded transfers. */
static const transfer_motion_t fixed_motion = {V7_TRANSFER_TOWER, 0U};

static uint8_t fixed_send(float d, float q, uint8_t tray, const transfer_motion_t *motion)
{
    if (send_planar(d, q, motion, tray)) return 1U;
    /* An absolute command can be resent once after a local TX failure. */
    fixed_warning(7U, 0U, 1U);
    osDelay(50U);
    if (send_planar(d, q, motion, tray))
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
                               fmaxf(V7_PUSH_WORK_MIN_DEG, nominal->q - 36.0f),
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
    if (!tower_lift_move_calibrated_with_poll(nominal->s, motion->tower.lift.rpm, collect_place_frame, &history))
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

static uint8_t pick_material(uint8_t color, uint32_t tray_started,
                             uint8_t tray_ring, const transfer_motion_t *motion)
{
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
    BSP_VISION_Idle();
    app_dbg_transfer_vision_target = color;
    app_dbg_transfer_lift_target = pick.s;
    if (!move_lift(pick.s, motion)) return 0U;
#if APP_TRANSFER_CLAW_ENABLE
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
        V7_TRANSFER_TOWER, retrieve != 0U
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
        if (!pick_material(colors[i], tray_started, tray_ring, motion)) goto failed;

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
    if (!move_planar(initial.d, planar_push_target(initial.q, 0U), motion, 0U) ||
        !move_lift(fmaxf(0.0f, initial.s), motion))
        goto failed;
    app_dbg_transfer_step = 3U;
    return 1U;

failed:
    tower_lite_stop();
    return 0U;
}

uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3],
                                  uint8_t retrieve)
{
    return run_transfer(colors, rings, retrieve);
}

typedef struct {
    float d, q;
    uint8_t tray, attempted, sent;
    const transfer_motion_t *motion;
} planar_move_t;

/* On ascent after a successful close or release. Never block lift polling for a
   planar retry. If the window was missed, dispatch normally at the top. */
static void fixed_start_near_top(int32_t position, void *context)
{
    planar_move_t *move = context;
    if (move->attempted || position < -TL_HELD_TURN_COUNTS || position > 2185) return;
    move->attempted = 1U;
    move->sent = send_planar(move->d, move->q, move->motion, move->tray);
}

/* 上下行及重发共用搬运参数，保留原位置检测与夹持确认。 */
static uint8_t fixed_lift_check(float degrees, void (*poll)(int32_t, void *), void *context,
                                uint8_t recovering)
{
    const uint8_t addr = TOWER_AXIS_ADDR_SHENG;
    const int32_t target = (int32_t)lroundf(-degrees * (65536.0f / 360.0f));
    uint8_t retried = 0U;
    app_dbg_transfer_axis_target = degrees;
    const uint16_t rpm = fixed_motion.tower.lift.rpm;
    while (recovering || !tower_lift_move_monitored(degrees, rpm, poll, context,
                                                    transfer_position))
    {
        recovering = 0U;
        const uint8_t cause = tower_lift_fault;
        if (poll == fixed_start_near_top && ((planar_move_t *)context)->attempted)
        {
            /* Do not let either planar axis run during lift recovery. */
            tower_lite_stop();
            ((planar_move_t *)context)->sent = 0U;
        }
        const uint8_t comm = cause == 1U || cause == 2U;
        if (cause == 2U) warn_feedback(addr, 0U);
        fixed_warning(comm ? 7U : 2U, addr, 1U);
        uint32_t last = HAL_GetTick();
        const uint32_t recovery_at=last;
        int32_t first = -999999;
        uint8_t stable = 0U;
        for (;;)
        {
            if (HAL_GetTick()-recovery_at>=1800U || cause==3U) {
                app_dbg_transfer_fault=comm?7U:2U;
                return 0U;
            }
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
                return 1U;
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
    return 1U;
}

static uint8_t fixed_lift(float degrees, void (*poll)(int32_t, void *), void *context)
{
    return fixed_lift_check(degrees, poll, context, 0U);
}

uint8_t APP_StationaryTransfer_VerifyTop(void)
{
    return fixed_lift_check(0.0f, NULL, NULL, 1U);
}

/* 四、五、七、八的三个环位都要等旋转、平推同时稳定。
   d 为机构角，旋转轴误差必须换回电机角。多圈位置不能对 360 度取余。 */
static uint8_t fixed_planar_once(float d, float q, uint8_t tray, uint8_t sent,
                                 const transfer_motion_t *motion)
{
    const uint8_t base = TOWER_AXIS_ADDR_DIZUO, push = TOWER_AXIS_ADDR_QIANHOU;
    if (!sent && !fixed_send(d, q, tray, motion)) return 0U;
    const uint32_t start = HAL_GetTick();
    uint32_t last_d = start, last_q = start;
    uint32_t stable_since = start;
    float anchor_d = 0.f, anchor_q = 0.f;
    unsigned pairs = 0;
    q = planar_push_target(q, tray);
    while (HAL_GetTick() - start < TRANSFER_AXIS_WAIT_MS)
    {
        const float actual_q = tower_axis_position_to_deg(push, transfer_position(push, last_q));
        const uint32_t q_time = HAL_GetTick();
        if (isfinite(actual_q)) last_q = q_time;
        const float actual_d = tower_axis_position_to_deg(base, transfer_position(base, last_d));
        const uint32_t now = HAL_GetTick();
        if (now - last_d > TRANSFER_AXIS_FEEDBACK_GAP_MS || now - last_q > TRANSFER_AXIS_FEEDBACK_GAP_MS)
            pairs = 0;
        if (isfinite(actual_d)) last_d = now;
        if (now - last_q >= TRANSFER_AXIS_LINK_LOST_MS) return link_lost(push);
        if (now - last_d >= TRANSFER_AXIS_LINK_LOST_MS) return link_lost(base);
        const uint8_t push_ok = isfinite(actual_q) && now - q_time <= TRANSFER_AXIS_FEEDBACK_GAP_MS &&
                                fabsf(actual_q - q) <= PLACE_COARSE_Q_DEG;
        app_dbg_transfer_axis_target = push_ok ? d : q;
        app_dbg_transfer_axis_actual = push_ok ? actual_d : actual_q;
        app_dbg_transfer_feedback_axis = push_ok ? base : push;
        if (now - start >= TRANSFER_AXIS_WAIT_MS) break;
        if (push_ok && isfinite(actual_d) &&
            fabsf(actual_d - d) * TL_DIZUO_CHILUN <= TL_S4_DROP_MOTOR_TOL_DEG)
        {
            /* Compare against a fixed pair, so slow settling cannot accumulate
               inside a sliding window. Do not retransmit while settling. */
            if (!pairs || fabsf(actual_d-anchor_d) > PLACE_COARSE_STABLE_DEG ||
                          fabsf(actual_q-anchor_q) > PLACE_COARSE_STABLE_DEG) {
                anchor_d=actual_d; anchor_q=actual_q; stable_since=now; pairs=0;
            }
            ++pairs;
            if (tray || (pairs>=3U && now-stable_since>=30U)) {
                app_dbg_transfer_feedback_axis = 0U;
                fixed_feedback_confirmed();
                return 1U;
            }
        } else pairs=0;
        osDelay(5U);
    }
    app_dbg_transfer_fault = app_dbg_transfer_feedback_axis;
    return 0U;
}

static uint8_t fixed_planar(float d, float q, uint8_t tray, uint8_t sent,
                            const transfer_motion_t *motion)
{
    if (fixed_planar_once(d,q,tray,sent,motion)) return 1;
    if (!TTL_EmmV5_DriveHealthy(TOWER_AXIS_ADDR_DIZUO) ||
        !TTL_EmmV5_DriveHealthy(TOWER_AXIS_ADDR_QIANHOU)) return 0;
    fixed_warning(7U, app_dbg_transfer_feedback_axis, 1U);
    osDelay(100U);
    if (!fixed_planar_once(d,q,tray,0U,motion)) return 0;
    app_dbg_transfer_fault=0;
    return 1;
}

static uint8_t fixed_transfer_held(const transfer_pose_t *dest, uint8_t tray, float lift)
{
    planar_move_t move = {dest->d, dest->q, tray, 0U, 0U, &fixed_motion};
    if (!fixed_lift(0.0f, APP_TRANSFER_CLAW_ENABLE ? fixed_start_near_top : NULL, &move))
        return 0U;
    app_dbg_transfer_step = tray ? 6U : 2U;
    if (!fixed_planar(move.d, move.q, tray, move.sent, move.motion)) return 0U;
    app_dbg_transfer_lift_target = lift;
    return fixed_lift(lift, NULL, NULL);
}

static uint8_t fixed_tray(uint8_t ring)
{
    for (unsigned n=0; !servo_tray_index(ring - 1U); ++n)
    {
        if (n>=2) {app_dbg_transfer_fault=10U;return 0U;}
        fixed_warning(10U, 0U, 1U);
        osDelay(100U);
    }
    app_dbg_transfer_wait = 0U;
    return 1U;
}

/* 第一槽在抬爪后、视觉校准前预选。后续换槽与放料或取料重叠。 */
uint8_t APP_StationaryTransfer_PrepareTray(uint8_t ring)
{
    return ring >= 1U && ring <= 3U && fixed_tray(ring);
}

/* Start the empty return at the same encoder clearance used for a
   loaded move. Index the tray only after the lift has cleared it. */
static uint8_t fixed_empty_return(const transfer_pose_t *dest, uint8_t tray,
                                  uint8_t next_slot, uint8_t *sent)
{
    planar_move_t move = {dest->d, dest->q, tray, 0U, 0U, &fixed_motion};
    if (!fixed_lift(0.0f, fixed_start_near_top, &move)) return 0U;
    *sent = move.sent;
    return !next_slot || fixed_tray(next_slot);
}

#if APP_TRANSFER_CLAW_ENABLE
static uint8_t fixed_open(void)
{
    for (unsigned n=0; !claw_try_open(); ++n)
    {
        if (n>=2) {app_dbg_transfer_fault=6U;return 0U;}
        fixed_warning(6U, 0U, 1U);
        osDelay(150U);
    }
    app_dbg_transfer_wait = 0U;
    return 1U;
}

static uint8_t fixed_close(void)
{
    /* Retry only a local send failure. Feedback polling never reissues close. */
    for (unsigned n=0; !claw_close_confirmed(); ++n)
    {
        if (n>=2) {app_dbg_transfer_fault=6U;return 0U;}
        fixed_warning(6U, 0U, 1U);
        osDelay(50U);
    }
    app_dbg_transfer_wait = 0U;
    return 1U;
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

uint8_t APP_StationaryTransfer_RunFixed(const uint8_t colors[3], const uint8_t rings[3],
                                       uint8_t retrieve, const uint8_t stack_dest[3],
                                       uint8_t travel_next)
{

    app_dbg_transfer_fault = app_dbg_transfer_feedback_axis = 0U;
    app_dbg_transfer_warning = app_dbg_transfer_wait = app_dbg_transfer_warning_axis = 0U;
    app_dbg_transfer_warning_mask = app_dbg_transfer_rechecks = 0U;
    app_dbg_transfer_warn13_mask = app_dbg_transfer_warn13_axis = 0U;
    app_dbg_transfer_gap_ms = 0U;
    app_dbg_transfer_cycle = 1U;
    app_dbg_transfer_step = 0U;
    if (!fixed_order_ok(colors, rings) ||
        (stack_dest && (retrieve || !fixed_order_ok(colors, stack_dest))))
    {
        app_dbg_transfer_fault = 29U;
        return 0U;
    }
    const transfer_pose_t initial = {
        TL_BASE_HOME_DEG,
        read_initial_axis(TOWER_AXIS_ADDR_SHENG, 1U),
        TL_QIANHOU_STOW_DEG
    };

    app_dbg_transfer_step = 1U;
    /* 校准时已在上方，若校准期间发生下滑则先抬起。 */
    if (!isfinite(initial.s)) {app_dbg_transfer_fault=11U;goto failed;}
    if (fabsf(initial.s)>12.f && !fixed_lift(0.0f,NULL,NULL)) goto failed;
    uint8_t sent = 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const uint8_t ring = stack_dest ? stack_dest[i] : rings[i];
        const transfer_pose_t *place = &rings_pose[ring - 1U];
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 1U;
#if APP_TRANSFER_CLAW_ENABLE
        if (i == 0U && !fixed_open()) goto failed;  /* 后续均已在放料处张爪 */
#endif
        if (!fixed_planar(pick.d, pick.q, 1U, sent, &fixed_motion)) goto failed;
        app_dbg_transfer_vision_target = colors[i];
        app_dbg_transfer_lift_target = pick.s;
        if (!fixed_lift(pick.s, NULL, NULL)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        if (!fixed_close()) goto failed;
#endif
        const float lift = stack_dest ? STACK_PLACE_LIFT_DEG : place->s;
        if (!fixed_transfer_held(place, 0U, lift)) goto failed;
        /* 夹爪在圆环上方时切到下一槽，第三次切回首槽。两站放料节拍相同。 */
        if (!fixed_tray(rings[(i + 1U) % 3U])) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        if (!fixed_open()) goto failed;
        claw_wait_release();
#endif
        if (i < 2U)
        {
            if (!fixed_empty_return(&pick, 1U, 0U, &sent)) goto failed;
        }
        else if (retrieve)
        {
            if (!fixed_empty_return(&rings_pose[rings[0]-1U], 0U, 0U, &sent)) goto failed;
        }
        else if (!fixed_lift(0.0f, NULL, NULL)) goto failed;
        ++v6_placed;
    }

    /* 仅粗加工区从环位取回。暂存区直接执行末尾的收臂及到位检查。 */
    for (uint8_t i = 0U; retrieve && i < 3U; ++i)
    {
        const transfer_pose_t *source = &rings_pose[rings[i] - 1U];
        app_dbg_transfer_cycle = i + 1U;
        app_dbg_transfer_step = 5U;
        if (!fixed_planar(source->d, source->q, 0U, sent, &fixed_motion)) goto failed;
        app_dbg_transfer_lift_target = source->s;
        if (!fixed_lift(source->s, NULL, NULL)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        if (!fixed_close()) goto failed;
#endif
        if (!fixed_transfer_held(&pick, 1U, pick.s)) goto failed;
#if APP_TRANSFER_CLAW_ENABLE
        if (!fixed_open()) goto failed;
        claw_wait_release();
#endif
        if (i < 2U)
        {
            const uint8_t next = rings[i + 1U];
            if (!fixed_empty_return(&rings_pose[next-1U], 0U, next, &sent)) goto failed;
        }
        else if (!fixed_lift(0.0f, NULL, NULL)) goto failed;
        ++v6_retrieved;
    }
    app_dbg_transfer_step = 4U;
    BSP_VISION_Idle();
    /* 四、七取回最后一件时已在盘上。五、八放完后从环位直接到盘上，
       不经相机零位。独立单测继续使用原来的结束姿态。 */
    if (travel_next && !retrieve &&
        !fixed_planar(pick.d, pick.q, 1U, 0U, &fixed_motion)) goto failed;
    if (!travel_next && (!fixed_send(initial.d, initial.q, 0U, &fixed_motion) ||
        !wait_axis(TOWER_AXIS_ADDR_DIZUO, initial.d, PLACE_COARSE_D_DEG) ||
        !wait_axis(TOWER_AXIS_ADDR_QIANHOU, initial.q, PLACE_COARSE_Q_DEG))) goto failed;
    if (!fixed_lift(0.0f, NULL, NULL)) goto failed;
    app_dbg_transfer_step = 3U;
    return 1U;

failed:
    tower_lite_stop();
    if (app_dbg_transfer_fault)
        fixed_warning(app_dbg_transfer_fault, app_dbg_transfer_feedback_axis, 0U);
    BSP_VISION_Idle();
    return 0U;
}
#endif
