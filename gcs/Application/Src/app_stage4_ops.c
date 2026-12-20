#include "app_stage4_ops.h"
#include "main.h"
#include "Base_motor.h"
#include "ops.h"
#include "bsp_vision.h"
#include <math.h>
#include <string.h>

/* Travel and gains for first bench tests. No encoder or pose reset at a ring. */
#define S4_MAX_SPEED      90.0f
#define S4_FINE_SPEED     32.0f
#define S4_POSITION_MM     1.0f
#define S4_CENTER_MM       1.4f
#define S4_MAX_FIRST_MM  190.0f
#define S4_SAMPLE_MS    4200U
#define S4_FRESH_MS      350U
#define S4_STILL_MS      170U
#define S4_MAX_PASSES       6U
#define R2_INDEX            1U
#define R2_MASK             (1U << R2_INDEX)

volatile s4_debug_t s4_dbg;
static uint32_t reference_epoch;
static uint8_t recovery_observe_only, recovery_slow;

/* S4 only. A missing R2 bit is different from a missing UART reply.
   A new fix requires 3 agreeing observations, never 3 extrapolations. */
#define S4_REPLY_MS        550U
#define S4_R2_HISTORY        5U
#define S4_POSES            32U   /* 10 ms loop, PnP parser admits <=250 ms */
#define S4_WIRE_MS           2U   /* 20 bytes, 115200 baud */
#define S4_SPEED_MS         50U
#define S4_BRAKE_S        .050f   /* velocity preview, not a fixed delay */
#define S4_BLIND_MS       3200U
#define S4_BLIND_MM       65.0f
#define S4_AGREE_MM        3.0f
#define S4_INNOVATION_MM   8.0f
#define S4_QUIET_MM_S      3.0f
#define S4_EMPTY_FRAMES      3U

typedef struct {
    uint32_t ms;
    s4_point_t xy;
    float yaw, travel;
} s4_pose_t;

typedef struct {
    uint32_t ms;
    s4_point_t xy;
} s4_fix_t;

/* MapTask owns the two history buffers. Keep them off its stack. */
static struct {
    s4_pose_t pose[S4_POSES];
    s4_fix_t fix[S4_R2_HISTORY];
    s4_point_t velocity, origin, target;
    uint32_t stamp, reply;
    float travel_at_fix;
    uint8_t head, poses, fixes, locked, suspect, mismatch, empty, have_reply;
} track;

static s4_point_t add(s4_point_t a, s4_point_t b)
{
    s4_point_t p = { a.x + b.x, a.y + b.y };
    return p;
}
static s4_point_t sub(s4_point_t a, s4_point_t b)
{
    s4_point_t p = { a.x - b.x, a.y - b.y };
    return p;
}
static float length(s4_point_t a) { return hypotf(a.x,a.y); }
static s4_point_t pos(void)
{
    s4_point_t p = { get_x(),get_y() };
    return p;
}

/* This particular arm mount: image right = vehicle rear, down = left.
   Apply the sign change exactly once. base_control uses forward, left, yaw. */
static s4_point_t image_to_ops(s4_point_t uv, float h)
{
    const float f = -uv.x, l = uv.y;
    s4_point_t xy = { f*cosf(h)-l*sinf(h), f*sinf(h)+l*cosf(h) };
    return xy;
}

static s4_point_t ops_to_body(s4_point_t xy, float h)
{
    s4_point_t fl = { xy.x*cosf(h)+xy.y*sinf(h), -xy.x*sinf(h)+xy.y*cosf(h) };
    return fl;
}

static uint8_t fail(uint8_t why)
{
    Motor_Stop();
    BSP_VISION_Idle();
    s4_dbg.fault = why;
    s4_dbg.ready = 0U;
    return 0U;
}

static float angle_error(void)
{
    float dh = s4_dbg.heading - ops_jiao;
    return atan2f(sinf(dh),cosf(dh));
}

static uint8_t feedback(float *gyro)
{
    base_pose_poll();
    return get_yaw_rate(gyro) && isfinite(*gyro) && ops_pose_fresh() &&
           reference_epoch == ops_discontinuities() && isfinite(get_x()) &&
           isfinite(get_y()) && isfinite(ops_jiao) && fabsf(angle_error()) < .12f;
}

/* Interpolate at the frame's capture time, including across yaw wrap.
   All times are HAL ticks. Unsigned differences also work at tick wrap. */
static uint8_t pose_at(uint32_t ms, s4_pose_t *out)
{
    uint8_t k = track.head;
    const s4_pose_t *later = &track.pose[k];
    const uint32_t now = later->ms, age = now-ms;
    if (age == 0U) { *out = *later; return 1U; }
    for (uint8_t i=1U; i<track.poses; ++i)
    {
        k = (k+S4_POSES-1U)%S4_POSES;
        const s4_pose_t *earlier = &track.pose[k];
        if (now-earlier->ms >= age)
        {
            const float t = (float)(ms-earlier->ms)/(later->ms-earlier->ms);
            const float dh = later->yaw-earlier->yaw;
            out->ms = ms;
            out->xy.x = earlier->xy.x+t*(later->xy.x-earlier->xy.x);
            out->xy.y = earlier->xy.y+t*(later->xy.y-earlier->xy.y);
            out->yaw = earlier->yaw+t*atan2f(sinf(dh),cosf(dh));
            out->travel = earlier->travel+t*(later->travel-earlier->travel);
            return 1U;
        }
        later = earlier;
    }
    return 0U;
}

static void record_pose(void)
{
    const uint32_t now = HAL_GetTick();
    const s4_pose_t *prev = &track.pose[track.head];
    s4_pose_t current = { now, pos(), ops_jiao, 0.f }, before;
    if (track.poses)
    {
        if (now == prev->ms) return;
        current.travel = prev->travel+length(sub(current.xy,prev->xy));
    }
    track.head = (track.head+1U)%S4_POSES;
    track.pose[track.head] = current;
    if (track.poses < S4_POSES) ++track.poses;
    if (pose_at(now-S4_SPEED_MS,&before))
    {
        track.velocity.x = (current.xy.x-before.xy.x)*(1000.f/S4_SPEED_MS);
        track.velocity.y = (current.xy.y-before.xy.y)*(1000.f/S4_SPEED_MS);
        s4_dbg.ops_speed_mm_s = length(track.velocity);
    }
}

/* Return image-axis residual in mm, with the original mount signs. */
static s4_point_t residual(void)
{
    s4_point_t fl = ops_to_body(sub(track.target,pos()),ops_jiao);
    fl.x = -fl.x;
    return fl;
}

static uint8_t history_live(void)
{
    if (!track.locked) return 0U;
    s4_dbg.history_age_ms = HAL_GetTick()-track.stamp;
    s4_dbg.travel_mm = track.pose[track.head].travel-track.travel_at_fix;
    return s4_dbg.history_age_ms <= S4_BLIND_MS && s4_dbg.travel_mm <= S4_BLIND_MM;
}

/* Store only measured world points. Missing frames never refresh the
   travel/time budget. While moving a single wrong label cannot move the
   target to a side ring. At rest require three mutually consistent fixes. */
static uint8_t update_fix(s4_pose_t capture, s4_point_t point, uint8_t stopped)
{
    uint8_t support = 0U;
    s4_point_t sum = {0};
    if (track.fixes && capture.ms-track.fix[0].ms > S4_FRESH_MS) track.fixes=0U;
    if (stopped)
    {
        for (uint8_t i=0U; i<track.fixes; ++i)
        {
            if (length(sub(track.fix[i].xy,point)) > S4_AGREE_MM)
            {
                track.fixes = 0U;
                break;
            }
        }
    }

    if (track.fixes < S4_R2_HISTORY) ++track.fixes;
    for (uint8_t i=track.fixes-1U; i>0U; --i) track.fix[i]=track.fix[i-1U];
    track.fix[0].xy = point;
    track.fix[0].ms = capture.ms;
    for (uint8_t i=0U; i<track.fixes; ++i)
    {
        if (capture.ms-track.fix[i].ms > 2U*S4_FRESH_MS ||
            length(sub(track.fix[i].xy,point)) > S4_AGREE_MM) continue;
        sum = add(sum,track.fix[i].xy);
        ++support;
    }
    if (support < 3U) return 0U;

    track.target.x = sum.x/support;
    track.target.y = sum.y/support;
    track.stamp = capture.ms;
    track.travel_at_fix = capture.travel;
    track.locked = 1U;
    track.suspect = 0U;
    s4_dbg.goal = track.target;
    s4_dbg.using_ops = 0U;
    return 1U;
}

/* Service UART and OPS in motion and while braking. Only a genuine packet
   with bit 1 set can contribute a point. PnPRead checks token, age and seq. */
static uint8_t sample_r2(float *gyro, uint8_t stopped, uint8_t *updated)
{
    vision_pnp_t m;
    const uint8_t received = BSP_VISION_PnPRead(&m);
    *updated = 0U;
    if (!feedback(gyro)) return fail(20U);
    record_pose();
    if (!received) return 1U;

    track.have_reply = 1U;
    track.reply = m.rx_ms;
    s4_dbg.mask = m.mask;
    if (!(m.mask & R2_MASK))
    {
        if (track.empty < S4_EMPTY_FRAMES) ++track.empty;
        if (track.locked) s4_dbg.using_ops = 1U;
        return 1U;
    }

    track.empty = 0U;
    if (stopped && (fabsf(*gyro) > .06f || fabsf(angle_error()) > .025f ||
                    s4_dbg.ops_speed_mm_s > S4_QUIET_MM_S))
    {
        track.fixes = 0U;
        return 1U;
    }
    s4_pose_t capture;
    const uint32_t stamp = m.rx_ms-m.age_ms-S4_WIRE_MS;
    if ((track.fixes && (int32_t)(stamp-track.fix[0].ms) <= 0) ||
        !pose_at(stamp,&capture)) return 1U;

    const s4_point_t uv = { .1f*m.u10[R2_INDEX], .1f*m.v10[R2_INDEX] };
    const s4_point_t point = add(capture.xy,image_to_ops(uv,capture.yaw));
    if (track.locked)
    {
        const float innovation = length(sub(point,track.target));
        if (innovation > S4_INNOVATION_MM)
        {
            track.suspect = 1U;
            if (++track.mismatch >= 2U) return fail(25U);
            return 1U;
        }
        track.mismatch = 0U;
        if (innovation > S4_AGREE_MM || (stopped && length(uv)>S4_CENTER_MM))
            track.suspect = 1U;
    }
    *updated = update_fix(capture,point,stopped);
    if (*updated && length(sub(track.target,track.origin)) > S4_MAX_FIRST_MM)
        return fail(24U);
    return 1U;
}

/* Only the raised R2 calibration may command the chassis. Returning from
   here always leads to a stopped observation, never directly to transfer. */
static uint8_t drive(float vmax)
{
    const s4_point_t start = pos(), path = sub(track.target,start);
    const float total = length(path);
    float best = total;
    uint32_t began = HAL_GetTick(), progress = began, stop_time = 0U;
    uint8_t braking = 0U;
    if (!isfinite(total) || total > S4_MAX_FIRST_MM) return fail(24U);
    while (HAL_GetTick() - began < 9500U)
    {
        float gyro;
        uint8_t updated;
        if (!sample_r2(&gyro,0U,&updated)) return 0U;
        const uint32_t now = HAL_GetTick();
        const s4_point_t here = pos(), delta = sub(track.target,here), moved = sub(here,start);
        const float dist = length(delta), yaw = angle_error();
        s4_dbg.residual = residual();
        if (now-track.reply > S4_REPLY_MS) return fail(21U);
        /* A reversed sign or a swapped axis must not run a complete leg. */
        if (total > S4_POSITION_MM &&
            ((moved.x*path.x + moved.y*path.y) < -4.f*total ||
             fabsf(moved.x*path.y - moved.y*path.x) > 10.f*total ||
             length(moved) > total + 10.f)) return fail(25U);
        if (!history_live() || (recovery_slow && (track.empty || track.suspect)))
        {
            /* Budget exhausted. Stop and allow visual re-lock at rest. */
            Motor_Stop();
            return 1U;
        }
        if (s4_dbg.history_age_ms > S4_FRESH_MS || track.suspect)
            s4_dbg.using_ops = 1U;
        if (dist <= S4_POSITION_MM && fabsf(yaw) < .012f)
        {
            if (!braking) { Motor_Stop(); stop_time = HAL_GetTick(); braking = 1U; }
            else if (fabsf(gyro) > .06f || s4_dbg.ops_speed_mm_s > S4_QUIET_MM_S)
                stop_time = now;
            else if (now-stop_time >= S4_STILL_MS) return 1U;
        }
        else
        {
            const s4_point_t fl = ops_to_body(delta,ops_jiao);
            const float w = fmaxf(-.25f,fminf(.25f,4.f*yaw-.22f*gyro));
            float gain = 0.f;
            if (dist+.6f < best || braking) { best = dist; progress = now; }
            if (now-progress > 1000U) return fail(26U);
            braking = 0U;
            if (dist > S4_POSITION_MM)
            {
                float speed = (dist < 25.f || s4_dbg.using_ops) ? S4_FINE_SPEED : vmax;
                float remaining = dist;
                if (s4_dbg.using_ops)
                {
                    /* Velocity only anticipates braking. OPS already includes
                       the travelled distance, so never integrate it twice. */
                    float closing = (delta.x*track.velocity.x+delta.y*track.velocity.y)/dist;
                    remaining -= fminf(.5f*dist,S4_BRAKE_S*fmaxf(0.f,closing));
                }
                gain = fminf(3.6f*remaining,speed)/dist;
            }
            base_control(gain*fl.x,gain*fl.y,w);
        }
        base_pose_delay(10U);
    }
    return fail(27U);
}

/* At rest prefer three actual R2 observations. If the gripper still hides
   the ring, require three fresh empty replies and a settled, live OPS fix. */
static uint8_t observe_r2(void)
{
    const uint32_t start = HAL_GetTick();
    uint32_t quiet = start;
    Motor_Stop();
    /* Also sample the run-out after the stop. A single 170 ms gap would
       smear the 50 ms speed estimate and the timestamps of late frames. */
    do
    {
        base_pose_delay(10U);
        record_pose();
    } while (HAL_GetTick()-start < S4_STILL_MS);
    BSP_VISION_PnPBegin();
    track.fixes = track.empty = 0U;
    while (HAL_GetTick()-start < S4_SAMPLE_MS)
    {
        uint8_t updated;
        float gyro;
        if (!sample_r2(&gyro,1U,&updated)) return 0U;
        const uint32_t now = HAL_GetTick();
        const uint8_t live = history_live();
        if (updated) return 1U;
        if (track.locked && now-track.reply > S4_REPLY_MS) return fail(21U);
        if (fabsf(gyro) > .06f || fabsf(angle_error()) >= .012f ||
            s4_dbg.ops_speed_mm_s > S4_QUIET_MM_S) quiet = now;
        if (live && !track.suspect && track.empty >= S4_EMPTY_FRAMES &&
            now-quiet >= S4_STILL_MS && now-track.reply <= S4_FRESH_MS &&
            length(sub(track.target,pos())) <= S4_CENTER_MM)
        {
            return 1U;
        }
        base_pose_delay(10U);
    }
    return fail(track.have_reply ? 22U : 21U);
}

void S4_Clear(void)
{
    s4_debug_t empty = {0};
    s4_dbg = empty;
    memset(&track,0,sizeof(track));
}

static uint8_t calibrate_from_rest(uint8_t observe_only)
{
    float previous = 0.f;
    uint8_t pass;
    record_pose();
    s4_dbg.state = 2U;
    for (pass=0U; pass<S4_MAX_PASSES; ++pass)
    {
        if (!observe_r2()) return 0U;
        s4_dbg.residual = residual();
        const float error = length(s4_dbg.residual);
        if (error <= S4_CENTER_MM)
        {
            Motor_Stop();
            BSP_VISION_Idle();
            /* Both completion paths hand off to the same fixed-angle batch. */
            s4_dbg.ops_finish = s4_dbg.using_ops;
            s4_dbg.state = 0U;
            s4_dbg.ready = 1U;
            return 1U;
        }
        if (observe_only) return fail(25U);
        if (pass && error > previous+3.f) return fail(25U);
        previous = error;
        if (!drive(!recovery_slow && error>35.f ? S4_MAX_SPEED : S4_FINE_SPEED)) return 0U;
    }
    return fail(28U);
}

uint8_t S4_Calibrate(void)
{
    S4_Clear();
    base_pose_poll();
    track.origin = pos();
    s4_dbg.heading = ops_jiao;
    reference_epoch = ops_discontinuities();
    recovery_observe_only = recovery_slow = 0U;
    return calibrate_from_rest(0U);
}

uint8_t S4_Reacquire(uint8_t reason)
{
    /* Hold the original yaw and origin. No previous batch or timed-out
       image can release the arm. A fresh camera token and 3 fixes are needed. */
    const s4_point_t origin = track.origin;
    const float heading = s4_dbg.heading;
    base_pose_poll();
    /* A transient stall or leg timeout gets one low-speed recovery after
       a fresh stationary fix. A repeated stall, inconsistent direction or
       lost coordinate frame requires confirmed R2 at the claw centre. */
    if (reason == 25U || reference_epoch != ops_discontinuities())
        recovery_observe_only = 1U;
    if (reason == 26U || reason == 27U || reason == 28U)
    {
        if (recovery_slow) recovery_observe_only = 1U;
        recovery_slow = 1U;
    }
    S4_Clear();
    track.origin = origin;
    s4_dbg.heading = heading;
    if (reference_epoch != ops_discontinuities())
    {
        /* No new driving is allowed in a changed coordinate frame. */
        reference_epoch = ops_discontinuities();
        track.origin = pos();
    }
    return calibrate_from_rest(recovery_observe_only);
}
