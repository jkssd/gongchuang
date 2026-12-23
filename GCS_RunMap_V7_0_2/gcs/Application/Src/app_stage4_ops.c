#include "app_stage4_ops.h"
#include "main.h"
#include "Base_motor.h"
#include "ops.h"
#include "bsp_vision.h"
#include <math.h>
#include <string.h>

/* Travel and gains for first bench tests. No encoder or pose reset at a ring. */
#define S4_MAX_SPEED     120.0f
#define S4_FINE_SPEED     40.0f
#define S4_RECOVERY_SPEED 32.0f
#define S4_MAX_W           0.40f
#define S4_MAX_HEADING_ERR 0.35f      /* 合并校准时的最大允许航向偏差，弧度 */
#define S4_YAW_TOL_RAD     0.010472f  /* 0.6° */
#define S4_LINE_AGREE_RAD  0.0261799f /* 相邻观测的目标航向相差不超过 1.5° */
#define S4_LINE_TOL_10     10         /* 圆心连线水平容差 1° */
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
/* Read-only observation for the post-job OPS handoff. These fields never
   steer or release the calibration controller from the V7.0.2 archive. */
static s4_point_t first_fix;
static float first_yaw;
static uint8_t have_first;
static uint8_t recovery_observe_only, recovery_slow;

/* Both ring stations. A missing R2 bit is different from a missing UART reply.
   A new fix requires 3 agreeing observations, never 3 extrapolations. */
#define S4_REPLY_MS        550U
#define S4_R2_HISTORY        7U   /* 最近七个实测世界坐标，至少三帧一致 */
#define S4_JUMP_FRAMES       5U   /* 同一异常位置须同时满足帧数和持续时间 */
#define S4_JUMP_MS         180U
#define S4_JUMP_AGREE_MM   4.0f
#define S4_KF_Q_MM2_S      1.5f   /* 静止圆环在 OPS 坐标系中的漂移方差率 */
#define S4_KF_R_MM2        0.64f  /* 一组观测的测量方差初值 */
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
    s4_point_t velocity, origin, target, jump_point;
    float target_variance;
    uint32_t jump_started, jump_latest;
    uint32_t stamp, reply;
    float travel_at_fix, line_heading, fix_yaw;
    uint32_t line_stamp, still_since;
    uint8_t line_samples, map_verified;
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

static float wrap(float a) { return atan2f(sinf(a), cosf(a)); }
static float angle_error(void) { return wrap(s4_dbg.heading - ops_jiao); }

/* 同帧圆心连线提供航向，R2 提供位移。以拍摄时刻的 OPS 航向抵消图像延迟，
   只接受三次一致的实测值。看不见连线时保持已有目标航向。 */
static void observe_heading(const vision_pnp_t *m, const s4_pose_t *capture)
{
    s4_dbg.line_count = m->line_count;
    s4_dbg.line_tenths = m->line_tenths;
    if (m->line_count < 2U)
    {
        track.line_samples = 0U;
        return;
    }
    if (track.line_samples && (int32_t)(capture->ms - track.line_stamp) <= 0) return;
    const float observed = wrap(capture->yaw - m->line_tenths * (3.14159265f / 1800.f));
    const float diff = wrap(observed - track.line_heading);
    if (!track.line_samples || capture->ms - track.line_stamp > S4_FRESH_MS ||
        fabsf(diff) > S4_LINE_AGREE_RAD)
    {
        track.line_heading = observed;
        track.line_samples = 1U;
    }
    else
    {
        track.line_heading = wrap(track.line_heading + .4f * diff);
        if (track.line_samples < 3U) ++track.line_samples;
    }
    track.line_stamp = capture->ms;
    if (track.line_samples >= 3U) s4_dbg.heading = track.line_heading;
}

static uint8_t feedback(float *gyro)
{
    base_pose_poll();
    return get_yaw_rate(gyro) && isfinite(*gyro) && ops_pose_fresh() &&
           reference_epoch == ops_discontinuities() && isfinite(get_x()) &&
           isfinite(get_y()) && isfinite(ops_jiao) && fabsf(angle_error()) < S4_MAX_HEADING_ERR;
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

static uint8_t yaw_shifted(float yaw)
{
    return track.locked && fabsf(wrap(yaw - track.fix_yaw)) > S4_YAW_TOL_RAD;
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
    uint8_t support = 0U, accepted = 0U;
    s4_point_t sum = {0};
    if (track.fixes && capture.ms-track.fix[0].ms > S4_FRESH_MS) track.fixes=0U;
    /* 静止时也保留其余好帧。单个异常点不能把整个窗口清空。 */
    if (track.fixes < S4_R2_HISTORY) ++track.fixes;
    for (uint8_t i=track.fixes-1U; i>0U; --i) track.fix[i]=track.fix[i-1U];
    track.fix[0].xy = point;
    track.fix[0].ms = capture.ms;
    for (uint8_t i=0U; i<track.fixes; ++i)
    {
        if (capture.ms-track.fix[i].ms > 2U*S4_FRESH_MS ||
            length(sub(track.fix[i].xy,point)) > S4_AGREE_MM) continue;
        if (stopped)
        {
            /* 静止确认要求组内任意两个点都在容差内。只跳过离群样本。 */
            uint8_t agrees = 1U;
            for (uint8_t j=0U; j<i; ++j)
                if ((accepted & (1U<<j)) &&
                    length(sub(track.fix[i].xy,track.fix[j].xy)) > S4_AGREE_MM)
                {
                    agrees = 0U;
                    break;
                }
            if (!agrees) continue;
            accepted |= 1U<<i;
        }
        sum = add(sum,track.fix[i].xy);
        ++support;
    }
    if (support < 3U) return 0U;

    const s4_point_t measured = {sum.x/support, sum.y/support};
    /* 圆环在场地上静止。对已经按采集时刻变换到 OPS 的坐标做卡尔曼更新，
       避免把小车自身的移动滤成滞后。停车复核或显著转向后以新实测组重置。 */
    if (!track.locked || stopped || yaw_shifted(capture.yaw))
    {
        track.target = measured;
        track.target_variance = S4_KF_R_MM2;
    }
    else
    {
        const float prior = track.target_variance + S4_KF_Q_MM2_S * .001f * (capture.ms-track.stamp);
        const float k = prior / (prior + S4_KF_R_MM2);
        track.target.x += k * (measured.x-track.target.x);
        track.target.y += k * (measured.y-track.target.y);
        track.target_variance = (1.f-k) * prior;
    }
    if (stopped && track.line_samples>=3U && track.line_stamp==capture.ms &&
        (!have_first || fabsf(wrap(capture.yaw-first_yaw))>.006f)) {
        first_fix=track.target;
        first_yaw=capture.yaw;
        have_first=1U;
    }
    track.stamp = capture.ms;
    track.travel_at_fix = capture.travel;
    track.fix_yaw = capture.yaw;
    track.locked = 1U;
    track.suspect = 0U;
    s4_dbg.goal = track.target;
    s4_dbg.using_ops = 0U;
    return 1U;
}

/* 连续异常必须指向同一个场地位置才算跳到另一个目标。
   离散跳点只丢弃，继续按已有目标低速校准，不更新实测有效期。 */
static uint8_t reject_jump(s4_point_t point, uint32_t stamp)
{
    track.suspect = 1U;
    s4_dbg.using_ops = 1U;
    ++s4_dbg.rejected;
    if (!track.mismatch || stamp-track.jump_latest > S4_FRESH_MS ||
        length(sub(point, track.jump_point)) > S4_JUMP_AGREE_MM)
    {
        track.jump_point = point;
        track.jump_started = stamp;
        track.mismatch = 1U;
    }
    else if (track.mismatch < S4_JUMP_FRAMES) ++track.mismatch;
    track.jump_latest = stamp;
    if (track.mismatch >= S4_JUMP_FRAMES && stamp-track.jump_started >= S4_JUMP_MS)
        return fail(25U);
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
    if (stopped && (fabsf(*gyro) > .06f || s4_dbg.ops_speed_mm_s > S4_QUIET_MM_S))
    {
        track.still_since = HAL_GetTick();
        track.fixes = track.empty = 0U;
    }
    if (!received) return 1U;

    track.have_reply = 1U;
    track.reply = m.rx_ms;
    s4_dbg.mask = m.mask;
    s4_pose_t capture;
    const uint32_t stamp = m.rx_ms - m.age_ms - S4_WIRE_MS;
    if ((stopped && (int32_t)(stamp - track.still_since) < 0) ||
        (track.fixes && (int32_t)(stamp - track.fix[0].ms) <= 0) ||
        !pose_at(stamp, &capture)) return 1U;
    if (!(m.mask & R2_MASK))
    {
        observe_heading(&m, &capture);
        if (fabsf(angle_error()) >= S4_MAX_HEADING_ERR) return fail(20U);
        track.mismatch = 0U; /* 空帧不能把前后两次跳框拼成一次连续偏移。 */
        if (track.empty < S4_EMPTY_FRAMES) ++track.empty;
        if (track.locked) s4_dbg.using_ops = 1U;
        return 1U;
    }

    track.empty = 0U;
    const s4_point_t uv = { .1f*m.u10[R2_INDEX], .1f*m.v10[R2_INDEX] };
    const s4_point_t point = add(capture.xy,image_to_ops(uv,capture.yaw));
    const uint8_t turned = yaw_shifted(capture.yaw);
    if (track.locked)
    {
        const float innovation = length(sub(point,track.target));
        /* 实际转向时保留原有爪心投影变化余量。跳框不能改变航向或刷新历史。 */
        if (innovation > (turned ? S4_BLIND_MM : S4_INNOVATION_MM))
            return reject_jump(point, stamp);
        track.mismatch = 0U;
        if (innovation > S4_AGREE_MM || (stopped && length(uv)>S4_CENTER_MM))
            track.suspect = 1U;
    }
    observe_heading(&m, &capture);
    if (fabsf(angle_error()) >= S4_MAX_HEADING_ERR) return fail(20U);
    if (turned && !stopped && fabsf(angle_error()) > S4_YAW_TOL_RAD)
    {
        track.fixes = 0U;
        return 1U;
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
    s4_point_t start = pos(), path = sub(track.target,start);
    float total = length(path);
    float best = total + 80.f * fabsf(angle_error());
    uint32_t began = HAL_GetTick(), progress = began;
    if (!isfinite(total) || total > S4_MAX_FIRST_MM) return fail(24U);
    while (HAL_GetTick() - began < 9500U)
    {
        float gyro;
        uint8_t updated;
        const float last_fix_yaw = track.fix_yaw;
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
        if (updated && yaw_shifted(last_fix_yaw))
        {
            /* 三帧重锁后的平移方向也要更新，避免把转动引起的偏移当成走偏。 */
            start = here;
            path = delta;
            total = dist;
            best = dist + 80.f * fabsf(yaw);
            if (total > S4_MAX_FIRST_MM) return fail(24U);
        }
        if (!history_live() || (recovery_slow && track.empty >= S4_EMPTY_FRAMES))
        {
            /* Budget exhausted. Stop and allow visual re-lock at rest. */
            Motor_Stop();
            return 1U;
        }
        if (s4_dbg.history_age_ms > S4_FRESH_MS || track.suspect)
            s4_dbg.using_ops = 1U;
        /* 只在复测中检查静止时间。即使只剩航向误差也必须持续收敛。 */
        if (dist <= S4_POSITION_MM && fabsf(yaw) <= S4_YAW_TOL_RAD) return 1U;
        {
            const s4_point_t fl = ops_to_body(delta,ops_jiao);
            const float wmax = recovery_slow ? .25f : S4_MAX_W;
            const float w = fmaxf(-wmax, fminf(wmax, 5.f*yaw - .22f*gyro));
            const float remaining_error = dist + 80.f * fabsf(yaw);
            float gain = 0.f;
            if (remaining_error + .6f < best) { best = remaining_error; progress = now; }
            if (now-progress > 1000U) return fail(26U);
            if (dist > S4_POSITION_MM)
            {
                const float speed = (s4_dbg.using_ops || recovery_slow) ? S4_RECOVERY_SPEED :
                                    (dist < 25.f ? S4_FINE_SPEED : vmax);
                float remaining = dist;
                if (s4_dbg.using_ops)
                {
                    /* Velocity only anticipates braking. OPS already includes
                       the travelled distance, so never integrate it twice. */
                    float closing = (delta.x*track.velocity.x+delta.y*track.velocity.y)/dist;
                    remaining -= fminf(.5f*dist,S4_BRAKE_S*fmaxf(0.f,closing));
                }
                gain = fminf((s4_dbg.using_ops || recovery_slow ? 3.6f : 4.8f)*remaining, speed)/dist;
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
    Motor_Stop();
    track.still_since = start;
    /* 保持同一条 PnP 数据流，停车稳定与采集新帧并行。 */
    track.fixes = track.empty = 0U;
    while (HAL_GetTick()-start < S4_SAMPLE_MS)
    {
        uint8_t updated;
        float gyro;
        if (!sample_r2(&gyro,1U,&updated)) return 0U;
        const uint32_t now = HAL_GetTick();
        const uint8_t live = history_live();
        if (updated && now - track.still_since >= S4_STILL_MS) return 1U;
        if (track.locked && now-track.reply > S4_REPLY_MS) return fail(21U);
        if (live && !yaw_shifted(ops_jiao) && !track.suspect && track.empty >= S4_EMPTY_FRAMES &&
            now-track.still_since >= S4_STILL_MS && now-track.reply <= S4_FRESH_MS &&
            (length(sub(track.target,pos())) <= S4_CENTER_MM ||
             (!recovery_slow && length(sub(track.target,pos())) + s4_dbg.travel_mm <= S4_BLIND_MM)))
        {
            /* 起步前已锁定或停车时短暂遮挡，仍可按历史实测组和当前 OPS 低速补正。
               保留原始时间和累计路程上限，最终放行仍需圆心和航向同时达标。 */
            s4_dbg.using_ops = 1U;
            return 1U;
        }
        base_pose_delay(10U);
    }
    return fail(track.have_reply ? 22U : 21U);
}

void S4_Clear(void)
{
    s4_debug_t empty = {0};
    have_first=0U;
    s4_dbg = empty;
    memset(&track,0,sizeof(track));
}

uint8_t S4_MapFix(s4_point_t *goal)
{
    if (!track.map_verified || !s4_dbg.ready || s4_dbg.ops_finish ||
        HAL_GetTick()-track.stamp > S4_FRESH_MS || !ops_pose_fresh() ||
        reference_epoch != ops_discontinuities()) return 0U;
    *goal = track.target;
    return 1U;
}

static uint8_t centered(void)
{
    const uint8_t level = s4_dbg.line_count < 2U ||
        (s4_dbg.line_tenths >= -S4_LINE_TOL_10 && s4_dbg.line_tenths <= S4_LINE_TOL_10);
    return length(residual()) <= S4_CENTER_MM && fabsf(angle_error()) <= S4_YAW_TOL_RAD && level;
}

/* Recheck the stopped position from disjoint frames before committing a map
   reference. A missing second group never blocks an already valid local fix.
   A confirmed displacement goes through the normal fine positioning loop. */
static uint8_t check_stopped_fix(void)
{
    const uint32_t start = HAL_GetTick();
    const s4_point_t first = track.target;
    track.fixes = track.line_samples = 0U;
    track.still_since = start;
    while (HAL_GetTick()-start < 450U)
    {
        uint8_t updated;
        float gyro;
        base_pose_delay(10U);
        if (!sample_r2(&gyro,1U,&updated)) return 0U;
        if (!updated || HAL_GetTick()-track.still_since < S4_STILL_MS) continue;
        s4_dbg.residual = residual();
        if (!centered()) return 2U;
        track.map_verified = track.line_samples >= 3U &&
            track.line_stamp == track.stamp && length(sub(track.target,first)) <= S4_AGREE_MM;
        return 1U;
    }
    /* No map update on a dropout. Reject evidence of motion or a conflicting fix. */
    if (track.suspect || track.mismatch || track.still_since != start ||
        !centered())
        return fail(22U);
    return 1U;
}

static uint8_t calibrate_from_rest(uint8_t observe_only)
{
    float previous = 0.f, previous_yaw = 0.f;
    uint8_t pass;
    record_pose();
    s4_dbg.state = 2U;
    BSP_VISION_PnPBegin();
    for (pass=0U; pass<S4_MAX_PASSES; ++pass)
    {
        if (!observe_r2()) return 0U;
        s4_dbg.residual = residual();
        uint8_t aligned = centered();
        if (aligned && !s4_dbg.using_ops)
        {
            const uint8_t checked = check_stopped_fix();
            if (!checked) return 0U;
            aligned = checked == 1U;
        }
        if (aligned)
        {
            Motor_Stop();
            BSP_VISION_Idle();
            /* Both completion paths hand off to the same fixed-angle batch. */
            s4_dbg.ops_finish = s4_dbg.using_ops;
            s4_dbg.state = 0U;
            s4_dbg.ready = 1U;
            return 1U;
        }
        const float error = length(s4_dbg.residual);
        if (observe_only) return fail(25U);
        if (pass && error > previous+3.f &&
            fabsf(wrap(ops_jiao - previous_yaw)) <= S4_YAW_TOL_RAD) return fail(25U);
        previous = error;
        previous_yaw = ops_jiao;
        if (!drive(!recovery_slow && error>35.f ? S4_MAX_SPEED : S4_FINE_SPEED)) return 0U;
    }
    return fail(28U);
}

uint8_t S4_Calibrate(float heading_deg)
{
    S4_Clear();
    base_pose_poll();
    track.origin = pos();
    s4_dbg.heading = heading_deg * (3.14159265f / 180.f);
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

uint8_t S4_RelativeFix(s4_point_t *delta)
{
    s4_point_t last;
    if (!have_first || !S4_MapFix(&last) ||
        fabsf(wrap(first_yaw-track.fix_yaw))>.006f) return 0;
    *delta=sub(first_fix,last);
    have_first=0;
    return 1;
}
void S4_ShiftFix(s4_point_t delta)
{
    track.target=add(track.target,delta);
    s4_dbg.goal=track.target;
}

