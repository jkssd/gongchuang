#include "bsp_raw_track.h"
#include "bsp_vision.h"
#include "bsp_claw.h"
#include "Base_motor.h"
#include "ops.h"
#include "v7_nav.h"
#include "v7_config.h"
#include "tower_lite.h"     /* tower_qianhou_move / tower_qianhou_stow */
#include "tower_axis.h"     /* 塔吊三轴完整控制（移植自原工程 zhuan_pan.c） */
#include "tower_arm.h"      /* 塔吊业务动作（移植自原工程 tower_task.c） */
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================
   前半部分服务独立手眼标定工具的原有视觉伺服接口；
   阶段三自动夹取走后面的 RawTrack_Stage3Grab()。
   ============================================================ */

/* ===== 跟踪状态（定义处；ST-LINK 可按符号直读） ===== */
volatile uint32_t raw_track_dbg_frames = 0;   /* 收到模式2帧数 */
volatile uint32_t raw_track_dbg_found = 0;    /* 其中看到目标色的帧数 */
volatile uint32_t raw_track_dbg_stable = 0;   /* 当前连续在窗内帧数 */
volatile uint32_t raw_track_dbg_stale = 0;    /* 视觉断流次数 */
volatile uint32_t raw_track_dbg_retries = 0;  /* 重发识别请求次数 */
volatile int32_t  raw_track_dbg_dx = 0;       /* 滤波后偏差 X（像素） */
volatile int32_t  raw_track_dbg_dy = 0;       /* 滤波后偏差 Y（像素） */
volatile int32_t  raw_track_dbg_qianhou = 0;  /* 当前伸缩目标角（度） */
volatile int32_t  raw_track_dbg_w = 0;        /* 当前锁头角速度（rad/s ×1000） */

static float    rt_dxf = 0.0f;      /* 偏差低通 X */
static float    rt_dyf = 0.0f;      /* 偏差低通 Y */
static float    rt_vf  = 0.0f;      /* 前向速度（斜坡后） */
static float    rt_vl  = 0.0f;      /* 左向速度（斜坡后） */
static float    rt_qianhou = 0.0f;  /* 前后伸缩轴目标角 */
static float    rt_rel0 = 0.0f;     /* 锁头基准（进入跟随时朝向） */
static float    rt_x0 = 0.0f;       /* 追踪起点 X（OPS 围栏/丢料回位用） */
static float    rt_y0 = 0.0f;       /* 追踪起点 Y */
static uint32_t rt_frame_ms = 0;    /* 最近一帧视觉时刻 */
static uint32_t rt_found_ms = 0;    /* 最近一次看到物料时刻 */
static uint32_t rt_tick_ms  = 0;    /* 上一拍时刻（算 dt） */
static uint8_t  rt_stale = 0;       /* 视觉断流 */
static uint8_t  rt_outside = 0;     /* 原始偏差越界（逃料） */
static uint8_t  rt_arm_on = 0;      /* 伸缩轴积分是否已启动 */
static uint8_t  rt_stable = 0;      /* 连续在窗帧数 */
static uint8_t  rt_return_on_loss = 1;  /* 丢目标是否回起点 */
static int16_t  rt_latest_dx = 0;   /* 最新原始偏差（闭爪居中判定用） */
static int16_t  rt_latest_dy = 0;

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              初始化一次跟随（对应原工程 zhui_zong_init + zhui_zong_run_lian 开头）
//  @Sample usage:     RawTrack_Init();
//------------------------------------------------------------------------------------------------------------------*/
void RawTrack_Init(void)
{
    rt_dxf = rt_dyf = 0.0f;
    rt_vf  = rt_vl  = 0.0f;
    rt_qianhou = RAW_TRACK_QIANHOU_START;   /* 原工程 zhui_zong_init(200)，这里 220 与工作位一致 */
    rt_stable = 0;
    rt_stale = 0;
    rt_outside = 0;
    rt_arm_on = 0;
    rt_latest_dx = rt_latest_dy = 0;
    rt_return_on_loss = 1;

    rt_rel0 = get_yaw_rel();                /* 锁头基准：追踪全程锁进入时朝向 */
    rt_x0   = get_x();                      /* 追踪起点：位移围栏/丢料回位原点 */
    rt_y0   = get_y();

    rt_frame_ms = HAL_GetTick();
    rt_found_ms = rt_frame_ms;
    rt_tick_ms  = rt_frame_ms;

    raw_track_dbg_frames = 0;
    raw_track_dbg_found = 0;
    raw_track_dbg_stable = 0;
    raw_track_dbg_stale = 0;
    raw_track_dbg_retries = 0;
    raw_track_dbg_dx = 0;
    raw_track_dbg_dy = 0;
    raw_track_dbg_qianhou = (int32_t)rt_qianhou;
    raw_track_dbg_w = 0;
}

void RawTrack_SetReturnOnLoss(uint8_t on)
{
    rt_return_on_loss = on ? 1U : 0U;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              发出停车指令并清零速度/伸缩积分状态
//  @Sample usage:     RawTrack_Stop();
//------------------------------------------------------------------------------------------------------------------*/
void RawTrack_Stop(void)
{
    rt_vf = 0.0f;
    rt_vl = 0.0f;
    rt_arm_on = 0;
    base_control(0.0f, 0.0f, 0.0f);
    Motor_Stop();
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              一拍视觉伺服（完整移植原工程 zhui_servo_tick）
//                      1) 解模式2帧  2) 偏差低通  3) 底盘速度(vf/vl)
//                      4) 前后伸缩轴积分  5) 丢料回起点  6) OPS围栏
//                      7) Y限位  8) 速度斜坡/限速  9) 锁头  10) 下发
//  @return            0=无新帧 1=新帧且看到物料 2=新帧但没看到物料
//------------------------------------------------------------------------------------------------------------------*/
uint8_t RawTrack_ServoTick(void)
{
    uint8_t  ret = 0;
    uint32_t now = HAL_GetTick();
    uint32_t dt_ms = now - rt_tick_ms;
    float    df = 0.0f, dl = 0.0f;
    float    vf_cmd = 0.0f, vl_cmd = 0.0f;

    rt_tick_ms = now;
    if (dt_ms > RAW_TRACK_DT_MAX_MS) dt_ms = RAW_TRACK_DT_MAX_MS;

    BSP_VISION_Poll();

    /* ---------- 1) 解新帧 ---------- */
    if (vision_raw_new)
    {
        vision_raw_new = 0;
        ret = vision_raw_found ? 1U : 2U;
        raw_track_dbg_frames++;

        if (vision_raw_found)
        {
            rt_found_ms = now;
            raw_track_dbg_found++;
        }
        rt_latest_dx = vision_raw_dx;
        rt_latest_dy = vision_raw_dy;
        /* 原始偏差越界（逃出视野）：不能靠低通把逃料压回窗口 */
        rt_outside = (uint8_t)(vision_raw_found &&
                     (vision_raw_dx > 35 || vision_raw_dx < -35 ||
                      vision_raw_dy > 35 || vision_raw_dy < -35));

        rt_frame_ms = now;
        rt_stale = 0;
    }

    /* ---------- 视觉断流：停车并清状态，绝不带旧误差继续走 ---------- */
    if (now - rt_frame_ms >= RAW_TRACK_FRAME_TIMEOUT_MS)
    {
        if (rt_stale == 0)
        {
            Motor_Stop();
            raw_track_dbg_stale++;
        }
        rt_stale = 1;
        rt_arm_on = 0;
        rt_vf = rt_vl = 0.0f;
        rt_dxf = rt_dyf = 0.0f;
        rt_stable = 0;
        raw_track_dbg_stable = 0;
        get_yaw_rel();                  /* 顺带喂 OPS 实时解算 */
        return 0;
    }

    /* ---------- 2) 偏差低通（只对新帧滤波，帧间沿用） ---------- */
    if (ret == 1U)
    {
        rt_dxf += RAW_TRACK_FILTER_ALPHA * ((float)rt_latest_dx - rt_dxf);
        rt_dyf += RAW_TRACK_FILTER_ALPHA * ((float)rt_latest_dy - rt_dyf);
        raw_track_dbg_dx = (int32_t)rt_dxf;
        raw_track_dbg_dy = (int32_t)rt_dyf;
    }

    /* ---------- 3)+4) 底盘速度 + 前后伸缩轴积分 ---------- */
    if (vision_raw_found)
    {
        /* 原工程：dx右正→后退对准；dy下正→左移对准 */
        vf_cmd = -RAW_TRACK_KP_F * rt_dxf;
        vl_cmd =  RAW_TRACK_KP_L * rt_dyf;

        /* 机械臂按 dy 累计伸缩角；新找到料时不补算前面的等待时间 */
        if (rt_arm_on == 0U)
        {
            dt_ms = 0U;
        }
        rt_arm_on = 1U;
        {
            float arm_rate = RAW_TRACK_KI_T * rt_dyf;
            float arm_step;
            float old_target = rt_qianhou;

            if (arm_rate >  RAW_TRACK_ARM_RATE_MAX) arm_rate =  RAW_TRACK_ARM_RATE_MAX;
            if (arm_rate < -RAW_TRACK_ARM_RATE_MAX) arm_rate = -RAW_TRACK_ARM_RATE_MAX;

            arm_step = arm_rate * (float)dt_ms * 0.001f;
            if (arm_step >  RAW_TRACK_ARM_STEP_MAX) arm_step =  RAW_TRACK_ARM_STEP_MAX;
            if (arm_step < -RAW_TRACK_ARM_STEP_MAX) arm_step = -RAW_TRACK_ARM_STEP_MAX;

            rt_qianhou += arm_step;
            if (rt_qianhou < 0.0f) rt_qianhou = 0.0f;
            if (rt_qianhou > RAW_TRACK_QIANHOU_MAX) rt_qianhou = RAW_TRACK_QIANHOU_MAX;

            /* 新帧或伸缩角有变化才下发，避免刷爆步进总线 */
            if (ret == 1U || rt_qianhou != old_target)
            {
                tower_qianhou_move(rt_qianhou);
            }
            raw_track_dbg_qianhou = (int32_t)rt_qianhou;
        }
    }
    else
    {
        rt_arm_on = 0U;
    }

    /* ---------- 5)~9) OPS 围栏 / 丢料回位 / Y限位 / 斜坡 / 锁头 ---------- */
    {
        float rel = get_yaw_rel();               /* 顺带喂 OPS 解算，也是锁头反馈 */
        float h   = ops_jiao;                    /* 当前场地航向 rad */
        float dxf = get_x() - rt_x0;             /* 起点以来场地位移 mm */
        float dyf = get_y() - rt_y0;
        float w = 0.0f;

        df =  dxf * cosf(h) + dyf * sinf(h);     /* 车体前向已走 */
        dl = -dxf * sinf(h) + dyf * cosf(h);     /* 车体左向已走 */

        /* 5) 短暂漏检先停留；持续丢料才回起点（闭爪阶段关闭） */
        if (vision_raw_found == 0 && rt_return_on_loss &&
            now - rt_found_ms >= RAW_TRACK_LOST_HOLD_MS)
        {
            vf_cmd = -RAW_TRACK_KP_BACK * df;
            vl_cmd = -RAW_TRACK_KP_BACK * dl;
            if (vf_cmd >  RAW_TRACK_BACK_VMAX) vf_cmd =  RAW_TRACK_BACK_VMAX;
            if (vf_cmd < -RAW_TRACK_BACK_VMAX) vf_cmd = -RAW_TRACK_BACK_VMAX;
            if (vl_cmd >  RAW_TRACK_BACK_VMAX) vl_cmd =  RAW_TRACK_BACK_VMAX;
            if (vl_cmd < -RAW_TRACK_BACK_VMAX) vl_cmd = -RAW_TRACK_BACK_VMAX;
        }

        /* 6) OPS 位移围栏：离追踪起点不超过 300mm */
        if (df >  RAW_TRACK_CAR_WEI && vf_cmd > 0.0f) vf_cmd = 0.0f;
        if (df < -RAW_TRACK_CAR_WEI && vf_cmd < 0.0f) vf_cmd = 0.0f;
        if (dl >  RAW_TRACK_CAR_WEI && vl_cmd > 0.0f) vl_cmd = 0.0f;
        if (dl < -RAW_TRACK_CAR_WEI && vl_cmd < 0.0f) vl_cmd = 0.0f;

        /* 7) 原料区 Y 限位线：只消速度的 +Y 分量（防撞转盘） */
        if (get_y() >= RAW_TRACK_Y_LIMIT_MM)
        {
            float vy = vf_cmd * sinf(h) + vl_cmd * cosf(h);
            if (vy > 0.0f)
            {
                vf_cmd -= vy * sinf(h);
                vl_cmd -= vy * cosf(h);
            }
        }

        /* 8) 速度斜坡：每拍最多变化 10mm/s */
        if      (rt_vf < vf_cmd - RAW_TRACK_CAR_DV) rt_vf += RAW_TRACK_CAR_DV;
        else if (rt_vf > vf_cmd + RAW_TRACK_CAR_DV) rt_vf -= RAW_TRACK_CAR_DV;
        else                                         rt_vf  = vf_cmd;

        if      (rt_vl < vl_cmd - RAW_TRACK_CAR_DV) rt_vl += RAW_TRACK_CAR_DV;
        else if (rt_vl > vl_cmd + RAW_TRACK_CAR_DV) rt_vl -= RAW_TRACK_CAR_DV;
        else                                         rt_vl  = vl_cmd;

        /* 限速 */
        if (rt_vf >  RAW_TRACK_CAR_VMAX) rt_vf =  RAW_TRACK_CAR_VMAX;
        if (rt_vf < -RAW_TRACK_CAR_VMAX) rt_vf = -RAW_TRACK_CAR_VMAX;
        if (rt_vl >  RAW_TRACK_CAR_VMAX) rt_vl =  RAW_TRACK_CAR_VMAX;
        if (rt_vl < -RAW_TRACK_CAR_VMAX) rt_vl = -RAW_TRACK_CAR_VMAX;

        /* 9) 锁头：车头漂出死区才纠（werr=基准-当前） */
        {
            float werr = rt_rel0 - rel;
            while (werr >  180.0f) werr -= 360.0f;
            while (werr < -180.0f) werr += 360.0f;
            if (werr > RAW_TRACK_W_DEAD || werr < -RAW_TRACK_W_DEAD)
            {
                w = RAW_TRACK_KP_W * werr * 0.01745329252f;   /* 度→rad/s */
                if (w >  RAW_TRACK_W_MAX) w =  RAW_TRACK_W_MAX;
                if (w < -RAW_TRACK_W_MAX) w = -RAW_TRACK_W_MAX;
            }
            raw_track_dbg_w = (int32_t)(w * 1000.0f);
        }

        /* 下发前再次限位：斜坡残留的 +Y 速度也必须截掉 */
        {
            float outward_y = rt_vf * sinf(h) + rt_vl * cosf(h);
            if (get_y() >= RAW_TRACK_Y_LIMIT_MM && outward_y > 0.0f)
            {
                float peak;
                rt_vf -= outward_y * sinf(h);
                rt_vl -= outward_y * cosf(h);
                /* 投影可能放大单轴分量；同比缩放保留沿限位线方向 */
                peak = fabsf(rt_vf);
                if (fabsf(rt_vl) > peak) peak = fabsf(rt_vl);
                if (peak > RAW_TRACK_CAR_VMAX)
                {
                    float scale = RAW_TRACK_CAR_VMAX / peak;
                    rt_vf *= scale;
                    rt_vl *= scale;
                }
            }
        }

        /* 10) 视觉速度追料，同时锁车头 */
        base_control(rt_vf, rt_vl, w);
    }

    /* ---------- 连续在窗帧数（供抓取判定） ----------
       ★ 严格照抄原工程 zhui_zong_run_lian 的计数规则：
           nframe==1 且在窗内 → ++stable；nframe==1 但出窗 → 清零
           nframe==2（没看到料）→ 清零
           nframe==0（本拍无新帧）→ 【保持不变】
         控制周期 20ms < 视觉帧周期 40ms，若在"无新帧"时清零，
         stable 永远累加不到 5，抓取就永远不会触发。 */
    if (ret == 1U)
    {
        if (rt_outside == 0U &&
            fabsf(rt_dxf) <= (float)RAW_TRACK_OK_PX &&
            fabsf(rt_dyf) <= (float)RAW_TRACK_OK_PX)
        {
            if (rt_stable < 255U) rt_stable++;
        }
        else
        {
            rt_stable = 0;
        }
    }
    else if (ret == 2U)
    {
        rt_stable = 0;
    }
    raw_track_dbg_stable = rt_stable;

    return ret;
}

uint8_t RawTrack_InWindow(void)
{
    if (rt_outside) return 0U;
    return (uint8_t)((fabsf(rt_dxf) <= (float)RAW_TRACK_OK_PX &&
                      fabsf(rt_dyf) <= (float)RAW_TRACK_OK_PX) ? 1U : 0U);
}

uint8_t RawTrack_StableCount(void) { return rt_stable; }
uint8_t RawTrack_Stale(void)       { return rt_stale; }

void RawTrack_LatestDelta(int16_t *dx, int16_t *dy)
{
    if (dx) *dx = rt_latest_dx;
    if (dy) *dy = rt_latest_dy;
}


/* Stage 3: image X -> chassis lateral; image Y -> push axis.
   The chassis interface takes lateral first. Its longitudinal command is
   negative for physical forward travel on this vehicle. */
#define S3_FRONT_HANDOFF_DEG (V7_PUSH_WORK_MIN_DEG + V7_PUSH_FRONT_WINDOW_DEG)
#define S3_STOW_TOL_DEG        3.0f
#define S3_FRAME_MS          250U
#define S3_REFRESH_MS        500U
#define S3_REQUEST_RETRY_MS  150U
#define S3_REJOIN_MS         600U
#define S3_MODE_RETRY_MS    1000U
#define S3_LOST_RECOVER_MS   900U
#define S3_COMMIT_LOST_MS   1200U
#define S3_POSE_MS           200U
#define S3_IMU_MS            350U
#define S3_DEAD_PX             6.0f
#define S3_GRAB_PX            30.0f
#define S3_GRAB_RAW_PX        38.0f
#define S3_GRAB_SPEED         60.0f
#define S3_PREVIEW_FAR_PX    300.0f
#define S3_PREVIEW_MS         65U
#define S3_YAW_ENTER_RAD      0.035f
#define S3_YAW_EXIT_RAD       0.0175f
#define S3_LOST_FRAMES          5U
#define S3_RETURN_TOL_MM        8.0f
/* The business angle -300 maps to +300 in the push driver's encoder. */
#define S3_RETURN_PUSH_DEG     TL_QIANHOU_STOW_DEG

volatile int32_t raw_track_dbg_vf, raw_track_dbg_vy, raw_track_dbg_qh_target;
volatile int32_t raw_track_dbg_ex, raw_track_dbg_ey, rtf_qianhou_encoder;
volatile int32_t rtf_target_motion_px_s;
volatile uint32_t raw_track_dbg_ext_cmd, rtf_qianhou_feedback_misses;
volatile uint8_t raw_track_dbg_ext_sat, rtf_grab_stage, rtf_grab_abort_reason;
volatile uint8_t rtf_vision_wait_state, rtf_stage3_pose_correcting;
volatile int32_t rtf_stage3_preview_deg10, rtf_stage3_camera_gyro_cdeg;
volatile int32_t rtf_stage3_yaw_error_cdeg;
volatile uint8_t rtf_stage3_camera_ready;
volatile uint32_t rtf_stage3_rejected, rtf_stage3_max_gap_ms, rtf_stage3_rejoins;
volatile uint8_t rtf_stage3_wait_color;
volatile uint8_t rtf_lift_failure_detail;
volatile raw_grab_fault_t raw_grab_fault;
volatile uint8_t rtf_stage3_search_active;
extern volatile uint8_t tower_lift_fault;

typedef struct {
    float x, y;
    uint32_t ms;
} stage3_sample_t;

typedef struct {
    stage3_sample_t sample[5];
    uint8_t count;
    float x, y, vx, vy;
} stage3_observation_t;

static float clampf(float value, float lo, float hi)
{
    return fmaxf(lo, fminf(hi, value));
}

static float stage3_preview_angle(float error)
{
    const float t = clampf(1.0f - error / S3_PREVIEW_FAR_PX, 0.0f, 1.0f);
    return TL_MOVING_GRASP_LIMIT_DEG * t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
}

static void stage3_observe(stage3_observation_t *obs, float x, float y, uint32_t now)
{
    if (obs->count && now - obs->sample[obs->count - 1U].ms > S3_FRAME_MS)
        obs->count = 0U;
    while (obs->count == 5U || (obs->count && now - obs->sample[0].ms > 350U))
    {
        --obs->count;
        for (uint8_t i = 0U; i < obs->count; ++i) obs->sample[i] = obs->sample[i + 1U];
    }
    if (!obs->count)
    {
        obs->x = x; obs->y = y;
    }
    else
    {
        obs->x += 0.55f * (x - obs->x);
        obs->y += 0.55f * (y - obs->y);
    }
    obs->sample[obs->count++] = (stage3_sample_t){x, y, now};
    float st = 0.0f, sx = 0.0f, sy = 0.0f, tt = 0.0f, tx = 0.0f, ty = 0.0f;
    for (uint8_t i = 0U; i < obs->count; ++i)
    {
        const float t = -(float)(now - obs->sample[i].ms) * 0.001f;
        st += t; sx += obs->sample[i].x; sy += obs->sample[i].y;
        tt += t * t; tx += t * obs->sample[i].x; ty += t * obs->sample[i].y;
    }
    const float denom = tt - st * st / obs->count;
    obs->vx = denom > 0.0001f ? (tx - st * sx / obs->count) / denom : 0.0f;
    obs->vy = denom > 0.0001f ? (ty - st * sy / obs->count) / denom : 0.0f;
}

static uint8_t stage3_capture_ready(const stage3_observation_t *obs)
{
    if (obs->count < 3U) return 0U;
    const stage3_sample_t *last = &obs->sample[obs->count - 1U];
    return last->ms - obs->sample[0].ms >= 80U &&
           fabsf(obs->x) <= S3_GRAB_PX && fabsf(obs->y) <= S3_GRAB_PX &&
           fabsf(last->x) <= S3_GRAB_RAW_PX && fabsf(last->y) <= S3_GRAB_RAW_PX &&
           hypotf(obs->vx, obs->vy) <= S3_GRAB_SPEED;
}

static float stage3_limit_speed(float encoder, float error_y)
{
    /* At a limit, transfer only the residual travel outside push range.
       Positive image Y is toward retraction, negative chassis forward. */
    if (encoder <= S3_FRONT_HANDOFF_DEG && error_y < -S3_DEAD_PX)
        return fminf(V7_PICK_FORWARD_MM_S, 0.92f * (-error_y - S3_DEAD_PX));
    if (encoder >= TL_QIANHOU_STOW_DEG - S3_STOW_TOL_DEG && error_y > S3_DEAD_PX)
        return -fminf(V7_PICK_FORWARD_MM_S, 0.92f * (error_y - S3_DEAD_PX));
    return 0.0f;
}

static float stage3_yaw_rate(float error, float hwt_rate, float camera_rate)
{
    /* HWT101 supplies sign; the camera's mounting-independent magnitude can
       strengthen damping when the two measurements agree. */
    float rate = hwt_rate;
    if (fabsf(hwt_rate) > 0.02f && fabsf(fabsf(hwt_rate) - camera_rate) <= 0.12f)
        rate = 0.7f * hwt_rate + 0.3f * copysignf(camera_rate, hwt_rate);
    return clampf(3.5f * error - 0.80f * rate, -0.22f, 0.22f);
}

static void stage3_base_stop(uint8_t *moving)
{
    if (*moving) Motor_Stop();
    *moving = 0U;
    raw_track_dbg_vf = raw_track_dbg_vy = raw_track_dbg_w = 0;
}

static uint8_t stage3_lift_diagnostic(void)
{
    const uint8_t read_fault = tower_grasp_read_fault;
    return read_fault ? read_fault : tower_lift_fault;
}

static uint8_t stage3_raise(void)
{
    tower_grasp_lift_stop();
    return tower_grasp_recover_to_top();
}

uint8_t RawTrack_Stage3Grab(uint8_t color, uint32_t timeout_ms, uint8_t dry_run)
{
    stage3_observation_t obs = {0};
    uint8_t lift_state = 0U; /* 0 tracking, 7 preview, 1 final descent, 6 closing */
    uint8_t moving = 0U, push_moving = 0U, correcting = 0U, capture_frames = 0U;
    float vf=0.f,vl=0.f;
    uint32_t cmd_at=HAL_GetTick();
    if (!timeout_ms || timeout_ms>20000U) timeout_ms=20000U;
    uint8_t target_visible = 0U, camera_valid = 0U, encoder_valid = 0U;
    uint8_t outside_frames = 0U, missing_frames = 0U;
    uint8_t returning = 0U, return_push_sent = 0U, return_base_done = 0U;
    uint8_t lift_retries = 0U, depth_ready = 0U;
    uint32_t descent_started = 0U;
    uint32_t started = HAL_GetTick(), requested = started;
    uint32_t last_capture = started - 1U;
    uint32_t switch_at = 0U;
    uint8_t rejoining = 0U, single = 0U;
    uint32_t last_frame = started, last_target = started, last_imu = started;
    uint32_t last_encoder = started, query_at = started - 40U, preview_at = started;
    uint32_t commit_good = started, yaw_stable_since = started;
    float push = 0.0f, push_goal = 0.0f, last_push_command = 0.0f;
    float camera_rate = 0.0f, raw_x = 0.0f, raw_y = 0.0f;
    base_pose_poll();
    const float heading = ops_jiao;
    const float start_x = get_x(), start_y = get_y();
    raw_track_dbg_frames = raw_track_dbg_found = raw_track_dbg_stable = raw_track_dbg_retries = 0U;
    raw_track_dbg_ext_cmd = rtf_qianhou_feedback_misses = 0U;
    rtf_grab_stage = rtf_grab_abort_reason = rtf_stage3_pose_correcting = 0U;
    rtf_stage3_camera_ready = 0U;
    rtf_stage3_search_active = 0U;
    rtf_lift_failure_detail = 0U;
    rtf_vision_wait_state = 0U;
    Motor_Stop();
    /* Arm the new colour before the first poll. A queued IDLE/table reply
       or an image acquired before this request cannot seed this pickup. */
    vision_stage3_new = 0U;
    rtf_stage3_rejected = rtf_stage3_max_gap_ms = rtf_stage3_rejoins = 0U;
    rtf_stage3_wait_color = 0U;
    /* Request the colour immediately at camera home, before the first tick. */
    requested = HAL_GetTick();
    last_capture = requested - 1U;
    BSP_VISION_RequestStage3(color);

retry_capture:
    tower_grasp_read_fault = 0U;
    for (;;)
    {
        base_pose_delay(20U);
        BSP_VISION_Poll();
        uint32_t now = HAL_GetTick();
        /* The mailbox may already contain the first good frame after a
           blocked read. Check its acquisition time before testing the gap. */
        const uint8_t fresh = vision_stage3_new &&
                              now - vision_stage3_capture_ms <= S3_FRAME_MS &&
                              (int32_t)(vision_stage3_capture_ms - last_capture) > 0;
        if (vision_stage3_new && !fresh) ++rtf_stage3_rejected;
        vision_stage3_new = 0U;
        uint8_t gap_during_drop = 0U;
        if (fresh)
        {
            const uint32_t received = vision_stage3_rx_ms;
            const uint32_t gap = received - last_frame;
            if (gap > rtf_stage3_max_gap_ms) rtf_stage3_max_gap_ms = gap;
            if (gap > S3_FRAME_MS || vision_stage3_capture_ms - last_capture > S3_FRAME_MS)
            {
                missing_frames = capture_frames = obs.count = 0U;
                camera_valid = 0U;
                gap_during_drop = lift_state == 1U || lift_state == 7U;
            }
            last_capture = vision_stage3_capture_ms;
            last_frame = received;
            if (rejoining) started = now;
            rejoining = 0U;
            rtf_stage3_wait_color = 0U;
            ++raw_track_dbg_frames;
            if (vision_stage3_gyro_valid)
            {
                last_imu = received; camera_valid = 1U;
                rtf_stage3_camera_gyro_cdeg = vision_stage3_gyro_cdeg_s;
                camera_rate = vision_stage3_gyro_cdeg_s * (0.01745329252f / 100.0f);
            }
            target_visible = vision_stage3_found;
            if (target_visible)
                missing_frames = 0U;
            else if (missing_frames < S3_LOST_FRAMES)
                ++missing_frames;
            if (target_visible)
            {
                raw_x = vision_stage3_dx; raw_y = vision_stage3_dy;
                last_target = received;
                stage3_observe(&obs, raw_x, raw_y, vision_stage3_capture_ms);
                ++raw_track_dbg_found;
                raw_track_dbg_dx = (int32_t)raw_x; raw_track_dbg_dy = (int32_t)raw_y;
                raw_track_dbg_ex = (int32_t)obs.x; raw_track_dbg_ey = (int32_t)obs.y;
                rtf_target_motion_px_s = (int32_t)hypotf(obs.vx, obs.vy);
                if (lift_state == 1U)
                {
                    if (fabsf(raw_x) <= 44.0f && fabsf(raw_y) <= 44.0f)
                    {
                        commit_good = received; outside_frames = 0U;
                    }
                    else if (outside_frames < 2U) ++outside_frames;
                }
            }
            else
            {
                obs.count = 0U;
                capture_frames = 0U;
            }
        }

        /* A valid empty image still uses the original return-to-search logic.
           Wait for the requested colour without spending its tracking budget. */
        const uint32_t silence = now - last_frame;
        if (fresh && !target_visible) started = now;
        if (!rejoining && (silence >= S3_REJOIN_MS || gap_during_drop ||
            (lift_state && now-last_capture > S3_FRAME_MS)))
        {
            rejoining = 1U;
            switch_at = now - S3_MODE_RETRY_MS;
            rtf_stage3_wait_color = color;
            ++rtf_stage3_rejoins;
        }
        if (!rejoining && target_visible && now-last_capture <= S3_FRAME_MS && now - started >= timeout_ms)
        {
            rtf_grab_abort_reason = 3U;
            break;
        }
        const uint32_t period = (!raw_track_dbg_frames || silence >= S3_FRAME_MS) ?
                                S3_REQUEST_RETRY_MS : S3_REFRESH_MS;
        if (now - requested >= period)
        {
            /* Try the original 11-byte target+gyro reply, then alternate
               with 0x11 only while silent. No IDLE or mode reset mid-grab. */
            if (rejoining && now - switch_at >= S3_MODE_RETRY_MS)
            {
                single = !single;
                switch_at = now;
            }
            if (single) BSP_VISION_RequestStage3Single(color);
            else BSP_VISION_RequestStage3(color);
            requested = HAL_GetTick();
            ++raw_track_dbg_retries;
            now = requested;
        }
        if (rejoining)
        {
            /* No commands from stale pixels. Stop once, then leave USART3
               quiet until vision returns and read the push encoder anew. */
            stage3_base_stop(&moving);
            if (push_moving) tower_qianhou_stop();
            push_moving = returning = return_push_sent = return_base_done = 0U;
            if (lift_state) {
                /* A lowered claw can hide the target. Cancel this descent
                   once and restore the camera view before reacquisition. */
                if (!stage3_raise()) { rtf_grab_abort_reason = 1U; break; }
                lift_state = rtf_grab_stage = 0U;
                last_capture = HAL_GetTick();
                vision_stage3_new = 0U;
            }
            camera_valid = target_visible = encoder_valid = correcting = 0U;
            obs.count = capture_frames = missing_frames = outside_frames = 0U;
            rtf_stage3_search_active = rtf_stage3_pose_correcting = 0U;
            rtf_stage3_camera_ready = 0U;
            rtf_vision_wait_state = 6U;
            vf = vl = 0.0f;
            continue;
        }

        /* Depth and a current camera stream are both required. A normal
           live image may be partly obscured by the descending claw. */
        if (lift_state == 1U)
        {
            const uint8_t attitude_shift = ops_is_ready() &&
                fabsf(remainderf(heading - ops_jiao, 6.2831853f)) > S3_YAW_ENTER_RAD;
            const uint8_t contradicted = outside_frames >= 2U || attitude_shift;
            /* A completed position transaction is consumed exactly once. */
            const int8_t arrived = contradicted ? 0 : depth_ready ? 1 : tower_grasp_final_lift_poll();
            if (arrived < 0) { rtf_grab_abort_reason = 1U; break; }
            if (contradicted || now - commit_good >= S3_COMMIT_LOST_MS)
            {
                rtf_grab_abort_reason = attitude_shift ? 4U : 2U;
                stage3_base_stop(&moving);
                if (push_moving) { tower_qianhou_stop(); push_moving = 0U; }
                if (!stage3_raise()) break;
                lift_state = rtf_grab_stage = 0U;
                obs.count = capture_frames = 0U;
                target_visible = 0U;
                continue;
            }
            if (arrived > 0)
            {
                depth_ready = 1U;
                if (!fresh || (int32_t)(last_capture - descent_started) < 0 ||
                    outside_frames || HAL_GetTick()-last_capture > S3_FRAME_MS) {
                    stage3_base_stop(&moving);
                    if (push_moving) { tower_qianhou_stop(); push_moving = 0U; }
                    continue;
                }
                if (!dry_run && !claw_start_close() && !claw_start_close())
                {
                    rtf_grab_abort_reason = 5U; /* Local USART6 transmit failed. */
                    break;
                }
                lift_state = rtf_grab_stage = 6U;
                stage3_base_stop(&moving);
                if (push_moving) tower_qianhou_stop();
                push_moving = 0U;
                if (dry_run) base_pose_delay(400U);
                else claw_wait_closed();
                const uint8_t ok = dry_run ? tower_grasp_recover_to_top() : tower_grasp_raise_held();
                rtf_grab_stage = ok ? 3U : 5U;
                if (!ok)
                {
                    rtf_grab_abort_reason = 1U;
                    raw_grab_fault = (raw_grab_fault_t){
                        1U, stage3_lift_diagnostic(),
                        rtf_vision_wait_state, lift_state
                    };
                }
                BSP_VISION_Idle();
                return ok;
            }
        }
        else if (lift_state == 7U && tower_grasp_lift_poll() < 0)
        {
            rtf_grab_abort_reason = 1U;
            break;
        }

        now = HAL_GetTick();
        if (now - query_at >= TL_AXIS_POSITION_POLL_MS)
        {
            query_at = now;
            const int32_t encoder = tower_qianhou_read_position();
            if (encoder != -999999)
            {
                push = encoder * (360.0f / 65536.0f);
                rtf_qianhou_encoder = encoder;
                if (!encoder_valid) { last_push_command = push_goal = push; encoder_valid = 1U; }
                last_encoder = HAL_GetTick();
            }
            else ++rtf_qianhou_feedback_misses;
        }

        now = HAL_GetTick();
        float hwt_rate = 0.0f;
        const uint8_t pose_valid = ops_is_ready() && ops_pose_fresh() && get_yaw_rate(&hwt_rate);
        const float error = remainderf(heading - ops_jiao, 6.2831853f);
        rtf_stage3_yaw_error_cdeg = (int32_t)(error * 5729.578f);
        const uint8_t imu_ready = camera_valid && now - last_imu <= S3_IMU_MS;
        rtf_stage3_camera_ready = imu_ready;
        const uint8_t position_ready = encoder_valid && now - last_encoder <= S3_POSE_MS;
        const uint8_t frame_ready = target_visible && now - last_capture <= S3_FRAME_MS;
        if (pose_valid && imu_ready)
        {
            if (fabsf(error) >= S3_YAW_ENTER_RAD)
                correcting = 1U;
            if (!correcting || fabsf(error) >= S3_YAW_EXIT_RAD ||
                fabsf(hwt_rate) >= 0.06f || camera_rate >= 0.10f)
                yaw_stable_since = now;
            else if (now - yaw_stable_since >= 180U)
                correcting = 0U;
        }
        rtf_stage3_pose_correcting = correcting;
        rtf_vision_wait_state = !imu_ready ? 0U : !pose_valid ? 5U : correcting ? 4U :
                                !frame_ready ? 1U : !position_ready ? 3U : 2U;

        /* Coast down through a single blank frame. No stale grab votes. */
        if (!frame_ready && moving==1U && !returning && !correcting &&
            position_ready && pose_valid && imu_ready && now-last_target<105U &&
            lift_state!=1U && v7_guard(get_x(),get_y(),ops_jiao,vf,vl,0,.20f)) {
            capture_frames=0;vf*=.70f;vl*=.70f;
            base_track_control(vf,vl);cmd_at=now;continue;
        }
        if (!frame_ready || !position_ready || !pose_valid || !imu_ready || correcting)
        {
            capture_frames = 0U;
            vf=vl=0.f;
            if (!frame_ready) obs.count = 0U;
            if (frame_ready && returning)
            {
                stage3_base_stop(&moving);
                if (push_moving) tower_qianhou_stop();
                push_moving = returning = return_push_sent = return_base_done = 0U;
                push_goal = last_push_command = push;
            }
            if (!frame_ready && missing_frames >= S3_LOST_FRAMES &&
                position_ready && pose_valid && imu_ready && now - last_frame <= S3_FRAME_MS &&
                lift_state != 1U)
            {
                if (!returning)
                {
                    stage3_base_stop(&moving);
                    if (push_moving) { tower_qianhou_stop(); push_moving = 0U; }
                    if (lift_state == 7U)
                    {
                        if (!stage3_raise()) { rtf_grab_abort_reason = 1U; break; }
                        lift_state = rtf_grab_stage = 0U;
                        continue; /* Check fresh vision again before moving. */
                    }
                    returning = 1U;
                }
                const float dx = start_x - get_x(), dy = start_y - get_y();
                const float distance = hypotf(dx, dy);
                if (distance <= S3_RETURN_TOL_MM) return_base_done = 1U;
                if (!return_base_done)
                {
                    const float c = cosf(ops_jiao), s = sinf(ops_jiao);
                    const float gain = fminf(2.2f, V7_PICK_SEARCH_MM_S / distance);
                    float f=gain*(dx*c+dy*s),l=gain*(-dx*s+dy*c);
                    float w=stage3_yaw_rate(error,hwt_rate,camera_rate);
                    if (!v7_guard(get_x(),get_y(),ops_jiao,f,l,w,.2f)) {rtf_grab_abort_reason=4;break;}
                    base_control(f,l,w);
                    moving = 1U;
                }
                else stage3_base_stop(&moving);

                if (!return_push_sent)
                {
                    return_push_sent = tower_track_push_position(S3_RETURN_PUSH_DEG);
                    push_moving = 1U;
                }
                push_goal = last_push_command = S3_RETURN_PUSH_DEG;
                raw_track_dbg_qh_target = (int32_t)lroundf(push_goal * 10.0f);
                rtf_stage3_search_active = return_base_done && fabsf(push_goal - push) <= 2.0f ? 4U : 3U;
                continue;
            }
            if (!frame_ready) returning = return_push_sent = return_base_done = 0U;
            rtf_stage3_search_active = 0U;
            if (push_moving)
            {
                tower_qianhou_stop(); push_moving = 0U;
                push_goal = last_push_command = push;
            }
            if (frame_ready && correcting && pose_valid && imu_ready && lift_state != 1U)
            {
                /* Slew directly to attitude control. */
                const float w = fabsf(error) < S3_YAW_EXIT_RAD && fabsf(hwt_rate) < 0.06f ?
                    0.0f : stage3_yaw_rate(error, hwt_rate, camera_rate);
                if (!v7_guard(get_x(),get_y(),ops_jiao,0,0,w,.2f)) {rtf_grab_abort_reason=4;break;}
                base_control(0.0f, 0.0f, w); moving = 2U;
                raw_track_dbg_w = (int32_t)(1000.0f * w);
            }
            else stage3_base_stop(&moving);
            if (lift_state == 7U && now - last_target >= S3_LOST_RECOVER_MS)
            {
                if (!stage3_raise()) { rtf_grab_abort_reason = 1U; break; }
                lift_state = rtf_grab_stage = 0U;
            }
            continue;
        }

        if (!fresh) continue;
        if (returning)
        {
            stage3_base_stop(&moving);
            if (push_moving) { tower_qianhou_stop(); push_moving = 0U; }
            returning = return_push_sent = return_base_done = 0U;
            rtf_stage3_search_active = 0U;
            push_goal = last_push_command = push;
        }
        const float ex = fabsf(obs.x) > S3_DEAD_PX ? obs.x : 0.0f;
        const float ey = fabsf(obs.y) > S3_DEAD_PX ? obs.y : 0.0f;
        const float limit_speed = stage3_limit_speed(push, ey);
        const float lateral = clampf(-1.30f * ex, -V7_PICK_LATERAL_MM_S, V7_PICK_LATERAL_MM_S);
        raw_track_dbg_vf = (int32_t)limit_speed;
        raw_track_dbg_vy = (int32_t)lateral;
        raw_track_dbg_w = 0;
        raw_track_dbg_ext_sat = push <= S3_FRONT_HANDOFF_DEG ? 1U :
                                fabsf(push - TL_QIANHOU_STOW_DEG) <= S3_STOW_TOL_DEG ? 2U : 0U;
        /* Keep the original 8.33..60 ms envelope. At 600 mm/s² this
           gives the original 5..36 mm/s change on each fresh image. */
        const float dt_ms=clampf((float)(now-cmd_at),1000.f/120.f,60.f);
        const float slew=V7_PICK_ACCEL_MM_S2*.001f*dt_ms;
        cmd_at=now;
        vf+=clampf(lateral-vf,-slew,slew);
        vl+=clampf(-limit_speed-vl,-slew,slew);
        if (!v7_guard(get_x(),get_y(),ops_jiao,vf,vl,0,.32f)) {
            rtf_grab_abort_reason=4;break;
        }
        base_track_control(vf,vl);
        moving=1U;
        /* A measured overshoot must not become a new sub-limit setpoint,
           even on a centred frame or immediately after reacquisition. */
        if (ey != 0.0f)
            push_goal += clampf(0.20f * ey, -7.6f, 7.6f);
        else
            push_goal = push;
        push_goal = clampf(push_goal, V7_PUSH_WORK_MIN_DEG, TL_QIANHOU_STOW_DEG);
        if (fabsf(push_goal - last_push_command) >= 0.4f)
        {
            if (!tower_track_push_position(push_goal)) { rtf_grab_abort_reason=4U; break; }
            last_push_command = push_goal; push_moving = 1U;
            ++raw_track_dbg_ext_cmd;
        }
        raw_track_dbg_qh_target = raw_track_dbg_qianhou = (int32_t)(push_goal * 10.0f);

        if (lift_state == 1U) continue;
        const uint8_t ready = stage3_capture_ready(&obs) &&
                              fabsf(hwt_rate) < 0.12f && camera_rate < 0.14f;
        capture_frames = ready ? capture_frames + 1U : 0U;
        raw_track_dbg_stable = capture_frames;
        if (capture_frames >= 2U)
        {
            const uint8_t begun = lift_state == 7U ? tower_grasp_update_lower(TL_FIXED_GRASP_TARGET_DEG) :
                                                     tower_grasp_drop_begin();
            if (!begun) { rtf_grab_abort_reason = 1U; break; }
            if (!dry_run) bus_servo_load(CLAW_BUS_ID, 1U);
            lift_state = rtf_grab_stage = 1U;
            rtf_grab_abort_reason = 0U;
            depth_ready = 0U;
            descent_started = commit_good = HAL_GetTick(); outside_frames = 0U;
            continue;
        }

        const float predict_x = obs.x + clampf(0.15f * obs.vx, -45.0f, 45.0f);
        const float predict_y = obs.y + clampf(0.15f * obs.vy, -45.0f, 45.0f);
        const float angle = stage3_preview_angle(hypotf(predict_x, predict_y));
        rtf_stage3_preview_deg10 = (int32_t)lroundf(angle * 10.0f);
        if (lift_state == 0U && angle < -1.0f)
        {
            if (!tower_grasp_pre_lower_begin(angle)) { rtf_grab_abort_reason = 1U; break; }
            lift_state = rtf_grab_stage = 7U;
            preview_at = HAL_GetTick();
        }
        else if (lift_state == 7U && now - preview_at >= S3_PREVIEW_MS)
        {
            if (!tower_grasp_pre_lower_update(angle)) { rtf_grab_abort_reason = 1U; break; }
            preview_at = HAL_GetTick();
        }
    }
    stage3_base_stop(&moving);
    rtf_stage3_wait_color = 0U;
    rtf_stage3_search_active = 0U;
    if (push_moving) tower_qianhou_stop();
    if (rtf_grab_abort_reason == 1U)
        rtf_lift_failure_detail = tower_lift_fault;
    const uint8_t abort_lift = stage3_lift_diagnostic();
    const uint8_t recovered = lift_state == 0U ||
        (lift_state != 6U && stage3_raise());
    if (rtf_grab_abort_reason == 1U && recovered &&
        rtf_lift_failure_detail != 3U && lift_retries < 2U)
    {
        ++lift_retries;
        lift_state = rtf_grab_stage = 0U;
        obs.count = capture_frames = outside_frames = 0U;
        target_visible = push_moving = encoder_valid = 0U;
        vf=vl=0.f;
        rtf_grab_abort_reason = 0U;
        base_pose_delay(100U);
        goto retry_capture;
    }
    /* An automatic raise can reset tower_lift_fault. Preserve the original
       motor detail for a failed lift. No additional motor or camera queries. */
    raw_grab_fault = (raw_grab_fault_t){
        rtf_grab_abort_reason,
        abort_lift ? abort_lift : stage3_lift_diagnostic(),
        rtf_vision_wait_state, lift_state
    };
    rtf_grab_stage = 5U;
    BSP_VISION_Idle();
    return 0U;
}
