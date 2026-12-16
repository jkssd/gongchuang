#include "bsp_raw_track.h"
#include "bsp_vision.h"
#include "bsp_claw.h"
#include "Base_motor.h"
#include "ops.h"
#include "tower_lite.h"     /* tower_qianhou_move / tower_qianhou_stow */
#include "tower_axis.h"     /* 塔吊三轴完整控制（移植自原工程 zhuan_pan.c） */
#include "tower_arm.h"      /* 塔吊业务动作（移植自原工程 tower_task.c） */
#include <math.h>
#include <stdlib.h>

/* ============================================================
   原料区动态夹取 —— 完整移植原工程 tower_task.c：
     · zhui_zong_init()      跟随初始化
     · zhui_servo_tick()     一拍视觉伺服（底盘 + 伸缩轴 + 锁头 + 围栏）
     · zhui_zong_run_lian()  持续跟随并抓取
     · zhuazhua()            下降中继续追 → 闭爪前确认居中 → 合爪 → 抬升转车盘
     · zhui_grab_target_invalid() / zhui_close_centered()  闭爪判定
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

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              判断最新视觉状态是否允许继续闭爪跟随
//                      完整移植原工程 zhui_grab_target_invalid()
//  @return            1=目标无效（应放弃），0=可继续
//  @param             require_found 是否要求当前帧仍能看到目标
//------------------------------------------------------------------------------------------------------------------*/
static uint8_t grab_target_invalid(uint8_t require_found)
{
    BSP_VISION_Poll();
    if (vision_raw_new)
    {
        vision_raw_new = 0;
        rt_latest_dx = vision_raw_dx;
        rt_latest_dy = vision_raw_dy;
        rt_outside = (uint8_t)(vision_raw_found &&
                     (vision_raw_dx > 35 || vision_raw_dx < -35 ||
                      vision_raw_dy > 35 || vision_raw_dy < -35));
    }
    return (uint8_t)((require_found && vision_raw_found == 0) || rt_stale ||
           (vision_raw_new == 0 &&
            HAL_GetTick() - rt_frame_ms >= RAW_TRACK_FRAME_TIMEOUT_MS) ||
           rt_outside ||
           (vision_raw_found &&
            (vision_raw_dx > 35 || vision_raw_dx < -35 ||
             vision_raw_dy > 35 || vision_raw_dy < -35)));
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              闭爪前确认画面偏差在 ±5 像素内（缓存帧最多 80ms）
//                      完整移植原工程 zhui_close_centered()
//------------------------------------------------------------------------------------------------------------------*/
static uint8_t close_centered(void)
{
    return (uint8_t)(vision_raw_found && rt_stale == 0 &&
           (vision_raw_new || HAL_GetTick() - rt_frame_ms <= 80U) &&
           rt_latest_dx >= -5 && rt_latest_dx <= 5 &&
           rt_latest_dy >= -5 && rt_latest_dy <= 5);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              在动态跟随中下探闭爪，成功后抬升并转向车盘
//                      完整移植原工程 zhuazhua()
//  @return            1=抓取成功，0=未居中/目标丢失
//------------------------------------------------------------------------------------------------------------------*/
static uint8_t grab_close_and_raise(void)
{
    uint32_t t0;

    /* ① 只发下降命令，下降期间继续追料（原工程 tower_sheng_start(775,2500,250)） */
    tower_axis_sheng_start(775.0f, 2500U, 250U);
    tower_arm_claw_jiao();

    /* 下降时若连续两帧任一轴偏差 >20px，提前退出这段跟随 */
    t0 = HAL_GetTick();
    {
        uint8_t pao = 0;
        while (HAL_GetTick() - t0 < 120U)
        {
            uint32_t tick_start = HAL_GetTick();
            if (RawTrack_ServoTick() == 1U)
            {
                if (vision_raw_dx > 20 || vision_raw_dx < -20 ||
                    vision_raw_dy > 20 || vision_raw_dy < -20)
                {
                    if (++pao >= 2U) break;
                }
                else
                {
                    pao = 0;
                }
            }
            {
                uint32_t elapsed = HAL_GetTick() - tick_start;
                if (elapsed < RAW_TRACK_CONTROL_MS)
                {
                    HAL_Delay(RAW_TRACK_CONTROL_MS - elapsed);
                }
            }
        }
    }

    /* ② 闭爪前再确认一次居中，最多继续跟随 100ms */
    {
        uint32_t align_t0 = HAL_GetTick();
        uint8_t  close_invalid = 0, close_ok = 0;

        for (;;)
        {
            close_invalid = grab_target_invalid(1);
            close_ok = (uint8_t)(close_invalid == 0U && close_centered());
            if (close_invalid || close_ok || HAL_GetTick() - align_t0 >= 100U)
            {
                break;
            }
            {
                uint32_t tick_start = HAL_GetTick();
                uint32_t elapsed, tick_elapsed;
                RawTrack_ServoTick();
                elapsed = HAL_GetTick() - align_t0;
                tick_elapsed = HAL_GetTick() - tick_start;
                if (elapsed < 100U && tick_elapsed < RAW_TRACK_CONTROL_MS)
                {
                    uint32_t remaining = 100U - elapsed;
                    uint32_t tick_left = RAW_TRACK_CONTROL_MS - tick_elapsed;
                    HAL_Delay(remaining < tick_left ? remaining : tick_left);
                }
            }
        }

        if (close_ok == 0U)
        {
            /* 未居中：抬爪回识别姿态，放弃本次抓取 */
            rt_vf = rt_vl = 0.0f;
            Motor_Stop();
            tower_axis_dizuo_sheng(-140.0f, 0.0f, 220.0f, 1500U, 1U);
            tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500U, 1U);
            return 0U;
        }
    }

    /* ③ 合爪后继续追踪 150ms（夹爪可能遮挡目标，丢目标只停跟随不回退） */
    tower_arm_claw_dynamic_close();
    {
        uint32_t close_t0 = HAL_GetTick();
        uint8_t  grab_failed = 0;

        RawTrack_SetReturnOnLoss(0);

        while (HAL_GetTick() - close_t0 < 150U)
        {
            uint32_t tick_start = HAL_GetTick();

            if (grab_target_invalid(0)) { grab_failed = 1; break; }
            if (vision_raw_found == 0)  { break; }   /* 单纯遮挡不算失败 */
            RawTrack_ServoTick();
            if (grab_target_invalid(0)) { grab_failed = 1; break; }
            if (vision_raw_found == 0)  { break; }

            {
                uint32_t close_used = HAL_GetTick() - close_t0;
                uint32_t tick_elapsed = HAL_GetTick() - tick_start;
                if (close_used >= 150U) break;
                if (tick_elapsed < RAW_TRACK_CONTROL_MS)
                {
                    uint32_t close_left = 150U - close_used;
                    uint32_t tick_left = RAW_TRACK_CONTROL_MS - tick_elapsed;
                    HAL_Delay(close_left < tick_left ? close_left : tick_left);
                }
            }
        }
        Motor_Stop();
        rt_vf = rt_vl = 0.0f;

        /* 等满跟随时间窗再抬升 */
        {
            uint32_t close_elapsed = HAL_GetTick() - close_t0;
            if (close_elapsed < 150U) HAL_Delay(150U - close_elapsed);
        }

        RawTrack_SetReturnOnLoss(1);

        if (grab_failed || grab_target_invalid(0))
        {
            tower_axis_dizuo_sheng(-140.0f, 0.0f, 220.0f, 1500U, 1U);
            tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500U, 1U);
            return 0U;
        }
    }

    /* ④ 升降回0并收臂，接近后直接转车盘（原工程 tower_sheng_shou(0, zhui_qianhou+30, 2000, 1)） */
    tower_axis_sheng_shou(0.0f, rt_qianhou + 30.0f, 2000U, 1U);

    tower_axis_tongshi(-10.0f, 0.0f, 304.0f);
    HAL_Delay(300);
    tower_axis_tongshi(18.0f, 370.0f, 304.0f);

    return 1U;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              持续追踪并尝试抓取指定颜色的物料
//                      完整移植原工程 zhui_zong_run_lian(color, timeout_ms)
//  @return            1=抓取成功，0=超时/未居中/丢目标
//------------------------------------------------------------------------------------------------------------------*/
uint8_t RawTrack_Grab(uint8_t color, uint32_t timeout_ms)
{
    uint32_t t0, active_t0, last_m2;
    uint8_t  claw_lowered = 0;
    uint8_t  nframe = 0;

    /* 切到抓料速度参数组（原工程 ta_profile = TA_MOTION_CATCH） */
    (void)tower_motion_profile_set(TA_MOTION_CATCH);

    /* 请求识别该颜色，并冲刷旧帧（原工程 raw_zone_watch + vision_parse） */
    BSP_VISION_RawWatch(color);
    BSP_VISION_Poll();
    vision_raw_new = 0;
    vision_raw_found = 0;
    vision_raw_motion = 0;
    vision_raw_aligned = 0;
    rt_latest_dx = rt_latest_dy = 0;

    t0 = HAL_GetTick();
    active_t0 = t0;
    last_m2 = t0;

    while (HAL_GetTick() - active_t0 < timeout_ms)
    {
        uint32_t tick_start = HAL_GetTick();

        nframe = RawTrack_ServoTick();

        if (nframe == 1U)
        {
            /* 第一次看到料：非阻塞下降（底盘/前后轴继续跟随） */
            if (claw_lowered == 0U)
            {
                tower_axis_sheng_start(330.0f, 2500U, 243U);
                claw_lowered = 1U;
            }

            /* 连续在窗帧数达到阈值 → 下爪 */
            if (rt_stable >= RAW_TRACK_STABLE)
            {
                Motor_Stop();
                return grab_close_and_raise();
            }
        }

        /* 模式2看门狗：没有回包时重发识别请求 */
        if (nframe != 0U)
        {
            last_m2 = HAL_GetTick();
        }
        else if (HAL_GetTick() - last_m2 >= RAW_TRACK_VISION_RETRY_MS)
        {
            last_m2 = HAL_GetTick();
            BSP_VISION_RawWatch(color);
            raw_track_dbg_retries++;
        }

        /* 丢目标 20 秒：停车放弃 */
        if (HAL_GetTick() - rt_found_ms > RAW_TRACK_TARGET_LOST_MS)
        {
            base_control(0.0f, 0.0f, 0.0f);
            Motor_Stop();
            return 0U;
        }

        /* 固定 20ms 节奏（原工程 ZHUI_CONTROL_MS） */
        {
            uint32_t elapsed = HAL_GetTick() - tick_start;
            if (elapsed < RAW_TRACK_CONTROL_MS)
            {
                HAL_Delay(RAW_TRACK_CONTROL_MS - elapsed);
            }
        }
    }

    Motor_Stop();
    return 0U;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              抓取成功后抬到放料位并转向车盘
//                      原工程在 zhuazhua() 内部完成（见 grab_close_and_raise ④）；
//                      此函数保留给"抓取已在别处完成、只需抬臂"的场合。
//------------------------------------------------------------------------------------------------------------------*/
void RawTrack_RaiseToPlace(void)
{
    tower_axis_sheng_shou(0.0f, rt_qianhou + 30.0f, 2000U, 1U);
    tower_axis_tongshi(-10.0f, 0.0f, 304.0f);
    HAL_Delay(300);
    tower_axis_tongshi(18.0f, 370.0f, 304.0f);
}

/* ==================================================================
   跟随测试：底盘左右 + 夹爪前后平推（塔吊不旋转）
   ------------------------------------------------------------------
   图像 dx → 底盘左右平移 (vy)
   图像 dy → 夹爪前后平推（相对上电位置的增量）
   底盘不做前后（前后全部由平推负责）。
   平推从回零位置开始，每个新视觉帧最多修正一次目标角。
   ================================================================== */
volatile int32_t raw_track_dbg_vf = 0;   /* 恒为 0：底盘不参与前后 */
volatile int32_t raw_track_dbg_vy = 0;
volatile int32_t raw_track_dbg_du = 0;
volatile int32_t raw_track_dbg_ex = 0;
volatile int32_t raw_track_dbg_ey = 0;
volatile int32_t raw_track_dbg_refdx = 0;
volatile int32_t raw_track_dbg_refdy = 0;
volatile int32_t raw_track_dbg_dv = 0;
volatile uint32_t raw_track_dbg_selftest = 0;
volatile uint32_t raw_track_dbg_ext_cmd = 0;   /* 平推位置命令下发次数 */
volatile uint8_t  raw_track_dbg_ext_sat = 0;   /* 平推是否顶到限位 */

/* Use camera motion only when the measured displacement confirms its sign. */
static float follow_axis_error(float measured, float filtered, float delta,
                               float motion, float lead_frames, float deadband)
{
    /* Large observed offsets stay actionable after reacquisition or reversal. */
    if (fabsf(measured) >= 80.0f) return measured;
    if (lead_frames > 0.0f && fabsf(motion) >= 2.0f && delta * motion > 0.0f)
    {
        float lead = motion * lead_frames;
        if (lead > RTF_MAX_LEAD_PX) lead = RTF_MAX_LEAD_PX;
        if (lead < -RTF_MAX_LEAD_PX) lead = -RTF_MAX_LEAD_PX;
        float predicted = measured + lead;
        if (predicted * measured <= 0.0f || fabsf(predicted) <= deadband)
            return 0.0f;
        return predicted;
    }
    if (fabsf(measured) <= deadband || fabsf(filtered) <= deadband ||
        measured * filtered <= 0.0f)
        return 0.0f;
    return filtered;
}

#define RTF_ARC_SAMPLES 24U
#define RTF_ARC_MIN_SAMPLES 6U
#define RTF_ARC_HISTORY_MS 1200U
#define RTF_SEARCH_MISSED_FRAMES 3U
#define RTF_ARC_MAX_RADIUS_PX 2400.0f
#define RTF_ARC_MAX_AGE_MS 1900U
#define RTF_ARC_MAX_SHIFT_PX 300.0f
#define RTF_SEARCH_FRAME_GAP_MS  90U
#define RTF_SEARCH_LAT_MAX_MM_S   105.0f
#define RTF_SEARCH_PUSH_MAX_DEG_S 125.0f
#define RTF_SEARCH_LAT_ACCEL      360.0f
#define RTF_SEARCH_PUSH_ACCEL     440.0f
#define RTF_LIMIT_TRIM_MAX_MM    80.0f
#define RTF_LIMIT_TRIM_MAX_MM_S  25.0f
#define RTF_LIMIT_TOL_DEG         3.0f
#define RTF_STOP_RATE_PX_S      45.0f
#define RTF_SEARCH_LAT_PX_PER_MM 0.8f
#define RTF_SEARCH_PUSH_PX_PER_DEG 0.664f
#define RTF_GRASP_LEAD_MS 880U
#define RTF_GRASP_LOST_MS 650U
#define RTF_PRELOWER_FAR_PX 300.0f
#define RTF_FINE_ALIGN_PX    20.0f
#define RTF_PRELOWER_NEAR_PX RTF_FINE_ALIGN_PX
#define RTF_PRELOWER_UPDATE_DEG 25.0f
#define RTF_PRELOWER_UPDATE_MS  120U

typedef struct
{
    float x, y;
    uint32_t ms;
} FollowPoint;

typedef struct
{
    float cx, cy, radius, angle, rate;
    FollowPoint last;
    uint8_t valid;
} FollowArc;

static FollowArc shared_arc;
static float shared_x, shared_y, shared_heading;

void RawTrack_ResetSharedArc(void)
{
    base_pose_poll();
    shared_x = get_x();
    shared_y = get_y();
    shared_heading = ops_jiao;
    shared_arc.valid = 0U;
}

static uint8_t follow_arc_fit(const FollowPoint *point, uint8_t count, FollowArc *model)
{
    if (count < RTF_ARC_MIN_SAMPLES) return 0U;
    const FollowPoint *last = &point[count - 1U];
    uint32_t span = last->ms - point[0].ms;
    if (span < 180U || span > RTF_ARC_HISTORY_MS) return 0U;

    /* Center the samples before solving the linearized circle equation. */
    float mx = 0.0f, my = 0.0f;
    for (uint8_t i = 0U; i < count; ++i)
    {
        mx += point[i].x;
        my += point[i].y;
    }
    mx /= count;
    my /= count;
    float xx = 0.0f, xy = 0.0f, yy = 0.0f, xq = 0.0f, yq = 0.0f;
    for (uint8_t i = 0U; i < count; ++i)
    {
        float x = point[i].x - mx, y = point[i].y - my;
        float q = 0.5f * (x * x + y * y);
        xx += x * x;
        xy += x * y;
        yy += y * y;
        xq += x * q;
        yq += y * q;
    }
    float determinant = xx * yy - xy * xy;
    float chord = hypotf(last->x - point[0].x, last->y - point[0].y);
    if (chord < 25.0f || determinant <= 1e-5f * (xx + yy) * (xx + yy))
        return 0U;
    float cx = mx + (yy * xq - xy * yq) / determinant;
    float cy = my + (xx * yq - xy * xq) / determinant;
    float radius = hypotf(last->x - cx, last->y - cy);
    if (!isfinite(radius) || radius < 20.0f || radius > RTF_ARC_MAX_RADIUS_PX)
        return 0U;

    float angle = atan2f(last->y - cy, last->x - cx);
    float tt = 0.0f, ta = 0.0f;
    for (uint8_t i = 0U; i < count - 1U; ++i)
    {
        float t = -(float)(last->ms - point[i].ms);
        float offset = remainderf(atan2f(point[i].y - cy, point[i].x - cx) - angle, 6.283185f);
        if (fabsf(offset) > 1.5f) return 0U;
        tt += t * t;
        ta += t * offset;
    }
    float rate = ta / tt;
    float error_sq = 0.0f;
    for (uint8_t i = 0U; i < count - 1U; ++i)
    {
        float predicted = angle - rate * (float)(last->ms - point[i].ms);
        float ex = point[i].x - (cx + radius * cosf(predicted));
        float ey = point[i].y - (cy + radius * sinf(predicted));
        error_sq += ex * ex + ey * ey;
    }
    if (error_sq > 49.0f * count) return 0U;
    *model = (FollowArc){cx, cy, radius, angle, rate, *last, 1U};
    return 1U;
}

static uint8_t follow_arc_predict(const FollowArc *model, uint32_t now,
                                   float *x, float *y)
{
    uint32_t age = now - model->last.ms;
    if (!model->valid || age >= RTF_ARC_MAX_AGE_MS) return 0U;
    float ahead = model->angle + model->rate * (float)age;
    *x = model->cx + model->radius * cosf(ahead);
    *y = model->cy + model->radius * sinf(ahead);
    return hypotf(*x - model->last.x, *y - model->last.y) <= RTF_ARC_MAX_SHIFT_PX;
}

/* Keep the existing gain near center and ramp up for larger errors. */
static float follow_boost(float error)
{
    float magnitude = fabsf(error);
    if (magnitude <= RTF_BOOST_START_PX) return 1.0f;
    if (magnitude >= RTF_BOOST_FULL_PX) return 1.0f + RTF_BOOST_MAX;
    return 1.0f + RTF_BOOST_MAX * (magnitude - RTF_BOOST_START_PX)
                  / (RTF_BOOST_FULL_PX - RTF_BOOST_START_PX);
}

static void follow_output(float qh_abs, float *qh_sent, float vl_out, float longitudinal, float yaw_rate)
{
    if (qh_abs < qh_lim_lo) qh_abs = qh_lim_lo;
    if (qh_abs > qh_lim_hi) qh_abs = qh_lim_hi;
    raw_track_dbg_qh_target = (int32_t)(qh_abs * 10.0f);
    raw_track_dbg_ext_sat = qh_abs <= qh_lim_lo ? 1U : (qh_abs >= qh_lim_hi ? 2U : 0U);

    /* ---- 下发平推目标角 ---- */
    if (fabsf(qh_abs - *qh_sent) >= RTF_EXT_MIN_STEP)
    {
        tower_qianhou_move(qh_abs);
        *qh_sent = qh_abs;
        raw_track_dbg_ext_cmd++;
    }
    raw_track_dbg_qianhou = (int32_t)(*qh_sent * 10.0f);   /* ×10 便于观察小数 */

    if (rtf_swap_axes)
        base_control(vl_out, longitudinal, yaw_rate);
    else
        base_control(longitudinal, vl_out, yaw_rate);
    raw_track_dbg_vy = (int32_t)vl_out;
}

volatile uint8_t rtf_adjust_height = 0U;
volatile uint8_t rtf_grab_request = 0U;
volatile uint8_t rtf_grab_stage = 0U;
volatile uint8_t rtf_arc_prediction_active = 0U;
volatile uint8_t rtf_aux_search_active = 0U;
volatile int32_t rtf_target_motion_px_s = 0;
volatile uint8_t rtf_arc_search_phase = 0U; /* 2: predicted arc, 4: extend, 5: retract. */
/* 1: lift fault, 2: target loss, 3: alignment timeout, 4: height adjustment, 5: grip feedback. */
volatile uint8_t rtf_grab_abort_reason = 0U;
/* 0: no frame, 1: target absent, 2: aligning, 3: frame timeout. */
volatile uint8_t rtf_vision_wait_state = 0U;
volatile uint32_t rtf_grab_start_failures = 0U;
volatile int32_t rtf_qianhou_encoder = -999999;
volatile uint32_t rtf_qianhou_feedback_misses = 0U;

uint8_t RawTrack_FollowTest(uint8_t color, uint32_t timeout_ms, uint8_t auto_grab,
                            uint8_t dry_run)
{
    uint32_t t0, last_req;
    /* 起始角：读平推轴编码器，把"当前所在位置"（上电已摆在最长伸展处）作为基准。
       读不到才退回 RTF_QH_START。这条即"抓取流程开始前平推需要转到的角度"。 */
    float qh_sent;
    float qh_target;
    {
        float z = tower_axis_read_deg(TOWER_AXIS_ADDR_QIANHOU);
        if (isnan(z))
        {
            qh_sent = RTF_QH_START;
        }
        else
        {
            qh_sent = z;
        }
        qh_target = qh_sent;
        qh_zero_deg = qh_sent;
        qh_zero_probe[1] = *(volatile uint32_t *)&qh_zero_deg;
        /* 实测角若超出软件限幅，就把限幅撑开，避免一上电被猛拽 */
        if (qh_sent < qh_lim_lo) qh_lim_lo = qh_sent;
        if (qh_sent > qh_lim_hi) qh_lim_hi = qh_sent;
    }

    float vl_out = 0.0f;
    uint32_t last_frame, last_seen, last_update;
    int16_t previous_dx = 0, previous_dy = 0;
    uint8_t previous_visible = 0U;
    uint8_t adjusting_height = 0U;
    uint16_t stable  = 0;
    uint8_t grab_stable = 0U;
    uint8_t still_frames = 0U;
    uint8_t motion_sample_valid = 0U;
    uint8_t search_direction = 0U;
    uint32_t search_update_ms = 0U;
    float search_lat_origin = 0.0f, search_lat_speed = 0.0f, search_push_speed = 0.0f;
    float relative_speed = 0.0f;
    uint8_t relative_stable = 0U;
    float motion_pose_x, motion_pose_y, motion_qh;
    float camera_world_x = 0.0f, camera_world_y = 0.0f;
    float detection_camera_x = 0.0f, detection_camera_y = 0.0f;
    float model_heading;
    float last_target_x = 0.0f, last_target_y = 0.0f;
    float target_vx = 0.0f, target_vy = 0.0f;
    uint32_t claw_closed_ms = 0U;
    FollowPoint arc[RTF_ARC_SAMPLES];
    FollowArc trajectory = {0};
    uint8_t arc_count = 0U;
    uint8_t missed_frames = 0U;
    float saved_vx = 0.0f, saved_vy = 0.0f;
    float prelower_deg = 0.0f;
    uint32_t prelower_updated = 0U;
    uint32_t retry_at = 0U;
    rtf_grab_stage = 0U;
    rtf_grab_abort_reason = 0U;
    rtf_vision_wait_state = 0U;
    rtf_grab_request = auto_grab != 0U;
    int16_t  dx = 0, dy = 0;
    uint8_t  have = 0;
    uint8_t  forever = (timeout_ms == 0U);
    uint8_t  use_v = 1U;          /* 1=请求带运动量的13字节帧, 0=降级为9字节帧 */
    float    fl_dx = 0.0f;       /* 偏差低通状态 X */
    float    fl_dy = 0.0f;       /* 偏差低通状态 Y */

    raw_track_dbg_vf = 0;
    raw_track_dbg_vy = 0;
    raw_track_dbg_frames = 0;
    raw_track_dbg_found = 0;
    raw_track_dbg_stable = 0;
    raw_track_dbg_retries = 0;
    raw_track_dbg_qianhou = 0;

    /* The collision home is zero degrees, the fully extended position. */
    base_control(0.0f, 0.0f, 0.0f);
    Motor_Stop();
    if (!dry_run) claw_set_jiao();
    raw_track_dbg_ext_cmd = 0U;
    raw_track_dbg_qianhou = raw_track_dbg_qh_target = (int32_t)(qh_sent * 10.0f);
    BSP_VISION_ExpectRawColor(color);
    BSP_VISION_RawWatchV(color);

    t0 = HAL_GetTick();
    last_req = last_frame = last_seen = last_update = t0;
    motion_pose_x = get_x();
    motion_pose_y = get_y();
    motion_qh = qh_sent;
    base_pose_poll();
    const float hold_yaw = get_yaw_rel();
    const float hold_heading = ops_jiao;
    const float start_x = get_x(), start_y = get_y();
    model_heading = hold_heading;
    float dx0 = start_x - shared_x, dy0 = start_y - shared_y;
    float f0 = dx0 * cosf(shared_heading) + dy0 * sinf(shared_heading);
    float l0 = -dx0 * sinf(shared_heading) + dy0 * cosf(shared_heading);
    camera_world_x = rtf_sign_lat * (rtf_swap_axes ? f0 : l0) * RTF_SEARCH_LAT_PX_PER_MM;
    camera_world_y = RTF_LIMIT_REVERSE_SIGN * (rtf_swap_axes ? l0 : f0) *
                     RTF_SEARCH_LAT_PX_PER_MM + qh_sent * RTF_SEARCH_PUSH_PX_PER_DEG;

    for (;;)
    {
        uint32_t tick_start = HAL_GetTick();

        if (rtf_grab_stage == 0U && !forever && (HAL_GetTick() - t0 >= timeout_ms))
        {
            break;
        }

        BSP_VISION_Poll();

        uint8_t fresh = vision_raw_new;
        if (fresh)
        {
            vision_raw_new = 0;
            if (vision_raw_found)
            {
                missed_frames = 0U;
                have = 1U;
            }
            else
            {
                if (missed_frames < RTF_SEARCH_MISSED_FRAMES) missed_frames++;
                if (missed_frames >= RTF_SEARCH_MISSED_FRAMES) have = 0U;
                if (have) fresh = 0U; /* Hold briefly, never store a missing observation. */
            }
            rtf_vision_wait_state = vision_raw_found ? 2U : 1U;
            if (vision_raw_found)
            {
                dx = vision_raw_dx;
                dy = vision_raw_dy;
                raw_track_dbg_found++;
            }
            raw_track_dbg_frames++;
            raw_track_dbg_dx = dx;
            raw_track_dbg_dy = dy;
            last_req = last_frame = HAL_GetTick();
        }
        else if (HAL_GetTick() - last_req >= RAW_TRACK_VISION_RETRY_MS)
        {
            last_req = HAL_GetTick();
            /* Retry both protocol variants after consecutive missed responses. */
            if ((raw_track_dbg_retries % 3U) == 2U) use_v = !use_v;
            if (use_v)
                BSP_VISION_RawWatchV(color);
            else
                BSP_VISION_RawWatch(color);
            raw_track_dbg_retries++;
        }

        uint8_t adjust_requested = rtf_adjust_height != 0U;
        if (rtf_grab_stage == 0U && adjust_requested != adjusting_height)
        {
            base_control(0.0f, 0.0f, 0.0f);
            Motor_Stop();
            tower_lift_set_enabled(!adjust_requested);
            adjusting_height = adjust_requested;
            rtf_grab_request = 0U;
        }
        if (!fresh && HAL_GetTick() - last_frame >= RTF_SEARCH_FRAME_GAP_MS)
            have = 0U;
        if (HAL_GetTick() - last_frame >= RAW_TRACK_FRAME_TIMEOUT_MS)
        {
            have = 0U;
            if (raw_track_dbg_frames != 0U) rtf_vision_wait_state = 3U;
        }
        if (adjusting_height) have = 0U;

        /* Pair each real detection with feedback. A missing encoder sample
           breaks the velocity estimate instead of substituting the motor goal. */
        uint32_t now = HAL_GetTick();
        float encoder_deg = motion_qh;
        uint8_t encoder_valid = 0U;
        if ((have && fresh) || (!have && fresh && rtf_grab_stage == 0U))
        {
            int32_t encoder = tower_qianhou_read_position();
            rtf_qianhou_encoder = encoder;
            if (encoder != -999999)
            {
                encoder_deg = encoder * (360.0f / 65536.0f);
                encoder_valid = 1U;
            }
            else
                rtf_qianhou_feedback_misses++;
        }
        uint32_t age = now - last_seen;
        float scene_dx = 0.0f, scene_dy = 0.0f;
        /* Integrate camera displacement in the same coordinates as the fitted arc. */
        base_pose_poll();
        float gyro_z = 0.0f;
        uint8_t heading_valid = get_yaw_rate(&gyro_z);
        float yaw_error = remainderf(hold_yaw - get_yaw_rel(), 360.0f);
        float yaw_cmd = heading_valid ?
            fmaxf(-0.35f, fminf(0.35f, 0.07f * yaw_error - 0.30f * gyro_z)) : 0.0f;
        float pose_x = get_x(), pose_y = get_y();
        float heading = ops_jiao;
        float field_x = pose_x - motion_pose_x;
        float field_y = pose_y - motion_pose_y;
        float forward = field_x * cosf(heading) + field_y * sinf(heading);
        float left = -field_x * sinf(heading) + field_y * cosf(heading);
        float lateral = rtf_swap_axes ? forward : left;
        camera_world_x += rtf_sign_lat * lateral * RTF_SEARCH_LAT_PX_PER_MM;
        float longitudinal_delta = rtf_swap_axes ? left : forward;
        camera_world_y += RTF_LIMIT_REVERSE_SIGN * longitudinal_delta * RTF_SEARCH_LAT_PX_PER_MM +
                          (encoder_deg - motion_qh) * RTF_SEARCH_PUSH_PX_PER_DEG;
        motion_pose_x = pose_x;
        motion_pose_y = pose_y;
        motion_qh = encoder_deg;

        /* A large heading change invalidates this local translation model. */
        if (cosf(heading - model_heading) < 0.9962f)
        {
            model_heading = heading;
            trajectory.valid = 0U;
            arc_count = 0U;
            previous_visible = 0U;
        }

        if (fresh)
        {
            if (have && previous_visible && age >= 15U && age <= 120U)
            {
                float rate = hypotf((float)dx - previous_dx, (float)dy - previous_dy) *
                             1000.0f / (float)age;
                relative_speed += 0.55f * (rate - relative_speed);
                if (relative_speed <= RTF_STOP_RATE_PX_S)
                {
                    if (relative_stable < 3U) relative_stable++;
                }
                else relative_stable = 0U;
            }
            else
            {
                relative_speed = 0.0f;
                relative_stable = 0U;
            }
            if (have && previous_visible && encoder_valid && motion_sample_valid &&
                age >= 15U && age <= 120U)
            {
                float camera_x = camera_world_x - detection_camera_x;
                float camera_y = camera_world_y - detection_camera_y;
                float inv_dt = 1000.0f / (float)age;
                scene_dx = (float)dx - previous_dx + camera_x;
                scene_dy = (float)dy - previous_dy + camera_y;
                float scene_vx = scene_dx * inv_dt;
                float scene_vy = scene_dy * inv_dt;
                target_vx += 0.55f * (scene_vx - target_vx);
                target_vy += 0.55f * (scene_vy - target_vy);
                float pixel_rate = hypotf(target_vx, target_vy);
                rtf_target_motion_px_s = (int32_t)pixel_rate;
                saved_vx = target_vx;
                saved_vy = target_vy;
                if (pixel_rate <= RTF_STOP_RATE_PX_S)
                {
                    if (still_frames < 4U) still_frames++;
                }
                else
                    still_frames = 0U;
            }
            else
            {
                still_frames = 0U;
                target_vx = target_vy = 0.0f;
                rtf_target_motion_px_s = 0;
            }
            motion_sample_valid = encoder_valid;
            if (still_frames >= 4U)
            {
                trajectory.valid = 0U;
                arc_count = 0U;
            }
            if (have)
            {
                detection_camera_x = camera_world_x;
                detection_camera_y = camera_world_y;
                last_target_x = (float)dx + camera_world_x;
                last_target_y = (float)dy + camera_world_y;
            }
        }
        float predicted_x, predicted_y;
        uint8_t arc_ok = follow_arc_predict(&trajectory, now, &predicted_x, &predicted_y);
        /* Brief occlusion during descent does not restart the lift. When the
           target remains visible, keep the current depth and finish alignment. */
        uint8_t target_lost = !have && age >= RTF_GRASP_LOST_MS;
        if ((rtf_grab_stage == 1U || rtf_grab_stage == 7U) && !target_lost && !adjust_requested)
        {
            int8_t lift_status = tower_grasp_lift_poll();
            if (lift_status < 0)
                rtf_grab_stage = 4U;
            else if (lift_status > 0)
            {
                if (rtf_grab_stage == 7U)
                {
                    rtf_grab_stage = 8U;
                }
                else if (dry_run && !adjust_requested)
                {
                    Motor_Stop();
                    rtf_grab_stage = tower_test_return_to_top() ? 3U : 5U;
                    return rtf_grab_stage == 3U;
                }
                else
                {
                    rtf_grab_stage = 2U;
                }
                grab_stable = 0U;
            }
        }
        if (rtf_grab_stage == 4U ||
            (rtf_grab_stage != 0U &&
             ((target_lost && rtf_grab_stage != 6U) || adjust_requested)))
        {
            rtf_grab_abort_reason = rtf_grab_stage == 4U ?
                                    (rtf_grab_abort_reason >= 5U ? rtf_grab_abort_reason : 1U) :
                                    adjust_requested ? 4U : 2U;
            if (rtf_grab_stage == 1U || rtf_grab_stage == 7U) tower_grasp_lift_stop();
            if (rtf_grab_stage == 6U) claw_set_jiao();
            Motor_Stop();
            rtf_grab_request = 0U;
            rtf_grab_stage = 4U;
            if (!tower_grasp_recover_to_top())
            {
                rtf_grab_stage = 5U;
                return 0U;
            }
            if (rtf_grab_abort_reason == 7U)
            {
                rtf_grab_stage = 5U;
                return 0U;
            }
            rtf_grab_stage = 0U;
            if (auto_grab && !adjust_requested)
            {
                /* Keep the chassis and push position for a visual replan of this target. */
                rtf_grab_request = 1U;
                retry_at = HAL_GetTick();
            }
            qh_target = qh_sent;
            grab_stable = previous_visible = 0U;
            still_frames = motion_sample_valid = 0U;
            /* Keep recent observations; their existing age gates expire stale fits. */
            rtf_arc_search_phase = 0U;
            rtf_arc_prediction_active = 0U;
            vl_out = fl_dx = fl_dy = 0.0f;
            have = 0U;
            continue;
        }
        /* After closing, the jaws can hide the requested color. The servo
           confirms contact here, and the return step checks the held material. */
        if (rtf_grab_stage == 6U && now - claw_closed_ms >= 400U)
        {
            Motor_Stop();
            if (!claw_grip_contact_detected())
            {
                if (claw_dbg_close_angle == 999.0f)
                {
                    if (HAL_GetTick() - claw_closed_ms < 750U) continue;
                    rtf_grab_abort_reason = 7U; /* Claw position feedback unavailable. */
                }
                else
                {
                    claw_set_jiao();
                    rtf_grab_abort_reason = 5U;
                }
                rtf_grab_stage = 4U;
                continue;
            }
            rtf_grab_stage = tower_test_return_to_top() ? 3U : 5U;
            return rtf_grab_stage == 3U;
        }

        uint32_t elapsed_ms = now - last_update;
        /* 低帧率或重新捕获时，单帧最多补一个标称周期。 */
        float scale = (elapsed_ms < RTF_NOMINAL_MS ? elapsed_ms : RTF_NOMINAL_MS)
                      / (float)RTF_NOMINAL_MS;

        if (have && fresh)
        {
            if (search_direction != 0U)
            {
                search_direction = 0U;
                vl_out = search_lat_speed;
                tower_qianhou_stop();
                if (encoder_valid) qh_sent = encoder_deg;
                qh_target = qh_sent;
            }
            float ex = (float)dx;
            float ey = (float)dy;
            rtf_arc_prediction_active = 0U;
            rtf_aux_search_active = 0U;
            rtf_arc_search_phase = 0U;
            if (arc_ok && hypotf(last_target_x - predicted_x, last_target_y - predicted_y) > 30.0f)
            {
                trajectory.valid = 0U;
                arc_count = 0U;
            }
            if (encoder_valid && still_frames < 4U &&
                (arc_count == 0U || now - arc[arc_count - 1U].ms >= 35U))
            {
                while (arc_count != 0U &&
                       (arc_count == RTF_ARC_SAMPLES || now - arc[0].ms > RTF_ARC_HISTORY_MS))
                {
                    --arc_count;
                    for (uint8_t index = 0U; index < arc_count; ++index)
                        arc[index] = arc[index + 1U];
                }
                arc[arc_count++] = (FollowPoint){last_target_x, last_target_y, now};
                if (follow_arc_fit(arc, arc_count, &trajectory))
                {
                    if (fabsf(remainderf(heading - shared_heading, 6.283185f)) < 0.035f)
                        shared_arc = trajectory;
                }
                else if ((!trajectory.valid || now - trajectory.last.ms > 120U) &&
                         arc_count >= 2U && shared_arc.valid &&
                         fabsf(remainderf(heading - shared_heading, 6.283185f)) < 0.035f)
                {
                    /* Re-anchor phase and angular speed using the current color. */
                    const FollowPoint *cur = &arc[arc_count - 1U], *prev = &arc[arc_count - 2U];
                    float x = cur->x - shared_arc.cx, y = cur->y - shared_arc.cy;
                    float px = prev->x - shared_arc.cx, py = prev->y - shared_arc.cy;
                    uint32_t dt = cur->ms - prev->ms;
                    if (dt <= 150U && fabsf(hypotf(x, y) - shared_arc.radius) < 12.0f &&
                        fabsf(hypotf(px, py) - shared_arc.radius) < 12.0f)
                    {
                        trajectory = shared_arc;
                        trajectory.last = *cur;
                        trajectory.angle = atan2f(y, x);
                        trajectory.rate = remainderf(trajectory.angle - atan2f(py, px), 6.283185f) /
                                          (float)dt;
                    }
                }
            }
            if (age >= RTF_OCCLUSION_MS)
            {
                fl_dx = fl_dy = 0.0f;
            }
            last_seen = last_update = now;
            fl_dx += RTF_FILTER_A * (ex - fl_dx);
            fl_dy += RTF_FILTER_A * (ey - fl_dy);
            raw_track_dbg_ex = (int32_t)fl_dx;
            raw_track_dbg_ey = (int32_t)fl_dy;
            raw_track_dbg_du = vision_raw_has_uv ? vision_raw_du : 0;
            raw_track_dbg_dv = vision_raw_has_uv ? vision_raw_dv : 0;
            float lead_frames = 0.0f;
            if (still_frames < 4U && previous_visible && age > 0U && age < RTF_OCCLUSION_MS)
            {
                lead_frames = RTF_LEAD_MS / (float)age;
                if (lead_frames > 1.5f) lead_frames = 1.5f;
            }
            float deadband = rtf_grab_stage == 0U && !rtf_grab_request ? RTF_DEAD_PX : 5.0f;
            float motion_x = target_vx * ((float)age * 0.001f);
            float motion_y = target_vy * ((float)age * 0.001f);
            float e_lat = follow_axis_error(ex, fl_dx, scene_dx,
                                            motion_x, lead_frames, deadband);
            float e_fb = follow_axis_error(ey, fl_dy, scene_dy,
                                           motion_y, lead_frames, deadband);
            previous_dx = dx;
            previous_dy = dy;
            previous_visible = 1U;
            /* 阶跃注入（Kp 测试用，默认 0 不起作用） */
            {
                float sx = 0.0f, sy = 0.0f;
                if (rtf_step_px != 0)
                {
                    if (rtf_step_axis == 1 || rtf_step_axis == 3) sy = (float)rtf_step_px;
                    if (rtf_step_axis == 2 || rtf_step_axis == 3) sx = (float)rtf_step_px;
                }
                e_lat += sx;
                e_fb  += sy;
            }

            float step = rtf_sign_ext * rtf_kp_ext * e_fb * follow_boost(e_fb);
            if (still_frames < 4U && relative_stable >= 3U &&
                fabsf(ex) <= RTF_FINE_ALIGN_PX && fabsf(ey) <= RTF_FINE_ALIGN_PX)
                step += target_vy * (0.001f * RTF_NOMINAL_MS) / RTF_SEARCH_PUSH_PX_PER_DEG;
            if (step > RTF_MAX_DQH) step = RTF_MAX_DQH;
            if (step < -RTF_MAX_DQH) step = -RTF_MAX_DQH;
            if (step == 0.0f)
                qh_target = qh_sent;
            qh_target = fmaxf(RTF_EXT_ABS_MIN, fminf(TL_QIANHOU_STOW_DEG, qh_target + step * scale));
            float lcmd = rtf_sign_lat * rtf_kp_lat * e_lat * follow_boost(e_lat);
            if (still_frames < 4U && relative_stable >= 3U &&
                fabsf(ex) <= RTF_FINE_ALIGN_PX && fabsf(ey) <= RTF_FINE_ALIGN_PX)
                lcmd += rtf_sign_lat * target_vx / RTF_SEARCH_LAT_PX_PER_MM;
            if (lcmd >  RTF_MAX_V) lcmd =  RTF_MAX_V;
            if (lcmd < -RTF_MAX_V) lcmd = -RTF_MAX_V;

            /* 斜坡：每拍最多变化 RTF_MAX_DV，软起软停 */
            float dv = RTF_MAX_DV * scale;
            if (lcmd == 0.0f) vl_out = 0.0f;
            else if (vl_out < lcmd - dv) vl_out += dv;
            else if (vl_out > lcmd + dv) vl_out -= dv;
            else                                  vl_out  = lcmd;

            /* ---- 对准程度（只做指示） ---- */
            if (fabsf(ex) <= RTF_DEAD_PX && fabsf(ey) <= RTF_DEAD_PX &&
                e_lat == 0.0f && e_fb == 0.0f)
            {
                if (stable < 65535U) stable++;
            }
            else
            {
                stable = 0;
            }
            raw_track_dbg_stable = stable;

            /* Allow a moving target while it stays inside the capture window. */
            if ((rtf_grab_stage == 0U && rtf_grab_request &&
                 (retry_at == 0U || now - retry_at >= 600U)) || rtf_grab_stage == 2U || rtf_grab_stage == 7U || rtf_grab_stage == 8U)
            {
                float lead_x = ex + motion_x * lead_frames;
                float lead_y = ey + motion_y * lead_frames;
                /* Finish coarse alignment before descending. */
                float window_x = RTF_FINE_ALIGN_PX;
                float window_y = RTF_FINE_ALIGN_PX;
                uint8_t preparing = rtf_grab_stage == 7U || rtf_grab_stage == 8U;
                uint8_t required_frames = preparing ? 2U : 3U;
                uint8_t centered = fabsf(ex) <= window_x && fabsf(ey) <= window_y &&
                                   (relative_stable >= 3U || still_frames >= 4U ||
                                    (fabsf(lead_x) <= window_x && fabsf(lead_y) <= window_y));
                float distance = hypotf(ex, ey);
                float arrival_x, arrival_y;
                float mapped_distance = distance;
                if (follow_arc_predict(&trajectory, now + RTF_GRASP_LEAD_MS, &arrival_x, &arrival_y))
                    mapped_distance = fminf(distance, hypotf(arrival_x - camera_world_x, arrival_y - camera_world_y));

                /* Quintic smootherstep maps distance to motor shaft angle. */
                float progress = fmaxf(0.0f, fminf(1.0f, (RTF_PRELOWER_FAR_PX - mapped_distance) /
                                 (RTF_PRELOWER_FAR_PX - RTF_PRELOWER_NEAR_PX)));
                float curve = progress * progress * progress *
                              (10.0f + progress * (-15.0f + 6.0f * progress));
                float prelower = TL_MOVING_GRASP_LIMIT_DEG * curve;
                uint8_t near_approach = rtf_grab_stage == 0U &&
                    distance <= RTF_PRELOWER_FAR_PX && prelower < -5.0f &&
                    (hypotf(lead_x, lead_y) < distance - 1.0f || mapped_distance < distance - 1.0f);
                if (preparing && !(centered && still_frames >= 4U) &&
                    now - prelower_updated >= RTF_PRELOWER_UPDATE_MS &&
                    distance <= RTF_PRELOWER_FAR_PX &&
                    prelower_deg - prelower >= RTF_PRELOWER_UPDATE_DEG)
                {
                    if (tower_grasp_update_lower(prelower))
                    {
                        prelower_deg = prelower;
                        prelower_updated = now;
                        rtf_grab_stage = 7U;
                    }
                    else
                        rtf_grab_stage = 4U;
                    continue;
                }
                if ((centered && relative_stable >= 3U) || near_approach)
                    grab_stable++;
                else
                    grab_stable = 0U;

                if (grab_stable >= required_frames)
                {
                    grab_stable = 0U;
                    rtf_grab_request = 0U;
                    if (rtf_grab_stage == 0U)
                    {
                        uint8_t direct_drop = centered && relative_stable >= 3U;
                        if (direct_drop ? tower_grasp_drop_begin() : tower_grasp_pre_lower_begin(prelower))
                        {
                            rtf_grab_abort_reason = 0U;
                            prelower_deg = prelower;
                            prelower_updated = now;
                            rtf_grab_stage = direct_drop ? 1U : 7U;
                        }
                        else
                        {
                            rtf_grab_start_failures++;
                            if (auto_grab)
                            {
                                rtf_grab_request = 1U;
                                retry_at = HAL_GetTick();
                            }
                        }
                    }
                    else if (preparing)
                    {
                        if (tower_grasp_update_lower(TL_FIXED_GRASP_TARGET_DEG))
                        {
                            rtf_grab_stage = 1U;
                        }
                        else
                            rtf_grab_stage = 4U;
                    }
                    else
                    {
                        claw_start_close();
                        claw_closed_ms = HAL_GetTick();
                        rtf_grab_stage = 6U;
                    }
                }
            }
            else
                grab_stable = 0U;

            float trim = 0.0f;
            float push_error = rtf_sign_ext * ey;
            if (heading_valid && ops_is_ready() && encoder_valid &&
                ((push_error < -5.0f && encoder_deg <= RTF_EXT_ABS_MIN + RTF_LIMIT_TOL_DEG &&
                  qh_target <= RTF_EXT_ABS_MIN + 1.0f) ||
                 (push_error > 5.0f && encoder_deg >= TL_QIANHOU_STOW_DEG - RTF_LIMIT_TOL_DEG &&
                  qh_target >= TL_QIANHOU_STOW_DEG - 1.0f)))
            {
                float axis_x = rtf_swap_axes ? -sinf(hold_heading) : cosf(hold_heading);
                float axis_y = rtf_swap_axes ? cosf(hold_heading) : sinf(hold_heading);
                float offset = (pose_x - start_x) * axis_x + (pose_y - start_y) * axis_y;
                float direction = copysignf(1.0f, RTF_LIMIT_REVERSE_SIGN * push_error);
                float remaining = fmaxf(0.0f, RTF_LIMIT_TRIM_MAX_MM - direction * offset);
                trim = direction * fminf(RTF_LIMIT_TRIM_MAX_MM_S,
                       fminf(0.65f * (fabsf(push_error) - 5.0f), 2.0f * remaining));
            }
            uint8_t heading_aligned = heading_valid && fabsf(yaw_error) <= 4.0f;
            if (!heading_aligned) trim = 0.0f;
            raw_track_dbg_vf = (int32_t)trim;
            follow_output(qh_target, &qh_sent, heading_aligned ? vl_out : 0.0f, trim, yaw_cmd);

            if (!forever && !rtf_grab_request && rtf_grab_stage == 0U && stable >= RTF_STABLE_N)
            {
                base_control(0.0f, 0.0f, 0.0f);
                Motor_Stop();
                return 1U;
            }
        }
        else if (!have)
        {
            previous_visible = 0U;
            grab_stable = 0U;
            rtf_arc_prediction_active = 0U;
            rtf_aux_search_active = 0U;
            rtf_arc_search_phase = 0U;
            fl_dx = fl_dy = 0.0f;
            relative_stable = still_frames = motion_sample_valid = 0U;

            if (rtf_grab_stage == 0U && !adjusting_height &&
                raw_track_dbg_frames != 0U && now - last_frame < RTF_SEARCH_FRAME_GAP_MS)
            {
                const float lo = RTF_EXT_ABS_MIN, hi = TL_QIANHOU_STOW_DEG;
                if (search_direction == 0U)
                {
                    search_lat_origin = camera_world_x;
                    search_lat_speed = vl_out;
                    search_push_speed = 0.0f;
                    search_direction = qh_sent <= lo ? 5U : 4U;
                    search_update_ms = now;
                    qh_target = fmaxf(lo, fminf(hi, qh_sent));
                }
                uint32_t delta_ms = now - search_update_ms;
                if (delta_ms >= RTF_LOOP_MS)
                {
                    float dt = fminf((float)delta_ms, RTF_NOMINAL_MS) * 0.001f;
                    float lateral_px = search_direction == 4U ? -45.0f : 45.0f;
                    float push_goal = search_direction == 4U ? lo : hi;
                    float lat_goal = search_lat_origin + lateral_px;
                    uint8_t tangent_ok = !arc_ok && arc_count >= 2U && age < 550U;
                    if (arc_ok || tangent_ok)
                    {
                        float ahead_x, ahead_y;
                        if (tangent_ok)
                        {
                            float dt_ahead = (float)(age + 100U) * 0.001f;
                            predicted_x = last_target_x + saved_vx * dt_ahead;
                            predicted_y = last_target_y + saved_vy * dt_ahead;
                        }
                        else if (follow_arc_predict(&trajectory, now + 100U, &ahead_x, &ahead_y))
                        {
                            predicted_x = ahead_x;
                            predicted_y = ahead_y;
                        }
                        lat_goal = fmaxf(search_lat_origin - 120.0f,
                                         fminf(search_lat_origin + 120.0f, predicted_x));
                        push_goal = fmaxf(lo, fminf(hi, encoder_deg +
                                    (predicted_y - camera_world_y) / RTF_SEARCH_PUSH_PX_PER_DEG));
                    }
                    /* Trapezoidal speed limits, with braking distance on each axis. */
                    float lat_error = rtf_sign_lat * (lat_goal - camera_world_x) /
                                      RTF_SEARCH_LAT_PX_PER_MM;
                    float push_error = push_goal - qh_target;
                    float lat_v = copysignf(fminf(RTF_SEARCH_LAT_MAX_MM_S, sqrtf(2.0f * RTF_SEARCH_LAT_ACCEL * fabsf(lat_error))), lat_error);
                    float push_v = copysignf(fminf(RTF_SEARCH_PUSH_MAX_DEG_S, sqrtf(2.0f * RTF_SEARCH_PUSH_ACCEL * fabsf(push_error))), push_error);
                    search_lat_speed += fmaxf(-RTF_SEARCH_LAT_ACCEL * dt, fminf(RTF_SEARCH_LAT_ACCEL * dt, lat_v - search_lat_speed));
                    search_push_speed += fmaxf(-RTF_SEARCH_PUSH_ACCEL * dt, fminf(RTF_SEARCH_PUSH_ACCEL * dt, push_v - search_push_speed));
                    qh_target = fmaxf(lo, fminf(hi, qh_target + search_push_speed * dt));
                    follow_output(qh_target, &qh_sent,
                                  heading_valid && fabsf(yaw_error) <= 4.0f ? search_lat_speed : 0.0f,
                                  0.0f, yaw_cmd);
                    search_update_ms = now;
                    if (!arc_ok && !tangent_ok && qh_target <= lo) search_direction = 5U;
                    if (!arc_ok && !tangent_ok && qh_target >= hi) search_direction = 4U;
                }
                rtf_arc_prediction_active = arc_ok;
                rtf_arc_search_phase = arc_ok ? 2U : search_direction;
            }
            else
            {
                vl_out = 0.0f;
                base_control(0.0f, 0.0f, 0.0f);
                raw_track_dbg_vy = 0;
                if (search_direction != 0U)
                {
                    tower_qianhou_stop();
                    search_direction = 0U;
                }
            }
            stable = 0;
            raw_track_dbg_stable = 0;
            raw_track_dbg_vf = 0;
        }

        {
            uint32_t elapsed = HAL_GetTick() - tick_start;
            if (elapsed < RTF_LOOP_MS)
            {
                HAL_Delay(RTF_LOOP_MS - elapsed);
            }
        }
    }

    base_control(0.0f, 0.0f, 0.0f);
    Motor_Stop();
    if (search_direction != 0U) tower_qianhou_stop();
    return 0U;
}

/* ==================================================================
   轴辨识：用小动作测出"图像偏差"对"各机构动作"的响应
   ------------------------------------------------------------------
   本函数只做有限幅度动作，测完立即停车，不做闭环。
   ================================================================== */

/* ===== 运行时可变量（ST-LINK 直接写，不必重烧） ===== */
volatile uint8_t rtf_swap_axes  = 1U;
volatile uint8_t rtf_ext_from_u = 1U;
volatile float   rtf_sign_lat   = -1.0f;
volatile float   rtf_sign_ext   = +1.0f;
volatile float   rtf_kp_lat     = 0.30f;
volatile float   rtf_kp_ext     = 0.20f;
volatile float   rtf_ki_lat     = 0.0f;
volatile float   rtf_ki_ext     = 0.0f;
volatile float   rtf_kd_lat     = 0.0f;
volatile float   rtf_kd_ext     = 0.0f;
volatile int32_t rtf_step_px    = 0;
volatile int32_t rtf_step_axis  = 0;
volatile int32_t raw_track_dbg_qh_target = 0;
volatile float   qh_zero_deg = -1.0f;
volatile float   qh_lim_lo = RTF_EXT_ABS_MIN;   /* 运行时下限（可被实测起点撑开） */
volatile float   qh_lim_hi = TL_QIANHOU_STOW_DEG;   /* 运行时上限 */
/* 供上位机观测用的 8 字节探针：魔数 + 编码器实测角度（IEEE754 位） */
volatile uint32_t qh_zero_probe[2] = { 0xA5C3E1F2u, 0u };
