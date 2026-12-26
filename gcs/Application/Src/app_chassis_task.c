/* APP 层：底盘定位 + 跑图
   对应原工程 main() 里的作用：
     while (1) { base_pose_poll(); HAL_Delay(1); }
   任务划分（CubeMX 管理）：
     PoseTask  —— 5ms 固定周期维护定位（IMU 航向 + OPS 测量轮 SE(2) 解算）
     NavTask   —— 串口屏刷新（t0/t1）
     MapTask   —— 上电准备后沿 route 跑图，或直接进入指定工作位测试

   跑图期间 MapTask 自己驱动定位轮询（goto_xy_ops / base_pose_delay 内部调用），
   通过 app_dbg_map_running 让 PoseTask 让出，避免同一窗口计数被取走两次。 */
#include "app_chassis_task.h"
#include "v7_config.h"
#include "app_stationary_transfer.h"
#include "app_stage4_ops.h"
#include "app_tower_measure.h"
#include "Base_motor.h"
#include "ops.h"
#include "bsp_imu.h"
#include "bsp_screen.h"
#include "bsp_vision.h"
#include "bsp_hecal.h"
#include "tower_lite.h"
#include "X_V2_TLL.h"
#include "tower_cal.h"
#include "bsp_raw_track.h"
#include "bsp_claw.h"
#include "servo.h"
#include "tower_arm.h"
#include "tower_axis.h"   /* tower_axis_stop / 三轴地址 / TTL 使能 */
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ==================================================================
   手眼标定模式（本次改动新增）
   ----------------------------------------------------------------
   APP_HE_CAL_MODE = 1 时：
     · 上电仍做"上电校准"：夹爪初始化 → 塔吊回零 → 走到 Flash 校准角度 → 收臂
     · 之后【不动车、不扫码、不夹取】，只等上位机经 MaixCAM2 转发来的
       标定指令（bsp_hecal.c：三轴绝对定位 / 查位 / 夹爪三态）
     · 目的：让上位机把三轴推到不同姿态、同时拍照，
             标定"图像像素 ↔ 机构运动"的换算关系（手眼标定）
   APP_HE_CAL_MODE = 0 时：
     · 共用上电校准，之后按启动开关跑图或测试
   ================================================================== */
#define APP_HE_CAL_MODE      0   /* 回退：关闭手眼标定模式，恢复跑图+动态夹取 */
/* 标定模式下是否仍然初始化定位子系统（IMU+OPS）。
   之前因为 HardFault 整段跳过；FPU 根因已修，这里置 1 做空跑验证。 */
#define APP_POSE_INIT        1

/* ==================================================================
   仿真模式（车不上电时台架联调）
   ----------------------------------------------------------------
   APP_SIM_MODE = 1 时：
     · 导航直接返回"已到达"，不驱动底盘、不等 OPS 收敛
     · 塔吊三轴等待立即成功（tower_sim_mode=1），不真动
     · 串口链路保持真实：仍会向 MaixCAM2 发扫码/识别请求，
       也仍会解析 MaixCAM2 回传的任务码与模式2帧
   配合 MaixCAM2 的 SIM_MODE（合成二维码/模式2数据），
   可在车完全不上电的情况下验证整条流程时序与协议正确性。
   正式跑车前必须改回 0。
   ================================================================== */
/* ==================================================================
   正式跑图使用扫码任务码，在原料工作位执行阶段三。
   下列四个 TEST 全为 0 时跑图。只开一个则跳过导航，执行同一个工作位函数。
   ================================================================== */
#define APP_GRAB_CYCLE_COUNT  3U
#define APP_GRAB_DRY_RUN     0U   /* 启用夹爪和夹持确认。 */
#define APP_STAGE2_TEST         0  /* 扫码 */
#define APP_STAGE3_TEST         0  /* 原料区独立测试 */
#define APP_STAGE4_TEST         0  /* 粗加工区放料并取回 */
#define APP_STAGE5_TEST         0  /* 暂存区放料 */
#define APP_STATION_TEST    (APP_STAGE2_TEST || APP_STAGE3_TEST || APP_STAGE4_TEST || APP_STAGE5_TEST)
/* Keep homing and station vision. Stage 2 is selectable independently
   of material handling. The station-only test switches stay off. */
#define ROUTE_CAL_ONLY (V7_SKIP_MATERIAL && !APP_STATION_TEST)
#define S4_ACTIVE_RECOVERY (APP_STAGE4_TRANSFER_ENABLE && !APP_TOWER_MANUAL_MEASURE)

#if (APP_STAGE3_TEST + APP_STAGE2_TEST + APP_STAGE4_TEST + APP_STAGE5_TEST + APP_HE_CAL_MODE) > 1
#error Select only one startup test mode
#endif
#if APP_TOWER_MANUAL_MEASURE && !APP_STAGE4_TEST
#error Select the stage-four station test for tower measurement
#endif
#define APP_FOLLOW_TIMEOUT_MS 20000U    /* tracking an acquired colour */

#define APP_SIM_MODE         0

#if APP_SIM_MODE
#define APP_NAV(x,y,th,r,d,id)  (++app_dbg_sim_steps, base_pose_delay(400U), 1U)
#define APP_BACK_START(x,y,th)  (++app_dbg_sim_steps, 1U)
#define APP_BACK_WAIT()         (1U)
#define APP_BACK_FAILED()       (0U)
#define APP_BACK(x,y,th)        do { (void)(x); (void)(y); (void)(th); } while (0)
#else
#define APP_NAV(x,y,th,r,d,id)  goto_xy_ops((x),(y),(th),(r),(d),(id))
#define APP_BACK_START(x,y,th)  goto_xy_back_start((x),(y),(th))
#define APP_BACK_WAIT()         goto_xy_back_wait()
#define APP_BACK_FAILED()       goto_xy_back_failed()
#define APP_BACK(x,y,th)        goto_xy_back((x),(y),(th))
#endif
/* ===== 跑图节奏 ===== */
#define NAV_START_DELAY_MS  5000U    /* 塔吊回零时间，双雷达模式在此期间转动底盘。 */

/* 失能指令重发（APP_CHASSIS_MOVE_ENABLE=0 时用） */
#define RELEASE_ROUNDS   8U
#define RELEASE_GAP_MS   300U

/* ===== 起跑闸门 =====
   跑图和各阶段单测共用省赛回零顺序。两轴都回复接受后，利用起跑延时等待动作完成。 */
#define TOWER_GATE_ENABLE   1

/* ==================================================================
   塔吊校准角度"一键保存"模式
   ----------------------------------------------------------------
   背景：Emm V5 是开环步进，驱动器上电角度从 0 起算、掉电丢失基准。
         所以"手动摆好姿态再读角度"读到的一定是 0，保存的是无意义的值。
   正确做法：校准角度 = 相对【碰撞回零点】的固定角度。
     1) 把 TOWER_CAL_SAVE_MODE 改成 1，编译烧录；
     2) 上电：回零完成后，程序【不动车、不跑图】，
        把底座和前后轴走到你要的校准姿态对应的角度；
     3) 摆好后等 TOWER_CAL_SAVE_WAIT_MS，程序自动读取两轴当前角度写 Flash；
     4) 断电，把 TOWER_CAL_SAVE_MODE 改回 0，重新烧录；
     5) 以后每次上电：回零 → 自动走到保存的校准角度。
   ★ 烧录用 Erase Sectors，不要 Full Chip Erase，否则 Sector7 参数被擦。
   ================================================================== */
#define TOWER_CAL_SAVE_MODE     0
/* 保存前等待时间：给机械臂走到位的时间 */
#define TOWER_CAL_SAVE_WAIT_MS  8000U

/* ===== 调试观察量：故意不加 static，方便用 ST-LINK 按地址读 ===== */
volatile uint8_t app_claw_test_request = 0U;
volatile uint8_t app_claw_test_result = 0U;

volatile uint32_t app_dbg_pose_stage = 0;   /* 1=开始 2=电机处理完成 3=IMU初始化完成 4=航向基准完成 5=OPS锚定完成 */
volatile uint8_t  app_dbg_release_ok = 0;   /* 1=至少一轮失能帧发送成功 */
volatile uint8_t  app_dbg_imu_ok     = 0;   /* BSP_IMU_Init 返回值（200Hz 配置确认） */
volatile uint32_t app_dbg_tx_cnt     = 0;   /* 屏幕指令发送成功次数 */
volatile uint32_t app_dbg_tx_fail    = 0;   /* 屏幕指令发送失败次数 */
volatile uint32_t app_dbg_yaw_try    = 0;   /* yaw_init 实际尝试次数 */
volatile uint32_t app_dbg_map_running = 0;  /* 1=MapTask 正在驱动定位轮询 */
volatile uint32_t app_dbg_map_idx    = 0;   /* 当前路点序号（从1开始） */
volatile uint32_t app_dbg_map_phase  = 0;   /* 1~8 工作阶段，9 回启停区 1 */
volatile uint32_t app_dbg_map_fail   = 0;   /* 导航或工作位失败后停车 */
volatile uint32_t app_dbg_qr_cnt     = 0;   /* 累计收到的有效二维码帧数（验证UART通） */
volatile uint8_t  app_dbg_qr_waiting = 0;  /* 1=MapTask正在等扫码结果，允许NavTask响应微移 */
/* ===== 底盘调试安全开关 =====
   APP_CHASSIS_MOVE_ENABLE
     1 = 正常跑车（默认，比赛用）
     0 = 【调试安全模式】底盘完全不动：
           · 上电只发失能命令，四个底盘电机无力，推都推不动
           · MapTask 不调用 goto_xy_ops / turn_to_head，直接写定位锚点跳过导航
           · 只保留"到点 → 发扫码请求 → 等任务码 → 下一段"的流程，
             方便在没接动力/怕撞场地时验证扫码与任务码链路
   配合塔吊单独开关 TOWER_ARM_MOVE_ENABLE 可以做到"车不动、塔吊动"或两者都不动。 */
#define APP_CHASSIS_MOVE_ENABLE   1

/* 塔吊（底座/前后）是否允许动作：
   1 = 正常（回零 + 走到校准角度）
   0 = 塔吊也不动，只使能不移动 —— 调试扫码链路时可彻底避免机构动作 */
#define TOWER_ARM_MOVE_ENABLE     1

volatile uint8_t  app_dbg_tower_home = 0;  /* 0=准备中 1=启动放行 2=启动失败 */
volatile uint8_t  app_dbg_tower_ack  = 0;  /* 两轴回零指令均收到接受回复 */

/* 三轴姿态观测探针：魔数 + 底座/升降/平推角度（IEEE754 位）+ 计数 */
volatile uint8_t app_dbg_grab_cycles = 0U;
static volatile uint8_t app_grab_vision_owned = 0U;
static volatile uint8_t app_stage4_chassis_parked = 0U;
/* PoseTask owns IMU reads during fixed transfers. Hand off before driving. */
volatile uint8_t v613_parked_poll;
static volatile uint8_t pose_poll_busy, boot_failed;
volatile uint8_t app_dbg_stage4_warning, app_dbg_stage4_home_warning;
volatile uint32_t app_dbg_stage4_rechecks, app_dbg_stage4_home_rechecks;
volatile uint32_t app_dbg_map_stage  = 0;  /* MapTask 进度：1=等定位 2=等塔吊回零 3=起跑倒计时 4=跑图中 9=跑完 */

/* ===== 硬件在环仿真开关 =====
   由 APP_CHASSIS_MOVE_ENABLE 决定默认值：底盘不动时自动开启仿真导航，
   流程照原工程顺序推进（路点 → 阶段1 → 请求扫码 → 等任务码 → 下一段），
   验证的是"跑图与扫码的工作流程"，不是底盘运动性能。
   ST-LINK 也可以临时改写这个变量（掉电复位后回到宏决定的默认值）。 */
volatile uint8_t  app_sim_nav = (APP_CHASSIS_MOVE_ENABLE ? 0 : 1);
volatile uint32_t app_dbg_sim_steps = 0;   /* 仿真模式下已跳过的路点数 */

static void boot_abort(uint8_t reason)
{
    Motor_Stop();
    app_dbg_map_stage=75U;
    app_dbg_map_fail=1U;
    boot_failed=reason;
}
#include "v7_nav.h"
#include "v7_lidar.h"
#if V7_LIVE_RADAR
#include "v7_usb_radar.h"
#endif
#define APP_BOOT_SCAN (V7_LIVE_RADAR && APP_CHASSIS_MOVE_ENABLE && !APP_STATION_TEST && !APP_HE_CAL_MODE && !APP_SIM_MODE)
#define ROUTE_LEN v7_len
volatile uint8_t app_dbg_raw_count;
volatile uint32_t v6_run_ms;
#if !APP_STATION_TEST
/* Arrival snapshots before local station corrections, in map coordinates. */
typedef struct {
    float x, y, heading;
    uint32_t elapsed_ms;
} v6_arrival_t;
volatile v6_arrival_t v6_arrivals[V7_CAP];

static void record_arrival(unsigned i, uint32_t began)
{
    base_pose_poll();
    v6_arrivals[i]=(v6_arrival_t){get_x(),get_y(),ops_jiao*57.2957795f,HAL_GetTick()-began};
}

/* Intermediate waypoints use live odometry. A pose offset is not a sensor fault.
   Never snap OPS to the nominal spin centre or translate back to that point. */
volatile uint32_t v6_heading_trim_count;
volatile uint32_t v6_heading_trim_waypoint;

volatile uint32_t v613_recovery_count, v613_last_waypoint;
volatile uint8_t v613_last_reason, v613_retry;

static uint8_t route_reacquire(uint32_t epoch, uint8_t reason, uint8_t attempt)
{
    Motor_Stop();
    ++v613_recovery_count;
    v613_last_waypoint=app_dbg_map_idx;
    v613_last_reason=reason;
    v613_retry=attempt;
    const uint32_t start=HAL_GetTick();
    uint8_t good=0U;
    float parked_x=0.f,parked_y=0.f;
    /* A stopped gyro does not rule out wheel slip. Require a stable
       position window too, then use its LAST sample for the suffix. */
    while (HAL_GetTick()-start < 1600U) {
        float rate;
        osDelay(10U);
        base_pose_poll();
        if (ops_discontinuities()!=epoch) {
            v613_nav_reason=NAV_GAP;
            break;
        }
        if (get_yaw_rate(&rate) && isfinite(rate) && fabsf(rate)<0.12f &&
            ops_pose_fresh() && isfinite(get_x()) && isfinite(get_y()) && isfinite(ops_jiao)) {
            if (!good || hypotf(get_x()-parked_x,get_y()-parked_y)>2.f) {
                parked_x=get_x();parked_y=get_y();good=1U;
            } else if (++good>=8U && HAL_GetTick()-start>=250U) return 1U;
        } else good=0U;
    }
    v613_retry=0U;
    return 0U;
}

volatile v6_arrival_t v701_last_pose, v701_start_pose;
volatile uint32_t v701_last_error, v701_last_phase, v701_soft_count;
volatile uint8_t v701_home_offset;

static void nav_snapshot(unsigned phase,unsigned reason)
{
    v701_last_pose=(v6_arrival_t){get_x(),get_y(),ops_jiao*57.2957795f,HAL_GetTick()};
    v701_last_phase=phase;
    v701_last_error=reason;
}

/* Last reason for an interrupted leg, retained through replanning.
   1 yaw, 2 route, 4 invalid axis, 5 driver axis mismatch. */
volatile uint32_t v7_yaw_corrections;
volatile float v7_leg_yaw_error;
static uint8_t reject_leg(uint32_t detail,float yaw)
{
    v7_leg_detail=detail;
    v7_leg_yaw_error=yaw;
    return NAV_INVALID;
}

/* The approach may stop one radius before a planned outside pivot.
   Measure the actual tangent point. A trim, retry or late arrival cannot
   turn a normal pivot into a rolling turn. */
static float bend_at(const wp_t *w,unsigned i,float x,float y,float yaw)
{
    if (i>=v7_len || w!=&route[i]) return 0.f;
    float r=v7_corner_arc(i,x,y,yaw);
    if (!r) return 0.f;
    float a=route[i-1].th*.01745329252f;
    float dx=w->x-x,dy=w->y-y;
    float along=dx*cosf(a)+dy*sinf(a);
    int turn=remainderf(w->th-route[i-1].th,360.f)>0.f?1:-1;
    /* The outer lane can still carry its keep-out offset at the tangent.
       Preserve the original tolerance towards the forbidden square. */
    float outside=route[i-1].axis==1 ? (y-w->y)*copysignf(1.f,w->y)
                                      : (x-w->x)*copysignf(1.f,w->x);
    if (fabsf(along-r)>7.f || outside < -7.f || outside > V7_KEEP_OUT_MM ||
        !v7_lidar_corner_clear(r,turn,HAL_GetTick())) return 0.f;
    return along;
}

static uint8_t rolling_leg;
/* Retry navigation only. Never rewind a QR, grab or completed ring job. */
static uint8_t route_motion(const wp_t *w, uint32_t epoch)
{
    const uint8_t slow=v6_slow_route;
    uint8_t aligned=0U;
    v7_leg_detail=0U;
    rolling_leg=0U;
    /* Keep the measured entry line available for a mid-arc retreat. */
    if (!w->spin) v7_trace_begin(0,0,0,0,-1);
    for (uint8_t attempt=0U; ; ++attempt) {
        base_pose_poll();
        v613_nav_reason=NAV_OK;
        /* Preserve the inactive map axis even on a reduced-speed retry. */
        float x=get_x(),y=get_y();
        float X=w->spin || w->axis==2 ? x : w->x;
        float Y=w->spin || w->axis==1 ? y : w->y;
        int h=(int)lroundf(w->th/90.f);
        /* Point navigation has no yaw gate on a translation. The OPS
           integrator still needs its own gyro samples at all times. */
        const int straight=v7_point_mode && !w->spin;
        const float yaw=ops_jiao*57.2957795f;
        const int parking=(w->phase==2 || w->phase==V7_HOME_PHASE) && v7_zone(x,y)==4 &&
                          v7_zone(X,Y)==4 && h==1 && (straight || fabsf(remainderf(yaw-90.f,360.f))<19.f);
        const float envelope=fmaxf(fabsf(remainderf(yaw-90.f,360.f)),fabsf(w->th-90.f));
        float delta=remainderf(yaw-w->th,360.f);
        uint8_t ok=0U;
        if (v7_changed()) v613_nav_reason=NAV_INVALID;
        else if (ops_discontinuities()!=epoch) v613_nav_reason=NAV_GAP;
        else if (!ops_pose_fresh()) v613_nav_reason=NAV_STALE;
        else if (!isfinite(delta)) v613_nav_reason=reject_leg(1,delta);
        /* Align to the bay heading before the diagonal. */
        else if ((!straight || (parking && w->axis==V7_LAUNCH)) &&
                 !w->spin && !aligned && fabsf(delta)>.50f && fabsf(delta)<=6.f &&
                 v7_live_clear(x,y,x,y,h,1,delta)) {
            aligned=1U;
            ++v7_yaw_corrections;
            v6_slow_route=1U;
            uint8_t trimmed=turn_to_head(w->th);
            Motor_Stop();
            v6_slow_route=slow;
            if (!trimmed) return 0U;
            base_pose_delay(V7_SETTLE_MS);
            continue;
        }
        /* A sub-tolerance join is already complete. No extra stop or jog. */
        else if (!w->spin && (straight || fabsf(delta)<=1.f) && fabsf(X-x)+fabsf(Y-y)<10.f) {
            v6_slow_route=slow;
            v613_retry=0U;
            return 1U;
        }
        else if (straight && parking && w->phase==2 && y>1000.f &&
                 !v7_lane_clear(x,y,X,Y,h,delta)) v613_nav_reason=reject_leg(2,delta);
        else if (!w->spin && w->axis==V7_LAUNCH &&
                 (!((w->phase==2U && w==route) ||
                    (w->phase==V7_HOME_PHASE && w==&route[v7_len-1])) ||
                  !v7_launch_clear(h,x,y,X,Y))) v613_nav_reason=reject_leg(2,delta);
        else if (!w->spin && w->axis!=V7_LAUNCH && w->axis!=1+(h&1))
            v613_nav_reason=reject_leg(4,delta);
        else if (!straight && (parking ? !v7_lane_clear(x,y,X,Y,1,envelope) :
                 !v7_live_clear(x,y,X,Y,h,w->spin,delta))) v613_nav_reason=reject_leg(2,delta);
        else if (!straight && !w->spin && fabsf(delta)>1.0f) v613_nav_reason=reject_leg(1,delta);
        else if (w->spin) {
            v7_corner_radius=attempt?0.f:bend_at(w,app_dbg_map_idx-1U,x,y,yaw);
            rolling_leg=v7_corner_radius!=0.f;
            ok=turn_to_head(w->th);
            v7_corner_radius=0.f;
        }
        else {
            float bend=0.f;
            if (w->axis!=V7_LAUNCH) {
                unsigned i=app_dbg_map_idx;
                if (!attempt && i && i<v7_len && w==&route[i-1] &&
                    v7_corner_arc(i,w->x,w->y,w->th)!=0.f)
                    bend=copysignf(V7_BEND_MM,remainderf(route[i].th-w->th,360.f));
                v7_trace_begin(x,y,X,Y,h);
                v7_trace_bearing(yaw);
            }
            v7_track_offset=w->axis==1?w->y:w->x;
            if (parking) v6_slow_route=1;
            v7_drive_axis=w->axis;
            ok=goto_xy_ops(X,Y,w->th,bend,0U,0.f);
            v7_drive_axis=0U;
            if (ok && w->dwell && fabsf(remainderf(ops_jiao*57.2957795f-w->th,360.f))>V6_SPIN_TRIM_DEG)
                ok=turn_to_head(w->th);
            v7_track_offset=0.f;
        }
        Motor_Stop();
        v6_slow_route=slow;
        v613_retry=0U;
        if (ops_discontinuities()!=epoch) {
            v613_nav_reason=NAV_GAP;
            return 0U;
        }
        if (ok) return 1U;
        const uint8_t why=v613_nav_reason;
        if ((why==NAV_TIMEOUT || why==NAV_NO_PROGRESS) && ops_pose_fresh()) {
            float remaining=w->spin?fabsf(remainderf(ops_jiao*57.2957795f-w->th,360.f)):
                w->axis==V7_LAUNCH?hypotf(X-get_x(),Y-get_y()):fabsf(w->axis==2?Y-get_y():X-get_x());
            /* Once the planned cardinal direction has been reached, let
               the next leg use its actual angle and swept footprint. */
            if (w->spin ? remaining<.6f : remaining<=8.f) {
                v613_nav_reason=NAV_OK;
                return 1U;
            }
        }
        if (attempt>=2U || why==NAV_INVALID || why==NAV_GAP || why==NAV_NO_PROGRESS) return 0U;
        if (!route_reacquire(epoch,why,attempt+1U)) return 0U;
        v6_slow_route=1U;
    }
}

/* Re-read live pose after transient loss. Do not restart a station job. */
static void plan_from_ops(unsigned phase,int repair)
{
    for (unsigned k=0;k<3;k++) {
        base_pose_poll();
        v7_lidar_sync();
        if (v7_changed()) v7_fixture();
        if (ops_pose_fresh() && (repair?v7_repair:v7_append)(get_x(),get_y(),ops_jiao*57.2957795f,phase)) {
            v613_retry=0U;
            return;
        }
        uint8_t reason=ops_pose_fresh()?(uint8_t)(10U+v7_plan_error):NAV_STALE;
        nav_snapshot(phase,reason);
        if (reason==12U || reason==13U) break;
        if (k<2) (void)route_reacquire(ops_discontinuities(),reason,k+1U);
    }
    Motor_Stop();app_dbg_map_phase=phase;app_dbg_map_stage=118U;++app_dbg_map_fail;
}

/* 只在本阶段成功完成、机械臂已到行驶姿态后进入。途中重规划只调用
   plan_from_ops，不允许它改变 USB 任务状态。 */
static void start_transfer(unsigned phase,int repair)
{
    v7_preview_target(phase);
    app_dbg_map_phase=phase;
    app_dbg_map_stage=4U;
    v61_transit=1U;
#if V7_MANUAL_OBSTACLES
    v7_fixture();
#elif V7_LIVE_RADAR
    /* 首次和每次工作结束后先收新帧。等待期间继续更新 OPS 并让出 CPU。
       单路缺帧时仍沿用所有已确认的障碍，行驶中继续接收。 */
    const uint32_t budget=app_sim_nav ? 0U : v7_usb_begin_plan();
    if (budget) {
        const uint32_t start=HAL_GetTick();
        while (HAL_GetTick()-start<budget && !v7_lidar_plan_ready(HAL_GetTick())) {
            base_pose_poll();
            osDelay(5U);
        }
    }
#endif
    plan_from_ops(phase,repair);
}

static uint8_t replan_aligned,update_retries;
static uint8_t recover_leg(unsigned i,const wp_t *w,unsigned *used)
{
    const unsigned phase=w->phase;
    const uint8_t why=v613_nav_reason;
    nav_snapshot(phase,why);
    Motor_Stop();
    /* Confirmed new information is not a second failure of the same plan.
       The append-only report queue has an independent hard limit. */
    if ((v7_changed()?++update_retries>V7_POSTS:++*used>2) || why==NAV_GAP ||
        !route_reacquire(ops_discontinuities(),why,3U)) {
        app_dbg_map_stage=118U;++app_dbg_map_fail;return 0;
    }
    const uint32_t epoch=ops_discontinuities();
    unsigned interrupted=0;
refresh_map: ;
    if (v7_changed()) v7_lidar_sync();
    const int update=v7_changed();
    if (update) v7_fixture();
    float x=get_x(),y=get_y(),heading=ops_jiao*57.2957795f;
    int a=v7_zone(x,y);
    if (!ops_pose_fresh() || a<0 || !isfinite(heading)) goto unsafe;
    if (v7_map.overflow) goto unsafe;
    /* Only the original dock manoeuvre can continue inside 04. A turn
       in progress, including one in 04, is chosen again by the planner. */
    int in_bay=(phase==2 || phase==V7_HOME_PHASE) && a==4 && v7_zone(w->x,w->y)==4;
    if (update && in_bay && !w->spin && !(v7_blocked&(1UL<<a)) &&
        w->axis==V7_LAUNCH) {
        if (phase!=V7_HOME_PHASE) replan_aligned=1;
        v613_retry=0;
        return 1;
    }
    replan_aligned=0;
    if (!update && !w->spin && (why==NAV_NO_PROGRESS || why==NAV_TIMEOUT)) {
        /* A progress fault is not a confirmed post. Exclude this cell
           temporarily only when the interrupted leg actually entered it. */
        if (why==NAV_NO_PROGRESS && v7_entered(x,y) && !v7_work(a)) v7_avoid(a);
        else for (int k=1;k<=48;k++) {
            int z=v7_zone(x+(w->x-x)*k/48.f,y+(w->y-y)*k/48.f);
            if (z!=a) {v7_avoid(z);break;}
        }
    }
    v7_len=i;
    /* First try a normal suffix. Only an occupied current cell permits
       the special one-way exit. Never unmask it in the global search. */
    if (v7_repair(x,y,heading,phase)) {v613_retry=0;return 1;}
    if (v7_plan_error==2 && (v7_blocked&(1UL<<a))) {
        /* A newly occupied corner cannot be a search origin. Restore the
           entry bearing, then use the normal checked retreat to its neighbour. */
        if (w->spin) {
            if (!rolling_leg || !i || !turn_to_head(route[i-1].th)) goto unsafe;
            base_pose_delay(V7_SETTLE_MS);
            x=get_x();y=get_y();heading=ops_jiao*57.2957795f;
        }
        if (w->axis==V7_LAUNCH || v7_prepare_escape(x,y,heading)!=1) goto unsafe;
        Point p=v7_return_point;
        int dest=v7_zone(p.x,p.y);
        if (v7_changed() && interrupted++<V7_POSTS && route_reacquire(epoch,NAV_INVALID,3U))
            goto refresh_map;
        if (v7_changed() || ops_discontinuities()!=epoch || !ops_pose_fresh()) goto unsafe;
        v7_escaping=1U;
        uint8_t ok=goto_xy_ops(p.x,p.y,heading,0.f,0U,0.f);
        Motor_Stop();
        v7_escaping=0U;
        if (v7_changed() && interrupted++<V7_POSTS && v613_nav_reason!=NAV_GAP &&
            route_reacquire(epoch,NAV_INVALID,3U)) goto refresh_map;
        if (!ok || v7_changed() || ops_discontinuities()!=epoch || !ops_pose_fresh() ||
            v7_zone(get_x(),get_y())!=dest ||
            !(hypotf(get_x()-p.x,get_y()-p.y)<=12.f) ||
            !(fabsf(remainderf(ops_jiao*57.2957795f-heading,360.f))<=1.f)) goto unsafe;
        ++v7_escape_count;
        v7_trace_begin(0,0,0,0,-1);
    }
    plan_from_ops(phase,1);
    return !app_dbg_map_fail;
unsafe:
    Motor_Stop();v613_retry=0U;
    nav_snapshot(phase,19U);
    app_dbg_map_stage=118U;++app_dbg_map_fail;
    return 0U;
}

static uint8_t arrival_valid(unsigned i, uint32_t began, uint32_t epoch)
{
    const volatile v6_arrival_t *a=&v6_arrivals[i];
    if (!isfinite(a->x) || !isfinite(a->y) || !isfinite(a->heading)) {
        v613_nav_reason=NAV_INVALID;
        return 0U;
    }
    if (ops_discontinuities()!=epoch) {
        v613_nav_reason=NAV_GAP;
        return 0U;
    }
    if (ops_pose_fresh()) return 1U;
    v613_nav_reason=NAV_STALE;
    if (!route_reacquire(epoch,NAV_STALE,1U)) return 0U;
    v613_retry=0U;
    record_arrival(i,began);
    if (!ops_pose_fresh() || ops_discontinuities()!=epoch ||
        !isfinite(a->x) || !isfinite(a->y) || !isfinite(a->heading)) return 0U;
    v613_nav_reason=NAV_OK;
    return 1U;
}

static uint8_t home_ok(const wp_t *end)
{
    return ops_pose_fresh() && hypotf(get_x()-end->x,get_y()-end->y)<=V6_HOME_TOL_MM &&
           fabsf(remainderf(ops_jiao*57.2957795f-end->th,360.f))<=V6_HOME_TOL_DEG;
}
#endif

void APP_PoseTask(void *argument)
{
    (void)argument;
    app_dbg_pose_stage = 1;

#if APP_HE_CAL_MODE && !APP_POSE_INIT && !V7_OPS_CALIBRATION
    /* ===== 手眼标定模式：定位子系统整段跳过 =====
       标定只用三轴 + 相机，不需要 IMU / OPS / 底盘定位。
       而且实测这条初始化链（Motor_Release×8 → BSP_IMU_Init → yaw_init
       → qi_dian）在这个台架上跑到 qi_dian 时会把片子打进 HardFault，
       整机 tick 直接停摆（UART 也没人收了）。标定模式不跑它最省事：
       底盘电机失能、原地待命，谁也别来碰。 */
    Motor_Stop();
    for (uint8_t i = 0; i < RELEASE_ROUNDS; i++)
    {
        (void)Motor_Release();
        osDelay(RELEASE_GAP_MS);
    }
    app_dbg_pose_stage = 99U;      /* 99 = 标定模式：定位子系统未启用 */
    for (;;)
    {
        osDelay(1000);
    }
#else
#if APP_CHASSIS_MOVE_ENABLE && !V7_OPS_CALIBRATION
    /* 使能四个底盘电机（先清旧命令）。失败则停车并原地等待。 */
    for (unsigned n=0; Motor_Enable() == 0; ++n)
    {
        if (boot_failed || n>=4U) {boot_abort(7);osThreadExit();return;}
        Motor_Stop();
        app_dbg_stage4_warning = 7U;
        ++app_dbg_stage4_rechecks;
        osDelay(500);
    }
    app_dbg_release_ok = 1;
#else
    /* 【调试安全模式】底盘电机保持失能：先清残留运动命令，再逐台失能。
       车这时候没有动力，即使误发速度指令也不会动。 */
    Motor_Stop();
    for (uint8_t i = 0; i < RELEASE_ROUNDS; i++)
    {
        app_dbg_release_ok = Motor_Release();
        osDelay(RELEASE_GAP_MS);
    }
#endif
    app_dbg_pose_stage = 2;

    /* IMU 200Hz 配置：上电瞬间可能还没就绪，重试 */
    for (uint8_t attempt = 0; attempt < 10U; attempt++)
    {
        app_dbg_imu_ok = BSP_IMU_Init();
        if (app_dbg_imu_ok)
        {
            break;
        }
        osDelay(200);
    }
    app_dbg_pose_stage = 3;

    /* 航向基准：没建起来导航全废，读不到就一直重试 */
    for (uint8_t attempt = 0; attempt < 5U && !is_yaw_ready(); attempt++)
    {
        yaw_init();
        app_dbg_yaw_try = (uint32_t)(attempt + 1U);
        if (!is_yaw_ready())
        {
            osDelay(200);
        }
    }
    for (unsigned n=0; !app_dbg_imu_ok || !is_yaw_ready(); ++n)
    {
        if (boot_failed || n>=3U) {boot_abort(20);osThreadExit();return;}
        app_dbg_stage4_warning = 20U;
        ++app_dbg_stage4_rechecks;
        if (!app_dbg_imu_ok) app_dbg_imu_ok = BSP_IMU_Init();
        yaw_init();
        ++app_dbg_yaw_try;
        if (!app_dbg_imu_ok || !is_yaw_ready()) osDelay(200U);
    }
    app_dbg_pose_stage = 4;

    /* 启动测量轮编码器与 TIM7 1ms 采样，锚定起始坐标 */
    float boot_head=START_HEAD_DEG;
#if APP_BOOT_SCAN
    if (!app_sim_nav) {
        base_scan_reference();
        boot_head+=V7_BOOT_OFFSET_DEG;
    }
#endif
    qi_dian(START_X_MM, START_Y_MM, boot_head);
    for (unsigned n=0; !ops_is_ready(); ++n)
    {
        if (boot_failed || n>=5U) {boot_abort(20);osThreadExit();return;}
        app_dbg_stage4_warning = 20U;
        ++app_dbg_stage4_rechecks;
        osDelay(200U);
        qi_dian(START_X_MM, START_Y_MM, boot_head);
    }
    app_dbg_pose_stage = 5;

#if V7_OPS_CALIBRATION
    uint32_t release_at=HAL_GetTick();
#endif
    /* 5ms 维护定位。跑图期间由 MapTask 内部轮询接管，这里让出。 */
    for (;;)
    {
#if V7_OPS_CALIBRATION
        if (!app_dbg_release_ok && HAL_GetTick()-release_at>=1000U) {
            release_at=HAL_GetTick();
            app_dbg_release_ok=Motor_Release();
        }
#endif
        if (ops_is_ready() && (!app_dbg_map_running || v613_parked_poll))
        {
            pose_poll_busy=1U;
            base_pose_poll();
            pose_poll_busy=0U;
        }
        osDelay(5);
    }
#endif /* APP_HE_CAL_MODE */
}

/* ===== 跑图任务（MapTask）：按工作流程逐阶段移动 ===== */
/* Set the same starting pose at the material station in either mode,
   using the references already established by the startup tasks. */
static uint8_t app_prepare_stage3(void)
{
    app_dbg_grab_cycles = 0U;
    app_dbg_map_stage = 76U;
    if (!tower_qianhou_move_timed(V7_PUSH_WORK_MIN_DEG))
    {
        app_dbg_map_stage = 74U;
        return 0U;
    }
    if (!tower_lift_move_calibrated(0.0f))
    {
        app_dbg_map_stage = 75U;
        return 0U;
    }
    if (!APP_GRAB_DRY_RUN) claw_set_jiao();
    return 1U;
}

/* Same stationary landmark, same arm configuration and nearly equal yaw:
   the unknown camera lever arm cancels. Do not assume an absolute platter
   location, or treat a rotating material as a fixed map landmark. */
volatile s4_point_t v7_slip_mm[2];
volatile uint8_t v7_fix_status[2]; /* 1 applied, 2 no pair, 3 yaw/gap, 4 outlier */
static int apply_slip(unsigned i,s4_point_t delta)
{
    v7_slip_mm[i]=delta;
    if (!ops_pose_fresh() || !(hypotf(delta.x,delta.y)<=40.f) ||
        !v7_guard(ops_x+delta.x,ops_y+delta.y,ops_jiao,0,0,0,0)) {
        v7_fix_status[i]=4;return 0;
    }
    ops_x+=delta.x;ops_y+=delta.y;
    v7_fix_status[i]=1;
    return 1;
}

typedef struct { s4_point_t map; float yaw,z; uint32_t epoch; } TableFix;
static int table_fix(TableFix *out)
{
    base_pose_delay(70U);
    const float x=ops_x,y=ops_y,h=ops_jiao;
    const uint32_t epoch=ops_discontinuities();
    uint32_t start=HAL_GetTick(),reply=start;
    unsigned n=0;
    s4_point_t sum={0};
    float sz=0;
    uint32_t last=0,first=0;
    vision_pnp_t m;
    BSP_VISION_TableBegin();
    for (;;) {
        const uint32_t now=HAL_GetTick();
        if (now-start>=800U) {
            /* Fresh empty frames keep the original optional correction.
               A silent link gets a new token, never a stale reference. */
            if (now-reply<=250U) break;
            start=now;
            n=0;sum=(s4_point_t){0};sz=0;
            BSP_VISION_TableBegin();
        }
        base_pose_delay(10U);
        if (!ops_pose_fresh() || epoch!=ops_discontinuities() ||
            hypotf(ops_x-x,ops_y-y)>1.5f || fabsf(remainderf(ops_jiao-h,6.2831853f))>.004f) break;
        if (!BSP_VISION_TableRead(&m) || m.age_ms>=200U) continue;
        uint32_t stamp=m.rx_ms-m.age_ms-2U;
        if ((int32_t)(stamp-start)<0 || (n && (int32_t)(stamp-last)<=0) ||
            HAL_GetTick()-stamp>230U) continue;
        reply=m.rx_ms;
        if (m.mask!=2U) continue;
        float f=-.1f*m.u10[1],l=.1f*m.v10[1],z=.1f*m.u10[2];
        if (hypotf(f,l)>260.f || z<150.f || z>600.f) continue;
        float X=x+cosf(h)*f-sinf(h)*l,Y=y+sinf(h)*f+cosf(h)*l;
        if (n && (stamp-last>250U || hypotf(X-sum.x/n,Y-sum.y/n)>3.f ||
                  fabsf(z-sz/n)>5.f)) { n=0;sum=(s4_point_t){0};sz=0; }
        /* Check all samples including very fast ones. Dropping every
           other frame could hide alternating false detections. */
        if (!n) first=stamp;
        last=stamp;sum.x+=X;sum.y+=Y;sz+=z;
        if (++n>=3U && stamp-first>=40U) {
            *out=(TableFix){{sum.x/n,sum.y/n},h,sz/n,epoch};
            BSP_VISION_Idle();
            return 1;
        }
    }
    BSP_VISION_Idle();
    return 0;
}

static void table_recheck(TableFix *ref,int *valid)
{
    TableFix cur;
    v7_fix_status[0]=2;
    if (!table_fix(&cur)) return;
    if (!*valid || ref->epoch!=cur.epoch) {
        *ref=cur; *valid=1; return;
    }
    if (fabsf(remainderf(cur.yaw-ref->yaw,6.2831853f))>.006f ||
        fabsf(cur.z-ref->z)>7.f) {v7_fix_status[0]=3;return;}
    apply_slip(0,(s4_point_t){ref->map.x-cur.map.x,ref->map.y-cur.map.y});
}

static uint8_t app_run_grab_cycles(const uint8_t colors[3], const uint8_t rings[3])
{
    base_pose_poll();
    TableFix ref={0};
    v7_fix_status[0]=2;
    int valid=table_fix(&ref);
    if (ROUTE_CAL_ONLY) {
        table_recheck(&ref,&valid);
        return 1U;
    }

    const float approach_x = get_x();
    const float approach_y = get_y();
    const float approach_heading = ops_jiao * (180.0f / 3.14159265f);

    app_dbg_grab_cycles = 0U;
    unsigned tries=0;
    while (app_dbg_grab_cycles < APP_GRAB_CYCLE_COUNT)
    {
        /* Only the first slot has not already been selected during arm return. */
        if (++tries>6 || (app_dbg_grab_cycles == 0U &&
            !servo_tray_index(rings[0] - 1U) && !servo_tray_index(rings[0] - 1U)))
        {
            app_dbg_map_stage = 88U;
            break;
        }
        /* 上一件放盘时已确认预张到位，回臂后直接追下一件。 */
        /* Dynamic pickup starts from the current extended pose. The vision
           tracker reads the push encoder and controls both tracking axes. */
        app_dbg_map_stage = 80U;
        uint8_t ok = RawTrack_Stage3Grab(colors[app_dbg_grab_cycles], APP_FOLLOW_TIMEOUT_MS,
                                        APP_GRAB_DRY_RUN);
        Motor_Stop();
        if (!ok)
        {
            app_dbg_map_stage = 82U;
            break;
        }

        app_dbg_map_stage = 90U;
        if (!APP_BACK_START(approach_x, approach_y, approach_heading))
        {
            tower_lite_stop(); /* A loaded ascent may already have started both planar axes. */
            app_dbg_map_stage = 89U;
            break;
        }

        /* The tray moves with the chassis. Overlap lowering with return,
           but never release before both have completed. */
        app_dbg_map_stage = 83U;
        if (!tower_place_turn_and_retract())
        {
            app_dbg_map_stage = APP_BACK_FAILED() ? 89U : 85U;
            Motor_Stop();
            break;
        }
        app_dbg_map_stage = 84U;
        if (!tower_place_lower())
        {
            app_dbg_map_stage = APP_BACK_FAILED() ? 89U : 86U;
            Motor_Stop();
            tower_lite_stop();
            break;
        }
        if (!APP_BACK_WAIT())
        {
            app_dbg_map_stage = 89U;
            break;
        }

        if (!APP_GRAB_DRY_RUN)
        {
            if (!claw_try_open() && !claw_try_open()) {
                app_dbg_map_stage = 86U;
                tower_lite_stop();
                break;
            }
            claw_wait_release();
        }

        app_dbg_map_stage = 87U;
        /* 每件底盘都已回到原料区规划终点。前两件回臂追料，末件在盘上抬至顶端。 */
        const unsigned next = app_dbg_grab_cycles + 1U;
        const uint8_t next_ring = next < APP_GRAB_CYCLE_COUNT ? rings[next] : 0U;
        const uint8_t leave_on_tray = !APP_STATION_TEST && !app_sim_nav && next==APP_GRAB_CYCLE_COUNT;
        if (!(leave_on_tray ? tower_grasp_recover_to_top() : tower_place_return_to_zero(next_ring)))
        {
            app_dbg_map_stage = 88U;
            break;
        }
        app_dbg_grab_cycles++;
        ++app_dbg_raw_count;
        if (app_dbg_grab_cycles == APP_GRAB_CYCLE_COUNT)
            app_dbg_map_stage = 81U;
    }
    return app_dbg_grab_cycles == APP_GRAB_CYCLE_COUNT;
}

/* Shared stage-three job. Startup homing, route navigation and default
   test task selection belong to the callers. */
static uint8_t app_run_stage3(uint8_t batch)
{
    uint8_t colors[3], rings[3];
    if (!ROUTE_CAL_ONLY && !BSP_VISION_GetTaskBatch(batch, colors, rings))
    {
        raw_grab_fault = (raw_grab_fault_t){0}; /* No pickup started for this batch. */
        app_dbg_map_stage = 82U;
        return 0U;
    }
    app_grab_vision_owned = 1U;
    /* A route scan can leave a queued stop/reset. The pickup job owns
       vision and motion until its final stop, in both execution modes. */
    vision_reset_new = 0U;
    vision_scan_new = 0U;
    const uint8_t ok = app_prepare_stage3() && app_run_grab_cycles(colors, rings);
    Motor_Stop();
    BSP_VISION_Idle();
    app_grab_vision_owned = 0U;
    return ok;
}

/* Only the original QR search window may move the chassis. */
static volatile uint32_t qr_search_start;
static uint8_t app_scan_task_code(void)
{
    uint32_t cnt_before = app_dbg_qr_cnt;

    base_pose_delay(90U);           /* 停稳后请求扫码 */

    vision_qr_new = vision_scan_new = vision_reset_new = 0U;
    qr_search_start = HAL_GetTick();
    app_dbg_qr_waiting = 1U;        /* 允许NavTask在扫码期间执行微移 */
    BSP_VISION_RequestQR();         /* 原工程 identify_QR_code() */
    {
        uint32_t last_request = osKernelGetTickCount();
        while (app_dbg_qr_cnt == cnt_before)
        {
            base_pose_delay(5U);
            uint32_t now = osKernelGetTickCount();
            if (app_dbg_qr_cnt == cnt_before && now - last_request >= 1000U)
            {
                BSP_VISION_RequestQR();
                last_request = now;
            }
        }
    }
    app_dbg_qr_waiting = 0U;
    Motor_Stop();
    BSP_VISION_Idle();

    /* NavTask only increments the counter for a validated task code. */
    return 1U;
}

#define STAGE4_TOL_PX       2.0f  /* Mode 3 uses half-resolution pixel offsets. */
#define STAGE4_FRAME_MS     350U
#define STAGE4_TIMEOUT_MS   45000U
#define STAGE4_STALL_MS     8000U
#define STAGE4_SETTLE_MS     90U
#define STAGE4_MAX_SPEED    100.0f
#define STAGE4_HEAD_TOL_RAD 0.04363f /* 2.5 degrees */
#define STAGE4_HEAD_MAX_W   0.35f
#define S4_TEST_YAW_TOL_RAD 0.010472f  /* 0.6 degrees from startup heading */
#define S4_TEST_QUIET_MM    0.60f      /* OPS displacement over the quiet window */
#define STAGE4_RING_LINE_REF_TENTHS 0 /* Provincial ring line reference. */
#define RING_SEARCH_STEP_MM  30.0f
#define RING_SEARCH_SPEED    42.0f
#define RING_SEARCH_TOL_MM    4.0f

/* 1 vision loss, 2 chassis attitude, 3 stall, 4 time, 5 no yaw reference,
   6 push position, 7 no camera packets, 8 search timeout, 9 camera still moving,
   10 lift position, 11 local claw TX failure during R2 calibration. */
volatile uint8_t app_dbg_stage4_fault;
volatile uint8_t app_dbg_stage4_step, app_dbg_stage4_camera_gyro_used;
volatile float app_dbg_stage4_heading, app_dbg_stage4_x, app_dbg_stage4_y;
#if !S4_ACTIVE_RECOVERY
/* 仅保留给手动测量等非搬运模式。跑图和单测的两个工位共用 PnP。 */
static float stage4_wrap(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static uint8_t app_stage4_settle_attitude(float heading_deg)
{
    const uint8_t strict = v7_station_type(app_dbg_map_phase) == 4U && !APP_TOWER_MANUAL_MEASURE;
    const float tolerance = strict ? S4_TEST_YAW_TOL_RAD : STAGE4_HEAD_TOL_RAD;
    /* ops_jiao already fuses HWT101 yaw and gyro Z. The camera reports
       only angular speed magnitude, so it can confirm rest but not turn sign. */
    float still_x = get_x(), still_y = get_y();
    const float heading = heading_deg * (3.14159265f / 180.0f);
    const uint32_t start = HAL_GetTick();
    uint32_t request = start - 100U, last_camera = start, last_stable = start;
    uint8_t camera_seen = 0U, camera_stable = 0U, holding = 1U;
    vision_camera_gyro_valid = 0U;
    app_dbg_stage4_camera_gyro_used = 0U;
    while (HAL_GetTick() - start < 8000U)
    {
        base_pose_delay(20U);
        const uint32_t now = HAL_GetTick();
        if (now - request >= 100U)
        {
            BSP_VISION_RequestCameraGyro();
            request = now;
        }
        BSP_VISION_Poll();
        if (vision_camera_gyro_valid && vision_camera_gyro_rx_ms != last_camera)
        {
            last_camera = vision_camera_gyro_rx_ms;
            camera_seen = 1U;
            /* All three axes: the MaixCam2 may be mounted at a pitch angle. */
            if (vision_camera_gyro_cdeg_s <= 800U)
            {
                if (camera_stable < 2U) ++camera_stable;
            }
            else camera_stable = 0U;
        }
        float gyro;
        if (!ops_is_ready() || !get_yaw_rate(&gyro) ||
            (strict && (!ops_pose_fresh() || !isfinite(gyro) ||
                        !isfinite(ops_jiao) || !isfinite(get_x()) || !isfinite(get_y()))))
        {
            if (strict) camera_stable = 0U;
            if (!holding) Motor_Stop();
            holding = 1U;
            last_stable = now;
            continue;
        }
        const float error = stage4_wrap(heading - ops_jiao);
        app_dbg_stage4_heading = error;
        if (fabsf(error) > tolerance)
        {
            const float w = fmaxf(-STAGE4_HEAD_MAX_W, fminf(STAGE4_HEAD_MAX_W,
                                                          5.0f * error - 0.35f * gyro));
            base_control(0.0f, 0.0f, w);
            holding = camera_stable = 0U;
            last_stable = now;
            continue;
        }
        if (!holding)
        {
            Motor_Stop();
            holding = 1U;
        }
        /* Pure yaw control only. Do not accept R2 while coasting sideways. */
        if (fabsf(gyro) > 0.08f ||
            (strict && hypotf(get_x()-still_x, get_y()-still_y) > S4_TEST_QUIET_MM))
        {
            last_stable = now;
            if (strict)
            {
                still_x = get_x();
                still_y = get_y();
                camera_stable = 0U;
            }
        }
        if (now - last_stable >= 220U &&
            ((camera_stable >= 2U && now - last_camera < 350U && vision_camera_gyro_valid) ||
             (!camera_seen && now - start >= 900U)))
        {
            app_dbg_stage4_camera_gyro_used = camera_seen;
            return 1U;
        }
    }
    app_dbg_stage4_fault = camera_seen && camera_stable < 2U ? 9U : 2U;
    return 0U;
}

static uint8_t app_stage4_align_ring(float heading_deg, uint8_t hold_heading)
{
    uint8_t stable = 0U, movement = 0U, angle_samples = 0U;
    uint8_t heading_locked = hold_heading;
    uint32_t start = HAL_GetTick();
    uint32_t requested = start - 500U;
    uint32_t stopped_at = start, last_target = start, last_progress = start;
    uint32_t last_gyro = start;
    float best_error = INFINITY;
    float yaw_target = heading_deg * (3.14159265f / 180.0f);
    float candidate_yaw = yaw_target;

    app_dbg_stage4_fault = 0U;
    app_grab_vision_owned = 1U;
    vision_ring_new = vision_ring_found = vision_ring_yaw_valid = vision_ring_all_visible = 0U;
    while (HAL_GetTick() - start < STAGE4_TIMEOUT_MS)
    {
        uint32_t now = HAL_GetTick();
        if (now - requested >= 500U)
        {
            BSP_VISION_RequestRing2();
            requested = now;
        }
        BSP_VISION_Poll();
        uint8_t fresh = vision_ring_new;
        vision_ring_new = 0U;
        uint8_t target = vision_ring_found && HAL_GetTick() - vision_ring_rx_ms < STAGE4_FRAME_MS;
        float gyro;
        uint8_t gyro_ok = get_yaw_rate(&gyro);
        if (gyro_ok) last_gyro = now;
        if (target) last_target = now;
        const uint8_t reference = heading_locked ||
                                  (vision_ring_all_visible && vision_ring_yaw_valid);
        if (!target || !gyro_ok || !reference)
        {
            if (movement)
            {
                Motor_Stop();
                stopped_at = HAL_GetTick();
            }
            movement = stable = angle_samples = 0U;
            if ((heading_locked && now - last_target >= 3500U) || now - last_gyro >= 1000U ||
                (!heading_locked && now - start >= 12000U))
            {
                app_dbg_stage4_fault = !gyro_ok ? 2U : !heading_locked ? 7U : 1U;
                return 0U;
            }
        }
        else if (fresh && (movement || (int32_t)(vision_ring_rx_ms - stopped_at) >= STAGE4_SETTLE_MS))
        {
            const float head = ops_jiao;
            if (!hold_heading && vision_ring_all_visible && vision_ring_yaw_valid)
            {
                /* Original field convention: positive optical line angle
                   calls for a negative chassis rotation. */
                float observed = head - (vision_ring_yaw_tenths - STAGE4_RING_LINE_REF_TENTHS) *
                                        (3.14159265f / 1800.0f);
                float innovation = stage4_wrap(observed - candidate_yaw);
                if (angle_samples == 0U || fabsf(innovation) > 0.08727f)
                {
                    candidate_yaw = observed;
                    angle_samples = 1U;
                }
                else
                {
                    candidate_yaw += 0.4f * innovation;
                    if (angle_samples < 3U) angle_samples++;
                }
                if (angle_samples >= 3U)
                {
                    yaw_target = candidate_yaw;
                    heading_locked = 1U;
                }
            }
            else angle_samples = 0U;

            /* Mode 3 camera axes: image right = rear, image down = left. */
            const float x = -(float)vision_ring_dx;
            const float y = (float)vision_ring_dy;
            const float yaw_error = stage4_wrap(yaw_target - head);
            const uint8_t aligned = fabsf(x) <= STAGE4_TOL_PX && fabsf(y) <= STAGE4_TOL_PX;
            app_dbg_stage4_x = x;
            app_dbg_stage4_y = y;
            app_dbg_stage4_heading = yaw_error;

            uint8_t next = 0U;
            if (heading_locked)
            {
                if (fabsf(yaw_error) > STAGE4_HEAD_TOL_RAD) next = 2U;
                else if (!aligned) next = 1U;
            }
            if (next != movement && movement)
            {
                Motor_Stop();
                stopped_at = HAL_GetTick();
                movement = stable = 0U;
                base_pose_delay(10U);
                continue;
            }

            if (next == 2U)
            {
                float w = fmaxf(-STAGE4_HEAD_MAX_W, fminf(STAGE4_HEAD_MAX_W,
                                                        4.0f * yaw_error - 0.2f * gyro));
                base_control(0.0f, 0.0f, w);
                last_progress = now;
            }
            else if (next == 1U)
            {
                const float error = hypotf(x, y);
                if (error + 1.0f < best_error)
                {
                    best_error = error;
                    last_progress = now;
                }
                if (now - last_progress >= STAGE4_STALL_MS)
                {
                    app_dbg_stage4_fault = 3U;
                    return 0U;
                }
                const float gain = fminf(3.0f, STAGE4_MAX_SPEED / error);
                base_control(x * gain, y * gain, 0.0f);
            }
            else if (aligned && heading_locked && fabsf(yaw_error) <= STAGE4_HEAD_TOL_RAD &&
                     fabsf(gyro) <= 0.08f)
            {
                if (++stable >= 3U) return 1U;
            }
            else stable = 0U;

            if (next) stable = 0U;
            movement = next;
        }
        base_pose_delay(10U);
    }
    app_dbg_stage4_fault = heading_locked ? 4U : 5U;
    return 0U;
}
static uint8_t app_find_ring_reference(uint8_t require_line)
{
    const float origin_x = get_x(), origin_y = get_y(), heading = ops_jiao;
    const float c = cosf(heading), s = sinf(heading);
    uint8_t leg = 0U, seen = 0U, consecutive = 0U, received = 0U, side_index = 0U;
    static const float side_path[] = {RING_SEARCH_STEP_MM, 0.0f, -RING_SEARCH_STEP_MM, 0.0f};
    float side_target = 0.0f;
    uint32_t request = HAL_GetTick() - 500U, last_frame = HAL_GetTick();
    const uint32_t started = last_frame;
    uint32_t leg_started = last_frame;
    vision_ring_new = 0U;
    vision_ring_search_flags = 0U;
    for (;;)
    {
        uint32_t now = HAL_GetTick();
        if (now - request >= 500U)
        {
            BSP_VISION_RequestRing2();
            request = now;
        }
        BSP_VISION_Poll();
        now = HAL_GetTick();
        if (vision_ring_new)
        {
            vision_ring_new = 0U;
            received = 1U;
            last_frame = vision_ring_rx_ms;
            const uint8_t ring2 = vision_ring_found && vision_ring_id == 2U;
            if (ring2 && (!require_line || (vision_ring_all_visible && vision_ring_yaw_valid)))
            {
                Motor_Stop();
                if (++consecutive >= 3U) return 1U;
                base_pose_delay(20U);
                continue;
            }
            consecutive = 0U;
        }
        if (now - last_frame >= 2500U)
        {
            app_dbg_stage4_fault = 7U;
            return 0U;
        }
        if (now - leg_started >= 4500U || now - started >= STAGE4_TIMEOUT_MS)
        {
            app_dbg_stage4_fault = 8U;
            return 0U;
        }
        const float dx = get_x() - origin_x, dy = get_y() - origin_y;
        const float forward = dx * c + dy * s, lateral = -dx * s + dy * c;
        const uint8_t boxes = (vision_ring_search_flags & 0x10U) != 0U;
        const uint8_t edge = (vision_ring_search_flags & 0x08U) != 0U;
        if (boxes) seen = 1U;
        if ((leg == 0U && (forward <= -RING_SEARCH_STEP_MM + RING_SEARCH_TOL_MM ||
                           edge || (seen && !boxes))) ||
            (leg == 1U && fabsf(forward) <= RING_SEARCH_TOL_MM) ||
            (leg == 2U && (fabsf(side_target - lateral) <= RING_SEARCH_TOL_MM || edge)))
        {
            Motor_Stop();
            if (++leg == 2U)
            {
                /* Search both sides of the origin using equal-length single-axis steps. */
                const float change = side_path[side_index] - lateral;
                side_target = lateral + fmaxf(-RING_SEARCH_STEP_MM, fminf(RING_SEARCH_STEP_MM, change));
                side_index = (side_index + 1U) % 4U;
            }
            else if (leg == 3U)
            {
                leg = 0U;
                seen = boxes;
            }
            leg_started = now;
        }
        else if (received && now - last_frame < STAGE4_FRAME_MS && now - leg_started >= 100U)
        {
            float vx = 0.0f, vy = 0.0f;
            if (leg == 0U) vx = -RING_SEARCH_SPEED;
            else if (leg == 1U) vx = copysignf(RING_SEARCH_SPEED, -forward);
            else vy = copysignf(RING_SEARCH_SPEED, side_target - lateral);
            base_control(vx, vy, stage4_wrap(heading - ops_jiao));
        }
        else Motor_Stop();
        base_pose_delay(20U);
    }
}

static uint8_t app_prepare_ring_station(float heading_deg)
{
    Motor_Stop();
    BSP_VISION_Idle();
    app_grab_vision_owned = 1U;
    app_dbg_stage4_fault = 0U;
    app_dbg_stage4_step = 1U;
    const uint8_t timed = v7_station_type(app_dbg_map_phase) == 4U;
    uint8_t stowed;
    if (timed) stowed = tower_qianhou_move_timed(TL_QIANHOU_STOW_DEG);
    else
    {
        tower_qianhou_stow();
        stowed = tower_qianhou_wait_position(TL_QIANHOU_STOW_DEG, 3500U);
    }
    if (!stowed)
    {
        tower_qianhou_stop();
        osDelay(60U);
        if (timed) stowed = tower_qianhou_move_timed(TL_QIANHOU_STOW_DEG);
        else
        {
            tower_qianhou_stow();
            stowed = tower_qianhou_wait_position(TL_QIANHOU_STOW_DEG, 3500U);
        }
    }
    if (!stowed)
    {
        app_dbg_stage4_fault = 6U;
        tower_qianhou_stop();
    }
    uint8_t aligned = 0U;
    if (stowed)
    {
        const uint8_t processing = v7_station_type(app_dbg_map_phase) == 4U;
        app_dbg_stage4_step = 2U;
        if (app_stage4_settle_attitude(heading_deg))
        {
            app_dbg_stage4_step = 3U;
            if (app_find_ring_reference(!processing))
            {
                app_dbg_stage4_step = 4U;
                aligned = app_stage4_align_ring(heading_deg, processing);
                if (aligned) app_dbg_stage4_step = 5U;
            }
        }
    }
    Motor_Stop();
    BSP_VISION_Idle();
    app_grab_vision_owned = 0U;
    return aligned;
}

#else
static void stage4_recheck(uint8_t code)
{
    app_dbg_stage4_warning = app_dbg_stage4_fault = code;
    ++app_dbg_stage4_rechecks;
    Motor_Stop();
    BSP_VISION_Poll();
    base_pose_delay(60U);
}

#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
static uint8_t stage4_claw_move(uint16_t position)
{
    /* 仅在本机 TX 失败时重试。RX 暂缺时保持当前姿态，持续查位置。 */
    if (!claw_move_confirmed(position, CLAW_S4_R2_MOVE_MS) &&
        !claw_move_confirmed(position, CLAW_S4_R2_MOVE_MS))
    {
        app_dbg_stage4_fault = 11U;
        app_dbg_map_stage = 105U;
        app_grab_vision_owned = 0U;
        return 0U;
    }
    return 1U;
}

#endif

static uint8_t stage4_stow(uint8_t startup)
{
    if (startup) tower_qianhou_stow();
    else (void)tower_transfer_push_position(TL_QIANHOU_STOW_DEG);
    return tower_qianhou_wait_position(TL_QIANHOU_STOW_DEG, 3500U);
}

#if !APP_STATION_TEST
/* In the standard field the storage R2 and the vehicle pose are the
   processing pose rotated clockwise by 90 degrees. The common unknown
   arm-to-centre offset cancels. Never substitute the approach waypoints. */
volatile s4_point_t v614_r2[2], v614_xy_delta, v614_tool_fl;
volatile uint8_t v614_fix_mask;
static uint32_t v614_fix_epoch;
static void ring_map_update(uint8_t processing)
{
    s4_point_t fix;
    if (!S4_MapFix(&fix)) return;
    /* fix = mean(capture OPS + R(capture yaw) * [-PnP u, PnP v]).
       The line gives residual rotation relative to the station axes. */
    const float e = ops_jiao - s4_dbg.heading;
    const float cs = cosf(e), sn = sinf(e);
    if (processing) {
        const float ax = V614_PROC_R2_X_MM - fix.x;
        const float ay = V614_PROC_R2_Y_MM - fix.y;
        /* Estimate the effective forward/left offset at 0 + e4, including
           any OPS bias already present at processing. */
        v614_tool_fl = (s4_point_t){cs*ax + sn*ay, -sn*ax + cs*ay};
        v614_r2[0] = fix;
        v614_fix_epoch = ops_discontinuities();
        v614_fix_mask = 1U;
        return;
    }
    v614_r2[1] = fix;
    v614_fix_mask |= 2U;
    if (v614_fix_mask != 3U || v614_fix_epoch != ops_discontinuities()) return;
    /* At storage, rotate the tool by -90 + e5 and compare the observed
       R2 with the map. Apply the difference only once, before leaving. */
    const float f = v614_tool_fl.x, l = v614_tool_fl.y;
    const float dx = V614_STORE_R2_X_MM - (fix.x + sn*f + cs*l);
    const float dy = V614_STORE_R2_Y_MM - (fix.y - cs*f + sn*l);
    v614_xy_delta = (s4_point_t){dx,dy};
    /* 400 mm lane, 300 mm body. Reject a disagreement beyond the working
       margin rather than moving the map to a possibly different ring. */
    if (hypotf(dx,dy) <= 40.f) {
        /* MapTask is the sole pose writer here. Retain counters and IMU age. */
        ops_x += dx;
        ops_y += dy;
        v614_fix_mask |= 4U;
    }
}
#endif

/* Keep the arm raised and the chassis parked until the current prerequisite
   has been rechecked. Do not return to the beginning of the job on a miss. */
static uint8_t app_run_ring_station(float heading_deg, uint8_t phase)
{
    Motor_Stop();
    BSP_VISION_Idle();
    app_grab_vision_owned = 1U;
    app_dbg_map_stage = 104U; /* let NavTask show POSE+R2 and RETRY during alignment */
    app_dbg_stage4_step = 1U;
    app_dbg_stage4_fault = app_dbg_stage4_warning = 0U;
    app_dbg_stage4_rechecks = 0U;
    /* 仅检查夹爪在上方。保留开头建立的两轴零位和 OPS 坐标。 */
    if (!tower_lift_move_calibrated(0.0f))
    {
        stage4_recheck(10U);
        if (!APP_StationaryTransfer_VerifyTop()) {
            app_dbg_map_stage=107U; app_grab_vision_owned=0U; return 0U;
        }
    }

    const uint8_t batch = phase >= 6U;
    const uint8_t retrieve = v7_station_type(phase) == 4U;
    uint8_t colors[3] = {0}, rings[3] = {0}, dest[3] = {0};
    if (!ROUTE_CAL_ONLY && !BSP_VISION_GetTaskBatch(batch, colors, rings)) {
        app_dbg_map_stage=109U;
        app_grab_vision_owned=0U;
        return 0U;
    }
    /* The second QR ring group selects tray slots and roughing positions.
       For stacking, look up the FIRST storage position of each colour. */
    if (!ROUTE_CAL_ONLY && phase == 8U) {
        uint8_t first[3], base[3];
        if (!BSP_VISION_GetTaskBatch(0U, first, base)) {
            app_dbg_map_stage=109U; app_grab_vision_owned=0U; return 0U;
        }
        for (unsigned i=0; i<3; ++i) {
            for (unsigned j=0; j<3; ++j)
                if (colors[i]==first[j]) dest[i]=base[j];
            if (!dest[i]) {
                app_dbg_map_stage=109U; app_grab_vision_owned=0U; return 0U;
            }
        }
    }
    /* 大张确认到位后再选盘和准备相机。 */
#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
    const uint16_t saved_claw_pos = claw_bus_last_target();
    if (!stage4_claw_move(CLAW_S4_R2_POS)) return 0U;
#endif
    if (!ROUTE_CAL_ONLY && !APP_StationaryTransfer_PrepareTray(rings[0])) {
        app_dbg_map_stage=107U; app_grab_vision_owned=0U; return 0U;
    }
    const uint8_t stowed = (APP_STATION_TEST || app_sim_nav) ? stage4_stow(0U) :
        tower_qianhou_wait_position(TL_QIANHOU_STOW_DEG, 3500U);
    if (!stowed)
    {
        stage4_recheck(6U);
        if (!stage4_stow(0U))
        {
            app_dbg_map_stage = 105U;
            app_grab_vision_owned = 0U;
            return 0U;
        }
    }

    app_dbg_stage4_step = 4U;
    app_dbg_stage4_fault = 0U;
    /* No first layer was placed during a route-only run. */
    uint8_t aligned = S4_Calibrate(heading_deg, !ROUTE_CAL_ONLY && phase == 8U);
    uint8_t retry=0U;
    while (!aligned || !s4_dbg.ready)
    {
        const uint8_t why = s4_dbg.fault ? s4_dbg.fault : 22U;
        if (why == 21U) {
            /* No fresh camera fix. Stay parked and request a new token.
               Do not cycle the claw or spend a mechanical retry. */
            app_dbg_stage4_fault=why;
            base_pose_delay(50U);
            aligned=S4_Reacquire(why);
            continue;
        }
        if (retry++ >= 2U) break;
        stage4_recheck(why);
#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
        /* 两站重拍前都重发校准位置，保留进入时的张爪位置。 */
        if (!stage4_claw_move(CLAW_S4_R2_POS)) return 0U;
#endif
        /* Request new frames. Let the tracker retain the previous
           motion fault across further camera timeouts. */
        aligned = S4_Reacquire(why);
    }
    Motor_Stop();
    if (!aligned || !s4_dbg.ready) {
        BSP_VISION_Idle();
        app_dbg_stage4_fault = s4_dbg.fault;
        app_dbg_map_stage = 105U;
        app_grab_vision_owned = 0U;
        return 0U;
    }
    if (retrieve) {
        s4_point_t drift;
        v7_fix_status[1]=2;
        if (S4_RelativeFix(&drift) && apply_slip(1,drift))
            S4_ShiftFix(drift);
    }
#if !APP_STATION_TEST
    if (retrieve) v614_fix_mask = 0U;
    ring_map_update(retrieve);
#if V7_LIVE_DEPARTURE
    /* Stages 4/5/7/8. Anchor the next encoder interval at the measured
       R2-aligned body pose. Keep the IMU zero and the map frame unchanged. */
    base_pose_poll();
    const float calibrated_yaw=remainderf(ops_jiao*57.2957795f,360.f);
    base_record_head(calibrated_yaw<0.f?calibrated_yaw+360.f:calibrated_yaw);
    ops_pos_reset(get_x(),get_y());
#endif
#endif
    BSP_VISION_Idle();
#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
    if (!stage4_claw_move(saved_claw_pos)) return 0U;
#endif
    app_dbg_stage4_fault = 0U;
    if (ROUTE_CAL_ONLY) {
        app_grab_vision_owned=0U;
        return 1U;
    }
    app_dbg_stage4_step = 5U;
    app_stage4_chassis_parked = 1U;
    app_dbg_map_stage = 108U;
    v613_parked_poll=1U;
    const uint8_t ok = APP_StationaryTransfer_RunFixed(colors, rings, retrieve, phase == 8U ? dest : NULL,
                                                         !APP_STATION_TEST && !app_sim_nav);
    v613_parked_poll=0U;
    for (unsigned k=0;pose_poll_busy && k<150;k++) osDelay(1U);
    if (pose_poll_busy) { Motor_Stop();app_dbg_map_stage=107;app_grab_vision_owned=0;return 0; }
    BSP_VISION_Idle();
    app_grab_vision_owned = 0U;
    if (!ok) app_dbg_map_stage = 107U;
    return ok;
}
#endif

/* 单测只跳过路点并可预置任务码。到站后的动作和返回值共用这一入口。 */
static uint8_t app_station_job(uint8_t phase, float heading_deg)
{
    switch (v7_station_type(phase))
    {
    case 2U:
        /* Keep the verified travel pose throughout the QR stop. */
        if ((ROUTE_CAL_ONLY && !V7_ROUTE_QR) || app_scan_task_code()) return 1U;
        app_dbg_map_stage = 77U;
        return 0U;
    case 3U:
        return app_run_stage3(phase == 6U);
    case 4U:
    case 5U:
#if S4_ACTIVE_RECOVERY
        /* 两站分别以本站航向建立新观测。三次放料后仅粗加工区取回。 */
        return app_run_ring_station(heading_deg, phase);
#else
        if (app_prepare_ring_station(heading_deg)) return 1U;
        app_dbg_map_stage = 105U;
        return 0U;
#endif
    default:
        return 0U;
    }
}


/* Scope local geometry to a real job, including the station-only images.
   Never let an early return or a failed grip leak the exemption. */
static uint8_t app_run_station(uint8_t phase,float heading_deg)
{
    v7_station_work(phase);
    uint8_t ok=app_station_job(phase,heading_deg);
    v7_station_work(0);
    return ok;
}

#if !APP_STATION_TEST
volatile uint8_t v7_returning;
#if !V7_LIVE_DEPARTURE
/* Optional legacy return to the recorded station point. */
#define ST_RETURN_XY_MM 3.f
#define ST_RETURN_RAD   .010472f
static uint8_t station_return(const wp_t *w,uint32_t epoch)
{
    const int station=v7_zone(w->x,w->y);
    const float target=w->th*.01745329252f;
    const uint32_t started=HAL_GetTick();
    uint32_t progress=started;
    float best=1.e6f,speed=0.f;
    int prev=0;
    unsigned stable=0,updates=0;
    while (HAL_GetTick()-started<8000U) {
        base_pose_poll();
        /* Reports during a job remain latched. At return or on another
           update, brake first and rebuild this local move from fresh OPS.
           The job cell is reserved; adjacent cells affect the next leg. */
        if (v7_changed()) {
            if (++updates>V7_POSTS || !route_reacquire(epoch,NAV_INVALID,3U))
                return ops_discontinuities()!=epoch?NAV_GAP:NAV_INVALID;
            v613_retry=0U;
            v7_fixture();
            if (v7_map.overflow) return NAV_INVALID;
            prev=0;stable=0;speed=0.f;best=1.e6f;progress=HAL_GetTick();
            continue;
        }
        float x=get_x(),y=get_y(),h=ops_jiao,gyro;
        if (!ops_pose_fresh() || !isfinite(x) || !isfinite(y)) return NAV_STALE;
        if (ops_discontinuities()!=epoch) return NAV_GAP;
        if (!isfinite(h) || !get_yaw_rate(&gyro) || !isfinite(gyro)) return NAV_GYRO;
        float dx=w->x-x,dy=w->y-y,angle=remainderf(target-h,6.283185307f);
        float distance=hypotf(dx,dy);
        if (v7_zone(x,y)!=station || distance>300.f || fabsf(angle)>.35f)
            return NAV_INVALID;
        int need_x=fabsf(dx)>ST_RETURN_XY_MM,need_y=fabsf(dy)>ST_RETURN_XY_MM;
        if (!need_x && !need_y && fabsf(angle)<=ST_RETURN_RAD) {
            if (!stable) Motor_Stop();
            if (++stable>=9U && fabsf(gyro)<.08f) return NAV_OK;
            prev=0; speed=0.f;
            base_pose_delay(10U);
            continue;
        }
        stable=0;
        const uint32_t now=HAL_GetTick();
        float cost=fabsf(dx)+fabsf(dy)+100.f*fabsf(angle);
        if (cost+.5f<best) { best=cost;progress=now; }
        if (now-progress>1000U) return NAV_NO_PROGRESS;
        /* Preserve the clearance axis first. Once clear, correct small
           heading errors during the remaining translation. */
        int xfirst=v7_station_type(w->phase)==5U;
        int axis=(need_x && (xfirst || !need_y))?1:need_y?2:3;
        if (prev!=axis) speed=0.f;
        prev=axis;
        float f=0.f,l=0.f,turn=0.f;
        const int clear_face = xfirst ? !need_x : !need_y;
        if (axis==3 || (clear_face && fabsf(angle) <= .08726646f && fabsf(angle) > ST_RETURN_RAD))
            turn=fmaxf(-.35f,fminf(.35f,5.f*angle-.22f*gyro));
        if (axis!=3) {
            float rem=axis==1?dx:dy;
            float wanted=fmaxf(-80.f,fminf(80.f,5.f*rem));
            speed+=fmaxf(-5.f,fminf(5.f,wanted-speed));
            float c=cosf(h),s=sinf(h);
            f=(axis==1?c:s)*speed;
            l=(axis==1?-s:c)*speed;
        }
        if (!v7_guard(x,y,h,f,l,turn,.20f)) return NAV_INVALID;
        base_control(f,l,turn);
        base_pose_delay(10U);
    }
    return NAV_TIMEOUT;
}

static uint8_t finish_station(const wp_t *w,uint8_t *balanced)
{
    base_pose_poll();
    const uint32_t epoch=ops_discontinuities();
    if (!ops_pose_fresh()) return NAV_STALE;
    float dx=get_x()-w->x,dy=get_y()-w->y;
    float err=remainderf(ops_jiao-w->th*.01745329252f,6.283185307f);
    if (fabsf(dx)<=ST_RETURN_XY_MM && fabsf(dy)<=ST_RETURN_XY_MM &&
        fabsf(err)<=ST_RETURN_RAD) return NAV_OK;
    /* Verify upper lift and travel pose before any return translation. */
    Motor_Stop();
    if (!*balanced && !tower_travel_pose(1U)) {
        app_dbg_map_stage=74U;
        return NAV_INVALID;
    }
    *balanced=1U;
    v61_transit=0;
    v7_station_work(w->phase);
    v7_returning=1U;
    uint8_t result=station_return(w,epoch);
    Motor_Stop();
    v7_returning=0U;
    v7_station_work(0);
    return result;
}
#endif
#endif

void APP_MapTask(void *argument)
{
    (void)argument;
#if V7_LIVE_RADAR
    if (!app_sim_nav && !APP_STATION_TEST) v7_usb_start();
#endif

    /* 1) 等定位就绪（航向基准 + OPS 编码器）。原工程在进入 chusai_run 前
          main() 已经完成 HWT101_Init + yaw_init，这里等价等这两步完成。 */
    app_dbg_map_stage = 1U;
    app_dbg_map_phase = 1U;
#if !APP_HE_CAL_MODE
    uint32_t init_at=HAL_GetTick();
    while (!is_yaw_ready() || !ops_is_ready())
    {
        if (boot_failed || HAL_GetTick()-init_at>12500U) {boot_abort(20);osThreadExit();return;}
        osDelay(50);
    }
#endif

#if TOWER_GATE_ENABLE
    /* TowerTask completes startup preparation before MapTask starts the delay. */
    app_dbg_map_stage = 2U;
    uint32_t gate_at=HAL_GetTick(), gate_elapsed=0U;
    while (app_dbg_tower_home != 1U)
    {
        /* 夹爪独立等待 RX，不能被塔吊回零的时限误判为回零失败。 */
        const uint32_t now=HAL_GetTick();
        if (!claw_dbg_open_wait) gate_elapsed+=now-gate_at;
        gate_at=now;
        if (boot_failed || gate_elapsed>10500U) {boot_abort(7);osThreadExit();return;}
        if (app_dbg_tower_home == 2U)
        {
            app_dbg_map_stage = 75U;
            Motor_Stop();
        }
        osDelay(50);
    }
#endif

    /* 双雷达在两轴回零指令应答后的原有等待窗口内扫转。
       静止采样、回零收发和夹爪应答均已结束，USB 无需应答放行。 */
    app_dbg_map_stage = 3U;
#if APP_BOOT_SCAN
    const uint32_t home_at=HAL_GetTick();
    if (app_sim_nav) osDelay(NAV_START_DELAY_MS);
#else
    osDelay(NAV_START_DELAY_MS);
#endif
    if (boot_failed) {Motor_Stop();osThreadExit();return;}

    /* 接管定位轮询后，MapTask 独占陀螺仪，USB 只读 OPS 快照。 */
    app_dbg_map_running = 1U;
    for (unsigned k=0;pose_poll_busy && k<150;k++) osDelay(1U);
    if (pose_poll_busy) { Motor_Stop();app_dbg_map_stage=75;++app_dbg_map_fail;
        app_dbg_map_running=0;osThreadExit();return; }
#if APP_BOOT_SCAN
    if (!app_sim_nav) {
        v61_transit=1U;
        (void)v7_usb_begin_plan();  /* 开始记录旋转中的点云，不等帧。 */
        uint8_t aligned=base_scan_turn(START_HEAD_DEG);
        v61_transit=0U;
        if (!aligned) {
            boot_abort(20U);app_dbg_map_running=0U;osThreadExit();return;
        }
        const uint32_t elapsed=HAL_GetTick()-home_at;
        if (elapsed<NAV_START_DELAY_MS) base_pose_delay(NAV_START_DELAY_MS-elapsed);
    }
#endif
    app_dbg_map_stage = 4U;
#if APP_STATION_TEST
    const uint8_t phase = APP_STAGE2_TEST ? 2U : APP_STAGE3_TEST ? 3U :
                          APP_STAGE4_TEST ? 4U : 5U;
    Motor_Stop();
    app_dbg_map_phase = phase;
    if (phase != 2U && !vision_task_valid) BSP_VISION_LoadDefaultTask();

    /* 原地单测沿用摆车朝向。跑图完成导航后使用工作位路点朝向。 */
    float station_heading = get_head();
#if APP_TOWER_MANUAL_MEASURE
    for (uint8_t i = 0U; i < ROUTE_LEN; ++i)
        if (route[i].phase == phase && route[i].dwell) station_heading = route[i].th;
#endif
    const uint8_t ok = app_run_station(phase, station_heading);
    if (phase >= 4U) app_stage4_chassis_parked = 1U;
    Motor_Stop();
    v61_transit=0U;
    app_dbg_map_running = 0U;
    if (ok) app_dbg_map_stage = 9U;
    else if (phase != 2U) app_dbg_map_fail++;  /* 扫码超时在扫码函数内计数。 */
    for (;;) { osDelay(1000U); }
#else
#if S4_ACTIVE_RECOVERY
    v614_fix_mask=0U;
#endif
    v6_slow_route=V6_ROUTE_ONLY;
    const uint32_t began=HAL_GetTick();
    if (!stage4_stow(1U) && !stage4_stow(1U)) {
        app_dbg_map_stage=74U;
        ++app_dbg_map_fail;
    }
    v7_fixture();
    uint8_t balanced=0U;
    /* Plan only the next transfer. Later jobs may change both the
       actual departure pose and the set of still occupied cells. */
    v7_len=0;
    v7_plans=0;
    if (!app_dbg_map_fail) {
        /* The car is still in bay 1. Discard wheel movement accumulated
           during placement/homing only. Keep the measured gyro heading. */
        base_pose_delay(60U);
        v701_start_pose=(v6_arrival_t){get_x(),get_y(),ops_jiao*57.2957795f,HAL_GetTick()};
        ops_pos_reset(START_X_MM,START_Y_MM);
        /* 首次回旋完成后才放行起步。 */
        if (!app_sim_nav) {
            Motor_Stop();
            balanced=tower_travel_pose(1U);
            if (!balanced) {app_dbg_map_stage=74U;++app_dbg_map_fail;}
        }
        if (!app_dbg_map_fail) start_transfer(2U,0);
    }
    /* Hold the verified departure pose until the next job. */
    replan_aligned=0;
    unsigned recoveries=0,active_phase=0;
    for (unsigned i = 0; !app_dbg_map_fail && i < ROUTE_LEN; )
    {
        const wp_t *w = &route[i];
        /* 当前直线由速度环急停。仅后续路线受阻时，在原路点交接
           采用后台新路线。已驶过及旁路的障碍只入图，不重做搜索。 */
        const uint32_t saved_before=v7_saved_zones;
        if (!app_sim_nav && v7_lidar_sync()) {
            uint32_t added=v7_saved_zones & ~saved_before;
            if (added & v7_remaining_zones(w,get_x(),get_y())) {
                const unsigned phase=w->phase;
                v7_len=i;
                plan_from_ops(phase,i!=0U);
                continue; /* route[i] may now be a different direction or action */
            }
            v7_fixture();
        }
        if (active_phase!=w->phase) {active_phase=w->phase;recoveries=0;update_retries=0;}
        uint8_t ok;

        app_dbg_map_stage=4U;
        app_dbg_stage4_step=0U;
        app_dbg_map_idx   = (uint32_t)i + 1U;
        app_dbg_map_phase = (uint32_t)w->phase;

        /* Collect the latest OPS sample after travel-pose verification. */
        if (i && route[i-1U].dwell && v7_station_type(route[i-1U].phase)>=4U && !V6_ROUTE_ONLY)
            base_pose_poll();
        const uint32_t leg_epoch = ops_discontinuities();
        if (app_sim_nav)
        {
            /* ---- 仿真模式：不驱电机，直接把定位锚点写成目标点 ----
               目的：在没有底盘动力时验证"跑图 → 到点 → 扫码 → 继续"的流程顺序。
               运动学完全跳过，只保留原工程的时序与状态迁移。 */
            qi_dian(w->x, w->y, w->th);
            app_dbg_sim_steps++;
            ok = 1U;
        }
        else {
            v7_preview_handoff(w);
            ok=route_motion(w,leg_epoch);
        }

        if (v7_changed()) {ok=0;v613_nav_reason=ops_discontinuities()!=leg_epoch?NAV_GAP:NAV_INVALID;}
        if (!ok)
        {
            if (!recover_leg(i,w,&recoveries)) break;
            continue;
        }
        const uint8_t raw_entry = (v7_station_type(w->phase)==3U && w->dwell);
        /* goto_xy_ops has already verified a quiet stop. Do not wait
           through another identical window just because a pivot follows. */
        if (raw_entry || w->spin) base_pose_delay(w->dwell?V7_WORK_SETTLE_MS:V7_SETTLE_MS);
        if (v7_changed()) {
            v613_nav_reason=ops_discontinuities()!=leg_epoch?NAV_GAP:NAV_INVALID;
            if (!recover_leg(i,w,&recoveries)) break;
            continue;
        }
        record_arrival(i,began);
        /* The next goto_xy_ops computes its direction using the actual
           X/Y and measured heading. Never gate it on distance to this point. */
        if ((w->dwell || i+1U < ROUTE_LEN) && !arrival_valid(i,began,leg_epoch)) {
            if (!recover_leg(i,w,&recoveries)) break;
            continue;
        }
        /* In point mode settle and verify only explicit turn waypoints.
           Never synthesize a turn after an ordinary straight. */
        const float limit=raw_entry?V614_RAW_TRIM_DEG:V6_SPIN_TRIM_DEG;
        if ((v7_point_mode?w->spin:raw_entry) && !app_sim_nav &&
            fabsf(remainderf(v6_arrivals[i].heading-w->th,360.f)) > limit) {
            wp_t trim = *w;
            trim.spin = 1U;
            ++v6_heading_trim_count;
            v6_heading_trim_waypoint=i+1U;
            ok=route_motion(&trim,ops_discontinuities());
            if (!ok) {
                if (!recover_leg(i,w,&recoveries)) break;
                continue;
            }
            base_pose_delay(V7_SETTLE_MS);
            record_arrival(i,began);
            if (!ops_pose_fresh()) {
                v613_nav_reason=NAV_STALE;
                if (!recover_leg(i,w,&recoveries)) break;
                continue;
            }
            if (v7_point_mode && fabsf(remainderf(v6_arrivals[i].heading-w->th,360.f))>limit) {
                v613_nav_reason=reject_leg(1,v6_arrivals[i].heading-w->th);
                if (!recover_leg(i,w,&recoveries)) break;
                continue;
            }
            v613_retry=0U;
        }
        ++i;
        if (replan_aligned && !w->dwell && w->axis==V7_LAUNCH &&
            fabsf(remainderf(w->th,90.f))<.1f) {
            replan_aligned=0;
            v7_len=i;
            plan_from_ops(w->phase,1);
            continue;
        }
        /* 工位只切换运动控制权。USB 持续采集并预规划，工序期间不改执行路线。 */
        if (w->dwell) {
            v61_transit=0U;
            v7_preview_target(w->phase+1U);
        }
        if (V6_ROUTE_ONLY || !w->dwell) {
            if (V6_ROUTE_ONLY && w->dwell) {
                base_pose_delay(400U);
                v7_reset_recovery();start_transfer(w->phase+1U,0);
            }
            continue;
        }

        if (w->phase!=2U && balanced) {
            if (!tower_travel_pose(0U)) {
                app_dbg_map_stage=74U;++app_dbg_map_fail;break;
            }
            balanced=0U;
        }
        const uint8_t station_ok=app_run_station(w->phase, w->th);
        if (!station_ok)
        {
            if (w->phase != 2U) app_dbg_map_fail++;
            break;
        }

        if (w->phase==2U) {
            /* QR motion has stopped. Align to the next leg at the live
               pose, without returning to the scan point or moving the arm. */
            v7_reset_recovery();
            start_transfer(w->phase+1U,!V7_LIVE_DEPARTURE);
            continue;
        }

        /* 三至八阶段统一确认盘上行驶姿态，下一站校准前再收臂。 */
        if (!app_sim_nav) {
            if (ROUTE_CAL_ONLY && v7_station_type(w->phase)==3U &&
                !tower_qianhou_move_timed(TL_QIANHOU_STOW_DEG)) {
                app_dbg_map_stage=74U; ++app_dbg_map_fail; break;
            }
            if (!(ROUTE_CAL_ONLY ? tower_travel_pose(1U) : tower_confirm_tray_pose())) {
                app_dbg_map_stage=74U; ++app_dbg_map_fail; break;
            }
            balanced=1U;
        }
        app_stage4_chassis_parked=0U;
#if V7_LIVE_DEPARTURE
        base_pose_poll();
#else
        if (!app_sim_nav) {
            uint8_t why=finish_station(w,&balanced);
            if (why!=NAV_OK) {
                Motor_Stop();
                nav_snapshot(w->phase,why);
                v7_leg_detail=6U;
                if (app_dbg_map_stage!=74U) app_dbg_map_stage=118U;
                ++app_dbg_map_fail;break;
            }
        }
#endif
        /* Restore navigation and consume pending posts before departure. */
        v7_reset_recovery();start_transfer(w->phase+1U,0);
    }

    v7_preview_target(0U);
    if (!app_dbg_map_fail) {
        const wp_t *end=&route[ROUTE_LEN-1];
        base_pose_delay(200U);
        record_arrival(ROUTE_LEN-1U,began);
        v701_home_offset=!home_ok(end);
    }
    v6_run_ms=HAL_GetTick()-began;
    Motor_Stop();
    v61_transit=0U;
    app_dbg_map_running = 0U;
    if (app_dbg_map_fail == 0U) app_dbg_map_stage = 9U;
    osThreadExit();
#endif
}

/* Standalone commissioning targets keep their own calibration UI. */
#define APP_MATCH_DISPLAY (!APP_STATION_TEST && !APP_HE_CAL_MODE && !APP_TOWER_MANUAL_MEASURE && !V7_OPS_CALIBRATION)
#if !APP_MATCH_DISPLAY
#if !APP_TOWER_MANUAL_MEASURE
static void format_home_ack(char out[3], int16_t ack)
{
    if (ack >= 0) snprintf(out, 3, "%02X", (unsigned)(uint8_t)ack);
    else memcpy(out, ack == TTL_HOME_NO_REPLY ? "--" : "IO", 3);
}
#endif

#if !APP_STATION_TEST && !APP_TOWER_MANUAL_MEASURE
/* Read the existing OPS sample. This task must never consume encoder
   counts or poll the IMU in competition with the drive task. */
static void format_ops_line(char *line,size_t cap)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    float x=ops_x,y=ops_y;
    __set_PRIMASK(key);
    if (!ops_pose_fresh() || !isfinite(x) || !isfinite(y) ||
        fabsf(x)>9999.f || fabsf(y)>9999.f) {
        snprintf(line,cap,"page0.t1.txt=\"OPS STALE\"");
        return;
    }
    snprintf(line,cap,"page0.t1.txt=\"X%ld Y%ld\"",lroundf(x),lroundf(y));
}
#endif
#endif

void APP_NavTask(void *argument)
{
#if APP_MATCH_DISPLAY
    uint8_t qr_show[12];
#else
    char buf0[48];
    char buf1[48];
    char qr_show[32];   /* 任务码显示缓冲 */
#endif
    uint8_t qr_valid = 0U;
    float scan_vx = 0.0f, scan_vy = 0.0f;   /* 低速扫描速度 mm/s（纯平移，无自转） */
    uint16_t scan_left_ms = 0U;             /* 剩余移动时间 ms */
    uint8_t  scan_was_moving = 0U;          /* 本次扫码过程中是否移动过 */
    uint32_t tick_ms = 200U;                /* 扫码 10ms，标定 20ms，行驶 80ms，其他 200ms */
#if !APP_MATCH_DISPLAY
    char last_buf0[48] = "";                /* 上次发给屏的内容，相同就不重发 */
    char last_buf1[48] = "";
#endif
    (void)argument;

    /* 淘晶驰屏上电初始化比 MCU 慢，太早发的指令会被直接丢掉。 */
    osDelay(300);

#if !APP_MATCH_DISPLAY
    /* 屏幕工程里 t0/t1 的「文本最大长度」(txt_maxl) 被设成了很小的值，
       字符串会被截断，这里开机把两个控件的上限放到 40 字符。 */
    (void)BSP_SCREEN_SendCmd("page0.t0.txt_maxl=40");
    (void)BSP_SCREEN_SendCmd("page0.t1.txt_maxl=40");
#endif

    for (;;)
    {
#if V7_OPS_CALIBRATION
        int32_t q,c;
        ops_get_cal_counts(&q,&c);
        const char *state=!app_dbg_release_ok?"TX?":!ops_pose_fresh()?"WAIT":"CAL";
        snprintf(buf0,sizeof buf0,"page0.t0.txt=\"%s Q%ld C%ld\"",state,(long)q,(long)c);
        snprintf(buf1,sizeof buf1,"page0.t1.txt=\"X%ld Y%ld H%ld\"",
                 lroundf(ops_x),lroundf(ops_y),lroundf(remainderf(ops_jiao,6.2831853f)*572.957795f));
        BSP_SCREEN_SendCmd(buf0);
        BSP_SCREEN_SendCmd(buf1);
        osDelay(125U);
        continue;
#endif
        /* 连抓期间由 MapTask 消费视觉帧，包括夹紧后的持料确认。 */
        if (!app_grab_vision_owned) BSP_VISION_Poll();

        /* 手眼标定服务：等三轴到位后回 REPORT（没开标定模式时是空操作）。
           放在这里是因为视觉串口只有 NavTask 在读，回包也必须是同一上下文。 */
        if (BSP_HECAL_IsActive()) BSP_HECAL_Tick();

        /* 只在扫码窗口内接受任务码，首帧成功就交给下一段导航。 */
        if (!app_dbg_qr_waiting) vision_qr_new = 0U;
        if (vision_qr_new)
        {
            vision_qr_new = 0;
            /* 锁存任务码到显示缓冲：4组三位数 452+321+254+312 */
#if APP_MATCH_DISPLAY
            for(unsigned j=0;j<12;j++) qr_show[j]=vision_qr[j];
#else
            snprintf(qr_show, sizeof(qr_show), "%d%d%d+%d%d%d+%d%d%d+%d%d%d",
                     vision_qr[0],  vision_qr[1],  vision_qr[2],
                     vision_qr[3],  vision_qr[4],  vision_qr[5],
                     vision_qr[6],  vision_qr[7],  vision_qr[8],
                     vision_qr[9],  vision_qr[10], vision_qr[11]);
#endif
            qr_valid = 1U;

            /* 只取消扫码速度的续发。跑图由下一段接管，单测由 MapTask 收尾。 */
            scan_left_ms = 0U;
            vision_scan_new = vision_reset_new = 0U;
            scan_was_moving = 0U;
            if (app_dbg_map_running == 2U) app_dbg_map_running = 1U;
            app_dbg_qr_waiting = 0U;
            ++app_dbg_qr_cnt;  /* 最后通知 MapTask，避免和后续路段争用。 */
        }

        /* ---- 复位指令（MaixCAM 主动要求回起点）---- */
        const uint8_t qr_motion = app_dbg_qr_waiting && vis_dbg_camera_ready &&
                                  HAL_GetTick()-qr_search_start < 11500U;
        if (!qr_motion) {
            vision_reset_new = vision_scan_new = 0U;
            if (scan_left_ms) {
                scan_left_ms=0U;
                Motor_Stop();
                if (app_dbg_map_running == 2U) app_dbg_map_running=1U;
            }
        }
        if (vision_reset_new && !app_grab_vision_owned)
        {
            int8_t rdx, rdy;
            rdx = vision_reset_dx;
            rdy = vision_reset_dy;
            vision_reset_new = 0;
            scan_left_ms = 0U;
            Motor_Stop();
            if (!app_stage4_chassis_parked && (rdx != 0 || rdy != 0))
            {
                float back_x = get_x() + (float)rdx;
                float back_y = get_y() + (float)rdy;
                app_dbg_map_running = 2U;
                if (ops_pose_fresh() && v7_live_clear(get_x(),get_y(),back_x,back_y,1,0,get_head()-90.f))
                    (void)goto_xy_ops(back_x, back_y, get_head(), 0.0f, 0U, 0.0f);
                Motor_Stop();
                app_dbg_map_running = 0U;
            }
        }

        if (vision_scan_new && !app_grab_vision_owned)
        {
            /* ★ 只在"扫码等待期间"才接受 MaixCAM 的走镜移动指令。
               其它阶段（跑图/其它工作位/空闲）一律拒绝并丢弃，
               否则扫码超时离开工作点后，MaixCAM 还在扫描并持续下发移动指令，
               会让车在每个任务点都缓慢移动。
               注意：扫码超时后 MaixCAM 仍在扫描，因此必须靠这里严格把关。 */
            if (!app_stage4_chassis_parked && app_dbg_qr_waiting == 1U)
            {
                /* 纯平移：vx=前后, vy=左右, 自转恒为0 */
                scan_vx = (float)vision_scan_vx;
                scan_vy = (float)vision_scan_vy;
                scan_left_ms = vision_scan_ms;
                vision_scan_new = 0;
                if ((scan_vx == 0.0f && scan_vy == 0.0f) || scan_left_ms == 0U)
                {
                    scan_left_ms = 0U;
                    Motor_Stop();
                }
                else
                {
                    app_dbg_map_running = 2U;        /* 2=低速扫描占用 */
                }
            }
            else
            {
                /* 不在扫码阶段：丢弃这条移动指令，必要时把车停下 */
                vision_scan_new = 0;
                scan_left_ms = 0U;
                if (scan_was_moving)
                {
                    scan_was_moving = 0U;
                    Motor_Stop();
                    if (app_dbg_map_running == 2U)
                    {
                        app_dbg_map_running = (app_dbg_qr_waiting) ? 1U : 0U;
                    }
                }
            }
        }

        if (app_grab_vision_owned)
        {
            scan_left_ms = 0U;
            scan_was_moving = 0U;
        }
        if (app_dbg_qr_waiting && !app_grab_vision_owned && !app_stage4_chassis_parked && scan_left_ms > 0U)
        {
            /* 每拍发低速指令（纯平移），移动期间 NavTask 继续轮询 vision，边走边扫 */
            if (!ops_pose_fresh() || !v7_guard(get_x(),get_y(),ops_jiao,scan_vx,scan_vy,0.f,.25f)) {
                scan_left_ms=0;Motor_Stop();
            } else base_control(scan_vx, scan_vy, 0.0f);
            if (scan_left_ms >= tick_ms) scan_left_ms = (uint16_t)(scan_left_ms - tick_ms);
            else scan_left_ms = 0U;
            if (scan_left_ms == 0U)
            {
                Motor_Stop();                    /* 时间到停车 */
                app_dbg_map_running = (app_dbg_qr_waiting) ? 1U : 0U;
            }
        }

#if APP_MATCH_DISPLAY
        /* Keep the task code and counts visible, including during a fault.
           This is the only USART2 owner. QR motion never waits for drawing. */
        int draw=0;
        if(!app_dbg_qr_waiting){
            draw=BSP_SCREEN_ShowTask(qr_valid?qr_show:NULL,
                                    app_dbg_raw_count+v6_retrieved,v6_placed);
            if(draw>0) app_dbg_tx_cnt++;
            if(draw<0) app_dbg_tx_fail++;
        }
#else
        /* 屏幕显示：
             · 手动测量：显示塔吊三轴编码器角度（D=底座, S=升降, Q=前后）
             · 标定模式：显示 HECAL + 最近一次下发的三轴目标角度
             · 跑图时显示实时 OPS 坐标，故障与工位状态优先 */
#if APP_TOWER_MANUAL_MEASURE
        if (app_dbg_map_stage == 75U || app_dbg_map_stage == 105U)
        {
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"CAL FAIL\"");
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"\"");
        }
        else
        {
            APP_TowerMeasure_FormatScreen(buf0, sizeof(buf0), buf1, sizeof(buf1));
        }
#else
        if (BSP_HECAL_IsActive())
        {
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"HECAL %s\"",
                     hecal_ready ? "READY" : "WAIT");
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"%d %d %d\"",
                     (int)hecal_cmd_dz, (int)hecal_cmd_sh, (int)hecal_cmd_qh);
        }
        else if (app_dbg_tower_home != 1U && app_dbg_stage4_home_warning)
        {
            if (app_dbg_stage4_home_warning == 7U)
            {
                char q[3], d[3], qs[3], ds[3];
                format_home_ack(q, tower_lite_home_ack[0]);
                format_home_ack(d, tower_lite_home_ack[1]);
                format_home_ack(qs, tower_home_diag[0]);
                format_home_ack(ds, tower_home_diag[1]);
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"HOME FAIL S:%s/%s\"", qs, ds);
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WARN:7 Q:%s D:%s\"", q, d);
            }
            else
            {
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"WAIT HOME %03u\"",
                         (unsigned)(app_dbg_stage4_home_rechecks % 1000U));
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WARN:%u\"",
                         (unsigned)app_dbg_stage4_home_warning);
            }
        }
#if !APP_STATION_TEST
        else if (app_dbg_map_stage==9U) {
            snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"%s %lus\"",v701_home_offset?"END OFFSET":(V6_ROUTE_ONLY ? "ROUTE" : "DONE"),(unsigned long)(v6_run_ms/1000U));
            snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"GET:%u PUT:%u\"", (unsigned)(app_dbg_raw_count+v6_retrieved),(unsigned)v6_placed);
        }
        else if (app_dbg_map_fail && app_dbg_map_stage==117U) {
            snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"NO PATH P%u\"",(unsigned)app_dbg_map_phase);
            snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E:117 MAP\"");
        }
        else if (app_dbg_map_stage==118U) {
            snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"STOP P%u\"",(unsigned)app_dbg_map_phase);
            snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E118 R%u D%u\"",
                     (unsigned)v701_last_error,(unsigned)v7_leg_detail);
        }
        else if (app_dbg_map_fail && app_dbg_map_stage==82U) {
            snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"FAULT W%lu R%u L%u\"",
                     (unsigned long)app_dbg_map_idx, (unsigned)raw_grab_fault.reason,
                     (unsigned)raw_grab_fault.lift);
            snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E:82 P:%lu V%u S%u\"",
                     (unsigned long)app_dbg_map_phase, (unsigned)raw_grab_fault.vision,
                     (unsigned)raw_grab_fault.step);
        }
        else if (app_dbg_map_fail) {
            snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"FAULT W%lu\"",(unsigned long)app_dbg_map_idx);
            if (app_dbg_map_fail && app_dbg_map_stage==105U)
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E105 R%u\"",(unsigned)app_dbg_stage4_fault);
            else if (app_dbg_map_fail && app_dbg_map_stage==107U)
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E107 R%u\"",(unsigned)app_dbg_transfer_fault);
            else if (app_dbg_map_fail && (app_dbg_map_stage==115U || app_dbg_map_stage==116U))
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E:%u R:%u P:%u\"",(unsigned)(uint8_t)app_dbg_map_stage,(unsigned)v613_nav_reason,(unsigned)(uint8_t)app_dbg_map_phase);
            else if (app_dbg_map_fail)
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"E:%lu P:%lu\"",(unsigned long)app_dbg_map_stage,(unsigned long)app_dbg_map_phase);
        }
        else if (v7_returning) {
            snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"RETURN P%u\"",(unsigned)app_dbg_map_phase);
            format_ops_line(buf1,sizeof(buf1));
        }
        else if (v7_escaping || v613_retry || (app_dbg_map_running && app_dbg_map_stage==4U)) {
            if (v7_escaping)
                snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"BACK Z%02d P%u\"",
                         v7_zone(v7_return_point.x,v7_return_point.y),(unsigned)app_dbg_map_phase);
            else if (v613_retry)
                snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"RETRY%u R%u\"",(unsigned)v613_retry,(unsigned)v613_last_reason);
            else
                snprintf(buf0,sizeof(buf0),"page0.t0.txt=\"P%u W%lu mm\"",
                         (unsigned)app_dbg_map_phase,(unsigned long)app_dbg_map_idx);
            format_ops_line(buf1,sizeof(buf1));
        }
#endif
        else if (app_dbg_map_stage == 1U && app_dbg_stage4_warning)
        {
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"WAIT %s %03u\"",
                     app_dbg_pose_stage == 1U ? "DRIVE" : "OPS/YAW",
                     (unsigned)(app_dbg_stage4_rechecks % 1000U));
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WARN:%u\"",
                     (unsigned)app_dbg_stage4_warning);
        }
#if APP_STAGE3_TEST
        else if (app_dbg_map_phase != 3U)
        {
            const char *status = app_dbg_tower_home == 2U ? "S3 HOME FAIL" :
                                 app_dbg_map_stage == 74U ? "S3 PUSH HOME FAIL" :
                                 app_dbg_map_stage == 75U ? "S3 LIFT HOME FAIL" :
                                 app_dbg_map_stage == 89U ? "S3 WAIT OPS/YAW" : "S3 WAIT HOME";
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"%s\"", status);
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"HOME:%u OPS:%lu\"",
                     (unsigned)tower_lite_home_fault, (unsigned long)app_dbg_pose_stage);
        }
#endif
        else if (v7_station_type(app_dbg_map_phase) == 3U)
        {
            const char *status = app_dbg_map_stage == 74U ? "S3 PUSH HOME FAIL" :
                                 app_dbg_map_stage == 75U ? "S3 LIFT HOME FAIL" :
                                 app_dbg_map_stage == 76U ? "S3 PREPARE" :
                                 app_dbg_map_stage == 4U ? "S3 APPROACH" :
                                 app_dbg_map_stage == 81U ? "S3 DONE" :
                                 app_dbg_map_stage == 82U ? "S3 FAIL" :
                                 app_dbg_map_stage == 85U ? "S3 TURN FAIL" :
                                 app_dbg_map_stage == 86U ? "S3 LOWER FAIL" :
                                 app_dbg_map_stage == 88U ? "S3 TRAY FAIL" :
                                 app_dbg_map_stage == 89U ? "S3 NAV FAIL" :
                                 app_dbg_map_stage == 90U ? "S3 RETURN" :
                                 app_dbg_map_stage == 83U ? "S3 TURN" :
                                 app_dbg_map_stage == 84U ? "S3 PLACE" :
                                 app_dbg_map_stage == 87U ? "S3 RESET" :
                                 rtf_stage3_wait_color ? "S3 CAM RETRY" :
                                 !rtf_stage3_camera_ready ? "S3 WAIT CAM" :
                                 rtf_vision_wait_state == 5U ? "S3 WAIT OPS" :
                                 rtf_stage3_pose_correcting ? "S3 POSE" :
                                 rtf_stage3_search_active == 3U ? "S3 RETURN LOST" :
                                 rtf_stage3_search_active == 4U ? "S3 WAIT HOME" :
                                 rtf_grab_stage == 7U ? "S3 PRE" :
                                 rtf_grab_stage == 1U ? "S3 DROP" :
                                 rtf_grab_stage == 6U ? "S3 GRAB" : "S3 TRACK";
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"S%u%s\"", (unsigned)app_dbg_map_phase, status+2);
            if (app_dbg_map_stage == 80U && rtf_stage3_wait_color)
            {
                const char *why = !vis_dbg_camera_ready ? "NO HB" :
                                  rtf_stage3_rejected ? "STALE" :
                                  vis_stage3_wrong ? "COLOR" :
                                  (vis_stage3_bad || vis_stage3_partial) ? "FRAME" : "NO RX";
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N%u C%u %02X %s\"",
                         (unsigned)app_dbg_grab_cycles + 1U, (unsigned)rtf_stage3_wait_color,
                         (unsigned)vis_stage3_mode, why);
            }
            else if (app_dbg_map_stage == 89U)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"NAV CODE:%u N:%u/3\"",
                         (unsigned)base_dbg_back_reason, (unsigned)app_dbg_grab_cycles);
            else if (app_dbg_map_stage == 85U || app_dbg_map_stage == 88U)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"TURN:%u N:%u/3\"",
                         (unsigned)tower_place_turn_state, (unsigned)app_dbg_grab_cycles);
            else
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u/3 X:%ld Y:%ld Q:%ld E:%u\"",
                         (unsigned)app_dbg_grab_cycles, (long)raw_track_dbg_dx,
                         (long)raw_track_dbg_dy, (long)(raw_track_dbg_qh_target / 10),
                         (unsigned)rtf_grab_abort_reason);
        }
        else if ((v7_station_type(app_dbg_map_phase) == 4U || v7_station_type(app_dbg_map_phase) == 5U) &&
                 app_dbg_stage4_step > 0U && app_dbg_stage4_step < 5U)
        {
            static const char *const prep_status[] = {"", "STOW", "POSE", "FIND R2", "ALIGN R2"};
            const uint8_t step = app_dbg_stage4_step;
            const uint8_t fault = app_dbg_stage4_fault;
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"P%u %s\"",
                     (unsigned)app_dbg_map_phase, S4_ACTIVE_RECOVERY && step == 4U ?
                     "POSE+R2" : prep_status[step <= 4U ? step : 0U]);
#if S4_ACTIVE_RECOVERY
            if (step == 4U && fault == 21U)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WAIT CAM\"");
            else if (fault == 11U)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"%s %u\"", fault ? "ERR" : "STEP",
                         (unsigned)(fault ? fault : step));
            else if (fault)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"RETRY %03u WARN:%u\"",
                         (unsigned)((app_dbg_stage4_rechecks + app_dbg_transfer_rechecks) % 1000U),
                         (unsigned)fault);
            else if (step == 4U && s4_dbg.line_count >= 2U)
            {
                const int angle = s4_dbg.line_tenths;
                const unsigned magnitude = (unsigned)(angle < 0 ? -angle : angle);
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"LINE:%c%u.%u N:%u\"",
                         angle < 0 ? '-' : '+', magnitude/10U, magnitude%10U,
                         (unsigned)s4_dbg.line_count);
            }
            else
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"STEP %u\"", (unsigned)step);
#else
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"%s %u\"", fault ? "ERR" : "STEP",
                     (unsigned)(fault ? fault : step));
#endif
        }
#if S4_ACTIVE_RECOVERY
        else if ((v7_station_type(app_dbg_map_phase) == 4U || v7_station_type(app_dbg_map_phase) == 5U) && app_stage4_chassis_parked)
        {
            const uint32_t stage = app_dbg_map_stage;
            const uint8_t step = app_dbg_transfer_step;
            const uint8_t waiting = app_dbg_transfer_wait;
            const unsigned axis = app_dbg_transfer_warning_axis;
            unsigned code = app_dbg_transfer_warning;
            const char *status = stage == 9U ? "DONE" : stage == 107U ? "STOP" :
                                 step == 1U ? "PICK" : step == 2U ? "PLACE" :
                                 step == 4U ? "RETURN" : step == 5U ? "RETRIEVE" :
                                 step == 6U ? "TRAY" : "TRANSFER";
            if (waiting && code == 7U && axis >= 1U && axis <= 3U)
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"%s WAIT %03u R:%u E:%u\"",
                         status, (unsigned)(app_dbg_transfer_rechecks % 1000U),
                         (unsigned)ttl_encoder_rx_bytes[axis], (unsigned)ttl_encoder_rx_result[axis]);
            else if (waiting)
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"%s WAIT %03u\"",
                         status, (unsigned)(app_dbg_transfer_rechecks % 1000U));
            else
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"%s\"", status);
            const unsigned n = app_dbg_transfer_cycle;
            const unsigned feedback = app_dbg_transfer_warn13_mask & 7U;
            if (!code && !waiting)
                code = app_dbg_stage4_warning ? app_dbg_stage4_warning : app_dbg_stage4_home_warning;
            if (waiting && !code)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u VERIFY POSE\"", n);
            else if (waiting || (code && code != 13U))
            {
                if (axis)
                    snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u WARN:%u AX:%u\"", n, code, axis);
                else
                    snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u WARN:%u\"", n, code);
            }
            else if (feedback)
            {
                static const char *const axes[8] = {"", "1", "2", "12", "3", "13", "23", "123"};
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u WARN:13 AX:%s\"", n, axes[feedback]);
            }
#if !APP_STATION_TEST
            else if (v7_station_type(app_dbg_map_phase) == 4U)
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"N:%u/3 %s\"",n,
                         (v614_fix_mask & 1U) ? "XY REF" : "LOCAL");
            else if (v614_fix_mask & 4U)
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"N:%u/3 XY:%+d,%+d\"",n,
                         (int)(int8_t)lroundf(v614_xy_delta.x),(int)(int8_t)lroundf(v614_xy_delta.y));
            else
                snprintf(buf1,sizeof(buf1),"page0.t1.txt=\"N:%u/3 LOCAL\"",n);
#else
            else
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u/3\"", n);
#endif
        }
#endif
        else if (qr_valid)
        {
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"%s\"", qr_show);
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"QR OK\"");
        }
        else
        {
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"WAIT QR\"");
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"\"");
        }
#endif

        /* 内容没变就不重发：标定模式下本循环 20ms 一拍，
           9600 波特率发一条 40 字节指令要 40ms，不能每拍都发。 */
        if (strcmp(buf0, last_buf0) != 0)
        {
            if (BSP_SCREEN_SendCmd(buf0))
            {
                app_dbg_tx_cnt++;
                strncpy(last_buf0, buf0, sizeof(last_buf0) - 1U);
                last_buf0[sizeof(last_buf0) - 1U] = '\0';
            }
            else
            {
                app_dbg_tx_fail++;
            }
        }

        if (strcmp(buf1, last_buf1) != 0)
        {
            if (BSP_SCREEN_SendCmd(buf1))
            {
                app_dbg_tx_cnt++;
                strncpy(last_buf1, buf1, sizeof(last_buf1) - 1U);
                last_buf1[sizeof(last_buf1) - 1U] = '\0';
            }
            else
            {
                app_dbg_tx_fail++;
            }
        }

#endif
        /* 标定模式要快速响应"到位回报"，正常模式保持原来的 200ms 节奏 */
        /* Only the screen task waits for USART2. Keep QR and calibration timing. */
        tick_ms = app_dbg_qr_waiting ? 10U : BSP_HECAL_IsActive() ? 20U :
                  (app_dbg_map_running && app_dbg_map_stage==4U) ? 80U : 200U;
#if APP_MATCH_DISPLAY
        if(draw>0 && !app_dbg_qr_waiting) tick_ms=1U;
#endif
        osDelay(tick_ms);
    }
}


/* ===== 塔吊任务（TowerTask）：上电初始化 + 回零，之后待命 ===== */
void APP_TowerTask(void *argument)
{
    (void)argument;

#if APP_HE_CAL_MODE
    /* ===== 标定模式：上电先把三轴"松掉"，等上位机下令再使能+回零 =====
       这样人可以先用手把机械臂摆开、把物料摆好，再让程序去找碰撞零点。
       上位机发 HEC_CTRL op=6（hecal_agent 的 "home"）后才使能 + 回零。
       ★ 失能后升降/伸缩轴可能被重力带走，手别放在机构里。
       ★ 丝杆/齿轮自锁的机构失能后也推不动，那种情况只能靠指令点动。 */
    (void)Motor_Enable();   /* 标定模式也要使能底盘 CAN 电机，否则 base_control 不出力 */
    BSP_HECAL_ReleaseAxes();
    /* 夹爪上电就夹紧：方便把物料塞进爪子缝隙里，用来确定"爪心"像素位置 */
    claw_set_close();
    osDelay(400);
    app_dbg_tower_home = 3U;      /* 3 = 标定模式：等上位机下令回零 */
    while (!hecal_home_req)
    {
        osDelay(100);
    }
    hecal_home_req = 0U;
#endif

#if APP_HE_CAL_MODE
    tower_lite_init();
#endif
#if !APP_GRAB_DRY_RUN
    BSP_CLAW_Init();
    tower_arm_init();
#endif
    /* Reissue the tray home position even if PWM was already initialized. */
    for (unsigned n=0; !servo_tray_index(0U); ++n)
    {
        if (boot_failed || n>=3U) {boot_abort(10);osThreadExit();return;}
        app_dbg_tower_home = 2U;
        ++app_dbg_stage4_home_rechecks;
        app_dbg_stage4_home_warning = 10U;
        osDelay(150U);
    }
    osDelay(1000);

#if !APP_HE_CAL_MODE
    {
        /* 共用省赛启动顺序：先建立航向，再触发两轴回零，确认接受后进入起跑等待。 */
        const uint32_t wait_at=HAL_GetTick();
        while (!app_dbg_imu_ok || !is_yaw_ready() || !ops_is_ready()) {
            if (boot_failed || HAL_GetTick()-wait_at>12500U) {boot_abort(20);osThreadExit();return;}
            osDelay(50U);
        }
        if (boot_failed) {osThreadExit();return;}
        app_dbg_tower_ack = tower_axis_home();
        if (!app_dbg_tower_ack) {
            ++app_dbg_stage4_home_rechecks;
            app_dbg_stage4_home_warning=7U;
            Motor_Stop();
            if (!tower_home_feedback_ok()) {
                app_dbg_tower_home=2U;
                boot_abort(7);osThreadExit();return;
            }
        }
        /* Only start the regular DMA driver after the two polling exchanges. */
        tower_lift_set_enabled(1U);
        for (unsigned n=0; !APP_GRAB_DRY_RUN && !claw_try_open(); ++n)
        {
            if (n>=2U) {boot_abort(6);osThreadExit();return;}
            app_dbg_tower_home = 2U;
            ++app_dbg_stage4_home_rechecks;
            app_dbg_stage4_home_warning = 6U;
            osDelay(150U);
        }
        app_dbg_stage4_home_warning = 0U;

        /* 自动任务继续保持电机使能；手动模式独立处理三轴失能。 */
        app_dbg_tower_home = 1U;
#if APP_TOWER_MANUAL_MEASURE
        /* MapTask releases the tower bus after a successful calibration. */
        while (app_dbg_map_stage != 9U)
        {
            osDelay(50U);
        }
        APP_TowerMeasure_Run();
#endif
        for (;;) { osDelay(1000U); }
    }
#else
    osDelay(500U);

#if !TOWER_ARM_MOVE_ENABLE
    /* ===== 塔吊调试安全模式：只使能，不回零、不动作 ===== */
    app_dbg_tower_home = 1U;
    for (;;)
    {
        osDelay(1000);
    }
#endif

    /* 回零：前后 + 底座两轴碰撞回零 */
    if (tower_lite_home())
    {
        if (tower_lite_wait_home(10000U))
        {
            app_dbg_tower_home = 1U;
        }
        else
        {
            app_dbg_tower_home = 2U;
            TowerCal_ApplyAfterHome();
        }
    }
    else
    {
        app_dbg_tower_home = 2U;
        TowerCal_ApplyAfterHome();
    }

#if TOWER_CAL_SAVE_MODE == 1
    for (;;)
    {
        osDelay(1000);
    }
#endif

    /* 之后保持待命 */
    for (;;)
    {
        osDelay(1000);
    }
#endif /* APP_HE_CAL_MODE */
}
