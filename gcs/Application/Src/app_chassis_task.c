/* APP 层：底盘定位 + 跑图
   对应原工程 main() 里的作用：
     while (1) { base_pose_poll(); HAL_Delay(1); }
   任务划分（CubeMX 管理）：
     PoseTask  —— 5ms 固定周期维护定位（IMU 航向 + OPS 测量轮 SE(2) 解算）
     NavTask   —— 串口屏刷新（t0/t1）
     MapTask   —— 跑图流程，按原工程 chusai_run() 的 9 个工作阶段组织

   跑图期间 MapTask 自己驱动定位轮询（goto_xy_ops / base_pose_delay 内部调用），
   通过 app_dbg_map_running 让 PoseTask 让出，避免同一窗口计数被取走两次。 */
#include "app_chassis_task.h"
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

/* ===== 起始锚点：照抄原工程 chusai_run() 的 qi_dian(1035, 1042.5, 90) ===== */
#define START_X_MM      1035.0f
#define START_Y_MM      1042.5f
#define START_HEAD_DEG  90.0f    /* 车头朝上 = 90 度 */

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
     · 正常流程：上电校准 → 扫码 → 开到物料区 → 停车，不再做任何夹取/放料动作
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
   独立测试宏仅在需要跳过路线、单独调试某个阶段时开启。
   ================================================================== */
#define APP_GRAB_CYCLE_COUNT  3U
#define APP_HOLD_WINDOW_PX   14
#define APP_HOLD_FRAMES       5U
#define APP_HOLD_CHECK_MS   900U
#define APP_GRAB_DRY_RUN     0U   /* 启用夹爪和夹持确认。 */
#define APP_STAGE2_TEST         0  /* 扫码 */
#define APP_STAGE3_TEST         0  /* 原料区独立测试 */
#define APP_STAGE4_TEST         1
#define S4_ACTIVE_RECOVERY (APP_STAGE4_TEST && APP_STAGE4_TRANSFER_ENABLE && !APP_TOWER_MANUAL_MEASURE)
#define APP_STAGE5_TEST         0  /* 暂存区放料 */

#if (APP_STAGE3_TEST + APP_STAGE2_TEST + APP_STAGE4_TEST + APP_STAGE5_TEST + APP_HE_CAL_MODE) > 1
#error Select only one startup test mode
#endif
#if APP_TOWER_MANUAL_MEASURE && !APP_STAGE4_TEST
#error Select the stage-four station test for tower measurement
#endif
#define APP_FOLLOW_TIMEOUT_MS 0U        /* 0 = 一直跟随（上电即持续跟随，不退出） */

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
#define NAV_START_DELAY_MS  5000U    /* 上电后等多久开始跑，留出放车/松手时间 */
#define NAV_DWELL_MS        10000U   /* 到达工作位后原地停留 10 秒 */

/* 失能指令重发（APP_CHASSIS_MOVE_ENABLE=0 时用） */
#define RELEASE_ROUNDS   8U
#define RELEASE_GAP_MS   300U

/* ===== 起跑闸门 =====
   TowerTask 完成上电准备后置 app_dbg_tower_home 为 1，MapTask 等待该标志。
   阶段四独立测试沿用省赛的回零指令顺序，随后利用起跑延时等待机构回零。
   其他模式仍根据驱动器状态和编码器确认回零。 */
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
volatile uint32_t app_dbg_map_phase  = 0;   /* 当前工作阶段号（1~8） */
volatile uint32_t app_dbg_map_fail   = 0;   /* 累计导航失败段数（只记录，不终止） */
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
volatile uint8_t  app_dbg_tower_ack  = 0;  /* 阶段四记录回零指令发送结果，其他模式记录接受回复。 */

/* 三轴姿态观测探针：魔数 + 底座/升降/平推角度（IEEE754 位）+ 计数 */
volatile uint8_t app_dbg_grab_cycles = 0U;
static volatile uint8_t app_grab_vision_owned = 0U;
static volatile uint8_t app_stage4_chassis_parked = 0U;
#if S4_ACTIVE_RECOVERY
volatile uint8_t app_dbg_stage4_warning, app_dbg_stage4_home_warning;
volatile uint32_t app_dbg_stage4_rechecks, app_dbg_stage4_home_rechecks;
#endif
volatile uint32_t app_dbg_grab_verify_failures = 0U;
volatile uint32_t app_dbg_map_stage  = 0;  /* MapTask 进度：1=等定位 2=等塔吊回零 3=起跑倒计时 4=跑图中 9=跑完 */

/* ===== 硬件在环仿真开关 =====
   由 APP_CHASSIS_MOVE_ENABLE 决定默认值：底盘不动时自动开启仿真导航，
   流程照原工程顺序推进（路点 → 阶段1 → 请求扫码 → 等任务码 → 下一段），
   验证的是"跑图与扫码的工作流程"，不是底盘运动性能。
   ST-LINK 也可以临时改写这个变量（掉电复位后回到宏决定的默认值）。 */
volatile uint8_t  app_sim_nav = (APP_CHASSIS_MOVE_ENABLE ? 0 : 1);
volatile uint32_t app_dbg_sim_steps = 0;   /* 仿真模式下已跳过的路点数 */

/* ===== 路线点 =====
   x/y     场地坐标 mm（原工程场地坐标系，原点在场地中心）
   th      到场朝向 deg
   zhuan_r 转向半径 mm，0=走到点再原地转
   drift   1=平移同时转向（漂移）
   spin    1=该点只做原地转（不追 XY），此时 x/y 无效
   dwell   1=到达该工作位后停 NAV_DWELL_MS；0=中间路点不停

   工作位按 phase 执行扫码、抓取或放料。 */
typedef struct
{
    float   x, y, th;
    float   zhuan_r;
    uint8_t drift;
    uint8_t spin;
    uint8_t dwell;
    uint8_t phase;
} wp_t;

#if !APP_STAGE4_TEST || APP_TOWER_MANUAL_MEASURE
static const wp_t route[] =
{
    /* 阶段一在进入路线前完成上电校准。 */
    /* 阶段二：扫码 */
    {  960.0f,     0.0f,  90.0f,   0.0f, 0U, 0U, 1U, 2U },

    /* 阶段三：原料区抓取 */
    {  930.0f,   925.0f, 180.0f, 400.0f, 1U, 0U, 0U, 3U },
    {  124.0f,   925.0f, 180.0f,   0.0f, 0U, 0U, 1U, 3U },

    /* 阶段四：粗加工区放料并取回 */
    {   10.0f,   880.0f, 270.0f,   0.0f, 1U, 0U, 0U, 4U },
    {   10.0f,  -790.0f, 270.0f,   0.0f, 0U, 0U, 0U, 4U },
    {    0.0f,     0.0f,   0.0f,   0.0f, 0U, 1U, 1U, 4U },

    /* 阶段五：暂存区放料 */
    { -868.0f,  -890.0f, 270.0f, 400.0f, 1U, 0U, 0U, 5U },
    { -810.0f,    48.0f, 270.0f,   0.0f, 0U, 0U, 1U, 5U },
};

#define ROUTE_LEN   (sizeof(route) / sizeof(route[0]))
#endif

void APP_PoseTask(void *argument)
{
    (void)argument;
    app_dbg_pose_stage = 1;

#if APP_HE_CAL_MODE && !APP_POSE_INIT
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
#if APP_CHASSIS_MOVE_ENABLE
    /* 使能四个底盘电机（先清旧命令）。失败则停车并原地等待。 */
    while (Motor_Enable() == 0)
    {
        Motor_Stop();
#if S4_ACTIVE_RECOVERY
        app_dbg_stage4_warning = 7U;
        ++app_dbg_stage4_rechecks;
#endif
        osDelay(500);
    }
    app_dbg_release_ok = 1;
#else
    /* 【调试安全模式】底盘电机保持失能：先清残留运动命令，再逐台失能。
       车这时候没有动力，即使误发速度指令也不会动。 */
    Motor_Stop();
    for (uint8_t i = 0; i < RELEASE_ROUNDS; i++)
    {
        if (Motor_Release())
        {
            app_dbg_release_ok = 1;
        }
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
#if S4_ACTIVE_RECOVERY
    while (!is_yaw_ready())
    {
        app_dbg_stage4_warning = 20U;
        ++app_dbg_stage4_rechecks;
        if (!app_dbg_imu_ok) app_dbg_imu_ok = BSP_IMU_Init();
        yaw_init();
        ++app_dbg_yaw_try;
        if (!is_yaw_ready()) osDelay(200U);
    }
#endif
    app_dbg_pose_stage = 4;

    /* 启动测量轮编码器与 TIM7 1ms 采样，锚定起始坐标 */
    qi_dian(START_X_MM, START_Y_MM, START_HEAD_DEG);
#if S4_ACTIVE_RECOVERY
    while (!ops_is_ready())
    {
        app_dbg_stage4_warning = 20U;
        ++app_dbg_stage4_rechecks;
        osDelay(200U);
        qi_dian(START_X_MM, START_Y_MM, START_HEAD_DEG);
    }
#endif
    app_dbg_pose_stage = 5;

    /* 5ms 维护定位。跑图期间由 MapTask 内部轮询接管，这里让出。 */
    for (;;)
    {
        if (ops_is_ready() && app_dbg_map_running == 0U)
        {
            base_pose_poll();
        }
        osDelay(5);
    }
#endif /* APP_HE_CAL_MODE */
}

/* ===== 跑图任务（MapTask）：按工作流程逐阶段移动 ===== */
#if !APP_GRAB_DRY_RUN && !CLAW_TX_ONLY
static uint8_t app_verify_held_material(float return_distance)
{
    uint8_t stable = 0U;
    uint32_t began = HAL_GetTick();
    uint32_t last_sample = vision_raw_rx_ms;
    float start_x = get_x();
    float start_y = get_y();
    while (HAL_GetTick() - began < APP_HOLD_CHECK_MS && !APP_BACK_FAILED())
    {
        BSP_VISION_Poll();
        if (vision_raw_new && vision_raw_rx_ms != last_sample)
        {
            vision_raw_new = 0U;
            last_sample = vision_raw_rx_ms;
            if (vision_raw_found &&
                vision_raw_dx >= -APP_HOLD_WINDOW_PX && vision_raw_dx <= APP_HOLD_WINDOW_PX &&
                vision_raw_dy >= -APP_HOLD_WINDOW_PX && vision_raw_dy <= APP_HOLD_WINDOW_PX)
            {
                if (stable < APP_HOLD_FRAMES) stable++;
                /* When the return requires movement, check the target remains with the gripper. */
                if (stable >= APP_HOLD_FRAMES &&
                    (return_distance <= 20.0f || hypotf(get_x() - start_x, get_y() - start_y) >= 12.0f))
                    return 1U;
            }
            else
                stable = 0U;
        }
        base_pose_delay(10U);
    }
    return 0U;
}
#endif

/* Set the same starting pose at the material station in either mode,
   using the references already established by the startup tasks. */
static uint8_t app_prepare_stage3(void)
{
    app_dbg_grab_cycles = 0U;
    app_dbg_map_stage = 76U;
    if (!tower_qianhou_move_timed(TL_QIANHOU_HOME_DEG))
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

static uint8_t app_run_grab_cycles(const uint8_t colors[3], const uint8_t rings[3])
{
    base_pose_poll();
    const float approach_x = get_x();
    const float approach_y = get_y();
    const float approach_heading = ops_jiao * (180.0f / 3.14159265f);

    app_dbg_grab_cycles = 0U;
    while (app_dbg_grab_cycles < APP_GRAB_CYCLE_COUNT)
    {
        if (!servo_tray_index(rings[app_dbg_grab_cycles] - 1U))
        {
            app_dbg_map_stage = 88U;
            break;
        }
        if (app_dbg_grab_cycles != 0U && !APP_GRAB_DRY_RUN)
            claw_set_jiao();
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

#if !APP_GRAB_DRY_RUN && !CLAW_TX_ONLY
        float return_distance = hypotf(get_x() - approach_x, get_y() - approach_y);
#endif
        app_dbg_map_stage = 90U;
        if (!APP_BACK_START(approach_x, approach_y, approach_heading))
        {
            app_dbg_map_stage = 89U;
            break;
        }

#if !APP_GRAB_DRY_RUN && !CLAW_TX_ONLY
        if (!app_verify_held_material(return_distance))
        {
            if (!APP_BACK_WAIT())
            {
                app_dbg_map_stage = 89U;
                break;
            }
            /* Contact was checked at closure. Check it again after the
               return when the jaws obscure the held object in the image. */
            if (!claw_grip_contact_detected())
            {
                app_dbg_grab_verify_failures++;
                if (!tower_place_return_to_zero())
                {
                    app_dbg_map_stage = 88U;
                    break;
                }
                claw_set_jiao();
                base_pose_delay(350U);
                continue;
            }
        }
#endif

        /* Tower waits service the asynchronous chassis return. Both must
           complete before lowering over the tray. */
        app_dbg_map_stage = 83U;
        if (!tower_place_turn_and_retract())
        {
            app_dbg_map_stage = APP_BACK_FAILED() ? 89U : 85U;
            break;
        }
        if (!APP_BACK_WAIT())
        {
            app_dbg_map_stage = 89U;
            break;
        }

        app_dbg_map_stage = 84U;
        if (!tower_place_lower())
        {
            app_dbg_map_stage = 86U;
            break;
        }

        if (!APP_GRAB_DRY_RUN)
        {
            claw_release_small();
            osDelay(400U);
        }

        app_dbg_map_stage = 87U;
        if (!tower_place_return_to_zero())
        {
            app_dbg_map_stage = 88U;
            break;
        }

        app_dbg_grab_cycles++;
        if (app_dbg_grab_cycles == APP_GRAB_CYCLE_COUNT)
            app_dbg_map_stage = 81U;
    }
    return app_dbg_grab_cycles == APP_GRAB_CYCLE_COUNT;
}

/* Shared stage-three job. Startup homing, route navigation and default
   test task selection belong to the callers. */
static uint8_t app_run_stage3(void)
{
    uint8_t colors[3], rings[3];
    if (!BSP_VISION_GetTaskBatch(0U, colors, rings))
    {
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

static uint8_t app_scan_task_code(void)
{
    uint32_t cnt_before = app_dbg_qr_cnt;

    base_pose_delay(200U);          /* 原工程 HAL_Delay(200) 停稳 */

    app_dbg_qr_waiting = 1U;        /* 允许NavTask在扫码期间执行微移 */
    BSP_VISION_RequestQR();         /* 原工程 identify_QR_code() */
    {
        uint32_t t_scan = osKernelGetTickCount();
        uint32_t last_request = t_scan;
        while (app_dbg_qr_cnt == cnt_before &&
               osKernelGetTickCount() - t_scan < 30000U)
        {
            base_pose_delay(20U);
            uint32_t now = osKernelGetTickCount();
            if (app_dbg_qr_cnt == cnt_before && now - last_request >= 1000U)
            {
                BSP_VISION_RequestQR();
                last_request = now;
            }
        }
    }
    app_dbg_qr_waiting = 0U;
    BSP_VISION_Idle();

    if (app_dbg_qr_cnt == cnt_before)
    {
        app_dbg_map_fail++;         /* Invalid scan: stop before entering the pickup area. */
    }
    /* 任务码已由 NavTask 锁存到 qr_show 并显示 */
    return app_dbg_qr_cnt != cnt_before;
}

#define STAGE4_TOL_PX       2.0f  /* Mode 3 uses half-resolution pixel offsets. */
#define STAGE4_FRAME_MS     350U
#define STAGE4_TIMEOUT_MS   45000U
#define STAGE4_STALL_MS     8000U
#define STAGE4_SETTLE_MS    160U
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
   12 ring line remains tilted after visual heading correction. */
volatile uint8_t app_dbg_stage4_fault;
volatile uint8_t app_dbg_stage4_step, app_dbg_stage4_camera_gyro_used;
volatile float app_dbg_stage4_heading, app_dbg_stage4_x, app_dbg_stage4_y;
#if S4_ACTIVE_RECOVERY
volatile uint8_t app_dbg_stage4_line_count;
volatile int16_t app_dbg_stage4_line_tenths;
#define S4_LINE_TOL_RAD     0.0174533f /* 圆心连线水平容差 1 度 */
#define S4_LINE_AGREE_RAD   0.0261799f /* 连续观测航向一致性 1.5 度 */
#define S4_LINE_OBSERVE_MS  2200U
#endif

static float stage4_wrap(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static uint8_t app_stage4_settle_attitude(float heading_deg)
{
    const uint8_t standalone = APP_STAGE4_TEST && !APP_TOWER_MANUAL_MEASURE;
    const float tolerance = standalone ? S4_TEST_YAW_TOL_RAD : STAGE4_HEAD_TOL_RAD;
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
            (standalone && (!ops_pose_fresh() || !isfinite(gyro) ||
                            !isfinite(ops_jiao) || !isfinite(get_x()) || !isfinite(get_y()))))
        {
            if (standalone) camera_stable = 0U;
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
            (standalone && hypotf(get_x()-still_x, get_y()-still_y) > S4_TEST_QUIET_MM))
        {
            last_stable = now;
            if (standalone)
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
    const uint8_t timed = app_dbg_map_phase == 4U;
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
        const uint8_t processing = app_dbg_map_phase == 4U;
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

static uint8_t app_run_ring_stage(float heading_deg, uint8_t processing)
{
    if (!app_prepare_ring_station(heading_deg))
    {
        app_dbg_map_stage = 105U;
        return 0U;
    }

    uint8_t colors[3], rings[3];
    app_dbg_map_stage = 108U;
    app_grab_vision_owned = 1U;
    uint8_t ok = BSP_VISION_GetTaskBatch(0U, colors, rings);
    ok = ok && APP_StationaryTransfer_Run(colors, rings, processing);
    BSP_VISION_Idle();
    app_grab_vision_owned = 0U;
    if (!ok) app_dbg_map_stage = 107U;
    return ok;
}

#if S4_ACTIVE_RECOVERY
static void stage4_recheck(uint8_t code)
{
    app_dbg_stage4_warning = app_dbg_stage4_fault = code;
    ++app_dbg_stage4_rechecks;
    Motor_Stop();
    BSP_VISION_Poll();
    base_pose_delay(60U);
}

/* 在抬起夹爪的相机姿态下观察同一帧的圆心连线，避免把图像平移
   混入航向校准。只有三个相互一致的静止观测可以修改航向。 */
static uint8_t stage4_observe_line(float *target_rad)
{
    const uint32_t start = HAL_GetTick();
    uint32_t quiet_since = start, last_sample = start;
    uint8_t samples = 0U;
    float candidate = ops_jiao;
    app_dbg_stage4_line_count = 0U;
    app_dbg_stage4_line_tenths = 0;
    Motor_Stop();
    BSP_VISION_PnPBegin();
    while (HAL_GetTick() - start < S4_LINE_OBSERVE_MS)
    {
        vision_pnp_t frame;
        float gyro;
        base_pose_delay(10U);
        const uint32_t now = HAL_GetTick();
        const uint8_t received = BSP_VISION_PnPRead(&frame);
        if (!ops_pose_fresh() || !get_yaw_rate(&gyro) || !isfinite(gyro) ||
            !isfinite(ops_jiao) || fabsf(gyro) > .06f)
        {
            quiet_since = now;
            samples = 0U;
            continue;
        }
        if (!received) continue;
        app_dbg_stage4_line_count = frame.line_count;
        app_dbg_stage4_line_tenths = frame.line_tenths;
        const uint32_t captured = frame.rx_ms - frame.age_ms - 2U;
        if (frame.line_count < 2U || (int32_t)(captured-quiet_since) < (int32_t)STAGE4_SETTLE_MS)
        {
            samples = 0U;
            continue;
        }
        /* 沿用省赛方向约定，画面右端更低时底盘向负方向旋转。 */
        const float observed = stage4_wrap(ops_jiao - frame.line_tenths * (3.14159265f/1800.f));
        const float innovation = stage4_wrap(observed-candidate);
        if (!samples || now-last_sample > STAGE4_FRAME_MS || fabsf(innovation) > S4_LINE_AGREE_RAD)
        {
            candidate = observed;
            samples = 1U;
        }
        else
        {
            candidate = stage4_wrap(candidate + .4f*innovation);
            ++samples;
        }
        last_sample = now;
        if (samples >= 3U)
        {
            *target_rad = candidate;
            BSP_VISION_Idle();
            return 1U;
        }
    }
    BSP_VISION_Idle();
    return 0U;
}

/* 先纯旋转校准航向，再交给 S4_Calibrate 对齐 R2 的 XY。 */
static uint8_t stage4_align_visual_heading(float *heading_deg)
{
    for (uint8_t pass = 0U; pass <= 3U; ++pass)
    {
        float target_rad;
        /* 圆心不足或视觉角度不稳定时，沿用已稳定的陀螺仪航向。 */
        if (!stage4_observe_line(&target_rad)) return 1U;
        if (fabsf(stage4_wrap(target_rad-ops_jiao)) <= S4_LINE_TOL_RAD) return 1U;
        if (pass == 3U) break;
        *heading_deg = target_rad * (180.f/3.14159265f);
        if (!app_stage4_settle_attitude(*heading_deg)) return 0U;
    }
    app_dbg_stage4_fault = 12U;
    return 0U;
}

/* Keep the arm raised and the chassis parked until the current prerequisite
   has been rechecked. Do not return to the beginning of the job on a miss. */
static uint8_t stage4_run_standalone(float heading_deg)
{
    Motor_Stop();
    BSP_VISION_Idle();
    app_grab_vision_owned = 1U;
    app_dbg_stage4_step = 1U;
    app_dbg_stage4_fault = 0U;
    if (!tower_qianhou_move_timed(TL_QIANHOU_STOW_DEG))
    {
        stage4_recheck(6U);
        if (!tower_qianhou_move_timed(TL_QIANHOU_STOW_DEG))
        {
            app_dbg_map_stage = 105U;
            app_grab_vision_owned = 0U;
            return 0U;
        }
    }

    app_dbg_stage4_step = 2U;
    app_dbg_stage4_fault = 0U;
    while (!app_stage4_settle_attitude(heading_deg))
        stage4_recheck(app_dbg_stage4_fault);

    app_dbg_stage4_fault = 0U;
    S4_Clear();
    if (!tower_lift_move_calibrated(0.0f))
    {
        stage4_recheck(10U);
        APP_StationaryTransfer_VerifyTop();
    }

    /* 相机视角稳定后完成圆心连线的调平，再允许 R2 对心移动。 */
    if (!stage4_align_visual_heading(&heading_deg))
    {
        stage4_recheck(app_dbg_stage4_fault);
        app_dbg_map_stage = 105U;
        app_grab_vision_owned = 0U;
        return 0U;
    }

    app_dbg_stage4_step = 4U;
    app_dbg_stage4_fault = 0U;
    uint8_t aligned = S4_Calibrate();
    while (!aligned || !s4_dbg.ready)
    {
        const uint8_t why = s4_dbg.fault ? s4_dbg.fault : 22U;
        stage4_recheck(why);
        if (why == 20U || fabsf(stage4_wrap(ops_jiao-heading_deg*0.01745329252f)) > .025f)
            while (!app_stage4_settle_attitude(heading_deg))
                stage4_recheck(app_dbg_stage4_fault);
        /* Request new frames. Let the tracker retain the previous
           motion fault across further camera timeouts. */
        aligned = S4_Reacquire(why);
    }
    Motor_Stop();
    BSP_VISION_Idle();
    app_dbg_stage4_fault = 0U;
    app_dbg_stage4_step = 5U;
    app_stage4_chassis_parked = 1U;
    app_dbg_map_stage = 108U;
    uint8_t colors[3] = {0}, rings[3] = {0};
    (void)BSP_VISION_GetTaskBatch(0U, colors, rings);
    const uint8_t ok = APP_StationaryTransfer_RunFixed(colors, rings);
    BSP_VISION_Idle();
    app_grab_vision_owned = 0U;
    if (!ok) app_dbg_map_stage = 107U;
    return ok;
}
#endif

void APP_MapTask(void *argument)
{
    (void)argument;


    /* 1) 等定位就绪（航向基准 + OPS 编码器）。原工程在进入 chusai_run 前
          main() 已经完成 HWT101_Init + yaw_init，这里等价等这两步完成。 */
    app_dbg_map_stage = 1U;
    app_dbg_map_phase = 1U;
#if !APP_HE_CAL_MODE
    while (!is_yaw_ready() || !ops_is_ready())
    {
        osDelay(50);
    }
#endif

#if TOWER_GATE_ENABLE
    /* TowerTask completes startup preparation before MapTask starts the delay. */
    app_dbg_map_stage = 2U;
    while (app_dbg_tower_home != 1U)
    {
        if (app_dbg_tower_home == 2U)
        {
            app_dbg_map_stage = 75U;
            Motor_Stop();
#if !S4_ACTIVE_RECOVERY
            for (;;) { osDelay(1000U); }
#endif
        }
        osDelay(50);
    }
#endif

    /* 3) 留出放车/松手时间 */
    app_dbg_map_stage = 3U;
    osDelay(NAV_START_DELAY_MS);

    /* 4) 接管定位轮询，开始跑图 */
    app_dbg_map_stage = 4U;
    app_dbg_map_running = 1U;
#if APP_STAGE2_TEST || APP_STAGE3_TEST || APP_STAGE4_TEST || APP_STAGE5_TEST
    uint8_t ok;
    Motor_Stop();
#if APP_STAGE2_TEST
    app_dbg_map_phase = 2U;
    tower_qianhou_extend();
    ok = app_scan_task_code();
    if (!ok) app_dbg_map_stage = 77U;
#else
    /* Standalone tests start at the station and use the default batch when
       there is no route QR result. The station job is shared with the route. */
    if (!vision_task_valid) BSP_VISION_LoadDefaultTask();
#if APP_STAGE3_TEST
    app_dbg_map_phase = 3U;
    ok = app_run_stage3();
#else
    app_dbg_map_phase = APP_STAGE4_TEST ? 4U : 5U;
#if APP_STAGE4_TEST && !APP_TOWER_MANUAL_MEASURE
    /* qi_dian records the power-up heading. The route's final 0 degree
       waypoint applies only after navigation, not to a car already at R2. */
    const float station_heading = get_head();
#else
    const wp_t *station = &route[0];
    for (uint8_t i = 0U; i < ROUTE_LEN; ++i)
        if (route[i].phase == app_dbg_map_phase && route[i].dwell) station = &route[i];
    const float station_heading = station->th;
#endif
#if S4_ACTIVE_RECOVERY
    ok = stage4_run_standalone(station_heading);
#elif APP_TOWER_MANUAL_MEASURE
    ok = app_prepare_ring_station(station_heading);
    if (!ok) app_dbg_map_stage = 105U;
#else
    ok = app_run_ring_stage(station_heading, APP_STAGE4_TEST);
#endif
    app_stage4_chassis_parked = 1U;
#endif
#endif
    Motor_Stop();
    app_dbg_map_running = 0U;
    if (ok) app_dbg_map_stage = 9U;
    else app_dbg_map_fail++;
    for (;;) { osDelay(1000U); }
#else
    uint8_t qr_scanned = 0U;   /* 本段是否已扫到码（扫码位用） */

    /* The route stows the push axis before moving. Keep the tower base
       at the calibrated pickup heading, just as in the standalone test. */
    for (uint8_t i = 0; i < (uint8_t)ROUTE_LEN; i++)
    {
        const wp_t *w = &route[i];
        uint8_t ok;

        app_dbg_map_idx   = (uint32_t)i + 1U;
        app_dbg_map_phase = (uint32_t)w->phase;

        /* ===== 空闲转场：先把前后伸缩轴收回最里面 =====
           原工程习惯是"没任务时爪子收在最里面，快到位才伸出"，
           避免行驶中机械臂外伸撞场地/障碍。
           到达工作位后（扫码位保持伸出以便相机看远）再伸出。 */
        if (w->phase <= 3U)
        {
            tower_qianhou_stow();
            osDelay(50);
        }

        if (app_sim_nav)
        {
            /* ---- 仿真模式：不驱电机，直接把定位锚点写成目标点 ----
               目的：在没有底盘动力时验证"跑图 → 到点 → 扫码 → 继续"的流程顺序。
               运动学完全跳过，只保留原工程的时序与状态迁移。 */
            qi_dian(w->x, w->y, w->th);
            app_dbg_sim_steps++;
            ok = 1U;
        }
        else if (w->spin)
        {
            ok = turn_to_head(w->th);
        }
        else
        {
            ok = goto_xy_ops(w->x, w->y, w->th, w->zhuan_r, w->drift, 0.0f);
        }

        Motor_Stop();

        if (ok == 0U)
        {
            app_dbg_map_fail++;
            break;
        }



        /* 扫码点伸出相机，原料工作位由阶段三准备抓取姿态。 */
        if (w->phase == 2U)
        {
            tower_qianhou_extend();
        }

        /* ===== 阶段1(扫码位)：请求 MaixCAM 扫码，等待有效任务码 ===== */
        /* 严格照抄原工程 goto_QR()/goto_QR_juesai_A() + qr_read_task()：
             到位 → HAL_Delay(200) 停稳
                  → identify_QR_code() 发第一次扫码模式
                  → 30 秒内每秒重发一次，期间持续 base_pose_poll()
                  → 收到 12 位有效任务码立即退出
                  → visual_idle() 把视觉切回空闲 → HAL_Delay(100) → 刷屏 */
        if (w->phase == 2U)
        {
            qr_scanned = app_scan_task_code();
        }

        if (w->phase == 2U && !qr_scanned)
        {
            app_dbg_map_stage = 77U;
            break;
        }

        if (w->phase == 3U && w->dwell)
        {
            if (!app_run_stage3())
            {
                app_dbg_map_fail++;
                break;
            }
        }
        else if ((w->phase == 4U || w->phase == 5U) && w->dwell)
        {
            if (!app_run_ring_stage(w->th, w->phase == 4U))
            {
                app_dbg_map_fail++;
                break;
            }
        }
        else if (w->phase > 2U && w->dwell)
        {
            base_pose_delay(NAV_DWELL_MS);
        }

    }

    /* 全部路点及工作位完成后停车。map_stage=9 表示流程完成。 */
    Motor_Stop();
    app_dbg_map_running = 0U;
    if (app_dbg_map_fail == 0U) app_dbg_map_stage = 9U;
    for (;;)
    {
        osDelay(1000);
    }
#endif
}

void APP_NavTask(void *argument)
{
    char buf0[48];
    char buf1[48];
    char qr_show[32];   /* 任务码显示缓冲 */
    uint8_t qr_valid = 0U;
    float scan_vx = 0.0f, scan_vy = 0.0f;   /* 低速扫描速度 mm/s（纯平移，无自转） */
    uint16_t scan_left_ms = 0U;             /* 剩余移动时间 ms */
    uint8_t  scan_was_moving = 0U;          /* 本次扫码过程中是否移动过 */
    uint32_t tick_ms = 200U;                /* 本拍周期（标定模式 20ms，正常 200ms） */
    char last_buf0[48] = "";                /* 上次发给屏的内容，相同就不重发 */
    char last_buf1[48] = "";
    (void)argument;

    /* 淘晶驰屏上电初始化比 MCU 慢，太早发的指令会被直接丢掉。 */
    osDelay(300);

    /* 屏幕工程里 t0/t1 的「文本最大长度」(txt_maxl) 被设成了很小的值，
       字符串会被截断，这里开机把两个控件的上限放到 40 字符。 */
    (void)BSP_SCREEN_SendCmd("page0.t0.txt_maxl=40");
    (void)BSP_SCREEN_SendCmd("page0.t1.txt_maxl=40");

    for (;;)
    {
        /* 连抓期间由 MapTask 消费视觉帧，包括夹紧后的持料确认。 */
        if (!app_grab_vision_owned) BSP_VISION_Poll();

        /* 手眼标定服务：等三轴到位后回 REPORT（没开标定模式时是空操作）。
           放在这里是因为视觉串口只有 NavTask 在读，回包也必须是同一上下文。 */
        if (BSP_HECAL_IsActive()) BSP_HECAL_Tick();

        /* ---- 扫到码：立即停车，任务码已拿到，直接进入下一个任务 ----
           不再回到扫码起点等待：扫到就停，车保持在当前位置，
           MapTask 随即推进到下一个任务点。 */
        if (vision_qr_new)
        {
            vision_qr_new = 0;
            app_dbg_qr_cnt++;
            /* 锁存任务码到显示缓冲：4组三位数 452+321+254+312 */
            snprintf(qr_show, sizeof(qr_show), "%d%d%d+%d%d%d+%d%d%d+%d%d%d",
                     vision_qr[0],  vision_qr[1],  vision_qr[2],
                     vision_qr[3],  vision_qr[4],  vision_qr[5],
                     vision_qr[6],  vision_qr[7],  vision_qr[8],
                     vision_qr[9],  vision_qr[10], vision_qr[11]);
            qr_valid = 1U;

            /* 立刻停止扫描移动，不回原位，直接往下走下一个任务 */
            scan_left_ms = 0U;
            vision_scan_new = 0U;
            scan_was_moving = 0U;
            if (!app_grab_vision_owned) Motor_Stop();
            if (app_dbg_map_running == 2U)
            {
                app_dbg_map_running = (app_dbg_qr_waiting) ? 1U : 0U;
            }
        }

        /* ---- 复位指令（MaixCAM 主动要求回起点）---- */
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
        if (!app_grab_vision_owned && !app_stage4_chassis_parked && scan_left_ms > 0U)
        {
            /* 每拍发低速指令（纯平移），移动期间 NavTask 继续轮询 vision，边走边扫 */
            base_control(scan_vx, scan_vy, 0.0f);
            if (scan_left_ms >= tick_ms) scan_left_ms = (uint16_t)(scan_left_ms - tick_ms);
            else scan_left_ms = 0U;
            if (scan_left_ms == 0U)
            {
                Motor_Stop();                    /* 时间到停车 */
                app_dbg_map_running = (app_dbg_qr_waiting) ? 1U : 0U;
            }
        }

        /* 屏幕显示：
             · 手动测量：显示塔吊三轴编码器角度（D=底座, S=升降, Q=前后）
             · 标定模式：显示 HECAL + 最近一次下发的三轴目标角度
             · 正常模式：只显示任务码 */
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
#if S4_ACTIVE_RECOVERY
        else if (app_dbg_tower_home != 1U && app_dbg_stage4_home_warning)
        {
            if (app_dbg_stage4_home_warning == 7U)
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"HOME TX FAIL\"");
            else
                snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"WAIT HOME %03u\"",
                         (unsigned)(app_dbg_stage4_home_rechecks % 1000U));
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WARN:%u\"",
                     (unsigned)app_dbg_stage4_home_warning);
        }
        else if (app_dbg_map_stage == 1U && app_dbg_stage4_warning)
        {
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"WAIT %s %03u\"",
                     app_dbg_pose_stage == 1U ? "DRIVE" : "OPS/YAW",
                     (unsigned)(app_dbg_stage4_rechecks % 1000U));
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WARN:%u\"",
                     (unsigned)app_dbg_stage4_warning);
        }
#endif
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
        else if (app_dbg_map_phase == 3U)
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
                                 !rtf_stage3_camera_ready ? "S3 WAIT CAM" :
                                 rtf_vision_wait_state == 5U ? "S3 WAIT OPS" :
                                 rtf_stage3_pose_correcting ? "S3 POSE" :
                                 rtf_stage3_search_active == 3U ? "S3 RETURN LOST" :
                                 rtf_stage3_search_active == 4U ? "S3 WAIT HOME" :
                                 rtf_grab_stage == 7U ? "S3 PRE" :
                                 rtf_grab_stage == 1U ? "S3 DROP" :
                                 rtf_grab_stage == 6U ? "S3 GRAB" : "S3 TRACK";
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"%s\"", status);
            if (app_dbg_map_stage == 89U)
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
        else if ((app_dbg_map_phase == 4U || app_dbg_map_phase == 5U) &&
                 app_dbg_stage4_step > 0U && app_dbg_stage4_step < 5U)
        {
            static const char *const prep_status[] = {"", "STOW", "POSE", "FIND R2", "ALIGN R2"};
            const uint8_t step = app_dbg_stage4_step;
            const uint8_t fault = app_dbg_stage4_fault;
            snprintf(buf0, sizeof(buf0), "page0.t0.txt=\"P%u %s\"",
                     (unsigned)app_dbg_map_phase, prep_status[step <= 4U ? step : 0U]);
#if S4_ACTIVE_RECOVERY
            if (fault)
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"WAIT %03u WARN:%u\"",
                         (unsigned)((app_dbg_stage4_rechecks + app_dbg_transfer_rechecks) % 1000U),
                         (unsigned)fault);
            else if (step == 2U && app_dbg_stage4_line_count >= 2U)
            {
                const int angle = app_dbg_stage4_line_tenths;
                const unsigned magnitude = (unsigned)(angle < 0 ? -angle : angle);
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"LINE:%c%u.%u N:%u\"",
                         angle < 0 ? '-' : '+', magnitude/10U, magnitude%10U,
                         (unsigned)app_dbg_stage4_line_count);
            }
            else
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"STEP %u\"", (unsigned)step);
#else
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"%s %u\"", fault ? "ERR" : "STEP",
                     (unsigned)(fault ? fault : step));
#endif
        }
#if APP_STAGE4_TEST && APP_STAGE4_TRANSFER_ENABLE
        else if (app_stage4_chassis_parked)
        {
            const uint32_t stage = app_dbg_map_stage;
            const uint8_t step = app_dbg_transfer_step;
            const uint8_t waiting = app_dbg_transfer_wait;
            const unsigned axis = app_dbg_transfer_warning_axis;
            unsigned code = app_dbg_transfer_warning;
            const char *status = stage == 9U ? "DONE" :
                                 step == 1U ? (app_dbg_transfer_pick_fallback == 5U ? "PICK TIME" :
                                               app_dbg_transfer_pick_fallback == 3U ? "PICK NOM" :
                                               app_dbg_transfer_pick_fallback ? "PICK HIST" : "PICK") :
                                 step == 2U ? "PLACE" :
                                 step == 4U ? "RETURN" : step == 5U ? "RETRIEVE" :
                                 step == 6U ? "TRAY" : step == 7U ? "PICK ALIGN" : "TRANSFER";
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
#if S4_ACTIVE_RECOVERY
            if (!code && !waiting)
                code = app_dbg_stage4_warning ? app_dbg_stage4_warning : app_dbg_stage4_home_warning;
#endif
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
            else
                snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"N:%u/3\"", n);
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

        /* 标定模式要快速响应"到位回报"，正常模式保持原来的 200ms 节奏 */
        tick_ms = BSP_HECAL_IsActive() ? 20U : 200U;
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

    tower_lite_init();
#if !APP_GRAB_DRY_RUN
    BSP_CLAW_Init();
    tower_arm_init();
#endif
    /* Reissue the tray home position even if PWM was already initialized. */
    while (!servo_tray_index(0U))
    {
        app_dbg_tower_home = 2U;
#if S4_ACTIVE_RECOVERY
        ++app_dbg_stage4_home_rechecks;
        app_dbg_stage4_home_warning = 10U;
        osDelay(150U);
#else
        for (;;) { osDelay(1000U); }
#endif
    }
    osDelay(1000);

#if !APP_HE_CAL_MODE
    {
#if S4_ACTIVE_RECOVERY
        /* 省赛上电只触发回零。MapTask 的起跑延时留给两轴完成动作。 */
        app_dbg_tower_ack = tower_lite_home_submit();
        if (!app_dbg_tower_ack)
        {
            app_dbg_tower_home = 2U;
            app_dbg_stage4_home_warning = 7U;
            for (;;) { osDelay(1000U); }
        }
#else
        uint8_t ack = tower_lite_home();
        app_dbg_tower_ack = ack;
        if (!tower_lite_wait_home(6000U))
        {
            app_dbg_tower_home = 2U;
            for (;;) { osDelay(1000U); }
        }
#endif

#if S4_ACTIVE_RECOVERY
        while (!APP_GRAB_DRY_RUN && !claw_try_open())
        {
            app_dbg_tower_home = 2U;
            ++app_dbg_stage4_home_rechecks;
            app_dbg_stage4_home_warning = 6U;
            osDelay(150U);
        }
        app_dbg_stage4_home_warning = 0U;
#else
        if (!APP_GRAB_DRY_RUN) claw_set_jiao();
#endif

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
#endif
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
}
