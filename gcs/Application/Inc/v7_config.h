#ifndef V7_CONFIG_H
#define V7_CONFIG_H
#include <stdint.h>

/* 0 正常运行。1 仅手推标定 OPS，四轮失能，不创建跑图和塔吊任务。 */
#ifndef V7_OPS_CALIBRATION
#define V7_OPS_CALIBRATION 0
#endif
#if V7_OPS_CALIBRATION != 0 && V7_OPS_CALIBRATION != 1
#error Invalid V7_OPS_CALIBRATION
#endif

/* Shared motion limits for the driver and route time estimates. */
#define V7_WHEEL_MM      251.327408f
#define V7_TRANSIT_RPM   260.f
#define V7_SLOW_RPM      100.f
#define V7_RAMP_RPM_S    320.f
#define V7_LOCAL_RAMP     320.f
#define V7_TURN_RAD_S    3.0f
#define V7_SLOW_RAD_S    1.25f
#define V7_SETTLE_MS     40U
#define V7_WORK_SETTLE_MS 70U

/* Transit feedback in mm, s, rad. Start with bounded corrections. */
#define V7_TRACK_KP      4.5f
#define V7_TRACK_KI      3.0f
#define V7_TRACK_MAX   110.f
#define V7_YAW_KP        6.f
#define V7_YAW_KD         .22f
#define V7_YAW_MAX        .45f


/* 只改这里两个编号。-1 表示不放。按 RadarViewer 蛇形编号，不能填写 25。
   地图上方 +Y，向右 +X
   24   15   14原料   05   04起点
   23   16禁 13       06禁 03
   22存 17   12       07   02																						扫码
   21   18禁 11       08禁 01
   20   19   10加工   09   00
   默认按通行中心模拟柱心。整个分区封锁，同时检查相邻路径净空。 */
#define V7_OBSTACLE_ZONE_A (-1)
#define V7_OBSTACLE_ZONE_B (-1)

/* 1 按 OPS 定位点规划，不扩张车身。0 保留原扫掠对照。仅出入库可斜移。 */
#ifndef V7_CENTER_ONLY
#define V7_CENTER_ONLY 1
#endif

/* OPS mm. Keep each approach lane on the transverse coordinate of its
   calibrated station. Change the heading in quarter turns (0..3).
   Recheck turn clearance and bay geometry after a calibration change. */
#define V7_SCAN_X    960.f
#define V7_SCAN_Y    (-30.f)
#define V7_SCAN_H      1
#define V7_RAW_X     0.f
#define V7_RAW_Y     900.f
#define V7_RAW_H       2
#define V7_PROC_X     10.f
#define V7_PROC_Y   (-820.f)
#define V7_PROC_H      0
#define V7_STORE_X  (-820.f)
#define V7_STORE_Y    48.f
#define V7_STORE_H     3

/* Independent serial channels. "1" and "2" below identify mounts, not IDs.
   Require a Zone 1 calibration at the same initial car pose for each module.
   2: temporary record from GCS_Nav/records/front.json; confirm via HELLO.
   1: no measured calibration yet. Keep disabled for map fusion until measured. */
#define V7_R1_CALIBRATED 0
#define V7_R1_U 0
#define V7_R1_V 0
#define V7_R1_Q6 0
#define V7_R2_CALIBRATED 1
#define V7_R2_U 185
#define V7_R2_V 2132
#define V7_R2_Q6 12980
/* 0 执行三至八阶段的两批抓放，1 只做工位校准。 */
#define V7_SKIP_MATERIAL 0
#define V7_ROUTE_QR      1
/* 夹放使能与离站方式分开。沿用校准后的实测位姿，逐段规划。 */
#define V7_LIVE_DEPARTURE 1

/* 每个轴单独设置转速（rpm）和驱动器加速度档位。同组同轴共用一行。
   回零、开局收臂、进站展开和跑图速度仍用各自的参数。 */
typedef struct { uint16_t rpm; uint8_t acceleration; } v7_axis_profile_t;
typedef struct { v7_axis_profile_t rotate, push, lift; } v7_tower_profile_t;

/* A 组。原料区夹后抬升、回盘、空爪返回，以及粗加工和暂存区搬运。 */
#define V7_TRANSFER_ROTATE  { .rpm = 108U, .acceleration = 100U }  /* 1 号旋转 */
#define V7_TRANSFER_PUSH    { .rpm = 108U, .acceleration = 100U }  /* 3 号平推 */
#define V7_TRANSFER_LIFT    { .rpm = 108U, .acceleration = 100U }  /* 2 号升降 */
/* 原料区夹住后底盘回位，按轮速 rpm、rpm/s 调节。 */
#define V7_TRANSFER_BACK_RPM    120.0f
#define V7_TRANSFER_BACK_RPM_S  360.0f

/* 3 号平推轴，电机角度向收回方向增大。开机回零仍以机械 0° 为基准。
   原料区前伸至工作下限，在前端容差内仍需前伸时由底盘补偿。 */
#define V7_PUSH_WORK_MIN_DEG     20.0f
#define V7_PUSH_FRONT_TOL_DEG    15.0f
/* 角度验收统一计入半个编码器计数，35° 对应的最近读数为 6372。 */
#define V7_PUSH_FRONT_WINDOW_DEG (V7_PUSH_FRONT_TOL_DEG + 180.0f / 65536.0f)

/* B 组。三、六阶段视觉跟踪和下爪。现有跟踪过程不转动塔吊底座。 */
#define V7_PICK_ROTATE      { .rpm = 150U, .acceleration = 200U }  /* 1 号旋转，预留 */
#define V7_PICK_PUSH        { .rpm = 150U, .acceleration = 200U }  /* 3 号平推 */
#define V7_PICK_LIFT        { .rpm = 150U, .acceleration = 200U }  /* 2 号升降 */
/* 视觉跟踪时的底盘限速和两个方向共用的软件加减速度。 */
#define V7_PICK_FORWARD_MM_S     46.0f
#define V7_PICK_LATERAL_MM_S    165.0f
#define V7_PICK_ACCEL_MM_S2     600.0f
#define V7_PICK_SEARCH_MM_S     100.0f  /* 丢目标时回搜索起点 */

/* 组合时按轴名对应，调试只需要改上面的六行。 */
#define V7_TRANSFER_TOWER { .rotate = V7_TRANSFER_ROTATE, .push = V7_TRANSFER_PUSH, .lift = V7_TRANSFER_LIFT }
#define V7_PICK_TOWER     { .rotate = V7_PICK_ROTATE, .push = V7_PICK_PUSH, .lift = V7_PICK_LIFT }

/* 仅在每次离站规划前等新点云。首次包含 USB 枚举。单位 ms。 */
#define V7_USB_FIRST_PLAN_MS 1800U
#define V7_USB_NEXT_PLAN_MS   900U

#ifndef V7_USB_RADAR_BENCH
#define V7_USB_RADAR_BENCH 0
#endif
#ifndef V7_RADAR_BENCH
#define V7_RADAR_BENCH 0
#endif
#if V7_OBSTACLE_ZONE_A < -1 || V7_OBSTACLE_ZONE_A > 24 || V7_OBSTACLE_ZONE_B < -1 || V7_OBSTACLE_ZONE_B > 24
#error Invalid V7 obstacle zone
#endif
#endif
