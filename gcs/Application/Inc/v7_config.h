#ifndef V7_CONFIG_H
#define V7_CONFIG_H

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
#define V7_RAW_Y     875.f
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

/* 工位调速。每行分别填写电机转速（rpm）和驱动器加速度档位（0~255）。
   档位 0 表示直接启动。回零、开局收臂、转场姿态和跑图速度独立。 */
#include <stdint.h>
typedef struct { uint16_t rpm; uint8_t acceleration; } v7_tower_profile_t;

/* A 组。夹住后抬升、回料盘、放料、空爪回物料位及四五七八阶段搬运。
   底座旋转、平推、升降三轴共用同一对参数。 */
#define V7_TRANSFER_TOWER  { .rpm = 108U, .acceleration = 100U }
/* 原料区夹住后底盘回位，按轮速 rpm、rpm/s 调节。 */
#define V7_TRANSFER_BACK_RPM    120.0f
#define V7_TRANSFER_BACK_RPM_S  360.0f

/* B 组。三、六阶段视觉跟踪平推、预下爪、最终下爪。 */
#define V7_PICK_TOWER      { .rpm = 150U, .acceleration = 200U }
/* 视觉跟踪时的底盘限速和两个方向共用的软件加减速度。 */
#define V7_PICK_FORWARD_MM_S     46.0f
#define V7_PICK_LATERAL_MM_S    165.0f
#define V7_PICK_ACCEL_MM_S2     600.0f
#define V7_PICK_SEARCH_MM_S     100.0f  /* 丢目标时回搜索起点 */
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
