#ifndef V7_CONFIG_H
#define V7_CONFIG_H

/* 0 正常运行。1 仅手推标定 OPS，四轮失能，不创建跑图和塔吊任务。 */
#ifndef V7_OPS_CALIBRATION
#define V7_OPS_CALIBRATION 0
#endif
#if V7_OPS_CALIBRATION != 0 && V7_OPS_CALIBRATION != 1
#error Invalid V7_OPS_CALIBRATION
#endif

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
   22存 17   12       07   02扫码
   21   18禁 11       08禁 01
   20   19   10加工   09   00
   默认按通行中心模拟柱心。整个分区封锁，同时检查相邻路径净空。 */
#define V7_OBSTACLE_ZONE_A 12
#define V7_OBSTACLE_ZONE_B 7

/* 1 仅出库首段可斜移，之后正交行驶。0 保留全正交通道对照。两者都检查车身扫掠。 */
#ifndef V7_CENTER_ONLY
#define V7_CENTER_ONLY 1
#endif

/* OPS mm. Keep each approach lane on the transverse coordinate of its
   calibrated station. Change the heading in quarter turns (0..3).
   Recheck turn clearance and bay geometry after a calibration change. */
#define V7_SCAN_X    960.f
#define V7_SCAN_Y      0.f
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
#ifndef V7_RADAR_BENCH
#define V7_RADAR_BENCH 0
#endif
#if V7_OBSTACLE_ZONE_A < -1 || V7_OBSTACLE_ZONE_A > 24 || V7_OBSTACLE_ZONE_B < -1 || V7_OBSTACLE_ZONE_B > 24
#error Invalid V7 obstacle zone
#endif
#endif
