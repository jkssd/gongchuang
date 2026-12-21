#ifndef V7_CONFIG_H
#define V7_CONFIG_H

/* 只改这里两个编号。-1 表示不放。按 RadarViewer 蛇形编号，不能填写 25。
   地图上方 +Y，向右 +X
   24   15   14原料   05   04起点
   23   16禁 13       06禁 03
   22存 17   12       07   02扫码
   21   18禁 11       08禁 01
   20   19   10加工   09   00
   默认按通行中心模拟柱心。整个分区封锁，同时检查相邻路径净空。 */
#define V7_OBSTACLE_ZONE_A 11
#define V7_OBSTACLE_ZONE_B 17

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
