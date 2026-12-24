#ifndef __BSP_WHEEL_ODOM_H
#define __BSP_WHEEL_ODOM_H

#include <stdint.h>

/* ===== 四轮编码器里程（麦轮逆解，只读） =====
   X42S 失能后仍跟踪编码器：电机不使能、不锁位时，四个轮子就是四个
   "自由滚动 + 自带编码器"的里程轮，承重大、不易打滑，作为 OPS 测量轮之外的
   第二条独立里程。

   本模块只读：不下发运动指令、不改 ops.c 解算逻辑。

   可靠性：四台驱动器共用一个 UART5，实测会有约 1% 的帧错位。
   单次读一帧无法分辨"坏帧"和"真实大位移"，所以每次采样都连读两帧，
   只有两帧差值在物理可能范围内才采纳；坏帧丢弃且不污染参考点。 */

/* 阻塞轮询一轮（四台驱动器各读一对帧），约 4x4ms；只允许单任务调用 */
void BSP_WHEEL_ODOM_Poll(void);

/* ===== 原始计数 ===== */
extern volatile int32_t  bsp_wheel_count[4];  /* 上电以来累计计数（已处理16位回绕） */
extern volatile uint16_t bsp_wheel_raw[4];    /* 最近一次采纳的 16 位原始值 */
extern volatile uint8_t  bsp_wheel_ok[4];     /* 1=本拍读到 */
extern volatile uint32_t bsp_wheel_ok_cnt;    /* 累计成功次数 */
extern volatile uint32_t bsp_wheel_fail_cnt;  /* 累计失败次数 */
extern volatile uint32_t bsp_wheel_bad[4];    /* 坏帧（两次读不一致）次数 */
extern volatile uint32_t bsp_poll_round;      /* 已完成轮询轮次 */

/* ===== 麦轮逆解输出（车体系） =====
   地址沿用原工程 motor_addr = {2,1,3,4}（左前/右前/左后/右后）。 */
extern volatile float bsp_odom_vx;            /* 前向速度 mm/s */
extern volatile float bsp_odom_vy;            /* 左向速度 mm/s */
extern volatile float bsp_odom_wr;            /* 轮速反解角速度 rad/s（可与陀螺对比做打滑判据） */
extern volatile float bsp_odom_mm_q;          /* 上电以来车体系前向累计位移 mm */
extern volatile float bsp_odom_mm_c;          /* 车体系侧向累计位移 mm */
extern volatile float bsp_wheel_mm_total[4];  /* 各轮累计位移 mm：直推后四个都应为正 */

/* 尺度（本车实测）：51200 计数/轮一圈，251 计数/mm，轮径约 65mm */

#endif /* __BSP_WHEEL_ODOM_H */
