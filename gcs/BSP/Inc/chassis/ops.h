#ifndef __OPS_H
#define __OPS_H
#include <stdint.h>

/* ===== 测量轮平面定位（正交双全向轮+陀螺仪航向，SE(2)增量积分） =====
   场地中心原点，X向右、Y向上；车头0度向右，90度向上，左转为正。
   必须同时接入 Base_motor.c 的 ops_yaw_update()，不能只替换ops.c。
   init/reset/update只能在主循环或运动函数调用，不可在中断调用。 */
extern volatile float ops_x, ops_y;           // 定位坐标mm
extern volatile float ops_jiao;               // 场地系航向rad（yaw_rel喂ops_yaw_update时刷新）

#define OPS_POSE_MAX_GAP_MS     100U /* 运动时丢失航向的判定阈值 */

void ops_pos_init(float x, float y);          /* 上电启动，只调一次；重锚用ops_pos_reset */
void ops_pos_reset(float x, float y);         /* 到已知坐标站点时重锚 */
void ops_pos_tick(void);                      /* TIM7每1ms：读计数攒增量 */
void ops_map_shift(float dx,float dy,float da);
uint8_t ops_yaw_update(float xin_jiao);       /* 1=接受本帧，禁止中断调用 */

/* 标定辅助：自 ops_pos_init 起累计的前轮/侧轮原始计数（已处理16位回绕）。
   推车一段已知距离后读取，用来算 OPS_CNT_Q / OPS_CNT_C：
     OPS_CNT_Q = |q_count| / 推车距离mm
     OPS_CNT_C = |c_count| / 推车距离mm */
void ops_get_cal_counts(int32_t *q, int32_t *c);
void ops_reset_cal_counts(void);
void ops_get_body_distance(float *forward_mm, float *left_mm);              /* 清零标定计数 */

/* OPS 是否已初始化（编码器已启动、TIM7 已在 1ms 采样） */
uint8_t ops_is_ready(void);
uint8_t ops_pose_fresh(void);
uint32_t ops_discontinuities(void);
#endif
