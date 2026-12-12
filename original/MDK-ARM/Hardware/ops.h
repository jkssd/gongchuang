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
uint8_t ops_yaw_update(float xin_jiao);       /* 1=接受本帧，禁止中断调用 */
#endif
