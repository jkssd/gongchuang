#ifndef __BASEMOTOR_H
#define __BASEMOTOR_H

#include "X_V2.h"
#include <stdbool.h>
#include <stdint.h>

static const uint8_t drive_acc = 0;   // 默认驱动器加速度档位

//横移方向系数（镜像底盘翻-1）
#define STRAFE_DIR_K   (+1.0f)

#define soft_stop_acc  4       // 软停斜坡加速度1-255：越小滑停越柔（4≈滑2mm）

extern const uint8_t motor_addr[4]; // FL、FR、RL、RR地址，测试与正式控制共用

extern uint8_t v6_slow_route, v61_transit;
extern float v7_track_offset;
enum { NAV_OK, NAV_GYRO, NAV_STALE, NAV_NO_PROGRESS, NAV_TIMEOUT, NAV_GAP, NAV_INVALID };
extern volatile uint8_t v613_nav_reason;
uint8_t Motor_Enable(void);      // 四轮使能：先清旧运动命令；1=全部发送成功，0=失败并停车
uint8_t Motor_Release(void);     // 四轮失能：电机轴自由转动（标定 OPS 用）；1=成功
void    Motor_Stop(void);        // 四轮立即刹车（0xFE）
void    Motor_SoftStop(void);    // 4轮软停：发0速+soft_stop_acc斜坡滑停（不甩头）

/* ===== 陀螺仪闭环（上电先 yaw_init() 采基准再用） ===== */
void    yaw_init(void);          // 上电静置后调一次：采20次平均当基准
uint8_t is_yaw_ready(void);      // 1=航向基准已建立，可用于导航/定位
float   get_yaw_rel(void);       // 相对原跑图车头的角度（左转正，-180~180），双雷达扫转后归零
// 主循环定位服务：共用5ms航向读取限频，禁止从中断调用；延时按实际经过时间计时。
void    base_pose_poll(void);
void    base_pose_delay(uint32_t ms); // 运动/停稳等待期间持续解算；yaw_init完成前退回普通HAL_Delay
// 实测角速度：左转正，rad/s；返回1=有效，0=不可用（输出置0），仅主循环调用。
uint8_t get_yaw_rate(float *rate_rad_s);
#define YAW_RATE_SIGN       (+1.0f) // 应与Yaw增加方向一致；实车手动左转验证
#define YAW_RATE_FILTER_MS  0U      // 不叠加软件低通，直接使用传感器输出角速度；保留零偏修正，不滤波角度P
#define YAW_RATE_STALE_MS  100U     // 超过此时间没有成功读取，停用角速度D
// 原地转到场地绝对角度：一个角度PD环，不追XY；1=进入角度范围，0=反馈失效或超时，均已急停。
uint8_t turn_to_head(float head);
void    base_scan_reference(void);      // 静止采样后、首次 OPS 锚定前设置摆放偏角
uint8_t base_scan_turn(float target);   // 原地转到跑图基准，再将相对角归零

void    set_pos(float x, float y, float hdeg);  //车头朝向(0右/90上/180左/270下)
void    base_record_head(float hdeg);          // 只同步车头记账；不重设OPS坐标、不解除定位故障
void    qi_dian(float x, float y, float tou);  // 上电锚定：起始坐标+朝向一次设完（记账+测量轮同步，替代set_pos+ops_pos_init两连调）
float   get_x(void);             // 当前场地 X 坐标（mm）
float   get_y(void);             // 当前场地 Y 坐标（mm）
float   get_head(void);          // 当前记账朝向：0右/90上/180左/270下

// tx/ty为目标坐标（mm），thdeg为绝对朝向（°），大于360时保持当前朝向。
// drift_on 为0时普通导航，为1时同步漂移；原地转向用 turn_to_head。
// zhuan_r 为漂移转向距离（mm），0或超过全程时按全段转向。
// identify_mm 为0时关闭预摆，400表示剩400mm开始识别，4000表示剩400mm展开动态抓取。
uint8_t goto_xy_ops(float tx, float ty, float thdeg, float zhuan_r, uint8_t drift_on, float identify_mm); // 1完成，0失败。

/* 动态抓取回位。 */
// tx/ty为场地坐标mm，head为角度；到位判断和急停与goto_xy_ops一致。
void goto_xy_back(float tx, float ty, float head);
// 非阻塞回位：由base_pose_poll推进；wait返回1完成，0表示故障/取消。
extern volatile uint8_t base_dbg_back_reason;
uint8_t goto_xy_back_start(float tx, float ty, float head);
uint8_t goto_xy_back_wait(void);
uint8_t goto_xy_back_failed(void);

/* 视觉和网格导航共用的车体速度控制。 */
void base_track_control(float vx, float vy); // 跟料已按实际时间限制加减速
void base_control(float vx, float vy, float omega);  // 前向/左向 mm/s + 自转 rad/s

#endif
