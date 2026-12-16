#ifndef __TOWER_LITE_H
#define __TOWER_LITE_H

#include <stdint.h>

/* 精简版塔吊控制：只保留 回零 + 底座调转
   基于原工程 zhuan_pan.c / X_V2_TLL.c，通过 USART3(921600) 控制步进驱动器。 */

/* 上电使能三轴电机 */
void tower_lite_init(void);
void tower_lift_set_enabled(uint8_t enabled);
/* 回零：返回1=两轴都接受命令（不等待动作完成） */
uint8_t tower_lite_home(void);
/* 等待回零完成：轮询0x3B回零状态标志，返回1=两轴回零完成，0=超时 */
uint8_t tower_lite_wait_home(uint32_t timeout_ms);
/* 底座转到指定角度(度，电机轴角度，带符号)，非阻塞 */
void tower_lite_turn(float angle_deg);

/* ===== 前后伸缩轴（爪子伸出/收回）=====
   角度约定：0=前伸到头(极限)，数增大=收缩。见 X_V2_TLL 位置模式。
   空闲/转场时用 tower_qianhou_stow() 缩到最里面；
   接近夹取点才用 tower_qianhou_extend() 伸出。 */
#define TL_BASE_HOME_DEG        0.0f
#define TL_QIANHOU_HOME_DEG     0.0f
#define TL_QIANHOU_STOW_DEG   320.0f   /* 收缩到底 */
#define TL_QIANHOU_WORK_DEG   220.0f   /* 伸出/工作位 */

/* 前后轴转到指定角度(度)，非阻塞 */
void tower_qianhou_move(float angle_deg);
void tower_qianhou_stop(void);
/* 缩到最里面（空闲姿态） */
void tower_qianhou_stow(void);
/* 伸到工作位（夹取/识别姿态） */
void tower_qianhou_extend(void);

/* 塔吊急停 */
void tower_lite_stop(void);
/* 读底座当前位置(度)，失败返回 0/非有限 */
float tower_lite_read_angle(void);

/* ===== 升降轴 + 三轴同步（照搬原工程 zhuan_pan.c 的角度与协议） =====
   原工程关键姿态（角度数值直接沿用）：
     抓料下降   tower_dizuo_tongshi(-140, 760, 220)  底座-140 升降760 前后220
     放料抬升   tower_dizuo_tongshi(  20, 220, 345)  底座 20 升降220 前后345
     识别姿态   tower_dizuo_sheng(-146, 0, 220, ...)  底座-146 升降0 前后220
   注：底座角度 0~270 表示转位，升降 0~760 表示高度，前后 0~345 表示伸缩。 */

/* 升降轴转到指定角度（0=零位，760=抓料高度），非阻塞 */
/* Encoder coordinate with the upper reset position defined as zero. */
#define TL_PICK_BASE_DEG  162.0f
#define TL_PICK_LIFT_DEG  461.5f
#define TL_PICK_PUSH_DEG  320.0f
#define TL_MOVING_GRASP_LIMIT_DEG (-335.0f)
#define TL_FIXED_GRASP_TARGET_DEG (-820.6f)  /* 原料区动态抓取最终升降轴角度 */
#define TL_PLACE_BASE_DEG (-410.0f)
#define TL_PLACE_PUSH_DEG (-315.0f)
#define TL_PLACE_LIFT_DEG (-412.0f)
int32_t tower_qianhou_read_position(void);
uint8_t tower_qianhou_wait_position(float angle_deg, uint32_t timeout_ms);
uint8_t tower_grasp_drop_begin(void);
uint8_t tower_grasp_pre_lower_begin(float angle_deg);
uint8_t tower_grasp_update_lower(float angle_deg);
int8_t tower_grasp_lift_poll(void); /* -1 failed, 0 moving, 1 arrived */
void tower_grasp_lift_stop(void);
uint8_t tower_grasp_recover_to_top(void);
/* Move to the lift angle shown on the manual measurement screen. */
uint8_t tower_lift_move_calibrated(float degrees);
uint8_t tower_test_fixed_grasp_drop(void);
uint8_t tower_test_return_to_top(void);
uint8_t tower_place_turn_and_retract(void);
uint8_t tower_place_lower(void);
uint8_t tower_place_return_to_zero(void);
void tower_sheng_move(float sheng_deg);

/* 三轴同时动作（底座/升降/前后），非阻塞，不等待 */
void tower_dizuo_tongshi(float zhuan, float sheng, float hou);

/* 等三轴到位（返回1=到位，0=超时） */
uint8_t tower_wait_all(uint32_t timeout_ms);

/* 等待升降轴到位 */
uint8_t tower_wait_sheng(uint32_t timeout_ms);

/* 仿真模式：1=塔吊不真动、等待立即成功（车不上电时台架联调用） */
 extern volatile uint8_t tower_sim_mode;

#endif
