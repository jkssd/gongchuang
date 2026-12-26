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
extern volatile int16_t tower_lite_home_ack[2];  /* [0] 3 号平推，[1] 1 号底座 */
/* 等待回零完成：轮询0x3B回零状态标志，返回1=两轴回零完成，0=超时 */
uint8_t tower_lite_wait_home(uint32_t timeout_ms);
extern volatile uint8_t tower_lite_home_fault;
/* 底座转到指定角度(度，电机轴角度，带符号)，非阻塞 */
void tower_lite_turn(float angle_deg);

/* ===== 前后伸缩轴（爪子伸出/收回）=====
   角度约定：0=前伸到头(极限)，数增大=收缩。见 X_V2_TLL 位置模式。
   空闲/转场时用 tower_qianhou_stow() 缩到最里面；
   接近夹取点才用 tower_qianhou_extend() 伸出。 */
#define TL_BASE_HOME_DEG        0.0f
#define TL_QIANHOU_HOME_DEG     0.0f
#define TL_QIANHOU_STOW_DEG   280.0f   /* 收缩工作上限 */
#define TL_QIANHOU_WORK_DEG   220.0f   /* 伸出/工作位 */
#define TL_AXIS_POSITION_POLL_MS 40U
#define TL_PLANAR_DELAY_MS       800U

/* Fixed wait from the end of a planar/rotation command. */
void tower_planar_wait_delay(uint32_t sent_at);
uint8_t tower_qianhou_move_timed(float angle_deg);

/* 只给开机、转场姿态和独立单轴接口使用。三至八阶段工作调速见 v7_config.h。 */
#define TL_VEL_DIZUO             108U
#define TL_EMPTY_BASE_RPM        120U
#define TL_VEL_QIANHOU           150U
#define TL_VEL_SHENG             300U
#define TL_PLANAR_ACCEL          100U
#define TL_DIZUO_CHILUN          2.5f
#define TL_DIZUO_FEN             2.0f
#define TL_S4_DROP_MOTOR_TOL_DEG 10.0f  /* 旋转电机轴角，非机构角 */
#define TL_DROP_PUSH_TOL_DEG     8.0f
#define TL_LIMIT_RPM(rpm, limit) ((rpm) > (limit) ? (limit) : (rpm))

/* 前后轴转到指定角度(度)，非阻塞 */
void tower_qianhou_move(float angle_deg);
void tower_qianhou_move_profile(float angle_deg, uint16_t rpm);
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
/* 阶段三至五回料盘的底座角只调 TL_TRAY_BASE_MOTOR_DEG（电机轴角，正值）。
   阶段三用负向电机角，四、五阶段按 2.5:1 换算为机构角，转向相同。
   平推和升降也共用下列料盘坐标，与圆环、收臂参数相互独立。 */
#define TL_TRAY_BASE_MOTOR_DEG  410.0f
#define TL_TRAY_PUSH_DEG        299.5f
#define TL_TRAY_LIFT_DEG        510.0f
uint8_t tower_home_feedback_ok(void);
/* 原料区跟踪与工位搬运各用自己的平推参数。 */
uint8_t tower_transfer_push_position(float angle_deg);
uint8_t tower_track_push_position(float angle_deg);
#define TL_MOVING_GRASP_LIMIT_DEG (-500.0f) /* 预下降最深位置，最终夹取另用标定角。 */
#define TL_FIXED_GRASP_TARGET_DEG (-820.6f)  /* 原料区动态抓取最终升降轴角度 */
int32_t tower_qianhou_read_position(void);
uint8_t tower_qianhou_wait_position(float angle_deg, uint32_t timeout_ms);
uint8_t tower_grasp_drop_begin(void);
uint8_t tower_grasp_pre_lower_begin(float angle_deg);
uint8_t tower_grasp_pre_lower_update(float angle_deg);
uint8_t tower_grasp_update_lower(float angle_deg);
int8_t tower_grasp_lift_poll(void); /* -1 failed, 0 moving, 1 arrived */
int8_t tower_grasp_final_lift_poll(void);
void tower_grasp_lift_stop(void);
uint8_t tower_grasp_recover_to_top(void);
/* Permit simultaneous base/push travel only in the last 100 motor
   degrees of a loaded ascent. No delay-based clearance estimate. */
#define TL_HELD_TURN_COUNTS ((100L * 65536L) / 360L)
uint8_t tower_grasp_raise_held(void);
/* Move to the lift angle shown on the manual measurement screen. */
uint8_t tower_lift_move_calibrated(float degrees);
/* Service a caller while waiting for the calibrated lift to settle. */
uint8_t tower_lift_move_calibrated_with_poll(float degrees, uint16_t rpm,
                                            void (*poll)(int32_t position, void *context),
                                            void *context);
/* Optional position reader for the fixed-angle transfer. Calls on both
   sides of a lift command share the same recovery and warning policy. */
typedef int32_t (*tower_position_reader_t)(uint8_t addr, uint32_t last_feedback);
uint8_t tower_lift_move_monitored(float degrees, uint16_t rpm,
                                  void (*poll)(int32_t, void *), void *context,
                                  tower_position_reader_t read_position);
extern volatile uint8_t tower_lift_fault;
/* E82 display only. Never used to decide whether to move or retry. */
extern volatile uint8_t tower_grasp_read_fault;
uint8_t tower_test_fixed_grasp_drop(void);
uint8_t tower_test_return_to_top(void);
extern volatile uint8_t tower_place_turn_state;
uint8_t tower_travel_pose(uint8_t tray);
uint8_t tower_confirm_tray_pose(void);
uint8_t tower_place_turn_and_retract(void);
uint8_t tower_place_lower(void);
/* 1..3 preselect the next tray slot after lifting. Zero keeps this slot. */
uint8_t tower_place_return_to_zero(uint8_t next_ring);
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
