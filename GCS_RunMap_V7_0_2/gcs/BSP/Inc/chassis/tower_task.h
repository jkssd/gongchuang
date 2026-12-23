#ifndef __TOWER_TASK_H
#define __TOWER_TASK_H

#include "zhuan_pan.h"
#include "servo.h"
#include "global_var.h"

void claw_set_identify(void);
/* 前后伸缩轴收回/伸出（只动前后轴，底座与升降不动）。
   空闲时调用 claw_retract() 把爪子缩到最里面；
   接近夹取点时才调用 claw_extend() 伸出到识别/抓取位。 */
#define CLAW_QIANHOU_STOW_DEG    320.0f   /* 收缩到底（数增大=收缩，见ta_qianhou_move） */
#define CLAW_QIANHOU_READY_DEG   280.0f   /* 识别/抓取伸出位 */
void claw_retract(void);   /* 非阻塞：前后轴缩到最里面 */
void claw_extend(void);    /* 非阻塞：前后轴伸到抓取位 */
//控制车上转盘
void car_zhuan_pan(uint16_t count);
void claw_set_jiao(void);
void claw_set_jiao_close(void);
void claw_set_dynamic_close(void); // 动态抓取独立合爪，时间在tower_task.c的DYNAMIC_CLAW_CLOSE_MS修改。
//从原料区转盘抓物料到车上转盘
void car_catch_zhuan_pan(uint8_t count);
void put_zhuan_pan(void);
//爪子开合
void claw_set(uint8_t state);
// 圆环抓放和预摆的最后一个参数 area，0 为粗加工区，1 为暂存区。
void catch_yuan_huan_close(uint8_t count, uint8_t slot, uint8_t area); // 最后一抓：已预摆到count环上空，抓回slot槽后收纳
//识别姿态：open最后严格等待三轴到位（上限2秒）。
void identify_pos(uint8_t state);
void identify_pos_start(void); // 行驶途中全开空爪并启动识别姿态，不等待到位
void put_zhuan_pan_close(void);
// 圆环抓放的等待时间和速度百分比直接写在各动作中。
// 升降、前后轴、底座的速度RPM和加速度档位分别调zhuan_pan.c中的TA_PUT_*（放料）、TA_CATCH_*（抓料）。
// 单轴升降（圆环下探、跨环抬升）调*_SHENG_SINGLE；其它升降动作调*_SHENG。
// 将当前车盘槽的物料放到 count 号圆环，车盘槽须提前选好。
void put_yuan_huan(uint8_t count, uint8_t next, uint8_t area);  // next=下一车盘槽号；0不转车盘
// 从count号圆环抓物料放回车上slot号槽位；机械臂须已预摆到count环上空。
// slot独立于环号，w=下一抓环号(塔吊预摆)，0=不预摆。
// 下一抓为1号环时，先上升、再转底座，随后同步发升降和伸缩；均使用silk=1。
void catch_yuan_huan(uint8_t count, uint8_t slot, uint8_t w, uint8_t area);
void put_yuan_huan_open(uint8_t count, uint16_t w, uint8_t area); // 最后一放后预摆到w环；1号环先升降、再底座、再同步升降和伸缩
// 码垛角度在tower_task.c的stack_yuan_huan中按环号调整，速度沿用放料配置。
// 当前车盘槽须提前选好；count=目标环，next=下一车盘槽，0不转盘。
void stack_yuan_huan(uint8_t count, uint8_t next);
// 追踪物料(视觉速度模式)：车右面面对转盘，dx调整前向速度，dy调整左向速度和机械臂伸缩。
// 底盘：像素偏差乘Kp直接得到车速，小偏差按比例降速；OPS用于围栏和丢料回位。
// 速度增益在tower_task.c的ZHUI_KP_F、ZHUI_KP_L中调整；机械臂继续按实际时间累计伸缩角度。
void zhui_zong_init(float qianhou_start);   // 进追踪前调一次：告诉它前后轴现在的绝对角度(度,>=0)
uint8_t zhui_motion_gate_enabled(void); // 读取tower_task.c第一行总开关：动静判断及放料前等底盘共用。
void zhui_zong_wait_motion(uint8_t enable); // 每批第2、3只启用运动确认；总开关在tower_task.c第一行。
uint8_t zhui_zong_run_lian(uint8_t color, uint32_t timeout_ms); // 首次跟随时非阻塞下降到300，继续对准后抓取；抓完回1
uint8_t zhuazhua(void); // 下降及闭爪前复核新帧居中，失败返回0；抓后使用当前车盘姿态。

#endif
