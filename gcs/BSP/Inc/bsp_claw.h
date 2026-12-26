#ifndef __BSP_CLAW_H
#define __BSP_CLAW_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================
   夹爪与车盘控制（照搬原工程 servo.c / bus_servo.c）

   · 车盘舵机：TIM1_CH1 PWM，角度 0~270°
   · 夹爪总线舵机：幻尔总线（USART6, 115200），角度 0~240°

   ★ USART6 说明：
     PC6=USART6_TX，PC7=USART6_RX，115200 8N1，接收由 CLAW_USART6_TX_ONLY 控制。

   ★ 与 bus_servo.c / servo.c 的关系：
     低层协议与 PWM 实现放在 BSP/Src/chassis/bus_servo.c 与 servo.c
     （从原工程完整移植）。本文件只做薄封装 + 夹爪开合，
     避免同一份总线舵机协议在工程里存在两份实现。

   ★ 与 tower_arm.c 的关系：
     本文件是【低层】：单条指令级（转槽、张爪、合爪…）。
     tower_arm.c 是【高层】：抓料/放料/预摆等成段动作。
     两层各自的名字互不重叠（高层用 tower_arm_ 前缀）。
   ============================================================ */

#include "bus_servo.h"   /* bus_servo_move / bus_servo_move_angle / bus_servo_load */

/* 初始化：夹爪总线舵机上力矩 + 车盘舵机 PWM(TIM1) */
void BSP_CLAW_Init(void);

/* 车盘转到指定槽位（1~3）。
   角度沿用原工程 tower_task.c 的 car_zhuan_pan 角度表：
       槽1 = 5°，槽2 = 124°，槽3 = 239°
   其它值（含 0）不做动作。 */
void car_zhuan_pan(int32_t slot);

/* 动作按 bus_servo.h 的两个原始位置下发。角度仅供反馈及旧接口使用。 */
#define CLAW_ANGLE_OPEN      (CLAW_OPEN_POS * 0.24f)
#define CLAW_ANGLE_CLOSE     (CLAW_CLOSE_POS * 0.24f)
#define CLAW_ANGLE_RELEASE   CLAW_ANGLE_OPEN
#define CLAW_ANGLE_JIAO      CLAW_ANGLE_OPEN
#define CLAW_ANGLE_IDENTIFY  CLAW_ANGLE_OPEN

/* 张爪、校准大张和预张按宏选择动作时长或位置反馈。发令失败返回 0。 */
uint8_t claw_move_confirmed(uint16_t target, uint16_t duration);
extern volatile uint8_t claw_dbg_open_wait;
extern volatile uint16_t claw_dbg_open_target;
extern volatile int16_t claw_dbg_open_pos;
uint8_t claw_try_open(void);
void claw_wait_release(void);
void claw_release_small(void);
void claw_set_open(void);      /* 张爪 */
extern volatile float claw_dbg_close_angle;
uint8_t claw_start_close(void);
uint8_t claw_send_close(void);
uint8_t claw_close_confirmed(void);
void claw_wait_closed(void);  /* 只发模式等动作时间，回读模式等本次位置确认 */
extern volatile uint8_t claw_dbg_feedback; /* 0 空闲，1 等待，2 达标，3 夹持稳定 */
void claw_set_close(void);     /* 合爪 */
void claw_set_jiao(void);      /* 动态抓取预备角 */
void claw_set_identify(void);  /* 识别姿态 */

#endif /* __BSP_CLAW_H */
