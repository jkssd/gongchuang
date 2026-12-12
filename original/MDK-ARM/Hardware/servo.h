#ifndef __SERVO_H
#define __SERVO_H

#include "tim.h"

void di_zuo_TTL_send(void);

void di_zuo_servo(uint8_t id, float angle, uint16_t ms);

void hx_ting(uint8_t id);

float hx_du_pos(uint8_t id);

//控制车上转盘
void servo_zhuan_pan(int32_t angle);

//控制爪子开合
void servo_zhua_zi(int32_t angle) ;

//总的舵机，到位减速
void di_zuo_acc(uint8_t id, float angle, uint16_t ms);

//多段梯形加减速：起步慢→中段快→收尾慢贴（8段速度斜坡）
void di_zuo_smooth(uint8_t id, float angle, uint16_t ms);

#endif
