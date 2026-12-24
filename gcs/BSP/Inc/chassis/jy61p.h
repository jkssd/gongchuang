#ifndef __JYP_H
#define __JYP_H

#include  "i2c.h"

uint8_t HWT101_Init(void);    /* yaw_init之前调用：确认200Hz，返回1=配置核对成功，0=失败 */
float HWT101_ReadYaw(void);   /* HWT101陀螺仪yaw角（I2C1）：±180°，读失败返回999.0 */
/* 返回1=读取成功，0=失败/空指针；失败时不改输出，不用999作角速度哨兵。 */
uint8_t HWT101_ReadGyroZ(float *gyro_z_dps); /* Z轴角速度，单位°/s */
uint8_t HWT101_ReadYawGyro(float *yaw_deg, float *gyro_z_dps); /* 同一次I2C读角度和角速度 */


#endif
