#ifndef __BSP_CONF_H
#define __BSP_CONF_H

/* 硬件配置集中定义：所有外设句柄、波特率、引脚宏都放这里 */
#include "main.h"
#include "i2c.h"
#include "usart.h"

/* HWT101 (I2C1, 7bit addr 0x50) —— 维特协议 */
#define BSP_IMU_I2C_ADDR        (0x50 << 1)
#define BSP_IMU_REG_ANGLE       0x3D   /* 角度区起始，连读6字节，第4,5字节=Yaw */
#define BSP_IMU_REG_GZ          0x39   /* Z轴角速度起始（0x39~0x3F 共14字节） */
#define BSP_IMU_REG_RRATE       0x03   /* 输出速率寄存器 */
#define BSP_IMU_REG_KEY         0x69   /* 解锁寄存器（写配置前必须先解锁） */
#define BSP_IMU_REG_SAVE        0x00   /* 保存配置寄存器 */
#define BSP_IMU_RATE_200HZ      0x000B /* 官方输出速率配置：200Hz */

/* 淘晶驰串口屏 (USART2, 9600 8N1) */
#define BSP_SCREEN_UART         (&huart2)
#define BSP_SCREEN_TIMEOUT_MS   100U

#endif /* __BSP_CONF_H */
