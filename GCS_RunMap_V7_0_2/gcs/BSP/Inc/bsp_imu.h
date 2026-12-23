#ifndef __BSP_IMU_H
#define __BSP_IMU_H

#include <stdint.h>

/* ============================================================
   HWT101 单轴航向陀螺仪（维特协议，I2C1，7位地址0x50）
   处理逻辑移植自原工程 MDK-ARM/Hardware/jy61p.c + Base_motor.c yaw_init()

   要点：
   - 输出速率配置为 200Hz，初始化时读回核对，不一致才解锁改写并保存
   - 读写失败时调用 I2C1_RecoverBus() 恢复总线后重试一次
   - yaw_init() 上电静置采 20 次做「圆周平均」建基准（避免 +179/-179 平均成 0）
   - 对外输出相对基准的航向，左转正，范围 (-180, 180]
   ============================================================ */

/* 初始化：确认 200Hz 输出速率。1=配置核对成功，0=失败 */
uint8_t BSP_IMU_Init(void);

/* 上电静置后调用一次：采 20 次圆周平均建立航向基准和角速度零偏。
   返回 1=基准可用，0=采样失败（此时不应用默认 0 当有效航向）。 */
uint8_t BSP_IMU_YawInit(void);

/* 基准是否已建立 */
uint8_t BSP_IMU_YawReady(void);

/* 读绝对偏航角（相对模块自身零位），±180°；失败返回 999.0f */
float BSP_IMU_ReadYaw(void);

/* 相对启动基准的航向（左转正，(-180,180]）；失败返回上次有效值。
   移植自原工程 yaw_rel()：5ms 读取限频，输出 ang_norm(y - yaw_base)。 */
float BSP_IMU_ReadYawRel(void);

/* 一次 I2C 连读角度+角速度（0x39 起 14 字节）。
   1=成功，0=失败；失败时不改输出。 */
uint8_t BSP_IMU_ReadYawGyro(float *yaw_deg, float *gyro_z_dps);

/* 读 Z 轴角速度（已扣除上电零偏），单位 °/s；1=成功 0=失败 */
uint8_t BSP_IMU_ReadGyroZ(float *gyro_z_dps);

/* 上电静置采到的角速度零偏（°/s），供调试观察 */
float BSP_IMU_GetGyroBias(void);

#endif /* __BSP_IMU_H */
