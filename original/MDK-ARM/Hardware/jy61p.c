#include "jy61p.h"
#include "main.h"   // MX_I2C1_Init

/* HWT101 陀螺仪（维特协议，I2C1，7位地址0x50）——已对照官方IIC协议手册核对：
   读法（手册IIC读取示例）：从0x3D连读6字节，Z轴角度(Yaw)在第4,5字节（低字节在前）
   换算：Yaw = int16 / 32768 * 180°，范围±180°。
   GZ寄存器0x39：int16 / 32768 * 2000°/s（编码比例，不是物理量程）。
   厂家IIC SDK每寄存器2字节，支持连续读取：0x39到0x3F共14字节。
   协议来源：https://github.com/WITMOTION/WitIIC_JY901 */
#define HWT101_I2C_ADDR  (0x50 << 1)
#define HWT101_REG_ANGLE  0x3D      /* 角度区起始（读6字节，第4,5字节=Yaw） */
#define HWT101_REG_GZ     0x39      /* Z轴角速度，低字节在前 */
#define HWT101_REG_RRATE  0x03      /* 输出速率寄存器 */
#define HWT101_REG_KEY    0x69      /* 解锁寄存器（写配置前必须先解锁） */
#define HWT101_REG_SAVE   0x00      /* 保存配置寄存器 */
#define HWT101_RATE       0x000B    /* 官方输出速率配置：200Hz */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              向陀螺仪写入一个寄存器，可在总线恢复后重试
//  @return            HAL 写入状态
//  @param             reg 寄存器地址
//  @param             val 待写入寄存器的值
//  @Sample usage:     hwt_write(reg, val);
//------------------------------------------------------------------------------------------------------------------
static HAL_StatusTypeDef hwt_write(uint8_t reg, uint16_t val)
{
    uint8_t d[2] = { (uint8_t)(val & 0xFF), (uint8_t)(val >> 8) };
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1, HWT101_I2C_ADDR, reg,
                                               I2C_MEMADD_SIZE_8BIT, d, 2, 20);
    if (status != HAL_OK && I2C1_RecoverBus())
    {
        status = HAL_I2C_Mem_Write(&hi2c1, HWT101_I2C_ADDR, reg,
                                   I2C_MEMADD_SIZE_8BIT, d, 2, 20);
    }
    return status;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              从陀螺仪读取寄存器，可在总线恢复后重试
//  @return            1=读取成功，0=失败
//  @param             reg 寄存器地址
//  @param             data 数据缓冲区
//  @param             len 数据长度（字节）
//  @Sample usage:     hwt_read(reg, data, len);
//------------------------------------------------------------------------------------------------------------------
static uint8_t hwt_read(uint8_t reg, uint8_t *data, uint16_t len)
{
    for (int retry = 0; retry < 2; retry++)
    {
        HAL_StatusTypeDef read_status = HAL_I2C_Mem_Read(&hi2c1, HWT101_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                                     data, len, 20);
        if (read_status == HAL_OK)
        {
            return 1;
        }
        /* 只在两次尝试之间恢复。 */
        if (retry == 0 && I2C1_RecoverBus())
        {
            continue;
        }
        break;
    }
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              把两个小端字节转换成有符号 16 位数
//  @return            解码值
//  @param             data 数据缓冲区
//  @Sample usage:     hwt_i16(data);
//------------------------------------------------------------------------------------------------------------------
static int16_t hwt_i16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[1] << 8) | data[0]);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取陀螺仪的输出速率配置
//  @return            1=读取成功，0=失败
//  @param             rate 陀螺仪速率配置输出
//  @Sample usage:     hwt_rate(rate);
//------------------------------------------------------------------------------------------------------------------
static uint8_t hwt_rate(uint16_t *rate)
{
    uint8_t data[2];
    if (hwt_read(HWT101_REG_RRATE, data, sizeof(data)) == 0)
    {
        return 0;
    }
    *rate = (uint16_t)hwt_i16(data);
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              检查并配置陀螺仪输出速率
//                      已经是200Hz就直接使用；需要修改时才解锁、写入、核对并保存。
//  @return            1=配置已确认，0=初始化失败
//  @param             /
//  @Sample usage:     HWT101_Init();
//------------------------------------------------------------------------------------------------------------------
uint8_t HWT101_Init(void)
{
    // ---------- 1. 直接读当前设置，不固定等待上电满1000ms ----------
    // 首次未读通时仍按下方有界重试处理，持续失败由调用方保持停车。
    uint16_t rate = 0xFFFF;
    uint8_t read_ok = 0;
    for (uint8_t attempt = 0; attempt < 3U; attempt++)
    {
        read_ok = hwt_rate(&rate);
        if (read_ok)
        {
            break;
        }
        if (attempt < 2U)
        {
            HAL_Delay(100);
        }
    }
    /* 尚未读通总线时，不把未知配置当作需要修改，避免接着盲写。 */
    uint8_t changed = read_ok && rate != HWT101_RATE;
    HAL_StatusTypeDef tx = HAL_OK;

    // ---------- 2. 需要修改时才写；写失败不继续，读回不符不保存 ----------
    if (changed)
    {
        tx = hwt_write(HWT101_REG_KEY, 0xB588);
        if (tx == HAL_OK)
        {
            HAL_Delay(200);
            tx = hwt_write(HWT101_REG_RRATE, HWT101_RATE);
        }
        if (tx == HAL_OK)
        {
            HAL_Delay(10);
            read_ok = hwt_rate(&rate);
        }
        if (tx == HAL_OK && read_ok && rate == HWT101_RATE)
        {
            tx = hwt_write(HWT101_REG_SAVE, 0x0000);
            if (tx == HAL_OK)
            {
                HAL_Delay(50);
                read_ok = hwt_rate(&rate);
            }
        }
    }

    // ---------- 3. 确认结果；200Hz设置成功仍不等于实测控制周期恰好5ms ----------
    uint8_t ok = tx == HAL_OK && read_ok && rate == HWT101_RATE;

    return ok;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取陀螺仪偏航角
//  @return            偏航角（°），读取失败返回 999.0
//  @param             /
//  @Sample usage:     HWT101_ReadYaw();
//------------------------------------------------------------------------------------------------------------------
float HWT101_ReadYaw(void)
{
    uint8_t data[6];
    if (hwt_read(HWT101_REG_ANGLE, data, sizeof(data)) == 0)
    {
        return 999.0f;
    }
    return hwt_i16(&data[4]) * 180.0f / 32768.0f;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取陀螺仪 Z 轴角速度
//  @return            1=读取成功，0=失败
//  @param             gyro_z_dps Z 轴角速度输出（°/s）
//  @Sample usage:     HWT101_ReadGyroZ(gyro_z_dps);
//------------------------------------------------------------------------------------------------------------------
uint8_t HWT101_ReadGyroZ(float *gyro_z_dps)
{
    uint8_t data[2];
    if (gyro_z_dps == NULL || hwt_read(HWT101_REG_GZ, data, sizeof(data)) == 0)
    {
        return 0;
    }
    *gyro_z_dps = hwt_i16(data) * 2000.0f / 32768.0f;
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              一次读取偏航角和 Z 轴角速度
//  @return            1=读取成功，0=失败
//  @param             yaw_deg 偏航角输出（°）
//  @param             gyro_z_dps Z 轴角速度输出（°/s）
//  @Sample usage:     HWT101_ReadYawGyro(yaw_deg, gyro_z_dps);
//------------------------------------------------------------------------------------------------------------------
uint8_t HWT101_ReadYawGyro(float *yaw_deg, float *gyro_z_dps)
{
    uint8_t data[14];
    if (yaw_deg == NULL || gyro_z_dps == NULL ||
        hwt_read(HWT101_REG_GZ, data, sizeof(data)) == 0)
    {
        return 0;
    }
    *gyro_z_dps = hwt_i16(data) * 2000.0f / 32768.0f;
    *yaw_deg = hwt_i16(&data[12]) * 180.0f / 32768.0f;
    return 1;
}
