/* ============================================================
   HWT101 驱动 —— 处理逻辑移植自原工程：
     MDK-ARM/Hardware/jy61p.c        （初始化 + 读写 + 总线恢复重试）
     MDK-ARM/Hardware/Base_motor.c   （yaw_init 圆周平均基准）

   与原工程保持一致的行为：
   - 200Hz 输出速率：先读回核对，不一致才解锁/改写/保存，写后必须复核
   - 读写失败 → I2C1_RecoverBus() → 重试一次
   - yaw_init 用 sin/cos 圆周平均，避免 +179 与 -179 被平均成 0
   - 输出相对基准航向，ang_norm 归一到 (-180, 180]
   ============================================================ */
#include "bsp_imu.h"
#include "bsp_conf.h"
#include "i2c.h"
#include "cmsis_os.h"
#include <math.h>

#define DEG2RAD  0.01745329252f
#define RAD2DEG  57.29577951f

static float   yaw_base       = 0.0f;   /* 上电基准角（°） */
static float   gyro_bias_dps  = 0.0f;   /* 上电静止采到的 Z 轴角速度零偏 */
static uint8_t yaw_ready      = 0;      /* 基准采样成功才允许使用相对航向 */

/* ===== 调试观察量：故意不加 static，方便用 ST-LINK 按地址读 =====
   bsp_dbg_imu_ping  : HAL_I2C_IsDeviceReady 结果（1=从机应答，0=没人应答）
   bsp_dbg_imu_err   : hi2c1.ErrorCode（0x04=AF NAK，0x01=BERR，0x02=ARLO，0x10=OVR）
   bsp_dbg_imu_rate  : 读回的 0x03 输出速率配置（0xFFFF=没读到）
   bsp_dbg_imu_yaw   : 最近一次 BSP_IMU_ReadYaw 原始读数 ×100（99900=读失败）
   bsp_dbg_imu_gyro  : 最近一次 BSP_IMU_ReadYawGyro 是否成功（1/0） */
volatile uint8_t  bsp_dbg_imu_ping = 0;
volatile uint32_t bsp_dbg_imu_err  = 0xFFFFFFFFU;
volatile uint32_t bsp_dbg_imu_rate = 0xFFFFFFFFU;
volatile int32_t  bsp_dbg_imu_yaw  = 0x7FFFFFFF;
volatile uint8_t  bsp_dbg_imu_gyro = 0;

/* 把角度限制在一周内的等效范围 (-180, 180] */
static float ang_norm(float e)
{
    while (e >  180.0f) e -= 360.0f;
    while (e < -180.0f) e += 360.0f;
    return e;
}

/* 两个小端字节 → 有符号 16 位 */
static int16_t hwt_i16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[1] << 8) | data[0]);
}

/* 写一个寄存器；失败时先恢复总线再重试一次 */
static HAL_StatusTypeDef hwt_write(uint8_t reg, uint16_t val)
{
    uint8_t d[2] = { (uint8_t)(val & 0xFF), (uint8_t)(val >> 8) };
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1, BSP_IMU_I2C_ADDR, reg,
                                                 I2C_MEMADD_SIZE_8BIT, d, 2, 20);
    if (status != HAL_OK && I2C1_RecoverBus())
    {
        status = HAL_I2C_Mem_Write(&hi2c1, BSP_IMU_I2C_ADDR, reg,
                                   I2C_MEMADD_SIZE_8BIT, d, 2, 20);
    }
    return status;
}

/* 读寄存器；两次尝试之间恢复一次总线。
   注意：I2C1_RecoverBus() 内部会 HAL_I2C_DeInit()，一旦恢复失败 I2C 就停摆，
   所以无论 recover 返回什么，末尾都兜底重新初始化一次。 */
static uint8_t hwt_read(uint8_t reg, uint8_t *data, uint16_t len)
{
    for (int retry = 0; retry < 2; retry++)
    {
        if (HAL_I2C_Mem_Read(&hi2c1, BSP_IMU_I2C_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, data, len, 20) == HAL_OK)
        {
            return 1;
        }
        if (retry == 0)
        {
            (void)I2C1_RecoverBus();   /* 返回值不可靠，末尾统一兜底 */
        }
    }

    /* 兜底：确保 I2C1 外设处于可用状态，别让它停在 DeInit 后 */
    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET || hi2c1.State == HAL_I2C_STATE_RESET)
    {
        HAL_I2C_DeInit(&hi2c1);
        MX_I2C1_Init();
    }
    return 0;
}

/* 读当前输出速率配置 */
static uint8_t hwt_rate(uint16_t *rate)
{
    uint8_t data[2];
    if (hwt_read(BSP_IMU_REG_RRATE, data, sizeof(data)) == 0)
    {
        return 0;
    }
    *rate = (uint16_t)hwt_i16(data);
    return 1;
}

/* 初始化：确认 200Hz。已经是 200Hz 就直接用，不盲写。 */
uint8_t BSP_IMU_Init(void)
{
    uint16_t rate = 0xFFFF;
    uint8_t  read_ok = 0;

    /* 0. 先做一次器件应答探测：能区分"线没接/没上电"和"驱动写错" */
    bsp_dbg_imu_ping = (HAL_I2C_IsDeviceReady(&hi2c1, BSP_IMU_I2C_ADDR, 3, 20) == HAL_OK) ? 1U : 0U;

    /* 1. 直接读当前设置，未读通时有界重试 */
    for (uint8_t attempt = 0; attempt < 3U; attempt++)
    {
        read_ok = hwt_rate(&rate);
        if (read_ok)
        {
            break;
        }
        if (attempt < 2U)
        {
            osDelay(100);
        }
    }
    bsp_dbg_imu_err  = hi2c1.ErrorCode;
    bsp_dbg_imu_rate = read_ok ? (uint32_t)rate : 0xFFFFU;
    /* 尚未读通总线时，不把未知配置当作需要修改，避免盲写 */
    uint8_t changed = read_ok && rate != BSP_IMU_RATE_200HZ;
    HAL_StatusTypeDef tx = HAL_OK;

    /* 2. 需要修改时才写；写失败不继续，读回不符不保存 */
    if (changed)
    {
        tx = hwt_write(BSP_IMU_REG_KEY, 0xB588);
        if (tx == HAL_OK)
        {
            osDelay(200);
            tx = hwt_write(BSP_IMU_REG_RRATE, BSP_IMU_RATE_200HZ);
        }
        if (tx == HAL_OK)
        {
            osDelay(10);
            read_ok = hwt_rate(&rate);
        }
        if (tx == HAL_OK && read_ok && rate == BSP_IMU_RATE_200HZ)
        {
            tx = hwt_write(BSP_IMU_REG_SAVE, 0x0000);
            if (tx == HAL_OK)
            {
                osDelay(50);
                read_ok = hwt_rate(&rate);
            }
        }
    }

    /* 3. 确认结果 */
    return (tx == HAL_OK && read_ok && rate == BSP_IMU_RATE_200HZ) ? 1 : 0;
}

/* 一次读取偏航角和 Z 轴角速度（0x39 起连续 14 字节） */
uint8_t BSP_IMU_ReadYawGyro(float *yaw_deg, float *gyro_z_dps)
{
    uint8_t data[14];
    if (yaw_deg == NULL || gyro_z_dps == NULL ||
        hwt_read(BSP_IMU_REG_GZ, data, sizeof(data)) == 0)
    {
        return 0;
    }
    *gyro_z_dps = hwt_i16(data) * 2000.0f / 32768.0f;
    *yaw_deg    = hwt_i16(&data[12]) * 180.0f / 32768.0f;
    bsp_dbg_imu_gyro = 1U;
    return 1;
}

/* 读绝对偏航角，失败返回 999.0f */
float BSP_IMU_ReadYaw(void)
{
    uint8_t data[6];
    if (hwt_read(BSP_IMU_REG_ANGLE, data, sizeof(data)) == 0)
    {
        bsp_dbg_imu_yaw = 99900;      /* 999.00 × 100 = 读失败标记 */
        return 999.0f;
    }
    {
        int16_t raw = hwt_i16(&data[4]);
        float   y   = raw * 180.0f / 32768.0f;
        bsp_dbg_imu_yaw = (int32_t)(y * 100.0f);
        return y;
    }
}

/* 上电静置建立基准：20 次圆周平均 + 角速度零偏。
   角度优先用 6 字节读（0x3D，最可靠），角速度单独读且失败不影响基准。 */
uint8_t BSP_IMU_YawInit(void)
{
    float ss = 0.0f, cc = 0.0f;   /* sin/cos 累加，用于圆周平均 */
    float gyro_sum = 0.0f;
    int   n = 0;                  /* 有效角样本数 */
    int   ng = 0;                 /* 有效角速度样本数 */

    for (int i = 0; i < 20; i++)
    {
        float y = BSP_IMU_ReadYaw();       /* 6 字节读，最可靠 */
        float rate_dps = 0.0f;

        if (y < 999.0f && y >= -180.0f && y <= 180.0f)
        {
            ss += sinf(y * DEG2RAD);
            cc += cosf(y * DEG2RAD);
            n++;
            if (BSP_IMU_ReadGyroZ(&rate_dps))
            {
                gyro_sum += rate_dps;
                ng++;
            }
        }
        osDelay(10);   /* 间隔10ms共约200ms，把噪声平均掉 */
    }

    yaw_ready = (n >= 3) && (ss * ss + cc * cc > 0.01f);
    if (yaw_ready)   /* 没读到基准时不能拿默认 0 当有效航向 */
    {
        yaw_base = atan2f(ss, cc) * RAD2DEG;
    }
    gyro_bias_dps = ng ? (gyro_sum / (float)ng) : 0.0f;
    return yaw_ready;
}

uint8_t BSP_IMU_YawReady(void)
{
    return yaw_ready;
}

/* 读 Z 轴角速度（已扣除上电零偏），单位 °/s。
   1=成功 0=失败；失败时不改输出。 */
uint8_t BSP_IMU_ReadGyroZ(float *gyro_z_dps)
{
    uint8_t data[2];
    if (gyro_z_dps == NULL || hwt_read(BSP_IMU_REG_GZ, data, sizeof(data)) == 0)
    {
        return 0;
    }
    *gyro_z_dps = hwt_i16(data) * 2000.0f / 32768.0f - gyro_bias_dps;
    return 1;
}

/* 上电静置采到的角速度零偏（°/s），供调试观察 */
float BSP_IMU_GetGyroBias(void)
{
    return gyro_bias_dps;
}

/* 相对基准航向（左转正）；读失败时保留上次有效值。
   移植自原工程 Base_motor.c 的 yaw_rel()：5ms 读取限频，输出 ang_norm(y - yaw_base)。 */
float BSP_IMU_ReadYawRel(void)
{
    static float    last = 0.0f;      /* 最近一次有效读数（限频/失败时原样返回） */
    static uint32_t last_poll = 0;    /* 上次真正读陀螺仪的时刻 */
    static uint8_t  polled = 0;       /* 是否已读过至少一次（首次不限频） */

    uint32_t now = osKernelGetTickCount();

    /* 5ms 读取限频：角度与角速度共用一次 I2C，不重复占用总线 */
    if (polled && (now - last_poll) < 5U)
    {
        return last;
    }
    polled = 1;
    last_poll = now;

    float y, rate_dps;
    if (BSP_IMU_ReadYawGyro(&y, &rate_dps) && y >= -180.0f && y <= 180.0f)
    {
        last = ang_norm(y - yaw_base);
    }
    return last;   /* 失败保留上次值 */
}
