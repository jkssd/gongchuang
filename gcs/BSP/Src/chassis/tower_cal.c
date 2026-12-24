#include "tower_cal.h"
#include "tower_lite.h"
#include "X_V2_TLL.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include <math.h>

/* Emm V5 三轴地址，与 tower_lite.c 保持一致 */
#define TC_ADDR_DIZUO    1
#define TC_ADDR_QIANHOU  3

/* 读回缓存 */
static tower_cal_t g_cal;

/* 诊断（ST-LINK 可按符号地址直读，观察保存/恢复是否执行） */
volatile uint32_t tc_dbg_stage = 0;
volatile uint32_t tc_dbg_saved_ok = 0;
volatile uint32_t tc_dbg_valid = 0;      /* 1=Flash里有有效参数 */
volatile uint32_t tc_dbg_dizuo_raw = 0;
volatile uint32_t tc_dbg_qianhou_raw = 0;

static uint32_t tower_cal_crc(uint32_t magic, float a, float b)
{
    union { float f; uint32_t u; } ua, ub;
    ua.f = a;
    ub.f = b;
    return magic + ua.u + ub.u;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              从 Flash Sector7 读回校准参数
//  @return            1=有效；0=无参数（填默认值）
//  @Sample usage:     TowerCal_Load(&p);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t TowerCal_Load(tower_cal_t *out)
{
    const tower_cal_t *flash = (const tower_cal_t *)TOWER_CAL_FLASH_ADDR;
    tower_cal_t p = *flash;   /* Flash 内存映射，直接读 */

    if (p.magic == TOWER_CAL_MAGIC &&
        p.crc == tower_cal_crc(p.magic, p.dizuo_deg, p.qianhou_deg) &&
        p.dizuo_deg > -3600.0f && p.dizuo_deg < 3600.0f &&
        p.qianhou_deg > -3600.0f && p.qianhou_deg < 3600.0f)
    {
        g_cal = p;
        tc_dbg_valid = 1;
        if (out) *out = p;
        return 1;
    }

    /* 无有效参数：给默认值 */
    g_cal.magic = TOWER_CAL_MAGIC;
    g_cal.dizuo_deg = TOWER_CAL_DEFAULT_DIZUO;
    g_cal.qianhou_deg = TOWER_CAL_DEFAULT_QIANHOU;
    g_cal.crc = tower_cal_crc(g_cal.magic, g_cal.dizuo_deg, g_cal.qianhou_deg);
    tc_dbg_valid = 0;
    if (out) *out = g_cal;
    return 0;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              保存校准参数到 Flash Sector7
//  @return            1=成功并校验通过；0=失败
//  @Sample usage:     TowerCal_Save(-138.0f, 220.0f);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t TowerCal_Save(float dizuo_deg, float qianhou_deg)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error = 0;
    uint32_t words[4];
    uint32_t i;
    const tower_cal_t *flash = (const tower_cal_t *)TOWER_CAL_FLASH_ADDR;

    tower_cal_t p;
    p.magic = TOWER_CAL_MAGIC;
    p.dizuo_deg = dizuo_deg;
    p.qianhou_deg = qianhou_deg;
    p.crc = tower_cal_crc(p.magic, p.dizuo_deg, p.qianhou_deg);

    words[0] = p.magic;
    {
        union { float f; uint32_t u; } ua, ub;
        ua.f = p.dizuo_deg;
        ub.f = p.qianhou_deg;
        words[1] = ua.u;
        words[2] = ub.u;
    }
    words[3] = p.crc;

    /* Flash 编程期间关中断，避免中断向量落在被擦扇区导致跑飞。 */
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        if (HAL_FLASH_Unlock() != HAL_OK)
        {
            __set_PRIMASK(primask);
            return 0;
        }

        erase.TypeErase = FLASH_TYPEERASE_SECTORS;
        erase.Sector = TOWER_CAL_FLASH_SECTOR;
        erase.NbSectors = 1;
        erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

        if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK)
        {
            HAL_FLASH_Lock();
            __set_PRIMASK(primask);
            return 0;
        }

        for (i = 0; i < 4; i++)
        {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                  TOWER_CAL_FLASH_ADDR + i * 4,
                                  words[i]) != HAL_OK)
            {
                HAL_FLASH_Lock();
                __set_PRIMASK(primask);
                return 0;
            }
        }
        HAL_FLASH_Lock();
        __set_PRIMASK(primask);
    }

    /* 读回校验 */
    if (flash->magic != TOWER_CAL_MAGIC ||
        flash->crc != tower_cal_crc(flash->magic, flash->dizuo_deg,
                                    flash->qianhou_deg))
    {
        return 0;
    }
    g_cal = *flash;
    tc_dbg_valid = 1;
    return 1;
}

void TowerCal_Erase(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error = 0;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (HAL_FLASH_Unlock() == HAL_OK)
    {
        erase.TypeErase = FLASH_TYPEERASE_SECTORS;
        erase.Sector = TOWER_CAL_FLASH_SECTOR;
        erase.NbSectors = 1;
        erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        (void)HAL_FLASHEx_Erase(&erase, &sector_error);
        HAL_FLASH_Lock();
    }
    __set_PRIMASK(primask);
    tc_dbg_valid = 0;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              由编码器读数反算轴角度（度）
//                      底座带 2.5 齿轮且方向反；前后方向正。
//  @return            角度（°）；读失败返回 NAN
//------------------------------------------------------------------------------------------------------------------*/
static float tower_read_deg(uint8_t addr)
{
    int32_t p = TTL_read_pos(addr);
    if (p == -999999) return NAN;

    /* 与 tower_lite_read_angle 一致的换算基准：65536/圈；
       底座带 2.5 减速且方向反，前后方向正。 */
    if (addr == TC_ADDR_DIZUO)
    {
        return (float)p * 360.0f / (65536.0f * 2.5f) * (-1.0f);
    }
    return (float)p * 360.0f / 65536.0f;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              一键保存当前塔吊姿态到 Flash
//  @return            1=成功；0=编码器读失败或写 Flash 失败
//  @Sample usage:     TowerCal_SaveCurrent();
//------------------------------------------------------------------------------------------------------------------*/
uint8_t TowerCal_SaveCurrent(void)
{
    float dizuo = tower_read_deg(TC_ADDR_DIZUO);
    float qianhou = tower_read_deg(TC_ADDR_QIANHOU);
    uint32_t du, qu;
    {
        union { float f; uint32_t u; } a, b;
        a.f = dizuo; b.f = qianhou;
        du = a.u; qu = b.u;
    }
    tc_dbg_dizuo_raw = du;
    tc_dbg_qianhou_raw = qu;

    if (isnan(dizuo) || isnan(qianhou))
    {
        tc_dbg_saved_ok = 0;
        return 0;
    }
    tc_dbg_saved_ok = TowerCal_Save(dizuo, qianhou);
    return (uint8_t)tc_dbg_saved_ok;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              回零完成后应用校准角度
//                      有 Flash 参数 → 走到保存角度；无参数 → 走默认角度。
//                      同时把前后轴伸到工作位（爪子伸出）。
//  @Sample usage:     TowerCal_ApplyAfterHome();
//------------------------------------------------------------------------------------------------------------------*/
void TowerCal_ApplyAfterHome(void)
{
    tower_cal_t p;
    tc_dbg_stage = 1;
    (void)TowerCal_Load(&p);

    /* 底座转到校准角度 */
    tower_lite_turn(p.dizuo_deg);

    /* 前后轴转到校准角度（正值=伸出工作位） */
    {
        float mag = fabsf(p.qianhou_deg);
        uint8_t dir = (p.qianhou_deg >= 0.0f) ? 0 : 1;
        TTL_Emm_V5_Pos_Control_Angle(TC_ADDR_QIANHOU, dir,
                                     420U, 200U, mag, true, false);
    }
    tc_dbg_stage = 2;
}
