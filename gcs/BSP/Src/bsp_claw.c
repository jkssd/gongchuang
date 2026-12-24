#include "bsp_claw.h"
#include "servo.h"        /* servo_init / servo_tray_index（TIM1_CH1 车盘 PWM） */
#include "bus_servo.h"    /* bus_servo_load / bus_servo_move（USART6 夹爪总线） */
#include "stm32f4xx_hal.h"

/* ============================================================
   夹爪总线舵机（幻尔）：USART6, PC6=TX, 115200 8N1
   —— 协议照搬原工程 bus_servo.c
   本文件只做薄封装：底层协议实现在 BSP/Src/chassis/bus_servo.c，
   车盘 PWM 实现在 BSP/Src/chassis/servo.c（TIM1_CH1 / PA8）。
   ============================================================ */

/* 夹爪舵机地址（原工程用 0x01） */
/*-------------------------------------------------------------------------------------------------------------------
//  @brief              初始化夹爪与车盘：夹爪总线舵机 + 车盘舵机 PWM(TIM1)
//  @Sample usage:     BSP_CLAW_Init();
//------------------------------------------------------------------------------------------------------------------*/
void BSP_CLAW_Init(void)
{
    /* 车盘舵机 PWM：原工程 main.c 里 HAL_TIM_PWM_Start(&htim1, CH1) + MOE_ENABLE。
       gcs 的 CubeMX 工程没有 TIM1，servo_init() 在 BSP 内部完成同样的初始化。 */
    servo_init();

    /* 夹爪上力矩：原工程 main.c 的 claw_bus_init() 做的事 */
    claw_bus_init();
    HAL_Delay(100);
    claw_set_jiao();       /* 默认摆到动态抓取预备角 */
    HAL_Delay(100);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              设置车盘舵机目标槽位
//  @param             slot 目标槽位 1~3（使用上电复位和任务共用的槽位标定）
//  @Sample usage:     car_zhuan_pan(2);
//------------------------------------------------------------------------------------------------------------------*/
void car_zhuan_pan(int32_t slot)
{
    if (slot >= 1 && slot <= 3)
    {
        (void)servo_tray_index((uint8_t)(slot - 1));
    }
    /* 其它槽号（含 0=不转）不动 */
}

/* 直接发送原始位置，所有放爪入口与复位一致。 */
uint8_t claw_try_open(void)   { return bus_servo_move(CLAW_BUS_ID, CLAW_OPEN_POS, 100U); }
void claw_set_open(void)      { (void)claw_try_open(); }
void claw_release_small(void) { claw_set_open(); }
void claw_set_jiao(void)      { claw_set_open(); }
void claw_set_identify(void)  { claw_set_open(); }

volatile float claw_dbg_close_angle = 999.0f;

uint8_t claw_send_close(void)
{
    return bus_servo_move(CLAW_BUS_ID, CLAW_CLOSE_POS, 100U);
}

uint8_t claw_start_close(void)
{
    const uint8_t loaded = bus_servo_load(CLAW_BUS_ID, 1U);
    HAL_Delay(20U);
    const uint8_t first = claw_send_close();
#if CLAW_TX_ONLY
    /* A duplicate absolute position is idempotent and tolerates a lost TX frame. */
    HAL_Delay(30U);
    const uint8_t second = claw_send_close();
    return loaded && (first || second);
#else
    return loaded && first;
#endif
}

uint8_t claw_close_confirmed(void)
{
    if (!claw_start_close()) return 0U;
    HAL_Delay(150U);
#if CLAW_TX_ONLY
    return 1U; /* Closing time elapsed; grip is not measured. */
#else
    claw_dbg_close_angle = bus_servo_read_angle(CLAW_BUS_ID);
    return claw_dbg_close_angle >= CLAW_ANGLE_CLOSE - 3.0f &&
           claw_dbg_close_angle <= CLAW_ANGLE_CLOSE + 3.0f;
#endif
}

uint8_t claw_grip_contact_detected(void)
{
#if CLAW_TX_ONLY
    return 0U;
#else
    claw_dbg_close_angle = bus_servo_read_angle(CLAW_BUS_ID);
    return claw_dbg_close_angle >= CLAW_ANGLE_OPEN + 3.0f &&
           claw_dbg_close_angle < CLAW_ANGLE_CLOSE - 3.0f;
#endif
}

void claw_set_close(void)
{
    (void)claw_close_confirmed();
}
