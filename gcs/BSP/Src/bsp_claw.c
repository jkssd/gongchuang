#include "bsp_claw.h"
#include "servo.h"        /* servo_init / servo_zhuan_pan（TIM1_CH1 车盘 PWM） */
#include "bus_servo.h"    /* bus_servo_load / bus_servo_move_angle（USART6 夹爪总线） */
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
//  @param             slot 目标槽位 1~3（沿用原工程 tower_task.c 的角度表）
//  @Sample usage:     car_zhuan_pan(2);
//------------------------------------------------------------------------------------------------------------------*/
void car_zhuan_pan(int32_t slot)
{
    if (slot == 1)
    {
        servo_zhuan_pan(5);
    }
    else if (slot == 2)
    {
        servo_zhuan_pan(124);
    }
    else if (slot == 3)
    {
        servo_zhuan_pan(239);
    }
    /* 其它槽号（含 0=不转）不动 */
}

/* 夹爪三态（角度值与原工程 tower_task.c 一致） */
void claw_release_small(void) { bus_servo_move_angle(CLAW_BUS_ID, CLAW_ANGLE_RELEASE, 100); }
void claw_set_open(void)     { bus_servo_move_angle(CLAW_BUS_ID, CLAW_ANGLE_OPEN, 100); }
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
    return claw_dbg_close_angle >= 125.0f &&
           claw_dbg_close_angle < CLAW_ANGLE_CLOSE - 3.0f;
#endif
}

void claw_set_close(void)
{
    (void)claw_close_confirmed();
}
void claw_set_jiao(void)     { bus_servo_move_angle(CLAW_BUS_ID, CLAW_ANGLE_JIAO, 100); }
void claw_set_identify(void) { bus_servo_move_angle(CLAW_BUS_ID, CLAW_ANGLE_IDENTIFY, 100); }
