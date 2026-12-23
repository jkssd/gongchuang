#include "servo.h"
#include "tim.h"
#include "stm32f4xx_hal.h"

/* ============================================================
   转盘（车盘）舵机 PWM —— TIM1_CH1 / PA8
   ------------------------------------------------------------
   TIM1 由 CubeMX 的 MX_TIM1_Init() 配置好（Prescaler=167, Period=19999 → 50Hz），
   本文件只负责：启动 PWM 输出、使能高级定时器 MOE、设置脉宽。

   ★ 说明：原工程 servo.c 里还有 servo_zhua_zi()（爪子 PWM 舵机，用 TIM3_CH1/PA6），
     但 gcs 的 CubeMX 工程没有 TIM3，且本车爪子已改用 USART6 总线舵机
     （见 bus_servo.c），该函数无调用点。这里保留为空实现，避免引用不存在的 htim3。
   ============================================================ */

static uint8_t servo_ready = 0;
/* Calibrate these three pulse widths to the physical tray marks if needed. */
#define TRAY_SLOT_0_US  500U
#define TRAY_SLOT_1_US 1388U
#define TRAY_SLOT_2_US 2277U

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              启动 TIM1_CH1 PWM 输出（PA8 车盘舵机）
//  @Sample usage:     servo_init();
//------------------------------------------------------------------------------------------------------------------*/
void servo_init(void)
{
    if (servo_ready)
    {
        return;
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, TRAY_SLOT_0_US);
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) return;
    __HAL_TIM_MOE_ENABLE(&htim1);              /* 高级定时器必须开 MOE 才有波形 */
    servo_ready = 1;
}

uint8_t servo_tray_index(uint8_t slot)
{
    static const uint16_t pulse_us[3] = {TRAY_SLOT_0_US, TRAY_SLOT_1_US, TRAY_SLOT_2_US};
    if (slot >= 3U) return 0U;
    servo_init();
    if (!servo_ready) return 0U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_us[slot]);
    return (TIM1->CR1 & TIM_CR1_CEN) && (TIM1->CCER & TIM_CCER_CC1E) &&
           (TIM1->BDTR & TIM_BDTR_MOE);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              设置车盘舵机目标角度（0~270°，脉宽 500~2500us）
//  @Sample usage:     servo_zhuan_pan(124);
//------------------------------------------------------------------------------------------------------------------
void servo_zhuan_pan(int32_t angle)
{
    uint16_t pulse_us;

    if (angle < 0)
    {
        angle = 0;
    }
    if (angle > 270)
    {
        angle = 270;
    }

    if (!servo_ready)
    {
        servo_init();
    }

    pulse_us = (uint16_t)(500 + (uint16_t)(angle * 2000 / 270));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_us);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              爪子 PWM 舵机（gcs 无 TIM3，改走 USART6 总线舵机，此处空实现）
//  @Sample usage:     servo_zhua_zi(angle);   // 不产生任何动作
//------------------------------------------------------------------------------------------------------------------
void servo_zhua_zi(int32_t angle)
{
    (void)angle;
}
