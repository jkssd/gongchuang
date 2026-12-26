#include "bsp_claw.h"
#include "Base_motor.h"
#include "servo.h"        /* servo_init / servo_tray_index（TIM1_CH1 车盘 PWM） */
#include "bus_servo.h"    /* bus_servo_load / bus_servo_move（USART6 夹爪总线） */
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

extern volatile uint32_t app_dbg_map_running;
extern volatile uint8_t v613_parked_poll;

/* Only the current OPS owner may consume encoder deltas. At startup and
   during fixed transfers PoseTask already polls while the claw waits. */
static void claw_delay(uint32_t ms)
{
    if (app_dbg_map_running && !v613_parked_poll) base_pose_delay(ms);
    else if (osKernelGetState()==osKernelRunning) osDelay(ms);
    else HAL_Delay(ms);
}

/* ============================================================
   夹爪总线舵机（幻尔）：USART6, PC6=TX, PC7=RX, 115200 8N1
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
    claw_delay(100U);
    claw_set_jiao();       /* 预张按 USART6 模式等待动作或回包 */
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

volatile uint8_t claw_dbg_open_wait;
volatile uint16_t claw_dbg_open_target;
volatile int16_t claw_dbg_open_pos;
static uint32_t open_sent_at;

uint8_t claw_move_confirmed(uint16_t target, uint16_t duration)
{
    if (!bus_servo_move(CLAW_BUS_ID, target, duration)) return 0U;
    open_sent_at=HAL_GetTick();
    claw_dbg_open_target=target;
    claw_dbg_open_pos=-1;
#if CLAW_USART6_TX_ONLY
    /* Keep the commanded motion interval, without a position request. */
    claw_delay(duration);
    return 1U;
#else
    claw_dbg_open_wait=1U;
    for (;;) {
        /* Each query arms RX DMA before TX. A missing reply is never a
           position, including for the fully open calibration target 0. */
        const int pos=bus_servo_read_pos(CLAW_BUS_ID);
        claw_dbg_open_pos=(int16_t)pos;
        if (pos>=0 && pos>=(int)target-CLAW_POS_TOL && pos<=(int)target+CLAW_POS_TOL) {
            claw_dbg_open_wait=0U;
            return 1U;
        }
        claw_delay(CLAW_POS_POLL_MS);
    }
#endif
}

void claw_wait_release(void)
{
    /* Count the original release interval once, starting at TX completion. */
    const uint32_t elapsed=HAL_GetTick()-open_sent_at;
    if (elapsed<CLAW_RELEASE_MS) claw_delay(CLAW_RELEASE_MS-elapsed);
}

uint8_t claw_try_open(void)   { return claw_move_confirmed(CLAW_OPEN_POS, 100U); }
void claw_set_open(void)      { while (!claw_try_open()) claw_delay(CLAW_POS_POLL_MS); }
void claw_release_small(void) { claw_set_open(); }
void claw_set_jiao(void)      { claw_set_open(); }
void claw_set_identify(void)  { claw_set_open(); }

volatile float claw_dbg_close_angle = 999.0f;

uint8_t claw_send_close(void)
{
    return bus_servo_move(CLAW_BUS_ID, CLAW_CLOSE_POS, CLAW_CLOSE_MS);
}

uint8_t claw_start_close(void)
{
    const uint8_t loaded = bus_servo_load(CLAW_BUS_ID, 1U);
    claw_delay(20U);
    return loaded && claw_send_close();
}

volatile uint8_t claw_dbg_feedback;

void claw_wait_closed(void)
{
#if CLAW_USART6_TX_ONLY
    claw_delay(CLAW_CLOSE_MS);
#else
    unsigned count=0U;
    int lo=0,hi=0;
    claw_dbg_feedback=1U;
    claw_dbg_close_angle=999.f;
    /* Let the commanded motion finish before testing for contact. No
       timeout grants permission to lift. Only fresh query replies count. */
    claw_delay(CLAW_CLOSE_MS);
    for (;;) {
        int pos=bus_servo_read_pos(CLAW_BUS_ID);
        if (pos>=0) claw_dbg_close_angle=pos*.24f;
        if (pos>=(int)CLAW_CLOSE_POS-CLAW_POS_TOL &&
            pos<=(int)CLAW_CLOSE_POS+CLAW_POS_TOL) {
            claw_dbg_feedback=2U;
            return;
        }
        if (pos>(int)CLAW_OPEN_POS+CLAW_POS_TOL &&
            pos<(int)CLAW_CLOSE_POS-CLAW_POS_TOL) {
            if (!count || pos<hi-CLAW_STABLE_SPAN || pos>lo+CLAW_STABLE_SPAN) {
                lo=hi=pos;
                count=0U;
            }
            if (pos<lo) lo=pos;
            if (pos>hi) hi=pos;
            if (++count>=CLAW_STABLE_SAMPLES) {
                claw_dbg_feedback=3U;
                return;
            }
        } else {
            count=0U; /* No reply, fully open, or outside the stroke. */
        }
        claw_delay(CLAW_POS_POLL_MS);
    }
#endif
}

uint8_t claw_close_confirmed(void)
{
    if (!claw_start_close()) return 0U;
    claw_wait_closed();
    return 1U;
}

void claw_set_close(void)
{
    while (!claw_close_confirmed()) claw_delay(CLAW_POS_POLL_MS);
}
