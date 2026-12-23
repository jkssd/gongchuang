#include "v7_config.h"
#if V7_RADAR_BENCH
#include "v7_radar.h"
#include "main.h"
#include "usart.h"
#include "cmsis_os.h"
#include "ops.h"
#include "Base_motor.h"
#include "bsp_imu.h"
#include <string.h>

static UART_HandleTypeDef radar2;
static USART_TypeDef *const hw[2]={USART2,USART1};
static struct {
    uint8_t rx[1024],tx[32];
    volatile unsigned wr,rd,over,sent,len;
} io[2];
static void irq(unsigned i)
{
    USART_TypeDef *u=hw[i];
    uint32_t sr=u->SR;
    if (sr&(USART_SR_RXNE|USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)) {
        uint8_t b=u->DR;
        unsigned next=(io[i].wr+1)&1023U;
        if ((sr&(USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)) || next==io[i].rd)
            ++io[i].over;
        else {io[i].rx[io[i].wr]=b;__DMB();io[i].wr=next;}
    }
    if ((sr&USART_SR_TXE) && (u->CR1&USART_CR1_TXEIE)) {
        if (io[i].sent<io[i].len) u->DR=io[i].tx[io[i].sent++];
        if (io[i].sent>=io[i].len) u->CR1&=~USART_CR1_TXEIE;
    }
}
void USART1_IRQHandler(void){irq(1);}
void USART2_IRQHandler(void){irq(0);}

static void ports(void)
{
    /* Bench only. Disconnect serial display from PA2/PA3 first.
       Two independent point-to-point links, both target ID 1. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    GPIO_InitTypeDef cfg={0};
    cfg.Pin=GPIO_PIN_9|GPIO_PIN_10;
    cfg.Mode=GPIO_MODE_AF_PP;
    cfg.Alternate=GPIO_AF7_USART1;
    cfg.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
    cfg.Pull=GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA,&cfg);
    huart2.Init.BaudRate=115200;
    radar2.Instance=USART1;
    radar2.Init=huart2.Init;
    if (HAL_UART_Init(&huart2)!=HAL_OK || HAL_UART_Init(&radar2)!=HAL_OK) Error_Handler();
    for (unsigned i=0;i<2;i++) {
        IRQn_Type n=i?USART1_IRQn:USART2_IRQn;
        v7_init(i,HAL_GetTick());
        HAL_NVIC_SetPriority(n,6,0);
        HAL_NVIC_EnableIRQ(n);
        hw[i]->CR1|=USART_CR1_RXNEIE;
    }
}
volatile unsigned v7_preview; /* 0 awaiting fix, 1 route ready, 2 no path */
volatile unsigned v7_preview_phase=2;
static void communicate(unsigned i,uint32_t now)
{
    if (io[i].over) {
        io[i].over=0;io[i].rd=io[i].wr;
        v7_init(i,now);
    }
    for (unsigned j=0;j<256 && io[i].rd!=io[i].wr;j++) {
        uint8_t b=io[i].rx[io[i].rd];io[i].rd=(io[i].rd+1)&1023U;
        v7_rx(i,&b,1,now);
    }
    if (!(hw[i]->CR1&USART_CR1_TXEIE)) {
        io[i].sent=0;
        io[i].len=v7_poll(i,now,io[i].tx);
        if (io[i].len) hw[i]->CR1|=USART_CR1_TXEIE;
    }
}
void v7_bench(void *arg)
{
    (void)arg;
    ports();
    unsigned imu=0,ready=0;
    uint32_t last=HAL_GetTick()-500,plan=last;
    for (;;) {
        uint32_t now=HAL_GetTick();
        if (!ready && now-last>=500U) {
            last=now;
            if (!imu) imu=BSP_IMU_Init();
            if (imu && !is_yaw_ready()) yaw_init();
            if (imu && is_yaw_ready()) {
                qi_dian(START_X_MM,START_Y_MM,START_HEAD_DEG);
                ready=ops_is_ready();
            }
        }
        if (ready) base_pose_poll();
        now=HAL_GetTick();
        for (unsigned i=0;i<2;i++) {
            v7_pose(i,get_x(),get_y(),ops_jiao,ready && ops_pose_fresh(),now);
            communicate(i,now);
        }
        if (now-plan>=100U) {
            plan=now;v7_preview=0;v7_len=0;
            if (ready && ops_pose_fresh() && (v7_radar[0].usable || v7_radar[1].usable))
                v7_preview=v7_append(get_x(),get_y(),ops_jiao*57.2957795f,v7_preview_phase)?1:2;
        }
        osDelay(2);
    }
}
#endif
