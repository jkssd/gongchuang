#include "bsp_fault.h"
#include "main.h"

/* HardFault 现场记录：出事先把 PC/LR/CFSR 存到 RAM，
   ST-LINK 直接按符号读出来就能定位是哪条指令挂的。
   （本次调试就是因为没有这个，只能干瞪眼） */

volatile uint32_t hf_count = 0;
volatile uint32_t hf_pc = 0, hf_lr = 0, hf_xpsr = 0;
volatile uint32_t hf_r0 = 0, hf_r1 = 0, hf_r2 = 0, hf_r3 = 0, hf_r12 = 0;
volatile uint32_t hf_cfsr = 0, hf_hfsr = 0, hf_bfar = 0, hf_mmfar = 0;
volatile uint32_t hf_psp = 0, hf_msp = 0;
volatile uint32_t hf_frame_src = 0;   /* 1=PSP 帧有效 2=MSP 帧有效 */

void BSP_Fault_Snapshot(uint32_t *psp, uint32_t *msp)
{
    uint32_t *f = NULL;

    hf_count++;
    hf_psp = (uint32_t)psp;
    hf_msp = (uint32_t)msp;
    hf_cfsr = SCB->CFSR;
    hf_hfsr = SCB->HFSR;
    hf_bfar = SCB->BFAR;
    hf_mmfar = SCB->MMFAR;

    /* xPSR 的 bit24..31 是标志位，正常帧里 T 位(bit24) 一定是 1。
       先用 PSP 帧试，不像就用 MSP 帧。 */
    if (psp != NULL && ((psp[7] >> 24) & 0xFFU) != 0U)
    {
        f = psp;
        hf_frame_src = 1;
    }
    else if (msp != NULL && ((msp[7] >> 24) & 0xFFU) != 0U)
    {
        f = msp;
        hf_frame_src = 2;
    }

    if (f != NULL)
    {
        hf_r0 = f[0];
        hf_r1 = f[1];
        hf_r2 = f[2];
        hf_r3 = f[3];
        hf_r12 = f[4];
        hf_lr = f[5];
        hf_pc = f[6];
        hf_xpsr = f[7];
    }
}

/* 注意：HardFault_Handler 本体在 stm32f4xx_it.c（CubeMX 生成），
   里面只调用本函数做快照，然后死循环。 */
