#ifndef __BSP_FAULT_H
#define __BSP_FAULT_H

#include <stdint.h>

/* HardFault 现场记录（调试用）
   用法：出事后用 ST-LINK 读 hf_pc / hf_lr / hf_cfsr，再去反汇编里查这条指令。 */

extern volatile uint32_t hf_count;
extern volatile uint32_t hf_pc, hf_lr, hf_xpsr;
extern volatile uint32_t hf_r0, hf_r1, hf_r2, hf_r3, hf_r12;
extern volatile uint32_t hf_cfsr, hf_hfsr, hf_bfar, hf_mmfar;
extern volatile uint32_t hf_psp, hf_msp, hf_frame_src;

/* 由 HardFault_Handler 调用：psp/msp 分别是故障时的两个栈指针 */
void BSP_Fault_Snapshot(uint32_t *psp, uint32_t *msp);

#endif
