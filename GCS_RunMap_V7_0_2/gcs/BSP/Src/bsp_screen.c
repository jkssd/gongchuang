#include "bsp_screen.h"
#include "bsp_conf.h"
#include "cmsis_os.h"
#include <string.h>

/* 先发 ASCII 指令，再紧接 3 字节原始 HEX 结束符 FF FF FF。
   不加空格/回车/换行，也不把 FF 当作 ASCII 字符发。
   返回 1 = 两段都发完，0 = 任意一段失败（屏没接线/波特率不对时能看出来）。 */
uint8_t BSP_SCREEN_SendCmd(const char *cmd)
{
    static const uint8_t end[3] = {0xFF, 0xFF, 0xFF};
    uint16_t len;

    if (cmd == 0) return 0;
    len = (uint16_t)strlen(cmd);
    if (len == 0) return 0;

    if (HAL_UART_Transmit(BSP_SCREEN_UART, (uint8_t *)cmd, len, BSP_SCREEN_TIMEOUT_MS) != HAL_OK)
    {
        return 0;
    }
    osDelay(10);  /* 用 RTOS 延时，不用 HAL_Delay（避免 TIM6/SysTick 同优先级死锁） */
    if (HAL_UART_Transmit(BSP_SCREEN_UART, (uint8_t *)end, 3, BSP_SCREEN_TIMEOUT_MS) != HAL_OK)
    {
        return 0;
    }
    return 1;
}
