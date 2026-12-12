#include "screen.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <string.h>
#include "global_var.h"

/* ============================================================
   screen.c —— 陶晶驰智能串口屏(USART2)

   说明：
   只向page0.t0.txt写任务码与抓取/放置正确次数。
============================================================ */

static uint8_t result_only = 0;

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将指令和结束符发往串口屏
//  @return            /
//  @param             cmd 要发送的命令
//  @Sample usage:     screen_send(cmd);
//------------------------------------------------------------------------------------------------------------------
void screen_send(const char *cmd)
{
    uint16_t len;
    static const uint8_t end[3] = {0xFF, 0xFF, 0xFF};

    if (cmd == 0)
    {
        return;
    }
    len = (uint16_t)strlen(cmd);
    if (len == 0)
    {
        return;
    }

    if (HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, 100) != HAL_OK)
    {
        return;
    }
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)end, 3, 100);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              向串口屏显示两批任务码和抓放计数
//  @return            /
//  @param             /
//  @Sample usage:     screen_send_task();
//------------------------------------------------------------------------------------------------------------------
void screen_send_task(void)
{
    char buf[96];

    if (result_only)
    {
        screen_send_counts();
        return;
    }

    /* 中文为GB2312，控件自行排版。 */
    snprintf(buf, sizeof(buf),
             "page0.t0.txt=\"%d%d%d+%d%d%d+%d%d%d+%d%d%d \xD7\xA5%u \xB7\xC5%u\"",
             batch1_color[0], batch1_color[1], batch1_color[2],
             batch1_ring[0],  batch1_ring[1],  batch1_ring[2],
             batch2_color[0], batch2_color[1], batch2_color[2],
             batch2_ring[0],  batch2_ring[1],  batch2_ring[2],
             (unsigned int)catch_ok_count, (unsigned int)place_ok_count);
    screen_send(buf);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              更新串口屏上的抓取和放置计数
//  @return            /
//  @param             /
//  @Sample usage:     screen_send_counts();
//------------------------------------------------------------------------------------------------------------------
void screen_send_counts(void)
{
    char buf[96];

    if (result_only == 0)
    {
        screen_send_task();
        return;
    }

    /* 结束后两项同时显示，用空格分开：正确抓取数：n 正确放置数：n。 */
    snprintf(buf, sizeof(buf),
             "page0.t0.txt=\"\xD5\xFD\xC8\xB7\xD7\xA5\xC8\xA1\xCA\xFD\xA3\xBA%u \xD5\xFD\xC8\xB7\xB7\xC5\xD6\xC3\xCA\xFD\xA3\xBA%u\"",
             (unsigned int)catch_ok_count, (unsigned int)place_ok_count);
    screen_send(buf);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              切换串口屏到成绩显示
//  @return            /
//  @param             /
//  @Sample usage:     screen_show_result();
//------------------------------------------------------------------------------------------------------------------
void screen_show_result(void)
{
    result_only = 1;
    screen_send("page0.t0.txt=\"\""); // 先清空任务码，不清零计数。
    screen_send_counts();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              清零抓放计数并刷新屏幕
//  @return            /
//  @param             /
//  @Sample usage:     screen_reset_counts();
//------------------------------------------------------------------------------------------------------------------
void screen_reset_counts(void)
{
    result_only = 0;
    catch_ok_count = 0;
    place_ok_count = 0;
    screen_send_counts();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              记录一次成功抓取并刷新屏幕
//  @return            /
//  @param             /
//  @Sample usage:     screen_record_catch();
//------------------------------------------------------------------------------------------------------------------
void screen_record_catch(void)
{
    if (catch_ok_count < UINT8_MAX)
    {
        catch_ok_count++;
    }
    screen_send_counts();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              记录一次成功放置并刷新屏幕
//  @return            /
//  @param             /
//  @Sample usage:     screen_record_place();
//------------------------------------------------------------------------------------------------------------------
void screen_record_place(void)
{
    if (place_ok_count < UINT8_MAX)
    {
        place_ok_count++;
    }
    screen_send_counts();
}
