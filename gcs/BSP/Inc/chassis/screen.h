#ifndef SCREEN_H
#define SCREEN_H

#include <stdint.h>

/* ============================================================
   screen 模块 —— 陶晶驰智能串口屏接口(USART2 TX=PA2, 9600 8N1)

   发送格式：ASCII 指令语法，中文文本为 GB2312 国标编码，
   命令后再发 3 字节原始 HEX 结束符，例如：
     page0.t0.txt="123"  然后发送 FF FF FF
   两部分之间不附加空格、回车或换行。

   只用page0.t0.txt；运行中：156+123+516+231 抓3 放2。
   结束后两项同时显示：正确抓取数：3 正确放置数：2。
   文本之间用空格分隔，由控件自行排版。
============================================================ */

/* 发一条屏幕指令（中文须已编码为GB2312，自动补原始 FF FF FF），
   用法 screen_send("page0.t0.txt=\"123\"") */
void screen_send(const char *cmd);

/* 把四组任务码与两项次数一起刷到page0.t0.txt */
void screen_send_task(void);

/* 次数变化时刷新同一个文本；按流程成功结果统计，不代表传感器确认。 */
void screen_send_counts(void);
/* 正式流程退出时先清空任务码，再显示累计次数；后续刷新不会恢复任务码。 */
void screen_show_result(void);
void screen_reset_counts(void);
void screen_record_catch(void);
void screen_record_place(void);

#endif
