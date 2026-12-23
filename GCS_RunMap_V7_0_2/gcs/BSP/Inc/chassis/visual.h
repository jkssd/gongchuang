#ifndef __VISUAL_H
#define __VISUAL_H

#include <stdint.h>
#include "global_var.h"

/* ============================================================
   视觉模块（对接 MaixCAM2 的 main.py 程序，115200，UART4）

   —— 主机模式命令（恢复5字节，视觉程序必须同步更新）——
     [0x66][模式][目标][校验][0x77]    校验 = (0x66+模式+目标) & 0xFF
     模式: 0=空闲  1=二维码  2=原料区(目标=颜色1~6)  3=圆环(粗加工/暂存)  4=暂存区码垛(目标=颜色1~6)

   模式设置后视觉逐帧连续回传，不需要序号、逐帧请求或回合确认。
   空闲保持相机取帧并每秒回心跳；模式5仍只在查询时回颜色结果。

   —— 视觉回传帧 ——
     [0x66][类型][数据...][校验][0x77]  校验 = 类型起到校验前所有字节之和 & 0xFF
     心跳   [0x66][0x00][0][0][校验][0x77]                          6字节(忽略)
     二维码 [0x66][0x09][12个数字][校验][0x77]                      16字节(也兼容TYPE=0x01)
     原料区 [0x66][0x02][FLAGS][dXH][dXL][dYH][dYL][校验][0x77]         9字节(FLAGS单字节)
     码垛   [0x66][0x04][FLAGS][dXH][dXL][dYH][dYL][AH][AL][校验][0x77] 11字节，无环号
            FLAGS: bit0=找到目标色 bit1=静止 bit2=XY对准 bit3=三物块连线角度有效
     圆环   [0x66][0x03][标志][环号][XH][XL][YH][YL][AH][AL][校验][0x77] 12字节
            标志位域: bit0=有环 bit1=有角度；环号=2(找到2号环)，0=未找到
     XY和角度均为有符号16位大端；模式4的XY为视觉指定颜色偏差除以2，电控直接使用传输值。
     模式4角度为三物块中心连线相对画面水平线的角度×10，右端更低为正，不除以2。
     bit2只表示XY对准；bit3无效时角度0不能作为调平成功。模式2、3格式不变。
============================================================ */

/* 视觉模式编号（和 main.py 一致） */
#define VIS_MODE_IDLE     0    /* 空闲：USB持续取帧，控制模式下每秒回心跳 */
#define VIS_MODE_QR       1    /* 二维码（板载摄像头） */
#define VIS_MODE_RAW      2    /* 原料区（USB摄像头看地面） */
#define VIS_MODE_ROUGH    3    /* 粗加工/暂存区圆环 */
#define VIS_MODE_STACK    4    /* 暂存区码垛物块，11字节XY+三物块连线角度帧 */

/* ===== UART4 接收状态（visual.c 里定义） ===== */
#define VISION_BUF_SIZE 32                  /* 帧缓冲大小(最长帧16字节) */

extern volatile uint8_t vision_rx_len;       /* 当前接收工作帧长度 */
extern uint8_t vision_rx_byte;               /* 中断单字节接收 */
extern uint8_t vision_rx_buf[VISION_BUF_SIZE];  /* 帧缓冲 */
extern uint8_t vis_frame_len;             /* 完整帧长度 */
extern volatile uint8_t vision_rx_flag;      /* 收到一帧=1（调 vision_parse 消费） */

/* ===== 解析结果（visual.c 里定义，任务代码里读） ===== */
/* 二维码结果（模式1） */
extern volatile uint8_t qr_new;           /* 收到新二维码帧=1，读完清零 */

/* 物块结果（模式2/4）FLAGS位域: bit0=识别 bit1=静止 bit2=XY已对准；模式4另有bit3 */
extern volatile uint8_t raw_flags;        /* 原始FLAGS字节(0x07=识别+静止+对准) */
extern volatile uint8_t raw_found;        /* bit0：看到目标色物块 */
extern volatile uint8_t raw_motion;       /* bit1：转盘停了 */
extern volatile uint8_t raw_aligned;     /* bit2：已对准可下爪(视觉判定偏差≤8px) */
extern volatile int16_t raw_dx, raw_dy;   /* 物块相对画面中心偏差(像素)：dx右正 dy下正 未识别=0（新协议，无需再减160/120） */
extern volatile uint8_t raw_new;          /* 收到新原料区帧=1，读完清零 */
extern volatile uint8_t stack_ang_ok; /* 模式4 FLAGS bit3；仅本帧三物块连线角度有效 */
extern volatile float stack_ang;          /* 模式4连线角度(度)，右端低为正；无效时清0 */

/* 圆环结果（模式3，粗加工/暂存共用） */
extern volatile uint8_t ring_found;       /* 标志字节：bit0=有环 bit1=有角度 */
extern volatile uint8_t ring_no;          /* 当前锁定环号 1/2/3，0=认不出 */
extern volatile int16_t ring_dx;          /* 环中心相对图像中心的水平偏差(像素) */
extern volatile int16_t ring_dy;          /* 环中心相对图像中心的垂直偏差(像素) */
extern volatile float   ring_ang;         /* 双环连线角度(度)，0=没测到 */
extern volatile uint8_t ring_new;         /* 收到新圆环帧=1，读完清零 */

/* 颜色查询结果（模式5，问答式，备用方案） */
extern volatile uint8_t color_code;       /* 1红2黄3蓝4绿5黑6浅蓝，0=没识别到 */
extern volatile uint8_t color_motion;       /* 1=转盘静止 0=在动 */
extern volatile uint8_t color_new;          /* 收到新颜色帧=1，读完清零 */

/* ===== 直接发送5字节模式命令；视觉随后连续回传 ===== */
void visual_idle(void);                   /* 模式0：空闲 */
void identify_QR_code(void);              /* 模式1：读二维码 */
void raw_zone_watch(uint8_t color);       /* 模式2：盯原料区，目标=颜色1~6 */
void zancun(uint8_t color);               /* 模式4：码垛盯中间物料，目标=颜色1~6 */
void rough_ring_watch(void);              /* 模式3：盯粗加工区圆环 */
void raw_color_query(void);               /* 模式5：问一次当前画面最大物块颜色(备用) */

/* ===== 接收处理 ===== */
void vision_service(void);                /* 主循环/等待中消费连续回传帧，不主动发请求 */
void visual_rx_start(void);               /* 上电挂UART4中断接收（调一次） */
void vision_parse(void);                     /* 有帧就校验+解析（主循环/等待函数里调） */

#endif
