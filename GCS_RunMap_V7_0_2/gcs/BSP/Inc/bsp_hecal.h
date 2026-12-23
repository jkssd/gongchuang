#ifndef __BSP_HECAL_H
#define __BSP_HECAL_H

#include <stdint.h>

/* ============================================================
   bsp_hecal —— 手眼标定服务（Hand-Eye CALibration service）

   背景
   ----------------------------------------------------------------
   看物料的 USB 摄像头固定在夹爪正上方，跟着夹爪一起
      前后平推（伸缩轴） / 左右旋转（底座轴） / 上下升降（升降轴）
   所以要"夹爪精确跟随物料"，必须先知道：
       1) 摄像头像素 → 机构运动的换算关系（2x2 雅可比）
       2) 爪心在图像里的像素坐标（TCP 投影点 p_c）
   这两件事都只能靠"动一下轴、看一眼图像"测出来，
   因此固件必须能被上位机远程控制三轴并回读位置。

   本模块就是这条标定通道：走 UART4（和视觉同一条链路），
   由 MaixCAM2 转发的上位机指令驱动。
   只有显式打开"标定模式"（HEC_CTRL op=1）后才接受运动指令，
   正常跑图时不可能误动。

   协议（UART4, 115200 8N1，与 bsp_vision 同一链路）
   ----------------------------------------------------------------
   所有帧：[0x66][type][payload...][CHK][0x77]
            CHK = 从 type 起累加到最后一个 payload 字节，取低 8 位

   上位机 → STM32：
     0x31 HEC_MOVE   11 字节  三轴绝对定位（"业务角度"，同 tower_dizuo_tongshi）
            [66][31][dz_L][dz_H][sh_L][sh_H][qh_L][qh_H][flags][CHK][77]
            dz/sh/qh: int16 小端，0.1° 单位
                     dz = 底座角度（带符号，±360）
                     sh = 升降角度（0=零位，760=抓料高度）
                     qh = 前后角度（0=前伸到头，数增大=收缩）
            flags: bit0=1 到位后再回报（保留，当前一律到位后回报）
     0x35 HEC_JOG    11 字节  三轴【相对】点动（增量，0.1°）
            [66][35][ddz_L][ddz_H][dsh_L][dsh_H][dqh_L][dqh_H][flags][CHK][77]
            ★ 标定就用这一条：不需要回零、不需要绝对基准，
              从当前位置走增量，永远不会大幅跳位。
     0x32 HEC_QUERY   5 字节  [66][32][00][CHK][77]   立即回一帧 REPORT
     0x33 HEC_CLAW    5 字节  [66][33][state][CHK][77]
            state: 0=张爪 1=合爪 2=动态抓取预备角 3=识别姿态
     0x34 HEC_CTRL    6 字节  [66][34][op][arg][CHK][77]
            op: 1=进入标定模式 2=退出标定模式 3=三轴急停
                4=设置速度百分比（arg=1~100） 5=清标志

   STM32 → 上位机：
     0x3A HEC_REPORT 23 字节
            [66][3A][dz_L][dz_H][sh_L][sh_H][qh_L][qh_H]
                   [p1×4][p2×4][p3×4][flags][CHK][77]
            dz/sh/qh = 最近一次下发的目标角度（0.1°）
            p1/p2/p3 = 底座/升降/前后 的 0x36 编码器原始计数（int32 小端）
            flags: bit0 底座到位 bit1 升降到位 bit2 前后到位
                   bit3 标定模式已打开  bit4 塔吊回零完成（可安全动作）
                   bit5 仍在运动中        bit6 三个编码器都读到了
                   bit7 上次指令因未开标定模式被丢弃
   ============================================================ */

/* ---- 帧类型 ---- */
#define HEC_MOVE         0x31       /* 绝对值移动: [66][31][dz][sh][qh][chk][77]，dz/sh/qh 各 int16，0.1° */
#define HEC_QUERY        0x32       /* 查状态: [66][32][flags][chk][77]，回 HEC_REPORT */
#define HEC_CLAW         0x33       /* 夹爪: [66][33][状态][chk][77]，0=开 1=合 2=夹角 3=识别位 */
#define HEC_CTRL         0x34       /* 控制: [66][34][op][arg][chk][77]，op 见下面 HEC_OP_* */
#define HEC_JOG          0x35       /* 相对点动(位置模式): [66][35][ddz][dsh][dqh][flags][chk][77] */
#define HEC_VJOG         0x36       /* 三轴速度: [66][36][vdz][vdsh][vdqh][chk][77]，0.1°/s（驱动器不一定支持） */
#define HEC_PMOVE        0x37       /* 梯形曲线移动: [66][37][ddz][dqh][chk][77]，固件 100Hz 生成曲线 */
#define HEC_CHASSIS      0x39       /* 底盘速度: [66][39][vx][vy][w][chk][77]，vx/vy 0.1mm/s、w 0.01rad/s */
#define HEC_TRACK        0x3B       /* 视觉偏差交给原工程跟踪器: [66][3B][dx][dy][chk][77] */
#define HEC_REPORT       0x3A       /* 状态回报: [66][3A][dz][sh][qh][p1][p2][p3][flags][chk][77] */

/* ---- 帧长度（含 66 与 77） ---- */
#define HEC_LEN_MOVE    11
#define HEC_LEN_QUERY    5
#define HEC_LEN_CLAW     5
#define HEC_LEN_CTRL     6
#define HEC_LEN_JOG     11
#define HEC_LEN_VJOG    10
#define HEC_LEN_PMOVE    8
#define HEC_LEN_CHASSIS  10
#define HEC_LEN_TRACK    8
#define HEC_LEN_TRACK    8
#define HEC_LEN_REPORT  23

/* ---- REPORT flags ---- */
#define HEC_RP_ARR_DIZUO 0x01       /* bit0 底座到位 */
#define HEC_RP_ARR_SHENG 0x02       /* bit1 升降到位 */
#define HEC_RP_ARR_QIANHOU 0x04       /* bit2 伸缩到位 */
#define HEC_RP_MODE_ON   0x08       /* bit3 标定模式已开（不开不收移动指令） */
#define HEC_RP_READY     0x10       /* bit4 已回零/可做绝对移动 */
#define HEC_RP_MOVING    0x20       /* bit5 正在运动 */
#define HEC_RP_POS_VALID 0x40       /* bit6 位置读数有效 */
#define HEC_RP_DROPPED   0x80       /* bit7 有指令被软限位丢弃 */

/* ---- CLAW 状态 ---- */
#define HEC_CLAW_OPEN       0
#define HEC_CLAW_CLOSE      1
#define HEC_CLAW_JIAO       2
#define HEC_CLAW_IDENTIFY   3

/* ---- CTCL op ---- */
#define HEC_OP_MODE_ON      1
#define HEC_OP_MODE_OFF     2
#define HEC_OP_STOP         3
#define HEC_OP_SPEED        4
#define HEC_OP_CLEAR        5
#define HEC_OP_HOME         6   /* 使能三轴并回零（回零完成才置 ready） */
#define HEC_OP_RELEASE      7   /* 立刻释放三轴电机：失能，方便手工摆姿态 */

/* ---- 调试观察量（ST-LINK 可按符号直读） ---- */
extern volatile uint8_t  hecal_mode;        /* 1=标定模式已打开 */
extern volatile uint8_t  hecal_ready;       /* 1=塔吊回零完成 */
extern volatile uint8_t  hecal_home_req;    /* 1=上位机要求"使能+回零" */
extern volatile float    hecal_cmd_dz;      /* 最近下发目标（°） */
extern volatile float    hecal_cmd_sh;
extern volatile float    hecal_cmd_qh;
extern volatile uint32_t hecal_dbg_moves;   /* 收到的 MOVE 帧数 */
extern volatile uint32_t hecal_dbg_reports; /* 已发出的 REPORT 帧数 */
extern volatile uint32_t hecal_dbg_dropped; /* 未开标定模式被丢弃的指令数 */
extern volatile uint32_t hecal_dbg_timeout; /* 等不到到位标志、超时回报的次数 */
extern volatile uint32_t hecal_dbg_tick;    /* 心跳（NavTask 每拍+1，判断系统是否还在跑） */

/* 由 bsp_vision.c 解析出一条 HECAL 指令后调用 */
void BSP_HECAL_OnFrame(const uint8_t *frame, uint8_t len);

/* 周期调用（NavTask，标定模式下 20ms 一次）：
   负责"等三轴到位 → 回一帧 REPORT" */
void BSP_HECAL_Tick(void);

/* 塔吊回零完成后由 TowerTask 调用，置 1 才允许动作 */
void BSP_HECAL_SetReady(uint8_t ready);

/* 释放三轴电机（失能）：机械臂变成"松的"，可以手工摆姿态。
   注意失能后重力可能会把升降/伸缩轴带走。 */
void BSP_HECAL_ReleaseAxes(void);

/* 当前是否打开了标定模式（NavTask 用它决定轮询周期与屏幕内容） */
uint8_t BSP_HECAL_IsActive(void);

#endif /* __BSP_HECAL_H */
