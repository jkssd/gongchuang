#ifndef __BSP_RAW_TRACK_H
#define __BSP_RAW_TRACK_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================
   独立手眼标定工具的原有视觉伺服接口。

   此旧模式的控制组成：
     1) 底盘视觉伺服：dx→前后速度, dy→左右速度（Kp_F / Kp_L）
     2) 前后伸缩轴跟随：dy 积分成伸缩角（KI_T），让爪子主动贴向物料
     3) 锁头：把车头锁在进入跟随时的朝向（Kp_W），防止边追边拧
     4) 丢料保护：短暂丢料先停，超过 200ms 回追踪起点（Kp_BACK）

   与视觉的接口用 bsp_vision.c 的模式2（vision_raw_*）：
     [66][02][FLAGS][XH][XL][YH][YL][CHK][77]
     FLAGS bit0=看到目标色 bit1=转盘静止 bit2=已对准
     dX 向右为正, dY 向下为正（相对爪心基准 640x480 时 356,237）
   ============================================================ */

/* ===== 参数（数值全部沿用原工程 tower_task.c 的 ZHUI_* 定义） ===== */
#define RAW_TRACK_KP_F          2.5f    /* 前向增益 mm/s per px（dx右正→后退对准） */
#define RAW_TRACK_KP_L          1.4f    /* 左向增益 mm/s per px（dy下正→左移对准） */
#define RAW_TRACK_KI_T          18.5f   /* 伸缩积分增益 度/px/秒 */
#define RAW_TRACK_ARM_RATE_MAX  220.0f  /* 伸缩角度最大变化率 度/秒 */
#define RAW_TRACK_ARM_STEP_MAX  10.0f   /* 单周期伸缩角度最大变化 度 */
#define RAW_TRACK_QIANHOU_MAX   300.0f  /* 前后轴最大收缩角（0=前伸到头） */
#define RAW_TRACK_QIANHOU_START 220.0f  /* 跟随起始伸缩角（原工程 raw_track_ready 用 200~220） */

#define RAW_TRACK_KP_W          4.0f    /* 锁头增益 度误差→rad/s */
#define RAW_TRACK_W_DEAD        1.0f    /* 锁头死区 度 */
#define RAW_TRACK_W_MAX         0.8f    /* 锁头角速度上限 rad/s */

#define RAW_TRACK_KP_BACK       1.5f    /* 丢目标回起点增益 mm/s per mm */
#define RAW_TRACK_BACK_VMAX     100.0f  /* 丢目标回起点速度上限 mm/s */
#define RAW_TRACK_LOST_HOLD_MS  200U    /* 短暂丢料先停，超过此时长才回起点 */

#define RAW_TRACK_CAR_VMAX      250.0f  /* 底盘最大速度 mm/s */
#define RAW_TRACK_CAR_DV        10.0f   /* 单拍最大速度变化 mm/s（斜坡） */
#define RAW_TRACK_CAR_WEI       300.0f  /* OPS 位移围栏 mm */
#define RAW_TRACK_Y_LIMIT_MM    955.0f  /* 原料区 Y 限位线 mm（防撞转盘） */

#define RAW_TRACK_FILTER_ALPHA  0.7f    /* 新视觉帧低通系数 */
#define RAW_TRACK_CONTROL_MS    20U     /* 标称跟随周期 ms（原工程 20ms） */
#define RAW_TRACK_DT_MAX_MS     40U     /* 积分时间步长上限 ms */

#define RAW_TRACK_OK_PX         4       /* 两轴收敛窗口 px */
#define RAW_TRACK_STABLE        5       /* 连续在窗帧数达到即下爪 */
#define RAW_TRACK_FRAME_TIMEOUT_MS 300U /* 超过此时长没视觉帧→停车 */
#define RAW_TRACK_VISION_RETRY_MS  200U /* 没回包时重发识别请求间隔 */
#define RAW_TRACK_TARGET_LOST_MS   20000U /* 连续丢目标此时长→放弃 */

/* 跟踪状态（ST-LINK 可按符号直读） */
extern volatile uint32_t raw_track_dbg_frames;   /* 收到的视觉帧数 */
extern volatile uint32_t raw_track_dbg_found;    /* 看到目标色的帧数 */
extern volatile uint32_t raw_track_dbg_stable;   /* 当前连续在窗内帧数 */
extern volatile uint32_t raw_track_dbg_stale;    /* 视觉断流次数 */
extern volatile uint32_t raw_track_dbg_retries;  /* 重发识别请求次数 */
extern volatile int32_t  raw_track_dbg_dx;       /* 最新滤波后偏差 X */
extern volatile int32_t  raw_track_dbg_dy;       /* 最新滤波后偏差 Y */
extern volatile int32_t  raw_track_dbg_qianhou;  /* 当前伸缩目标角 */
extern volatile int32_t  raw_track_dbg_w;        /* 当前锁头角速度 rad/s*1000 */

/* 初始化一次跟随：锁头基准、追踪起点、伸缩起始角、清历史 */
void RawTrack_Init(void);

/* 是否启用"丢目标回追踪起点"（闭爪阶段要关掉，避免边闭爪边后退） */
void RawTrack_SetReturnOnLoss(uint8_t on);

/* 处理一拍：解视觉帧 → 底盘速度 + 伸缩轴 + 锁头。返回 0/1/2
   0=无新帧 1=新帧且看到物料 2=新帧但没看到物料 */
uint8_t RawTrack_ServoTick(void);

uint8_t RawTrack_InWindow(void);
uint8_t RawTrack_StableCount(void);
uint8_t RawTrack_Stale(void);
void    RawTrack_LatestDelta(int16_t *dx, int16_t *dy);
void    RawTrack_Stop(void);

/* Stage 3: one dynamic pickup, with chassis heading maintained. */
uint8_t RawTrack_Stage3Grab(uint8_t color, uint32_t timeout_ms, uint8_t dry_run);
extern volatile uint8_t rtf_grab_stage, rtf_grab_abort_reason, rtf_stage3_camera_ready;
extern volatile uint8_t rtf_stage3_pose_correcting, rtf_vision_wait_state;
extern volatile uint8_t rtf_stage3_search_active, rtf_stage3_wait_color;
extern volatile uint32_t rtf_stage3_rejected;

/* E82 only. Keep the failed step even after the lift recovers and the tracker exits. */
typedef struct { uint8_t reason, lift, vision, step; } raw_grab_fault_t;
extern volatile raw_grab_fault_t raw_grab_fault;
extern volatile int32_t rtf_stage3_preview_deg10, rtf_stage3_yaw_error_cdeg;
extern volatile int32_t raw_track_dbg_qh_target, raw_track_dbg_vf, raw_track_dbg_vy;
#endif /* __BSP_RAW_TRACK_H */
