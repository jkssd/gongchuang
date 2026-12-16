#ifndef __BSP_RAW_TRACK_H
#define __BSP_RAW_TRACK_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================
   原料区动态夹取（完整移植原工程 tower_task.c 的
   zhui_zong_init / zhui_servo_tick / zhui_zong_run_lian / zhuazhua）

   原工程动态夹取由四部分组成，缺一不可：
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

/* 动态抓取一只：跟随对中 → 下降中继续追 → 确认居中 → 合爪 → 抬升转车盘
   返回 1=成功，0=未居中/丢目标/超时 */
uint8_t RawTrack_Grab(uint8_t color, uint32_t timeout_ms);

/* 抓取成功后抬到放料位并转向车盘 */
void RawTrack_RaiseToPlace(void);

/* ==================================================================
   跟随测试（底盘左右 + 前后伸缩，塔吊不旋转）
   ----------------------------------------------------------------
   用户方案：
     · 图像 dx（横向）→ 底盘左右平移
     · 图像 dy（纵向）→ 前后伸缩轴（爪子前推）
     · 平推达到行程端点时保持限位
   ================================================================== */
#define RTF_KP_LAT      0.46f   /* mm/s per pixel */
#define RTF_KP_EXT      0.14f   /* degrees per pixel per nominal 40 ms */
#define RTF_FILTER_A    0.48f

#define RTF_DEAD_PX     12.0f     /* 死区放大到 12px：物料静止时完全不动作，防抖 */
#define RTF_LIMIT_REVERSE_SIGN (+1.0f) /* Physical reverse on the current chassis wiring. */
#define RTF_MAX_V      130.0f     /* 底盘最大横移速度 mm/s */
#define RTF_MAX_DV      18.0f     /* 每 40 ms 最大横移速度变化 mm/s */
#define RTF_MAX_DQH      7.6f     /* 每 40 ms 最大平推修正角度 */

#define RTF_BOOST_START_PX 20.0f
#define RTF_BOOST_FULL_PX  60.0f
#define RTF_BOOST_MAX      0.65f

#define RTF_EXT_MIN_STEP    0.4f

/* 姿态时序（按现场要求）：
   上电校准 → 平推伸到最长（编码器实测为零点）
   读码/识别阶段 → 从最长处适当收回，便于相机看全物料
   识别完成、准备夹料 → 先伸出到最长伸展处，再下降合爪 */
#define RTF_QH_RECOG_RETRACT  40.0f   /* 识别时从最长处收回的角度（度） */
#define RTF_QH_RECOG_MS       900U    /* 收回后等待到位 */
#define RTF_QH_EXTEND_MS      900U    /* 伸出到最长后等待到位 */  /* 累计超过该角度才真正下发，避免刷爆步进总线 */
/* 平推绝对角上下限（回零后坐标系；0=前伸到头, 320=收缩到底） */
#define RTF_EXT_ABS_MIN       0.0f   /* 0° = 伸到最长（校准位） */

#define RTF_QH_START        200.0f /* raw_track_ready() in the reference project */
#define RTF_LOOP_MS     20U       /* 控制周期 */
#define RTF_NOMINAL_MS  40U
#define RTF_LEAD_MS     45.0f
#define RTF_MAX_LEAD_PX 12.0f
#define RTF_OCCLUSION_MS 160U    /* 最近真检测后最多续跟时间 */
#define RTF_STABLE_N    5U        /* 连续在窗帧数达到即判定跟随成功 */

extern volatile int32_t raw_track_dbg_vf;   /* 当前底盘前后速度 mm/s */
extern volatile int32_t raw_track_dbg_vy;   /* 当前底盘左右速度 mm/s */
extern volatile int32_t raw_track_dbg_du;   /* 帧间横向位移 px/帧（给底盘） */
extern volatile int32_t raw_track_dbg_dv;
extern volatile uint32_t raw_track_dbg_selftest;
extern volatile uint32_t raw_track_dbg_ext_cmd;   /* 平推位置命令实际下发次数 */
extern volatile uint8_t  raw_track_dbg_ext_sat;   /* 平推是否已顶到限位 */

/* 跟随测试：返回 1=已稳定对准，0=超时/丢目标 */
void RawTrack_ResetSharedArc(void);
uint8_t RawTrack_FollowTest(uint8_t color, uint32_t timeout_ms, uint8_t auto_grab,
                            uint8_t dry_run);
/* ==================================================================
   运行时可变增益（位置环 P，ST-LINK 直接写地址即可，不必重烧）
   ------------------------------------------------------------------
   rtf_kp_lat : 横向 mm/s per px（底盘左右）
   rtf_kp_ext : 纵向 度   per px（平推位置）
   先只调 P，P 合适后再加 I/D（rtf_ki_* / rtf_kd_* 目前已预留）
   ================================================================== */
extern volatile uint8_t rtf_swap_axes;   /* 1=底盘 vx/vy 交换（默认 1） */
extern volatile float rtf_sign_lat;  /* 底盘左右方向（+1/-1，运行时可变） */
extern volatile float rtf_sign_ext;  /* 平推前后方向（+1/-1，运行时可变） */
extern volatile float rtf_kp_lat;
extern volatile float rtf_kp_ext;
extern volatile float rtf_ki_lat;
extern volatile float rtf_ki_ext;
extern volatile float rtf_kd_lat;
extern volatile float rtf_kd_ext;

/* 阶跃测试：非 0 时给纵向/横向各叠加一个固定偏差（px），用来测 Kp 的响应 */
extern volatile int32_t rtf_step_px;
extern volatile int32_t rtf_step_axis;   /* 1=仅纵向(平推) 2=仅横向(底盘) 3=两者 */

/* 位置环输出（调试） */
extern volatile int32_t raw_track_dbg_qh_target;

/* 上电实测的平推最长伸展位角度（TowerTask 用编码器读取后写入）。
   < 0 表示尚未读到，此时退回 RTF_QH_START。 */
extern volatile float qh_zero_deg;

/* 供上位机观测：魔数 0xA5C3E1F2 + 编码器实测角度（IEEE754 位） */
extern volatile uint32_t qh_zero_probe[2];

/* 平推角度运行时限幅：若实测起点超出默认范围会自动撑开，避免一上电被猛拽 */
extern volatile float qh_lim_lo;
extern volatile float qh_lim_hi;
#endif /* __BSP_RAW_TRACK_H */
