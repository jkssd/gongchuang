#ifndef __TOWER_AXIS_H
#define __TOWER_AXIS_H

#include <stdint.h>
#include "X_V2_TLL.h"

/* ============================================================
   塔吊三轴完整控制（底座 / 升降 / 前后）
   ------------------------------------------------------------
   移植自原工程 工训赛省赛方案/MDK-ARM/Hardware/zhuan_pan.c。

   【与 tower_lite.c 的关系】
   tower_lite.c 是 gcs 工程原有的"精简塔吊"，提供：
       tower_lite_init / tower_lite_home / tower_lite_wait_home /
       tower_lite_turn / tower_lite_stop / tower_lite_read_angle
       tower_qianhou_move / tower_qianhou_stow / tower_qianhou_extend
       tower_sheng_move / tower_dizuo_tongshi / tower_wait_all / tower_wait_sheng
   本文件是"完整塔吊"，提供原工程 zhuan_pan.c 的全部能力：
       · 底座/升降/前后 三轴任意组合动作
       · 丝滑（提前放行）等待机制 + 编码器偏置
       · 放料/抓料 两套速度参数组
       · 角度↔0x36 编码器计数换算

   【命名协调规则】
   1) tower_lite 的公开接口一律不改名、不改语义；
      app_chassis_task.c / bsp_raw_track.c 里的现有调用不受影响。
   2) 本模块新增的能力统一用 tower_axis_ 前缀，避免与 tower_lite
      的 tower_sheng / tower_dizuo_* / tower_wait_* 重名：
        tower_sheng              -> tower_axis_sheng
        tower_sheng_start        -> tower_axis_sheng_start
        tower_dizuo_xian         -> tower_axis_dizuo_xian
        tower_dizuo_hou          -> tower_axis_dizuo_hou
        tower_dizuo_sheng        -> tower_axis_dizuo_sheng
        tower_sheng_hou          -> tower_axis_sheng_hou
        tower_sheng_shou         -> tower_axis_sheng_shou
        tower_sheng_shou_zhuan   -> tower_axis_sheng_shou_zhuan
        tower_dizuo_tongshi      -> tower_axis_tongshi
        tower_dizuo_tongshi_start-> tower_axis_tongshi_start
        tower_wait_mask          -> tower_axis_wait_mask
        tower_wait_all           -> tower_axis_wait_all
      下面这四个名字 gcs 里没有同名符号，保留原名便于与原工程对照：
        tower_speed_set / tower_motion_profile_set /
        tower_deg_to_read / tower_dizuo_set_pid / tower_dizuo_save_pid
   3) 静态函数 ta_yu_set / ta_yu_bu 在原工程里就是 static，
      本文件保持 static，不会与其它文件产生符号冲突。
   4) 本文件不重复实现 tower_lite 已有的前后轴单轴运动，
      前后轴单轴请直接用 tower_qianhou_move()。
   ============================================================ */

/* 等待掩码：组合 TA_WAIT_DIZUO / TA_WAIT_SHENG / TA_WAIT_QIANHOU */
#define TA_WAIT_DIZUO   0x01
#define TA_WAIT_SHENG   0x02
#define TA_WAIT_QIANHOU 0x04

/* 三轴电机地址（与 tower_lite.c 保持一致） */
#define TOWER_AXIS_ADDR_DIZUO    1
#define TOWER_AXIS_ADDR_SHENG    2
#define TOWER_AXIS_ADDR_QIANHOU  3

/* 动作参数组 */
#define TA_MOTION_DEFAULT 0U   /* 默认组 */
#define TA_MOTION_PUT     1U   /* 放料组（圆环放料、码垛） */
#define TA_MOTION_CATCH   2U   /* 抓料组（从圆环抓回） */

/* ------------------------------------------------------------
   初始化与回零
   ------------------------------------------------------------ */
/* 使能三轴驱动器（底座/升降/前后），非阻塞 */
void tower_axis_init(void);
void tower_axis_align_step(uint8_t addr, float degrees);

/* 开局回零：前后=碰撞回零，底座=单圈单向。
   返回 1=两轴都回复接受（不代表已回零到位）；0=至少一轴未确认 */
uint8_t tower_axis_home(void);
extern volatile int16_t tower_home_diag[2]; /* failure-only 0x3B, push / base */

/* 急停三轴 */
void tower_axis_stop(void);

/* ------------------------------------------------------------
   速度 / 参数组
   ------------------------------------------------------------ */
/* 设置普通姿态动作的速度百分比（100=原速）；返回旧值 */
uint16_t tower_speed_set(uint16_t percent);

/* 切换动作参数组（放料/抓料/默认）；返回旧组 */
uint8_t tower_motion_profile_set(uint8_t profile);

/* ------------------------------------------------------------
   单轴与组合动作
   ------------------------------------------------------------ */
/* 底座转到指定角度（带符号），非阻塞。
   与 tower_lite_turn 的区别：本函数使用完整塔吊的
   编码器偏置 + 丝滑提前量机制，并按参数组选择速度。 */
void tower_axis_turn(float angle_deg);

/* 升降轴单独动到指定角度并按参数等待 */
void tower_axis_sheng(float sheng_deg, uint16_t max_ms, uint8_t silk);

/* 升降轴非阻塞启动（速度/加速度由调用方指定） */
void tower_axis_sheng_start(float sheng_deg, uint16_t speed, uint8_t acc);

/* 底座先动：发底座 → 等 ms → 同步发升降+前后 */
void tower_axis_dizuo_xian(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk);

/* 升降前后先动：同步发升降+前后 → 等 ms → 发底座 */
void tower_axis_dizuo_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk);

/* 升降先动：发升降 → 等 ms → 同步发底座+前后 */
void tower_axis_dizuo_sheng(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk);

/* 底座+前后先动：同步发底座+前后 → 等 ms → 发升降 */
void tower_axis_sheng_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk);

/* 升缩同步并等待两轴（底座不动） */
void tower_axis_sheng_shou(float sheng, float hou, uint16_t ms, uint8_t silk);

/* 升缩同步 → 等两轴到位 → 再转底座（转底座不阻塞） */
void tower_axis_sheng_shou_zhuan(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk);

/* 三轴同时动：装一个多机包同一瞬间发车，不等待 */
void tower_axis_tongshi(float zhuan, float sheng, float hou);

/* 三轴同时"相对"动：同上，但参数是相对当前位置的增量（度），
   用的是驱动器的相对位置模式，不依赖回零/绝对基准。
   手眼标定就是用这个点动的：爪子在哪就从哪开始，永远不会大幅跳位。 */
void tower_axis_tongshi_rel(float dzhuan, float dsheng, float dhou);

/* 三轴同时动（只发命令，不读位置、不查到位、不等待完成） */
void tower_axis_tongshi_start(float zhuan, float sheng, float hou);

/* ------------------------------------------------------------
   等待
   ------------------------------------------------------------ */
/* 等待指定轴到位或达到提前量。silk=1 接近即放行，0 严格等到位 */
void tower_axis_wait_mask(uint8_t mask, uint16_t max_ms, uint8_t silk);

/* 等待三轴到位 */
void tower_axis_wait_all(uint16_t max_ms, uint8_t silk);

/* ------------------------------------------------------------
   角度换算与读取
   ------------------------------------------------------------ */
/* 角度 → 0x36 编码器计数（带符号倍率） */
int32_t tower_deg_to_read(uint8_t addr, float deg);

/* 由 0x36 编码器读数反算轴角度（度）；读失败返回 NaN */
float tower_axis_read_deg(uint8_t addr);
float tower_axis_position_to_deg(uint8_t addr, int32_t position);

/* ------------------------------------------------------------
   驱动器 PID（底座轴）
   ------------------------------------------------------------ */
/* 临时写并核对底座驱动器 PID：1=成功 */
uint8_t tower_dizuo_set_pid(uint32_t kp, uint32_t ki, uint32_t kd);

/* 写 Flash 并核对底座驱动器 PID：1=成功 */
uint8_t tower_dizuo_save_pid(uint32_t kp, uint32_t ki, uint32_t kd);

#endif /* __TOWER_AXIS_H */
