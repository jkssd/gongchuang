#ifndef __TOWER_CAL_H
#define __TOWER_CAL_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================
   塔吊校准角度掉电保存（STM32F407 内部 Flash Sector 7）

   背景：Emm V5 步进驱动器上电后角度从 0 起算，掉电丢失基准，
         因此"手动摆好姿态再读角度"读到的一定是 0（开环无绝对位置反馈）。
   做法：把校准角度作为【相对碰撞回零点的固定角度】保存到 MCU Flash，
         每次上电回零后自动走到该角度，从而实现"上电即到校准位"。

   Flash 布局：STM32F407VETx = 512KB，Sector7 = 0x08060000~0x0807FFFF。
               程序约 30KB（Sector0~3），Sector7 完全空闲。
   ★ 下载时必须选 Erase Sectors，不能 Full Chip Erase，否则参数被擦除。
   ============================================================ */

#define TOWER_CAL_FLASH_ADDR    0x08060000UL
#define TOWER_CAL_FLASH_SECTOR  FLASH_SECTOR_7
#define TOWER_CAL_MAGIC         0x54434C32UL   /* "TCL2" */

/* 默认校准角度：与 tower_lite 上电后 tower_lite_turn(0) 一致，
   仅在 Flash 无有效参数时使用。 */
#define TOWER_CAL_DEFAULT_DIZUO   0.0f
#define TOWER_CAL_DEFAULT_QIANHOU 220.0f   /* 前后轴伸出/工作位（相对回零点） */

typedef struct
{
    uint32_t magic;
    float    dizuo_deg;     /* 底座旋转轴校准角度（°） */
    float    qianhou_deg;   /* 前后伸缩轴校准角度（°），数增大=收缩 */
    uint32_t crc;           /* magic + 两角度位模式之和 */
} tower_cal_t;

/* 读回参数：1=有效，0=无参数（输出默认值） */
uint8_t TowerCal_Load(tower_cal_t *out);

/* 保存参数：擦 Sector7 → 写 → 读回校验；1=成功 */
uint8_t TowerCal_Save(float dizuo_deg, float qianhou_deg);

/* 擦除参数，恢复默认 */
void TowerCal_Erase(void);

/* 上电流程：回零后调用。有参数则走到保存角度；无参数则走默认角度。 */
void TowerCal_ApplyAfterHome(void);

/* 一键保存当前姿态（读两轴编码器角度 → 写 Flash） */
uint8_t TowerCal_SaveCurrent(void);

#endif
