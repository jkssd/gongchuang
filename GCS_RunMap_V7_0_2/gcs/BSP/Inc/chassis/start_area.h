#ifndef __START_AREA_H
#define __START_AREA_H

#include <stdint.h>

// ========================================================
//   场地坐标定义（单位 mm，原点=场地中心 1200,1200）

//   坐标系：X正=右，Y正=上
//   灰色车道：十字形，宽400mm，中心线上 X=0, Y=0
//   场地四角：左下(-1200,-1200)  右下(+1200,-1200)
//             左上(-1200,+1200)  右上(+1200,+1200)

//========================================================

/* --- 启停区2（右下，300×300mm）—— 比赛出发点 --- */
#define START2_X      1082  //1200.0f  /* 启停区2中心 X（距场地中心竖线的水平距离） */
#define START2_Y      -1077 //-1160.0f
/* 启停区2中心 Y（距场地中心横线的垂直距离） */
#define START2_HEAD     90.0f      /* 车头朝向：90=朝上（向原料区方向），0=右，180=左，270=下 */

/* --- 斜出启停区2：车头不变，麦轮直接斜着平移出去（避开右侧二维码板） --- */
#define DIAG_EXIT_DX  -132.0f     /* 斜出位移X：向左132=3×44（1082-132=950，落板正中车道） */
#define DIAG_EXIT_DY  +176.0f     /* 斜出位移Y：向上176=4×44 → 3-4-5勾股(132-176-220)，36.87°，落点(950,-901) */
#define DIAG_EXIT_VEL  100        /* 斜走速度 mm/s */

// 原料区
#define RAW_APPROACH_X   20//100.0f //23
#define RAW_APPROACH_Y  890 //800.0f //882

// 粗加工区
#define COARSE_X     23    // 145.0f//23.81
#define COARSE_Y    -827  // -740.0f//-847.5

// 暂存区
#define TEMP_X       -827 //-750.0f//847.5
#define TEMP_Y       23 //    110.f//23.81

// 二维码板位置
#define QR_X            1000.0f
#define QR_Y            -25.0f


#define COL_RED        1   /* 红色 */
#define COL_YELLOW     2   /* 黄色 */
#define COL_BLUE       3   /* 蓝色 */
#define COL_GREEN      4   /* 绿色 */
#define COL_BLACK      5   /* 黑色 */
#define COL_LIGHTBLUE  6   /* 浅蓝色 */

/* 正式抓料流程和测试入口共用的批次、准备姿态及抓后回位。 */
void raw_select_batch(uint8_t batch); // 0第一批，1第二批
void raw_track_ready(uint8_t lift_first);
void raw_approach_ready(void); // 行驶中展开动态抓取姿态并启动当前批次首色识别，不进入追料。
uint8_t raw_finish_grab(float approach_x, float approach_y, uint8_t last);

void start_area_init(void);
uint8_t goto_QR(void); // 1扫码阶段完成，0导航失败。
uint8_t goto_cujiagong(void); // 1完成；0导航/校准失败，主流程停止后续任务。
uint8_t goto_raw(void); // 三只均完成返回1；抓取重试耗尽返回0，主流程停止。
void goto_zancun(void);
uint8_t goto_raw_two(void);
void goto_zancun_two(void);
uint8_t goto_cujiagong_two(void);
uint8_t goto_raw_juesai(void);
uint8_t goto_raw_juesai_two(void);
void goto_QR_juesai(void);

// 决赛 A 独立路线。
void goto_QR_juesai_A(void);
uint8_t goto_raw_juesai_A(void);
uint8_t goto_cujiagong_A(void);
void goto_zancun_A(void);
uint8_t goto_raw_juesai_two_A(void);
uint8_t goto_cujiagong_two_A(void);
void goto_zancun_two_A(void);

// 决赛 B 独立路线。
void goto_QR_juesai_B(void);
uint8_t goto_raw_juesai_B(void);
uint8_t goto_cujiagong_B(void);
void goto_zancun_B(void);
uint8_t goto_raw_juesai_two_B(void);
uint8_t goto_cujiagong_two_B(void);
void goto_zancun_two_B(void);
#endif
