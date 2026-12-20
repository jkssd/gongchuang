#ifndef APP_STATIONARY_TRANSFER_H
#define APP_STATIONARY_TRANSFER_H

#include <stdint.h>

#define APP_STAGE4_TRANSFER_ENABLE 1
#define APP_STAGE4_USE_DEFAULT_TASK 1
#define APP_TRANSFER_CLAW_ENABLE   1
#define APP_TRANSFER_PLACE_VISION_ENABLE 0  /* 下降到标定高度后直接放料。 */

#if APP_STAGE4_TRANSFER_ENABLE
extern volatile uint8_t app_dbg_transfer_cycle;
extern volatile uint8_t app_dbg_transfer_step;
extern volatile uint8_t app_dbg_transfer_fault;
extern volatile uint8_t app_dbg_transfer_feedback_axis;
/* Independent test: a warning persists, a pending action clears on recovery. */
extern volatile uint8_t app_dbg_transfer_warning, app_dbg_transfer_wait;
extern volatile uint8_t app_dbg_transfer_warning_axis;
extern volatile uint32_t app_dbg_transfer_warning_mask, app_dbg_transfer_rechecks;
extern volatile uint8_t app_dbg_transfer_warn13_mask, app_dbg_transfer_warn13_axis;
extern volatile uint32_t app_dbg_transfer_gap_ms;
extern volatile uint8_t app_dbg_transfer_vision_target;
/* 0=三帧实测，1=部分历史帧，2=历史最佳姿态，3=料盘标定姿态，
   4=历史模型预测，5=总超时位置。 */
extern volatile uint8_t app_dbg_transfer_pick_fallback;
extern volatile uint8_t app_dbg_transfer_ring_reply;
#endif

/* The caller owns the vision and tower UARTs, with the chassis parked. */
uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3],
                                  uint8_t retrieve);
void APP_StationaryTransfer_VerifyTop(void);
uint8_t APP_StationaryTransfer_RunFixed(const uint8_t colors[3], const uint8_t rings[3]);

#endif
