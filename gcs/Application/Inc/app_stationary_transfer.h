#ifndef APP_STATIONARY_TRANSFER_H
#define APP_STATIONARY_TRANSFER_H

#include <stdint.h>

#define APP_STAGE4_TRANSFER_ENABLE 1
#define APP_STAGE4_USE_DEFAULT_TASK 1
#define APP_TRANSFER_CLAW_ENABLE   1
#define APP_TRANSFER_PLACE_VISION_ENABLE 0  /* 下降到标定高度后直接放料。 */

#if APP_STAGE4_TRANSFER_ENABLE
/* Completed sequences, not sensor confirmations of deposited pieces. */
extern volatile uint8_t v6_retrieved, v6_placed;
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
extern volatile uint8_t app_dbg_transfer_ring_reply;
#endif

/* The caller owns the vision and tower UARTs, with the chassis parked. */
uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3],
                                  uint8_t retrieve);
uint8_t APP_StationaryTransfer_VerifyTop(void);
uint8_t APP_StationaryTransfer_PrepareTray(uint8_t ring);
/* Both stations place three pieces. Only processing returns them to the tray. */
uint8_t APP_StationaryTransfer_RunFixed(const uint8_t colors[3], const uint8_t rings[3],
                                       uint8_t retrieve, const uint8_t stack_dest[3],
                                       uint8_t travel_next);

#endif
