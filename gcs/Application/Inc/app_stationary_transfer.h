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
extern volatile uint8_t app_dbg_transfer_vision_target;
extern volatile uint8_t app_dbg_transfer_ring_reply;
#endif

/* The caller owns the vision and tower UARTs, with the chassis parked. */
uint8_t APP_StationaryTransfer_Run(const uint8_t colors[3], const uint8_t rings[3],
                                  uint8_t retrieve);

#endif
