#ifndef APP_STAGE4_OPS_H
#define APP_STAGE4_OPS_H
#include <stdint.h>

typedef struct { float x,y; } s4_point_t;
typedef struct {
    s4_point_t goal, residual;
    float heading;
    uint8_t ready, state, fault, mask;
    /* Time and distance since the last confirmed camera fix. */
    uint32_t history_age_ms;
    float travel_mm, ops_speed_mm_s;
    uint8_t using_ops, ops_finish;
    uint8_t line_count;
    int16_t line_tenths;
    uint32_t rejected;  /* 仅统计被剔除的跳点，不计空帧。 */
} s4_debug_t;
extern volatile s4_debug_t s4_dbg;

/* Both ring stations, called by MapTask with the claw at the camera pose. */
uint8_t S4_Calibrate(float heading_deg, uint8_t stacked);
/* Retry from rest without shifting the station reference or extending the
   allowed travel. The last reason determines whether motion is allowed. */
uint8_t S4_Reacquire(uint8_t reason);
/* Valid only for a second, independent stopped R2 fix with a stable line. */
uint8_t S4_RelativeFix(s4_point_t *delta);
void S4_ShiftFix(s4_point_t delta);
uint8_t S4_MapFix(s4_point_t *goal);
void S4_Clear(void);
#endif
