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
} s4_debug_t;
extern volatile s4_debug_t s4_dbg;

/* Valid only in the Stage 4 MapTask, while the arm is at the camera pose. */
uint8_t S4_Calibrate(void);
/* Retry from rest without shifting the station reference or extending the
   allowed travel. The last reason determines whether motion is allowed. */
uint8_t S4_Reacquire(uint8_t reason);
void S4_Clear(void);
#endif
