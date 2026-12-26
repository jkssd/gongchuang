#ifndef V7_NAV_H
#define V7_NAV_H
#include <stdint.h>
#include "v6_route.h"

#define V7_LENGTH 305.f
#define V7_WIDTH 280.f
#define V7_MARGIN 5.f         /* pose reserve, separate from the field edge */
#define V7_EDGE_MM 25.f
#define V7_KEEP_OUT_MM 20.f  /* additional OPS clearance at the four yellow squares */
float v7_lane_reference(float line,float along);
#define V7_FIELD_LIMIT (1200.f - V7_EDGE_MM)
#define V7_POST_RADIUS 25.f
#define V7_POST_EXTRA 15.f
#define V7_POSTS 25
#define V7_CAP 128
#define V7_HOME_PHASE 9U
/* Keep mission phase numbers in every waypoint, even when replanning. */
static inline unsigned v7_station_type(unsigned phase)
{
    return (phase>=6U && phase<=8U) ? phase-3U : phase;
}
#define V7_LAUNCH 4U
#define V7_LAUNCH_SPEED 140.f

typedef struct {float x,y;} Point;
typedef struct {
    Point p[V7_POSTS];
    unsigned n, rev;
    uint8_t overflow;
} Posts;
extern Posts v7_map;
extern const unsigned v7_point_mode;
extern wp_t route[V7_CAP];
extern unsigned v7_len;
extern volatile uint32_t v7_blocked, v7_visited;
extern volatile unsigned v7_plans;
extern volatile unsigned v7_plan_error;
/* One producer. z=-1: confirmed OPS post centre in mm, otherwise a grid ID.
   1 published, 0 duplicate/ignored, -1 invalid, -2 overflow. */
int v7_report_post(int z,float x,float y);
extern volatile uint32_t v7_saved_zones;
void v7_trace_begin(float x,float y,float X,float Y,int h);
void v7_trace_bearing(float heading);
int v7_entered(float x,float y);
int v7_prepare_escape(float x,float y,float heading);
int v7_escape_clear(float x,float y,float X,float Y,int h,float error);
extern volatile unsigned v7_escaping, v7_escape_count, v7_drive_axis;
extern volatile uint32_t v7_leg_detail;
extern Point v7_return_point;
int v7_zone(float x,float y);
int v7_live_clear(float x,float y,float X,float Y,int h,int spin,float error);
int v7_lane_clear(float x,float y,float X,float Y,int h,float error);
float v7_bay_y(float error);
int v7_launch_clear(int h,float x,float y,float X,float Y);
int v7_transit_point_ok(float x,float y,float yaw);
int v7_clear(float x,float y,float X,float Y,int h,int spin);
int v7_append(float x,float y,float heading,unsigned phase);
int v7_repair(float x,float y,float heading,unsigned phase);
void v7_fixture(void);
int v7_work(int z);
int v7_changed(void);
void v7_preview_target(unsigned phase);
uint32_t v7_remaining_zones(const wp_t *w,float x,float y);
#define V7_BEND_MM 26.f
float v7_corner_arc(unsigned i,float x,float y,float yaw);
extern volatile float v7_corner_radius;
extern uint32_t v7_bend_zones;
void v7_preview_handoff(const wp_t *w);
void v7_preview_compute(float x,float y,float yaw,uint32_t known,const Point fixed[25]);
void v7_reset_recovery(void);
void v7_avoid(int z);
/* MapTask brackets a local job (2..8) and its return with this call.
   Phase zero ends the job. Navigation never uses a station exemption. */
void v7_station_work(unsigned phase);
int v7_guard(float x,float y,float yaw,float f,float l,float w,float horizon);
#endif
