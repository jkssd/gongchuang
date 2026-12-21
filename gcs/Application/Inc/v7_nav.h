#ifndef V7_NAV_H
#define V7_NAV_H
#include <stdint.h>
#include "v6_route.h"

#define V7_LENGTH 305.f
#define V7_WIDTH 280.f
#define V7_MARGIN 5.f
#define V7_POST_RADIUS 25.f
#define V7_POST_EXTRA 15.f
#define V7_POSTS 25
#define V7_CAP 128

typedef struct {float x,y;} Point;
typedef struct {
    Point p[V7_POSTS];
    unsigned n, rev;
    uint8_t overflow;
} Posts;
extern Posts v7_map;
extern wp_t route[V7_CAP];
extern unsigned v7_len;
extern volatile uint32_t v7_blocked, v7_visited;
extern volatile unsigned v7_plans;
extern volatile unsigned v7_plan_error;
int v7_zone(float x,float y);
int v7_live_clear(float x,float y,float X,float Y,int h,int spin,float error);
int v7_lane_clear(float x,float y,float X,float Y,int h,float error);
float v7_bay_y(float error);
int v7_clear(float x,float y,float X,float Y,int h,int spin);
int v7_append(float x,float y,float heading,unsigned phase);
void v7_fixture(void);
#endif
