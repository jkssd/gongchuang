
#include <stdio.h>
#include <math.h>
#include "v7_nav.h"
enum { NAV_OK, NAV_GYRO, NAV_STALE, NAV_NO_PROGRESS, NAV_TIMEOUT, NAV_GAP, NAV_INVALID };
static float x,y,ops_jiao,v7_track_offset;
static int turns,moves,failures,fresh=1;
static float offset_used;
static float cross_command(float ux,float uy,float dx,float dy,float v){
 const float kp=2;
 const int v61_transit=1;
 float cross = -dx * uy + dy * ux;
            /* Transit joins are explicit orthogonal legs. Never mix in a
               perpendicular velocity during a straight translation. */
            float c = v61_transit ? 0.f : kp * cross;
            
 return c;
}
static uint8_t v6_slow_route,v613_nav_reason,v613_retry;
static float get_x(void){return x;}
static float get_y(void){return y;}
static void Motor_Stop(void){}
static uint32_t ops_discontinuities(void){return 0;}
static int ops_pose_fresh(void){return fresh;}

static void base_pose_poll(void){}
static int route_reacquire(unsigned epoch,int why,int a){
 (void)epoch;(void)why;(void)a;fresh=1;return 1;
}
static int turn_to_head(float th){
 ++turns;
 if(failures>0){--failures;v613_nav_reason=NAV_TIMEOUT;return 0;}
 ops_jiao=th/57.2957795f;return 1;
}
static int goto_xy_ops(float X,float Y,float th,float r,int d,float z){
 (void)th;(void)r;(void)z;
 if((X!=x && Y!=y) || d || !fresh) return 0;
 ++moves;offset_used=v7_track_offset;
 if(failures>0){--failures;v613_nav_reason=NAV_TIMEOUT;return 0;}
 x=X;y=Y;return 1;
}
/* Retry navigation only. Never rewind a QR, grab or completed ring job. */
static uint8_t route_motion(const wp_t *w, uint32_t epoch)
{
    const uint8_t slow=v6_slow_route;
    for (uint8_t attempt=0U; ; ++attempt) {
        base_pose_poll();
        v613_nav_reason=NAV_OK;
        /* Preserve the inactive map axis even on a reduced-speed retry. */
        float x=get_x(),y=get_y();
        float X=w->spin || w->axis==2 ? x : w->x;
        float Y=w->spin || w->axis==1 ? y : w->y;
        int h=(int)lroundf(w->th/90.f);
        const float yaw=ops_jiao*57.2957795f;
        const int parking=(w->phase==2 || w->phase==6) && v7_zone(x,y)==4 &&
                          v7_zone(X,Y)==4 && h==1 && fabsf(remainderf(yaw-90.f,360.f))<19.f;
        const float envelope=fmaxf(fabsf(remainderf(yaw-90.f,360.f)),fabsf(w->th-90.f));
        float delta=remainderf(ops_jiao*57.2957795f-w->th,360.f);
        if (!w->spin && w->axis==2 && w->phase==6 && Y==START_Y_MM)
            Y=v7_bay_y(delta);
        uint8_t ok=0U;
        if (ops_discontinuities()!=epoch) v613_nav_reason=NAV_GAP;
        else if (!ops_pose_fresh()) v613_nav_reason=NAV_STALE;
        /* A sub-tolerance join is already complete. No extra stop or jog. */
        else if (!w->spin && isfinite(delta) && fabsf(X-x)+fabsf(Y-y)<10.f) {
            v6_slow_route=slow;
            v613_retry=0U;
            return 1U;
        }
        else if (parking ? !v7_lane_clear(x,y,X,Y,1,envelope) :
                 (w->axis==3 || !v7_live_clear(x,y,X,Y,h,w->spin,delta))) v613_nav_reason=NAV_INVALID;
        else if (!w->spin && fabsf(delta)>1.0f) v613_nav_reason=NAV_INVALID;
        else if (w->spin) ok=turn_to_head(w->th);
        else {
            v7_track_offset=0.f;
            if (parking) v6_slow_route=1;
            ok=goto_xy_ops(X,Y,w->th,0.f,0U,0.f);
            v7_track_offset=0.f;
        }
        Motor_Stop();
        v6_slow_route=slow;
        v613_retry=0U;
        if (ops_discontinuities()!=epoch) {
            v613_nav_reason=NAV_GAP;
            return 0U;
        }
        if (ok) return 1U;
        const uint8_t why=v613_nav_reason;
        if ((why==NAV_TIMEOUT || why==NAV_NO_PROGRESS) && ops_pose_fresh()) {
            float remaining=w->spin?fabsf(remainderf(ops_jiao*57.2957795f-w->th,360.f)):
                fabsf(w->axis==2?Y-get_y():X-get_x());
            /* Once the planned cardinal direction has been reached, let
               the next leg use its actual angle and swept footprint. */
            if (w->spin ? remaining<2.f : remaining<=15.f) {
                v613_nav_reason=NAV_OK;
                return 1U;
            }
        }
        if (attempt>=2U || why==NAV_INVALID || why==NAV_GAP) return 0U;
        if (!route_reacquire(epoch,why,attempt+1U)) return 0U;
        v6_slow_route=1U;
    }
}


#define CHECK(expr) do { if (!(expr)) { printf("FAIL %s\n", #expr); failed++; } } while (0)
int main(void){
 int failed=0;
 v7_fixture();
 wp_t w={930,875,90,0,0,0,0,3,2};
 x=922;y=0;ops_jiao=96/57.2957795f;
 CHECK(route_motion(&w,0));
 CHECK(turns==0 && moves==1 && offset_used==8 && v7_track_offset==0);
 v7_track_offset=8;
 for(int sign=-1;sign<=1;sign+=2) {
    CHECK(sign*cross_command(sign,0,0,0,500)>0);
    CHECK(-sign*cross_command(0,sign,0,0,500)>0);
    CHECK(cross_command(sign,0,0,-8,500)==0);
    CHECK(cross_command(0,sign,-8,0,500)==0);
    CHECK(fabsf(cross_command(0,sign,0,0,100))<=12);
    CHECK(fabsf(cross_command(0,sign,100,0,1000))<=85);
 }
 v7_track_offset=0;
 x=930;
 y=874;CHECK(route_motion(&w,0) && moves==1);
 y=0;failures=1;
 CHECK(route_motion(&w,0) && y==875 && !v6_slow_route);
 y=0;fresh=0;
 CHECK(route_motion(&w,0) && y==875);
 x=930;y=875;w.spin=1;w.axis=0;w.th=180;failures=1;
 CHECK(route_motion(&w,0));
 w.spin=0;w.axis=1;w.x=0;x=-830;y=0;ops_jiao=180/57.2957795f;
 CHECK(!route_motion(&w,0) && x==-830);
 w.axis=2;w.phase=6;w.th=90;w.x=x=1035;w.y=1042.5f;y=875;ops_jiao=91.5f/57.2957795f;
 CHECK(route_motion(&w,0) && y>1030 && y<=1042.5f);
 CHECK(turns==2);
 x=930;y=875;w.spin=1;w.axis=0;w.th=180;ops_jiao=174/57.2957795f;failures=1;
 CHECK(route_motion(&w,0) && turns==3);
 printf("motion checks: %d failed\n",failed);
 return !!failed;
}
