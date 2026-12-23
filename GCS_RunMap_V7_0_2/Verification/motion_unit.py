from pathlib import Path
import subprocess
here=Path(__file__).resolve().parent
src=(here/'../gcs/Application/Src/app_chassis_task.c').read_text(encoding='utf-8')
block=src[src.index('/* Retry navigation only.'):src.index('/* Re-read live pose')]
motor=(here/'../gcs/BSP/Src/chassis/Base_motor.c').read_text(encoding='utf-8')
feedback=motor[motor.index('float cross = -dx'):motor.index('float mx = v * ux')]
test=r"""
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
 """+feedback+r"""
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
""" +block+r"""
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
"""
out=here/'_build'
(out/'motion_unit.c').write_text(test,encoding='utf-8')
subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-I../gcs/Application/Inc','_build/motion_unit.c','../gcs/Application/Src/v7_nav.c','-o','_build/motion_unit.exe'],cwd=here,check=True)
raise SystemExit(subprocess.call([out/'motion_unit.exe'],cwd=here))




