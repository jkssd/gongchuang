#include <stdio.h>
#include <math.h>
#include "v7_nav.h"
static int failed;
#define CHECK(expr) do { if (!(expr)) { printf("FAIL %s\n", #expr); failed++; } } while (0)
int main(void) {
    v7_fixture();
    CHECK(v7_append(1035,1042.54f,90,2));
    CHECK(v7_live_clear(1035,1042.54f,1035,875,1,0,3));
    CHECK(!v7_live_clear(1035,1042.54f,1035,1060,1,0,3));
    CHECK(!v7_live_clear(1035,1042.54f,1035,1042.54f,1,1,90));
    CHECK(!v7_clear(1035,1042.5f,930,875,1,0));
    CHECK(!v7_clear(0,0,0,-480,1,0));
    CHECK(!v7_clear(-830,0,0,0,0,0));
    v7_len=0;
    CHECK(v7_append(960,0,96,3));
    CHECK(v7_append(124,925,173,4));
    CHECK(v7_append(10,-790,5,5));
    CHECK(v7_append(-810,48,263,6));
    CHECK(!v7_append(NAN,0,90,3));
    CHECK(!v7_append(960,0,NAN,3));
    v7_len=0;
    CHECK(v7_append(1035,1042.5f,90,2));
    CHECK(route[0].axis==2 && route[0].y<1042.5f && route[0].x==1035);
    CHECK(route[v7_len-1].dwell && route[v7_len-1].phase==2);
    v7_len=0;
    CHECK(v7_append(1035,1042.5f,90,2));
    CHECK(v7_append(960,0,90,3));
    CHECK(v7_append(124,925,180,4));
    CHECK(v7_append(10,-790,0,5));
    CHECK(v7_append(-810,48,270,6));
    unsigned next=2;
    float px=1035,py=1042.5f;
    for(unsigned i=0;i<v7_len;++i){
        wp_t w=route[i];
        CHECK(!w.drift && w.phase==next);
        CHECK(w.spin ? (px==w.x && py==w.y) : ((px==w.x)!=(py==w.y)));
        if(w.dwell) next++;
        px=w.x;py=w.y;
    }
    CHECK(next==6 && px==1035 && py==1042.5f);
    CHECK(v7_bay_y(0)==1042.5f && v7_bay_y(4)<1042.5f);
    CHECK(!v7_lane_clear(-830,0,0,5,0,0));
    printf("%d failed\n",failed);
    return !!failed;
}

