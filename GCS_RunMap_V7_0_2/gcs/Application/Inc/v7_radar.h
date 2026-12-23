#ifndef V7_RADAR_H
#define V7_RADAR_H
#include "v7_nav.h"
#include "link_protocol.h"
typedef struct {
    link_decoder_t decoder;
    uint32_t now,last,beat,request,probe,gridseq,resultseq,received,frames,errors,settled,firstseq;
    uint16_t seq,heading;
    int16_t u,v;
    uint8_t port,zone,cmd,ack,reply,running,stream,grid,count,previous,valid,still,window,usable;
    float x,y,yaw;
} Radar;
extern Radar v7_radar[2];
void v7_init(unsigned index,uint32_t now);
void v7_rx(unsigned index,const uint8_t *data,unsigned len,uint32_t now);
unsigned v7_poll(unsigned index,uint32_t now,uint8_t *wire);
void v7_pose(unsigned index,float x,float y,float yaw_rad,int fresh,uint32_t now);
void v7_bench(void *arg);
#endif
