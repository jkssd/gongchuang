#include "bsp_screen.h"
#include "bsp_conf.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>

/* 先发 ASCII 指令，再紧接 3 字节原始 HEX 结束符 FF FF FF。
   不加空格/回车/换行，也不把 FF 当作 ASCII 字符发。
   返回 1 = 两段都发完，0 = 任意一段失败（屏没接线/波特率不对时能看出来）。 */
uint8_t BSP_SCREEN_SendCmd(const char *cmd)
{
    static const uint8_t end[3] = {0xFF, 0xFF, 0xFF};
    uint16_t len;

    if (cmd == 0) return 0;
    len = (uint16_t)strlen(cmd);
    if (len == 0) return 0;

    if (HAL_UART_Transmit(BSP_SCREEN_UART, (uint8_t *)cmd, len, BSP_SCREEN_TIMEOUT_MS) != HAL_OK)
    {
        return 0;
    }
    osDelay(10);  /* 用 RTOS 延时，不用 HAL_Delay（避免 TIM6/SysTick 同优先级死锁） */
    if (HAL_UART_Transmit(BSP_SCREEN_UART, (uint8_t *)end, 3, BSP_SCREEN_TIMEOUT_MS) != HAL_OK)
    {
        return 0;
    }
    return 1;
}

/* TJC 480x272. 64 pixels = 12.67 mm at a 53.86 mm active height.
   No dependency on the 16-pixel HMI font. Draw only the changed strokes. */
enum { WHITE=65535, CYAN=2047, GOLD=65504 };
typedef struct { uint8_t x,y,w,h; } Bar;
/* x: left/right/centre, w=0: full glyph width. */
static const Bar strokes[] = {
    {0,0,0,6},{1,6,6,23},{1,35,6,23},{0,58,0,6},
    {0,35,6,23},{0,6,6,23},{0,29,0,6},{2,0,6,64},
    {0,29,6,6},{1,29,6,6},{0,0,6,6},{1,0,6,6},{1,58,6,6}
};
static const uint16_t digits[10]={0x33f,0x80,0x5b,0x4f,0x1c66,0x6d,0x7d,0x1207,0x7f,0x6f};
/* 任务码 / 抓取正确次数 / 放置正确次数. One nibble each for x, y, width, height - 1. */
static const uint16_t ink[]={
    0x921c,0x231c,0x4850,0xa850,0xae50,0x5e40,0x5330,0x3111,0xc120,0xa220,0x1411,0x4010,
    0x8210,0x0610,0x2ab0,0x32a0,0xcb12,0x9f30,0x3320,0x5420,0x9420,0x7520,0x5620,0x9620,
    0x3720,0xb720,0x1820,0x6811,0xd820,0x5010,0x4110,0xb310,0x2410,0x1510,0x6b10,0x5c10,
    0x4d10,0x3e10,0xbe10,0x2f10,0x1618,0x5717,0x7780,0x7070,0x0260,0x7b60,0xd113,0xe813,
    0xdc13,0x8312,0x2730,0x2e30,0x2411,0xc511,0x0811,0xbf20,0x3310,0x7610,0x201f,0x921d,
    0x6319,0xc615,0xb213,0x3430,0xc120,0x0420,0x4820,0x0a20,0xdc11,0x5d11,0xee11,0x0f20,
    0x8210,0xa210,0x7310,0x3910,0x4f10,0x601f,0x101d,0x8370,0x2040,0x2540,0x2840,0x2c40,
    0xe412,0x8411,0x9611,0xd711,0xa811,0xc911,0xba11,0xac11,0xdd11,0x0010,0x7010,0x7b10,
    0xcc10,0x0d10,0x9e10,0x8f10,0xef10,0x801f,0x3619,0x1070,0x9f60,0x9050,0x9750,0x4f40,
    0x0f30,0xe41b,0x631a,0xa41a,0x1617,0x4716,0x7160,0x0250,0xb212,0x7430,0x7830,0xb830,
    0x7b30,0xbb30,0x2411,0xc420,0x2720,0x0811,0x2d20,0x5e11,0xcf20,0x8010,0x7210,0x3310,
    0x5510,0x54a0,0x9613,0x7011,0x6211,0xd511,0x4611,0xa911,0x2a11,0x8a11,0xbb11,0x1c11,
    0x4e20,0x0210,0x1310,0x2410,0x3510,0x5510,0xc710,0x3910,0x7c10,0x6d10,0xcd10,0x0e10,
    0xde10,0x3f10,0xef10,0x4017,0x0980,0x9215,0xa450,0x0340,0x5330,0xd512,0x2a12,0x5b12,
    0x6e30,0x7011,0xa011,0x7620,0xa811,0xc811,0xba11,0x3d20,0xdd11,0x1e20,0x1110,0x2210,
    0x6210,0x3410,0x5410,0x2510,0x6510,0x1610,0x0710,0x8710,0x3810,0x6a10,0x1c10,0xac10,
    0xcc10,0x9d10,0x0f10,0x7f10,0xef10,0x04f0,0x2516,0x6715,0xd512,0x3730,0x5d12,0xa011,
    0x9211,0x7611,0x9611,0xa811,0xc811,0xba11,0x1c11,0xdd11,0x0e11,0x3f20,0x2010,0x3110,
    0x4210,0x8510,0xac10,0xcc10,0x9d10,0x8e10,0x7f10,0xef10,0x05f0,0x0ff0,0x10d0,0x13d0,
    0x27b0,0x2ab0,0x2cb0,0x1111,0x5111,0x9111,0xd111,0x2811,0xc811,0x2d11,0xcd11,0x7410,
    0x7610,0x2b10,0xcb10,
};
static const struct {uint16_t first,count;} glyphs[]={
    {0,14}, /* 任 */
    {14,26}, /* 务 */
    {40,18}, /* 码 */
    {58,19}, /* 抓 */
    {77,24}, /* 取 */
    {101,8}, /* 正 */
    {109,24}, /* 确 */
    {133,26}, /* 次 */
    {159,38}, /* 数 */
    {197,27}, /* 放 */
    {224,19}, /* 置 */
};
static const uint8_t legend[]={0,1,2, 3,4,5,6,7,8, 9,10,5,6,7,8};

static int paint(unsigned x,unsigned y,unsigned w,unsigned h,unsigned colour)
{
    char cmd[40];
    snprintf(cmd,sizeof cmd,"fill %u,%u,%u,%u,%u",x,y,w,h,colour);
    return BSP_SCREEN_SendCmd(cmd);
}

/* Commit at most one rectangle per RTOS tick. Newly scanned digits and
   changed counters take precedence over the one-time Chinese legend. */
int BSP_SCREEN_ShowTask(const uint8_t *code,unsigned gets,unsigned puts)
{
    static unsigned step,letter,rect;
    static uint16_t drawn[16];
    static const char *const init[]={"dim=100","vis 255,0","cls 0"};
    if(step<3) {
        if(!BSP_SCREEN_SendCmd(init[step]))return -1;
        ++step;
        return 1;
    }
    if(step<9) {
        /* 15 characters on one line: xxx+xxx+xxx+xxx. */
        unsigned x=3+32*(3+4*((step-3)/2));
        if(!((step&1)?paint(x,99,26,6,GOLD):paint(x+10,70,6,64,GOLD)))return -1;
        ++step;
        return 1;
    }
    for(unsigned i=0;i<16;i++){
        unsigned x,y,mask,width;
        if(i<12){
            x=3+32*(i+i/3);
            y=70;
            width=26;
            mask=code && code[i]<10 ? digits[code[i]] : 0x40;
        }else{
            unsigned n=i<14?gets:puts;
            x=390+45*(i%2);
            y=i<14?138:206;
            width=39;
            mask=digits[(i%2?n:n/10)%10];
        }
        if(mask==drawn[i])continue;
        unsigned delta=drawn[i]&~mask;
        if(!delta) delta=mask&~drawn[i];
        unsigned bit=0;
        while(!(delta&(1u<<bit))) bit++;
        /* Segment coordinates are relative to a 64-pixel cap height. */
        const Bar *b=&strokes[bit];
        unsigned dx=b->x==2?(width-6)/2:b->x==1?width-6:0;
        if(!paint(x+dx,y+b->y,b->w?b->w:width,b->h,
                  (mask&(1u<<bit))?(i<12?WHITE:GOLD):0))return -1;
        drawn[i]^=(uint16_t)(1u<<bit);
        return 1;
    }
    if(step<11){
        if(!paint(step==9?6:350,32,124,3,CYAN))return -1;
        ++step;
        return 1;
    }
    if(letter<sizeof legend){
        unsigned i=legend[letter];
        uint16_t v=ink[glyphs[i].first+rect];
        unsigned x=letter<3?146+64*letter:3+64*((letter-3)%6);
        unsigned y=letter<3?2:letter<9?138:206;
        if(!paint(x+4*(v>>12),y+4*((v>>8)&15),4*((v>>4)&15),
                  4*((v&15)+1),letter<3?CYAN:WHITE))return -1;
        if(++rect==glyphs[i].count){letter++;rect=0;}
        return 1;
    }
    return 0;
}
