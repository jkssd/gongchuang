
#include <stdio.h>
#include "bus_servo.h"
#define APP_TRANSFER_CLAW_ENABLE 1
#define APP_GRAB_DRY_RUN 0
#define APP_STATION_TEST 1
#define BUS_CMD_MOVE_TIME_WRITE 1
static unsigned failed,tx,pos,retries,attempts,elapsed;
static int app_dbg_stage4_fault,app_dbg_map_stage,app_grab_vision_owned;
static struct {uint8_t fault,ready;} s4_dbg;
#define CHECK(X) do {if (!(X)) { printf("FAIL %s\n",#X); ++failed; }} while(0)
static uint8_t bus_servo_transmit(uint8_t *f,uint16_t n){
 CHECK(n==10 && f[2]==1 && f[4]==1 && f[7]==100 && f[8]==0);
 pos=f[5]+256*f[6]; ++tx; elapsed=0;
 CHECK((pos==300 && f[9]==0x65)||(pos==80 && f[9]==0x42)||(pos==510 && f[9]==0x93));
 return 1;
}
static void base_pose_delay(unsigned t){elapsed+=t;}
static void Motor_Stop(void){}
static void BSP_VISION_Idle(void){}
static void stage4_recheck(unsigned code){(void)code;}
uint16_t claw_bus_last_target(void){return pos;}
static int S4_Calibrate(float h){
 (void)h;CHECK(pos==80 && elapsed>=100);
 return s4_dbg.ready=(++attempts>retries);
}
static int S4_Reacquire(unsigned why){(void)why;return S4_Calibrate(0);}
static uint8_t bus_checksum(uint8_t *p, uint8_t n)
{
    uint16_t sum = 0;
    while (n--) sum += *p++;
    return (uint8_t)(~sum);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按舵机位置值和运动时长控制舵机
//  @return            /
//  @param             id 设备地址
//  @param             pos 舵机位置值
//  @param             ms 舵机运动时长（ms）
//  @Sample usage:     bus_servo_move(id, pos, ms);
//------------------------------------------------------------------------------------------------------------------
uint8_t bus_servo_move(uint8_t id, uint16_t pos, uint16_t ms)
{
    uint8_t buf[10];

    if (pos > 1000)
    {
        pos = 1000;
    }

    buf[0] = 0x55;                          /* 帧头 */
    buf[1] = 0x55;
    buf[2] = id;
    buf[3] = 7;                             /* 长度：长度字节+指令+4参数+校验=7 */
    buf[4] = BUS_CMD_MOVE_TIME_WRITE;
    buf[5] = (uint8_t)(pos & 0xFF);         /* 位置低字节在前 */
    buf[6] = (uint8_t)(pos >> 8);
    buf[7] = (uint8_t)(ms & 0xFF);          /* 时间低字节在前 */
    buf[8] = (uint8_t)(ms >> 8);
    buf[9] = bus_checksum(&buf[2], 7);

    return bus_servo_transmit(buf, sizeof(buf));
}uint8_t claw_try_open(void)   { return bus_servo_move(CLAW_BUS_ID, CLAW_OPEN_POS, 100U); }
void claw_set_open(void)      { (void)claw_try_open(); }
void claw_release_small(void) { claw_set_open(); }
void claw_set_jiao(void)      { claw_set_open(); }
void claw_set_identify(void)  { claw_set_open(); }

volatile float claw_dbg_close_angle = 999.0f;

uint8_t claw_send_close(void)
{
    return bus_servo_move(CLAW_BUS_ID, CLAW_CLOSE_POS, 100U);
}

static uint8_t stage4_claw_move(uint16_t position)
{
    /* USART6 只发。底层已重试本机发送失败，留出动作时间后继续轮询定位。 */
    if (!bus_servo_move(CLAW_BUS_ID, position, CLAW_S4_R2_MOVE_MS) &&
        !bus_servo_move(CLAW_BUS_ID, position, CLAW_S4_R2_MOVE_MS))
    {
        app_dbg_stage4_fault = 11U;
        app_dbg_map_stage = 105U;
        app_grab_vision_owned = 0U;
        return 0U;
    }
    base_pose_delay(CLAW_S4_R2_MOVE_MS);
    return 1U;
}
static int check_station(int retrieve,float heading_deg) {
#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
    const uint16_t saved_claw_pos = claw_bus_last_target();
    if (!stage4_claw_move(CLAW_S4_R2_POS)) return 0U;
#endif
    uint8_t aligned = S4_Calibrate(heading_deg);
    for (uint8_t retry=0U; (!aligned || !s4_dbg.ready) && retry<2U; ++retry)
    {
        const uint8_t why = s4_dbg.fault ? s4_dbg.fault : 22U;
        stage4_recheck(why);
#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
        /* 暂存区只放不取。重拍前重发校准位置，不覆盖先前保存的张爪位置。 */
        if (!stage4_claw_move(CLAW_S4_R2_POS)) return 0U;
#endif
        /* Request new frames. Let the tracker retain the previous
           motion fault across further camera timeouts. */
        aligned = S4_Reacquire(why);
    }
    Motor_Stop();
    if (!aligned || !s4_dbg.ready) {
        BSP_VISION_Idle();
        app_dbg_stage4_fault = s4_dbg.fault;
        app_dbg_map_stage = 105U;
        app_grab_vision_owned = 0U;
        return 0U;
    }
#if !APP_STATION_TEST
    ring_map_update(retrieve);
#endif
    BSP_VISION_Idle();
#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN
    if (!stage4_claw_move(saved_claw_pos)) return 0U;
#endif

 return 1;
}
int main(void){
 claw_set_jiao(); CHECK(pos==300);
 claw_send_close(); CHECK(pos==510);
 claw_release_small(); CHECK(pos==300);
 for(int phase=4;phase<=5;++phase) for(retries=0;retries<=2;++retries){
    tx=attempts=0;s4_dbg.ready=0;
    CHECK(check_station(phase==4,phase==4?0:270));
    CHECK(attempts==1+retries);
    CHECK(pos==300 && elapsed>=100);
    CHECK(tx==2+(phase==5?retries:0));
 }
 printf("Claw checks: %u failed\n",failed);
 return !!failed;
}
