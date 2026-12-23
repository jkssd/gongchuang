from pathlib import Path
import subprocess
here=Path(__file__).resolve().parent
base=here/'../gcs'
app=(base/'Application/Src/app_chassis_task.c').read_text('utf8')
bus=(base/'BSP/Src/chassis/bus_servo.c').read_text('utf8')
claw=(base/'BSP/Src/bsp_claw.c').read_text('utf8')
def section(s,start,end):
    a=s.index(start)
    return s[a:s.index(end,a)]
test=r"""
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
"""+bus[bus.index('static uint8_t bus_checksum'):bus.index('\n}',bus.index('return bus_servo_transmit(buf, sizeof(buf));'))+2]+section(claw,'uint8_t claw_try_open','uint8_t claw_start_close')+section(app,'static uint8_t stage4_claw_move','\n#endif')+r"""
static int check_station(int retrieve,float heading_deg) {
"""+section(app,'    const uint16_t saved_claw_pos','    app_dbg_stage4_fault = 0U;\n    app_dbg_stage4_step = 5U;').replace('    const uint16_t saved_claw_pos','#if APP_TRANSFER_CLAW_ENABLE && !APP_GRAB_DRY_RUN\n    const uint16_t saved_claw_pos')+r"""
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
"""
out=here/'_build'
out.mkdir(exist_ok=True)
(out/'claw_unit.c').write_text(test,encoding='utf8')
subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-I../gcs/BSP/Inc/chassis','_build/claw_unit.c','-o','_build/claw_unit.exe'],cwd=here,check=True)
raise SystemExit(subprocess.call([out/'claw_unit.exe'],cwd=here))
