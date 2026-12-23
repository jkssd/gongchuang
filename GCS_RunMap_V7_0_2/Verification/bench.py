"""Offline Cortex-M4 tests against the exact linked firmware. Hardware I/O is simulated."""
from build import OUT,syms_of
from unicorn import Uc, UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE
from unicorn.arm_const import *
import struct,math,sys,functools
from collections import Counter
pack=struct.pack
u32=lambda x:struct.unpack('<I',pack('<f',x))[0]
flt=lambda x:struct.unpack('<f',pack('<I',x))[0]
@functools.lru_cache(maxsize=None)
def read(key):
    return syms_of(OUT/(key+'.elf'))
class Run:
    def __init__(self,key='runmap',failure='',code=(4,5,2,3,2,1,2,5,4,3,1,2)):
        self.key=key;self.failure=failure;self.code=code
        self.s,loads=read(key)
        u=self.u=Uc(UC_ARCH_ARM, UC_MODE_THUMB|UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for a,b in [(0x08000000,0x80000),(0x20000000,0x20000)]:u.mem_map(a,b)
        for loc,blob in loads:u.mem_write(loc,blob)
        self.ms=10;self.yaw=self.ops=0;self.boot=[];self.nav=[];self.actions=[]
        self.handoff=False;self.events=[];self.frame=0;self.axis={1:0,2:0,3:0};self.head=90.;self.cmd=[];self.calls=Counter()
        self.qr=0;self.grabs=[];self.ends=0;self.t0=0;self.batches=[];self.shifts=[]
        self.sent=[];self.timeline=[];self.tx_fault='';self.injected=0;self.attempts=Counter();self.ack={};self.status={};self.home_pos={};self.transfer_args=[]
        self.wire=[];self.queries=[];self.rx=bytearray()
        u.mem_map(0x40004000,0x1000)
        self.put('huart3',0x40004800,4)
        u.mem_write(self.s['huart3']+65,b'\x20\x20')
        mock="""osThreadExit HAL_UART_Transmit osDelay osKernelGetTickCount HAL_Delay HAL_GetTick
        Motor_Enable Motor_Stop MotorUart_Lock MotorUart_Unlock BSP_IMU_Init yaw_init is_yaw_ready
        ops_is_ready ops_pose_fresh base_pose_delay base_pose_poll get_yaw_rate get_head qi_dian
        BSP_CLAW_Init tower_arm_init servo_tray_index claw_try_open claw_set_jiao claw_release_small
        claw_set_open claw_start_close claw_close_confirmed servo_init
        HAL_UART_Transmit_DMA HAL_UART_Receive HAL_UART_Receive_IT HAL_UART_Receive_DMA
        HAL_UART_AbortTransmit osKernelGetState HAL_UART_Init claw_bus_last_target
        TTL_Emm_V5_En_Control ttl_send_locked TTL_EmmV5_Query
        goto_xy_ops turn_to_head goto_xy_back_start goto_xy_back_failed goto_xy_back_wait
        tower_lift_move_monitored tower_lift_move_calibrated_with_poll tower_grasp_recover_to_top
        tower_place_lower TTL_read_pos TTL_read_transfer_pos
        RawTrack_Stage3Grab BSP_VISION_RequestQR BSP_VISION_Idle BSP_VISION_Poll
        BSP_VISION_TableBegin BSP_VISION_TableRead BSP_VISION_PnPBegin BSP_VISION_PnPRead BSP_VISION_RequestRing2 BSP_VISION_RequestCameraGyro
        BSP_VISION_LoadDefaultTask APP_StationaryTransfer_Run APP_StationaryTransfer_RunFixed
        app_stage4_settle_attitude S4_Calibrate S4_Reacquire base_control
        BSP_SCREEN_SendCmd BSP_HECAL_IsActive"""
        for n in mock.split():
            if n not in self.s:continue
            loc=self.s[n]&~1
            u.hook_add(UC_HOOK_CODE,self.on,n,begin=loc,end=loc)
    def get(self,n,b=1):
        return int.from_bytes(self.u.mem_read(self.s[n],b),'little')
    def put(self,n,x,b=1):
        self.u.mem_write(self.s[n],int(x).to_bytes(b,'little'))
    def pos(self,x,y,h):
        self.head=h
        for n,v in [('ops_x',x),('ops_y',y),('ops_jiao',math.radians(h))]:
            if n in self.s:self.put(n,u32(v),4)
    def run(self,fn):
        u=self.u; self.fn=fn;self.done=False
        for reg,v in ((UC_ARM_REG_SP,0x2001fff0),(UC_ARM_REG_LR,0x807f001),(UC_ARM_REG_R0,0)):
            u.reg_write(reg,v)
        try:
            u.emu_start(self.s[fn]|1,0x807f000,count=65000000)
            assert self.done,'emulator instruction limit'
        except Exception:
            print(self.key,self.failure,self.fn,hex(u.reg_read(UC_ARM_REG_PC)),self.ms,self.nav,self.actions[-8:],self.cmd[-6:],self.calls,
                  {k:self.get(k) for k in ['app_dbg_map_phase','app_dbg_map_stage','app_dbg_stage4_fault','app_dbg_transfer_step','app_dbg_transfer_fault'] if k in self.s})
            raise
    def stop(self):
        self.done=True
        self.u.emu_stop()
    def on(self,u,addr,size,n):
        self.calls[n]+=1
        if n=="osThreadExit":
            assert (self.fn=="APP_MapTask" or self.get("boot_failed")) and not self.get("app_dbg_map_running",4)
            return self.stop()
        if n in ['BSP_VISION_RequestQR','Motor_Stop','BSP_VISION_Idle','goto_xy_ops','turn_to_head','S4_Calibrate','APP_StationaryTransfer_RunFixed']:self.events.append((self.ms,n,self.head))
        reg=u.reg_read
        a,b,c,d=[reg(UC_ARM_REG_R0+i) for i in range(4)]
        fp=lambda i:flt(reg(UC_ARM_REG_S0+i))
        phase=self.get('app_dbg_map_phase') if 'app_dbg_map_phase' in self.s else 0
        ret=1
        if phase in (4,5) and n in ['S4_Calibrate','S4_Reacquire','BSP_VISION_PnPBegin','APP_StationaryTransfer_RunFixed','claw_bus_last_target']:
            self.timeline.append((self.ms,n,self.get('claw_bus_dbg_last_position',2)))
        if n=='HAL_UART_Transmit':
            assert self.fn=='APP_TowerTask' and a==self.s['huart3'] and d==10
            msg=bytes(u.mem_read(b,c));axis,fn=msg[:2]
            if fn==0x3b:
                assert msg==bytes([axis,0x3b,0x6b]) and axis in (3,1)
                assert self.wire[:4]==['03f3ab01006b','01f3ab01006b','039a02006b','019a01006b']
                self.queries.append(axis)
                if axis in self.status:self.rx.extend([axis,fn,self.status[axis],0x6b])
                u.reg_write(UC_ARM_REG_R0,0)
                return u.reg_write(UC_ARM_REG_PC,reg(UC_ARM_REG_LR))
            self.wire.append(msg.hex())
            assert axis in (1,3)
            ret=0
            if fn==0xf3:
                assert msg==bytes([axis,0xf3,0xab,1,0,0x6b])
                self.boot.append(('enable',axis,1,0))
                self.rx.extend([axis,0xf3,2,0x6b])
            else:
                assert msg.hex() in ('039a02006b','019a01006b')
                self.boot.append(msg.hex())
                assert not self.rx
                ack=self.ack.get(axis,0xe2 if self.failure==f'reject{axis}' else 0x25 if self.failure==f'bad{axis}' else 2)
                if self.failure==f'lost{axis}' or ack is None:pass
                elif isinstance(ack,bytes):self.rx.extend(ack)
                elif ack<0:ret=1
                else:self.rx.extend([axis,0x9a,ack,0x6b])
            u.reg_write(UC_ARM_REG_R0,ret)
            return u.reg_write(UC_ARM_REG_PC,reg(UC_ARM_REG_LR))
        if n=='HAL_UART_Receive':
            assert self.fn=='APP_TowerTask' and a==self.s['huart3'] and c==1 and d in (0,2)
            if self.rx:
                u.mem_write(b,bytes([self.rx.pop(0)]));ret=0
            else:self.ms+=d;ret=3
            u.reg_write(UC_ARM_REG_R0,ret)
            return u.reg_write(UC_ARM_REG_PC,reg(UC_ARM_REG_LR))
        if n=='TTL_EmmV5_Query' and self.fn=='APP_TowerTask' and b==0x3b:
            u.reg_write(UC_ARM_REG_R0,0)
            return u.reg_write(UC_ARM_REG_PC,reg(UC_ARM_REG_LR))
        if n=='TTL_EmmV5_Query' or n.startswith('HAL_UART_Receive'):
            raise AssertionError('unexpected RX '+n)
        if n in ('claw_set_jiao','claw_release_small','claw_set_open','claw_start_close','claw_close_confirmed','claw_bus_last_target'):return
        if n=='BSP_CLAW_Init':
            self.boot.append(n)
            return
        if n=='claw_try_open':
            if self.fn=='APP_TowerTask':self.boot.append('open')
            return
        if n=='HAL_UART_Init':
            assert a==self.s['huart6']
            assert struct.unpack('<6I',u.mem_read(a,24))==(0x40011400,115200,0,0,0,8)
            ret=0
        elif n=='HAL_UART_Transmit_DMA':
            assert a==self.s['huart6']
            pkt=bytes(u.mem_read(b,c))
            assert pkt[:3]==bytes([85,85,1]) and c==pkt[3]+3 and (sum(pkt[2:])&255)==255,pkt.hex()
            assert pkt[4] in [1,31],pkt.hex()
            u.mem_write(a+65,b'\x20')
            ret=0
            if pkt[4]==1:
                pos,ms=struct.unpack('<HH',pkt[5:9])
                self.sent.append((self.ms,phase,pos,ms,pkt.hex()))
                if phase in (4,5):
                    self.timeline.append((self.ms,'TX',pos))
                    point='enter' if pos==80 else 'restore'
                    if (phase==5 and self.failure=='claw5' and point=='enter') or self.tx_fault==point or (self.tx_fault==point+'-once' and self.injected==0):
                        ret=1
                        self.injected+=1
            else:assert pkt[5]==1
        elif n=='osKernelGetState':ret=2
        elif n in ('osDelay','base_pose_delay','HAL_Delay'):
            self.ms+=a
            assert self.ms<(185000 if hasattr(self,'path') else 140000),'too long'
            if self.fn=='APP_PoseTask' and a==5:return self.stop()
            if self.fn=='APP_TowerTask' and a==1000 and self.get('app_dbg_tower_home') in (1,2):return self.stop()
            if self.fn=='APP_MapTask':
                if a==5000:
                    assert self.get('app_dbg_tower_home')==1
                    self.t0=self.ms
                if a==1000 and not self.get('app_dbg_map_running',4) and self.t0:return self.stop()
                if not self.t0 and self.ms>self.block_end:return self.stop()
            ret=0
        elif n in ('osKernelGetTickCount','HAL_GetTick'):ret=self.ms
        elif n in ('Motor_Enable','BSP_IMU_Init','yaw_init','BSP_CLAW_Init','tower_arm_init'):
            self.boot.append(n)
            if n=='yaw_init':self.yaw=1
        elif n=='is_yaw_ready':ret=self.yaw
        elif n in ('ops_is_ready','ops_pose_fresh'):ret=self.ops
        elif n=='get_yaw_rate':u.mem_write(a,pack('<f',0.0))
        elif n=='get_head':u.reg_write(UC_ARM_REG_S0,u32(self.head))
        elif n=='qi_dian':
            assert self.fn=='APP_PoseTask' and self.yaw
            self.pos(fp(0),fp(1),fp(2));self.ops=1
            self.boot.append((n,fp(0),fp(1),fp(2)))
        elif n=='TTL_Emm_V5_En_Control':self.boot.append(('enable',a,b,c))
        elif n=='servo_tray_index':
            if self.fn=='APP_TowerTask':self.boot.append(('tray',a))
            else:self.actions.append((phase,'index',a))
        elif n in ('goto_xy_ops','turn_to_head'):
            assert self.t0 and self.fn=='APP_MapTask' and self.key.startswith('runmap')
            assert not self.get('app_stage4_chassis_parked')
            if n=='turn_to_head':
                h=fp(0);self.pos(flt(self.get('ops_x',4)),flt(self.get('ops_y',4)),h)
                self.nav.append((phase,'spin',round(h)))
            else:
                x,y,h=fp(0),fp(1),fp(2);self.pos(x,y,h)
                self.nav.append((phase,round(x),round(y),round(h),round(fp(3)),a))
            if self.failure=='nav'+str(len(self.nav)):ret=0
        elif n=='BSP_VISION_RequestQR':
            self.qr+=1
            assert phase==2 and self.get('app_dbg_qr_waiting')
            if self.failure!='timeout':
                self.actions.append((2,'scan',self.code))
                u.mem_write(0x20011000,bytes(self.code))
                self.put('app_dbg_qr_cnt',self.qr,4)
                u.reg_write(UC_ARM_REG_R0,0x20011000)
                u.reg_write(UC_ARM_REG_PC,self.s['vision_set_task_code']|1)
                return
        elif n=='BSP_VISION_LoadDefaultTask':
            assert self.key.startswith('test') and phase>=3
            return
        elif n=='RawTrack_Stage3Grab':
            assert b==20000 and c==0 and phase==3
            self.grabs.append(a);self.actions.append((phase,'grab',a))
            ret=int(self.failure!='grab')
        elif n=='goto_xy_back_failed':ret=0
        elif n=='goto_xy_back_wait':ret=int(self.failure!='back')
        elif n=='BSP_VISION_RequestCameraGyro':
            self.put('vision_camera_gyro_valid',1)
            self.put('vision_camera_gyro_rx_ms',self.ms,4)
        elif n=='app_stage4_settle_attitude':
            self.actions.append((phase,'settle',round(fp(0))))
            return
        elif n in ('S4_Calibrate','S4_Reacquire'):
            self.actions.append((phase,n));self.attempts[phase]+=1
            return
        elif n=='BSP_VISION_TableRead':
            assert phase==3
            self.frame+=1
            u.mem_write(a,pack('<I7h4B',self.ms,0,0,3000,0,0,0,0,2,self.frame%256,10,0))
        elif n=='BSP_VISION_PnPRead':
            assert phase in (4,5)
            self.frame+=1
            if self.failure in ('reacquire','reacquire'+str(phase)) and self.attempts[phase]==1:ret=0
            u.mem_write(a,pack('<I7h4B',self.ms,0,0,0,0,0,0,0,2,self.frame%256,10,3))
        elif n=='BSP_VISION_RequestRing2':
            raise AssertionError('legacy alignment request at ring station')
        elif n in ('APP_StationaryTransfer_Run','APP_StationaryTransfer_RunFixed'):
            colors=tuple(u.mem_read(a,3));rings=tuple(u.mem_read(b,3))
            self.batches.append((phase,colors,rings));self.transfer_args.append((phase,n,c))
            if n.endswith('Fixed'):
                assert phase in (4,5) and self.get('app_stage4_chassis_parked') and self.u.mem_read(self.s['s4_dbg']+20,1)==b'\x01'
            else:raise AssertionError('legacy transfer path')
            if self.failure=='transfer'+str(phase):ret=0
            else:return
        elif n in ('tower_lift_move_monitored','tower_lift_move_calibrated_with_poll'):
            self.axis[2]=round(-fp(0)*65536/360)
            self.actions.append((phase,'lift',round(fp(0),1)))
        elif n in ('TTL_read_pos','TTL_read_transfer_pos'):
            if self.fn=='APP_TowerTask':
                raise AssertionError('unexpected position read during home')

            else:ret=self.axis[a]
        elif n=='ttl_send_locked':
            data=bytes(u.mem_read(a,b))
            assert data[:4]==b'\x00\xaa\x00\x12'  and data[5]==0xfd and data[-2:]==b'\x6b\x6b',data.hex()
            axis,dir=data[4],data[6]
            ticks=int.from_bytes(data[10:14],'big')
            assert data[14:16]==b'\x01\x00'
            step=self.get('app_dbg_transfer_step') if 'app_dbg_transfer_step' in self.s else 0
            self.cmd.append((phase,step,axis,dir,ticks))
            self.axis[axis]=round(ticks*(65536/(6400 if axis==1 else 3200))*(-1 if dir else 1))
            ret=int(self.failure=='stow' and phase==3 and self.get('app_dbg_grab_cycles')==3)
        elif n=='base_control' and 'v7_returning' in self.s and self.get('v7_returning'):
            f,l,w=fp(0),fp(1),fp(2)
            x,y,h=[flt(self.get(q,4)) for q in ('ops_x','ops_y','ops_jiao')]
            assert math.hypot(f,l)<=80.01 and abs(w)<=.351
            dx=f*math.cos(h)-l*math.sin(h)
            dy=f*math.sin(h)+l*math.cos(h)
            assert min(abs(dx),abs(dy))<.001 and (not w or not (f or l))
            self.pos(x+.01*dx,y+.01*dy,math.degrees(h+.01*w))
        elif n=='base_control':
            assert phase==5 and self.key=='test5' and fp(0)==fp(1)==0 and abs(fp(2))<=0.351
            self.head+=math.degrees(fp(2))*.02
            self.pos(0.,0.,self.head)
            self.shifts.append(fp(2))
        elif n=='BSP_HECAL_IsActive':ret=0
        u.reg_write(UC_ARM_REG_R0,ret&0xffffffff)
        u.reg_write(UC_ARM_REG_PC,reg(UC_ARM_REG_LR))
    def simulate(self):
        self.run('APP_PoseTask')
        assert self.get('app_dbg_pose_stage',4)==5
        self.run('APP_TowerTask')
        self.block_end=self.ms+500
        self.run('APP_MapTask')
        return self
if __name__=='__main__':
    for key in ('runmap','test2','test3','test4','test5'):
        r=Run(key).simulate()
        print(key,len(r.nav),r.batches,r.grabs,r.get('app_dbg_map_stage',4),r.get('app_dbg_map_fail',4),len(r.shifts))

