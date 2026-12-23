"""Run the original Maix application protocol functions and the ARM firmware parser."""
from bench import *
from build import root
from unittest.mock import MagicMock
from types import SimpleNamespace
import time,ast
sys.modules['maix']=MagicMock()
sys.path.insert(0,str(root/'MaixVision'))
import main as m
assert not m.SIM_MODE and m.find_model_path().endswith("model.mud")
class Wire:
    def __init__(self):
        self.s,loads=read('runmap')
        self.u=u=Uc(UC_ARCH_ARM, UC_MODE_MCLASS|UC_MODE_THUMB)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for a,x in [(0x08000000,0x80000),(0x20000000,0x20000)]:u.mem_map(a,x)
        for a,x in loads:u.mem_write(a,x)
        self.tx=b'';self.now=3000;self.nav_delay=0;self.stops=0
        self.put('huart4',0x40004c00,4)
        for n in ['ops_pose_fresh','HAL_UART_Transmit','HAL_GPIO_Init','vision_rx_rearm','HAL_UART_Receive_IT','HAL_GetTick',
                  'BSP_SCREEN_SendCmd','Motor_Stop','BSP_HECAL_IsActive','osDelay','base_control','goto_xy_ops']:
            loc=self.s[n]&~1
            u.hook_add(UC_HOOK_CODE,self.hook,n,begin=loc,end=loc)
    get=Run.get
    put=Run.put
    def hook(self,u,addr,size,n):
        val=int(n=='ops_pose_fresh')
        if n=='HAL_GetTick':val=self.now
        if n=='HAL_UART_Transmit':
            assert u.reg_read(UC_ARM_REG_R0)==self.s['huart4']
            self.tx+=bytes(u.mem_read(u.reg_read(UC_ARM_REG_R1),u.reg_read(UC_ARM_REG_R2)))
        if n=='Motor_Stop':self.stops+=1
        if n=='BSP_SCREEN_SendCmd':val=1
        if n in ('base_control','goto_xy_ops'):raise AssertionError(n+' outside scan window')
        if n=='osDelay' and u.reg_read(UC_ARM_REG_R0) in (200,10):
            self.nav_delay+=1
            return u.emu_stop()
        u.reg_write(UC_ARM_REG_R0,val)
        u.reg_write(UC_ARM_REG_PC,u.reg_read(UC_ARM_REG_LR))
    def call(self,n,x=0):
        u=self.u
        u.reg_write(UC_ARM_REG_R0,x)
        u.reg_write(UC_ARM_REG_SP,0x2001fff0)
        u.reg_write(UC_ARM_REG_LR,0x0807f001)
        u.emu_start(self.s[n]|1,0x0807f000,count=200000)
        assert n=='APP_NavTask' or u.reg_read(UC_ARM_REG_PC)==0x0807f000
        return u.reg_read(UC_ARM_REG_R0)
    def read(self):
        data,self.tx=self.tx,b''
        return data
    def write(self,data):
        self.packet=data
        for v in data:
            self.put('rx_byte',v)
            self.call('HAL_UART_RxCpltCallback',self.s['huart4'])
    def to_maix(self,f,v=0):
        self.call('BSP_VISION_'+f,v)
        return m.uart_poll_command()
w=Wire()
m._uart=m._uart_rx=w
m._camera_ready_at=None
m.uart_camera_ready_tick()
assert w.get('vis_dbg_camera_ready')
assert w.to_maix('RequestQR')==(m.CMD_MODE_QR,0)
digits=m.parse_task_code('452+321+254+312')
assert digits and m.parse_task_code('456+113+123+123') is None
w.put('app_dbg_qr_waiting',1)
w.put('app_dbg_map_running',1,4)
assert m.uart_send_qr(digits)
qr=w.packet
w.call('APP_NavTask')
assert w.get('app_dbg_qr_cnt',4)==1 and w.get('vision_task_valid') and w.stops==0
assert list(w.u.mem_read(w.s['vision_qr'],12))==digits
assert list(w.u.mem_read(w.s['batch1_ring'],3))==[3,2,1]
w.put('app_dbg_qr_waiting',0)
w.put('app_dbg_map_phase',3,4)
for i in range(4):
    w.write(qr)
    w.call('APP_NavTask')
assert w.nav_delay==5 and w.stops==0 and w.get('app_dbg_qr_cnt',4)==1
bad=bytearray(qr);bad[-2]^=1;w.write(bytes(bad));w.call('BSP_VISION_Poll')
assert w.get('vis_dbg_rx_bad',4)==1 and not w.get('vision_qr_new')
print('PASS heartbeat, QR format, checksum rejection, non-default task, duplicate QR frames do not stop the chassis after scan.')
m.read_camera_gyro=lambda:(1,125)
assert w.to_maix('Idle')==(0,0)
assert w.to_maix('RequestStage3',4)==(0x11,4)
x,y=m.RAW_REF_X_640,m.RAW_REF_Y_640
def det(label,x,y):
    return dict(label=label,cx=x,cy=y,score=.99,observed_edges=(x-32,y-32,x+32,y+32))
m.stage3_send(dict(color=4,until=time.monotonic()+5,label=m.RAW_COLOR_LABELS[4]),
    [det(m.RAW_COLOR_LABELS[c],x+v,y) for c,v in [(5,-120),(4,0),(2,120)]],
    SimpleNamespace(shape=(480,640,3)),time.monotonic(),m.CMD_STAGE3_OBJECTS)
assert len(w.packet)==28
w.call('BSP_VISION_Poll')
assert w.get('vision_stage3_count')==3 and w.get('vision_stage3_found')==1 and w.get('vision_stage3_gyro_cdeg_s',2)==125
assert w.get('vision_stage3_dx',2)==w.get('vision_stage3_dy',2)==0
assert w.to_maix('Idle')==(0,0)
mode,token=w.to_maix('TableBegin')
assert mode==0x13 and token
ptr=0x20011000
w.write(m._s4p_packet({2:((-2.3,5.2),0,0)},token,24,31))
assert not w.call('BSP_VISION_TableRead',ptr)
w.write(m._table_packet((-3.2,5.6,324.1),token,8,51))
assert w.call('BSP_VISION_TableRead',ptr)
p=struct.unpack('<I7h4B',w.u.mem_read(ptr,22))
assert p[2]==-32 and p[5]==56 and p[3]==3241 and p[8:]==(2,8,51,0),p
w.write(m._table_packet((12,33,320),token,8,0))
assert not w.call('BSP_VISION_TableRead',ptr)
assert w.to_maix('Idle')==(0,0)
print('PASS isolated STM32 + Maix platter packets, duplicate and R2 reject')
mode,token=w.to_maix('PnPBegin')
assert mode==0x12 and token
w.write(m._s4p_packet({2:((-2.3,5.2),0,0)},token,24,31,(3,-20,0,0)))
assert len(w.packet)==20 and w.call('BSP_VISION_PnPRead',0x20011000)==1
p=struct.unpack('<I7h4B',w.u.mem_read(0x20011000,22))
assert p[2]==-23 and p[5]==52 and p[7:]==(-20,2,24,31,3),p
assert w.to_maix('Idle')==(0,0)
# Real Maix encoder, with simulated side-ring geometry to exercise extended mode.
rel=m._arm_relative
m._arm_relative=lambda boxes,mid:(-150.,0.,150.,0.)
def emit(tok,seq):
    m.stage4_reply({2:((-1.1,0.3),0,0)},tok,seq,time.monotonic(),(3,7,0,0),[dict(label=s,s4_ring=True,cx=160*i,w=100) for i,s in enumerate(m.RING_LABELS,1)])
    assert len(w.packet)==28 and w.packet[1]==0x18
    return w.packet
mode,second=w.to_maix('PnPBegin')
assert mode==0x12 and second and second!=token
emit(token,25)
assert not w.call('BSP_VISION_PnPRead',0x20011000),'old station frame accepted'
extended=emit(second,25)
assert w.call('BSP_VISION_PnPRead',0x20011000)==1,'extended PnP not accepted'
p=struct.unpack('<I7h4B',w.u.mem_read(0x20011000,22))
assert p[2]==-11 and p[5]==3 and p[7:10]==(7,2,25) and p[-1]==3,p
w.write(extended)
assert not w.call('BSP_VISION_PnPRead',0x20011000),'duplicate accepted'
late=bytearray(extended);late[3]=26;late[5]=235;late[-2]=sum(late[1:-2])&255
w.write(late);assert not w.call('BSP_VISION_PnPRead',0x20011000),'expired accepted'
bad=bytearray(late);bad[5]=0;w.write(bad)
assert not w.call('BSP_VISION_PnPRead',0x20011000),'checksum error accepted'
m._arm_relative=rel
m.stage4_reply({2:((0.,0.),0,0)},second,26,time.monotonic(),(2,2,0,0),[dict(label=s,s4_ring=True,cx=160*i,w=100) for i,s in enumerate(m.RING_LABELS,1)])
assert len(w.packet)==20 and w.call('BSP_VISION_PnPRead',0x20011000)==1
print('PASS Maix <-> ARM: S3 and S4/S5 PnP 20/28 bytes, missing side edges, new token, old/expired/duplicate/corrupt rejected.')
