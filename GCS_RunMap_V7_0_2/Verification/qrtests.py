from protocol import *
from contextlib import redirect_stdout
import io
class Clock:
    def __init__(self):self.ms=0
    def monotonic(self): return self.ms/1000
    def sleep(self,s):self.ms+=int(round(s*1000))
class Cam:
    def read(self,block=True,block_ms=20):
        m.pytime.ms+=min(20,block_ms)
        return SimpleNamespace(width=lambda:640,height=lambda:480)
class UART:
    def __init__(self):self.data=[]
    def write(self,b):self.data.append((m.pytime.ms,bytes(b)))
class Light:
    def __init__(self):self.data=[]
    def duty(self,v):self.data.append((m.pytime.ms,v))
def scan(at,center=True,wrong=False,timeout=28):
    m.pytime=clk=Clock();m._uart=uart=UART()
    m.app=SimpleNamespace(need_exit=lambda:False)
    m._light={'duty':0,'pwm':Light()};m.light_adjust=lambda img:None
    m.uart_camera_ready_tick=lambda:None
    m.ENABLE_CENTER_ALIGN=center
    m._qr_multi_exposure_detect=lambda cam:(None,None,None)
    code='452+321+254+312'
    qr=SimpleNamespace(x=lambda:460,y=lambda:230,w=lambda:60,h=lambda:60)
    def detect(img,level):
        if clk.ms>=at:return code,qr
        return ('123+111+123+123',qr) if wrong else (None,None)
    m._qr_try_detect=detect
    with redirect_stdout(io.StringIO()):
        out=m.qr_scan_loop(Cam(),None,None,on_result=m.uart_send_qr,timeout_s=timeout)
    move=[(t,b) for t,b in uart.data if b[1]==m.SCAN_TYPE]
    success=[(t,b) for t,b in uart.data if b[1]==m.REPLY_QR]
    forward=[(t,b) for t,b in move if b[2:5]==bytes([226,0,20])]
    lights=m._light['pwm'].data
    if at<500:
        assert not lights and not move
    else:
        assert forward[0][0]==500 and lights[0]==(500,10),(move,lights)
    if at<timeout*1000:
        assert out==digits and len(success)==5 and success[0][0]<=at+40
        assert all(b[2] or b[3] for t,b in move) and all(b[1]!=0x0d for t,b in uart.data)
    else:
        assert not success and out is None
        assert [t for t,b in forward]==[500,2500,4500]
        assert move[-1][1][2:4]==b'\0\0'
    print('PASS',at,center,wrong,'lamp',lights[:1],'forward ms',[t for t,b in forward],'first QR ms',[t for t,b in success[:1]])
    return uart.data
class MotionWire(Wire):
    def __init__(self):
        self.drives=[]
        super().__init__()
    def hook(self,u,addr,size,n):
        if n=='base_control':
            self.drives.append(tuple(flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3)))
            u.reg_write(UC_ARM_REG_PC,u.reg_read(UC_ARM_REG_LR))
            return
        if n=='osDelay' and u.reg_read(UC_ARM_REG_R0) in (10,200) and self.drives:
            self.nav_delay+=1
            if self.get('app_dbg_qr_waiting') and self.nav_delay==1:
                self.next_packet=True
                return u.emu_stop()
        return super().hook(u,addr,size,n)
    def resume(self):
        self.u.emu_start(self.u.reg_read(UC_ARM_REG_LR)|1,0x0807f000,count=250000)
def qrtest():
    true_time=m.pytime
    for at,center,wrong in [(0,True,False),(220,True,False),(420,False,False),(3100,True,False),(780,True,True),(90000,True,False)]:scan(at,center,wrong)
    frames=scan(760,True,False)
    m.pytime=true_time
    q=MotionWire()
    m._uart=m._uart_rx=q
    q.write(bytes([0x66,0x10,0xa5,1,1,0xb7,0x77]))
    assert q.get('vis_dbg_camera_ready')
    assert q.to_maix('RequestQR')==(1,0)
    q.put('app_dbg_qr_waiting',1)
    q.put('app_dbg_map_running',1,4)
    for i,(t,packet) in enumerate(frames):
        if i==1:
            frame=q.u.context_save()
            ram=bytes(q.u.mem_read(0x2001e000,0x2000))
        q.write(packet)
        if i==1:
            q.u.context_restore(frame)
            q.u.mem_write(0x2001e000,ram)
        if i==0:
            q.call('APP_NavTask')
            assert q.drives==[(-30.,0.,0.)] and q.get('app_dbg_map_running',4)==2
        elif i==1:
            q.resume()
            assert q.get('app_dbg_qr_cnt',4)==1 and not q.get('app_dbg_qr_waiting') and q.get('app_dbg_map_running',4)==1
            assert q.to_maix('Idle')==(0,0)
        else:q.call('APP_NavTask')
    assert q.stops==0 and len(q.drives)==1 and q.get('app_dbg_qr_cnt',4)==1
    print('PASS actual ARM NavTask: scan motor command -> valid code -> release to navigation, zero calls to Motor_Stop. 4 duplicates ignored.')
if __name__=='__main__':qrtest()
