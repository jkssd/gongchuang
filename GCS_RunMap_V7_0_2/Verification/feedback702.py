"""Hand-push UART, injected slip, bad feedback and weight transfer, ARM only."""
from test_plan import *

class Free(Run):
    def __init__(self,bad=False):
        super().__init__('ops_free')
        self.bad=bad
        self.u.mem_map(0x40005000,0x1000)
        self.put('huart5',0x40005000,4)
        self.display=[]
        self.packets=[]
    def on(self,u,addr,size,n):
        a,b,c=[u.reg_read(UC_ARM_REG_R0+k) for k in range(3)]
        if n=='HAL_Delay':
            self.ms+=a
            return answer(u)
        if n=='HAL_UART_Transmit':
            assert a==self.s['huart5']
            p=bytes(u.mem_read(b,c))
            assert p[1:]==bytes([243,171,0,0,107]),p.hex()
            self.packets.append(p[0])
            return answer(u,int(self.bad and p[0]==4))
        if n=='BSP_SCREEN_SendCmd':
            self.display.append(bytes(u.mem_read(a,48)).split(b'\0')[0])
            if len(self.display)==4:return self.stop()
            return answer(u)
        return super().on(u,addr,size,n)

def free():
    for bad in [False,True]:
        q=Free(bad)
        q.run('APP_PoseTask')
        assert q.ops and q.get('app_dbg_release_ok')==int(not bad)
        assert q.packets==([2,1,3,4,4,4] if bad else [2,1,3,4])*8
        q.put('cal_q',(-46095)&0xffffffff,4)
        q.put('cal_c',45972,4)
        q.run('APP_NavTask')
        print('UART5 release frames',len(q.packets),q.display[-2:])
        assert (b'TX?' if bad else b'CAL') in q.display[-2] and b'Q-46095 C45972' in q.display[-2]
        assert b'X1035 Y1043 H900' in q.display[-1]

class Bias(Drive):
    def __init__(self,h,sign,correct=True):
        super().__init__(18,'runmap_point')
        self.fn="unit"
        self.correct=correct
        self.angle=h
        self.sign=sign
        self.t0=self.ops=1
        self.put('app_dbg_map_running',1,4)
        self.put('yaw_ready',1)
        self.put('v61_transit',1)
        self.put('v7_drive_axis',1+(h%180!=0),4)
        self.x,self.y,self.h=(0,-sign*680,h+2) if h%180 else (-sign*680,0,h+2)
        self.pos(self.x,self.y,self.h)
        self.wheel_peak=self.trim=self.side=self.rate=0
        self.stops=0
    def on(self,u,addr,size,n):
        if n=='Motor_Stop':self.stops+=1
        if n=='car_vel_out.constprop.0':
            result=super().on(u,addr,size,n)
            f,l,w=self.cmdv
            self.wheel_peak=max(self.wheel_peak,(abs(f)+abs(l)+176.7*abs(w))*60/251.327408)
            self.trim=max(self.trim,abs(flt(self.get('v7_speed_trim',4))))
            direction=self.sign*(1 if self.angle<180 else -1)
            if self.wheel_peak>1:
                assert direction*f>0, (self.angle,self.sign,f,l,w)
            self.side=max(self.side,abs(l))
            self.rate=max(self.rate,abs(w))
            if not self.correct:l=w=0.
            # Rollers produce 4% lateral drift. 6% drive loss plus
            # differential wheel error introduces additional yaw.
            self.cmdv=(f*.94,l+.04*f,w+.000045*f)
            return result
        return super().on(u,addr,size,n)
    def line(self):
        a=self.angle
        ok=call(self,'goto_xy_ops',(0,),(0 if a%180 else 680*self.sign,680*self.sign if a%180 else 0,a,0,0))
        assert ok and self.stops==1 and self.wheel_peak<=260.1
        return abs(self.x if a%180 else self.y),abs(self.h-a)

def lines():
    for h in [0,90,180,270]:
        for sign in (-1,1):
            base=Bias(h,sign,False).line()
            r=Bias(h,sign)
            new=r.line()
            print('line',h,sign,'control suppressed vs on, abs mm/deg',*[tuple(round(x,2) for x in p) for p in (base,new)],'wheel rpm',round(r.wheel_peak,1),'velocity trim',round(r.trim,1))
            assert r.side>10 and r.rate>.02 and r.trim>10 and r.wheel_peak>250
            assert new[0]<14 and new[1]<1 and new[0]<base[0]*.35

def feedback():
    for heading in [0,90,180,270]:
        r=Run('runmap_point')
        r.ops=1
        theta=math.radians(heading)
        r.pos(0,0,heading)
        # A fresh image has a zeroed estimator, seed it at this leg's start.
        r.put('v7_motor_x',u32(0.),4);r.put('v7_motor_y',u32(0.),4)
        for k in range(6):
            r.pos(9.8*k*math.cos(theta),9.8*k*math.sin(theta),heading)
            for i in range(4):
                call(r,'v7_wheel_sample',(i,round(10*65536/251.327408*k)*(1 if i%2==0 else -1),500+k*20+i*5))
        dx=flt(r.get('v7_motor_x',4));dy=flt(r.get('v7_motor_y',4))
        assert r.get('v7_wheel_fused',4)==1 and math.dist((dx,dy),(50*math.cos(theta),50*math.sin(theta)))<.05
        call(r,'v7_wheel_sample',(0,999999999,620))
        assert r.get('v7_wheel_fused',4)==0
        print('four positions + gyro',heading,round(dx,2),round(dy,2),'oversize sample rejected')

class MotorMix(Bias):
    """Let the actual mixer run, recover velocity from integer X42D rpm."""
    def __init__(self,h,sign):
        super().__init__(h,sign)
        self.wheels=[]
        self.samples=0
        self.differential=0
        self.minspeed=9999
        for n in ('Emm_V5_MMCL_Vel_Control','Emm_V5_Multi_Motor_Cmd'):
            loc=self.s[n]&~1
            self.u.hook_add(UC_HOOK_CODE,self.on,n,begin=loc,end=loc)
    def on(self,u,addr,size,n):
        if n=='car_vel_out.constprop.0':return
        if n=='Emm_V5_MMCL_Vel_Control':
            a,d,v=[u.reg_read(UC_ARM_REG_R0+i) for i in range(3)]
            i=len(self.wheels)
            assert a==(2,1,3,4)[i] and d in (0,1) and v<=260
            self.wheels.append(v if d==(i&1) else -v)
            return answer(u)
        if n=='Emm_V5_Multi_Motor_Cmd':
            a,b,c,d=(v*251.327408/60 for v in self.wheels)
            f=(a+b+c+d)*.25
            l=(-a+b+c-d)*.25
            w=(-a+b-c+d)*.25/176.7
            along=f*self.sign*(1 if self.angle<180 else -1)
            if not self.samples and not any(self.wheels):
                self.wheels=[]
                return answer(u)
            assert along>0,(self.samples,self.wheels)
            self.samples+=1
            self.minspeed=min(along,self.minspeed)
            self.differential+=int(max(self.wheels)!=min(self.wheels))
            self.wheel_peak=max(self.wheel_peak,*map(abs,self.wheels))
            self.wheels=[]
            self.cmdv=(f*.94,l+.04*f,w+.000045*f)
            return answer(u)
        return super().on(u,addr,size,n)

def rpm_test():
    for h,sign in [(a,b) for a in (0,90,180,270) for b in (-1,1)]:
        r=MotorMix(h,sign)
        err=r.line()
        print('integer wheel rpm',h,sign,'frames, differential, min along mm/s',r.samples,r.differential,round(r.minspeed,2),'errors',tuple(round(v,2) for v in err))
        assert r.differential>20 and r.samples>100 and r.wheel_peak>250 and err[0]<14 and err[1]<1

class WheelWire(Bias):
    """Exercise linked UART5 request + DMA parser with a synthetic NDTR."""
    def __init__(self,bad):
        super().__init__(0,1)
        self.bad=bad
        u=self.u
        u.mem_map(0x40005000,0x1000)
        self.put('huart5',0x40005000,4)
        self.put('hdma_uart5_rx',0x40005100,4)
        u.mem_write(self.s['huart5']+60,pack('<I',self.s['hdma_uart5_rx'])+b'\0\x20\x20')
        self.requests=[]
        self.was_fused=False
        self.rejected=False
        for n in ('MotorUart_TryWheel','HAL_UART_AbortReceive'):
            loc=self.s[n]&~1
            u.hook_add(UC_HOOK_CODE,self.on,n,begin=loc,end=loc)
    def on(self,u,addr,size,n):
        if n=='MotorUart_TryWheel':return answer(u,1)
        if n=='HAL_UART_AbortReceive':return answer(u,0)
        if n=='HAL_UART_Receive_DMA':
            self.rxbuf=u.reg_read(UC_ARM_REG_R1)
            self.capacity=u.reg_read(UC_ARM_REG_R2)
            return answer(u,0)
        if n=='HAL_UART_Transmit_DMA':
            assert u.reg_read(UC_ARM_REG_R0)==self.s['huart5']
            p=bytes(u.mem_read(u.reg_read(UC_ARM_REG_R1),u.reg_read(UC_ARM_REG_R2)))
            k=len(self.requests)
            i=k%4
            assert p==bytes(((2,1,3,4)[i],0x36,0x6b)),p
            self.requests.append(p)
            if self.get('v7_wheel_fused',4):self.was_fused=True
            elif 120<k<152:self.rejected=True
            # Signed multi-turn position, interleaved with a short velocity ACK.
            ticks=round((self.x+680)*65536/251.327408)
            reply=bytes((p[0],0xf6,2,107,p[0],0x36,i%2))+pack('>I',abs(ticks))+b'\x6b'
            if 120<=k<152:
                if self.bad=='lost':reply=b''
                if self.bad=='tail':reply=reply[:-1]+b'\x00'
                if self.bad=='id':reply=reply[:4]+b'\x05'+reply[5:]
                if self.bad=='slip' and i==0:reply=reply[:-5]+pack('>I',ticks+60000)+b'\x6b'
            if reply:u.mem_write(self.rxbuf,reply)
            u.mem_write(0x40005104,pack('<I',self.capacity-len(reply)))
            return answer(u,0)
        return super().on(u,addr,size,n)

def wire():
    for bad in ('lost','tail','id','slip'):
        r=WheelWire(bad)
        result=r.line()
        counts=[r.get(n,4) for n in ('v7_motor_frames','v7_motor_groups','v7_motor_rejects')]
        print('sim DMA',bad,len(r.requests),counts,r.was_fused,r.rejected)
        assert r.was_fused and r.rejected and counts[1]>10 and counts[2]>=8
        assert result[0]<14 and result[1]<1 and r.stops==1

class TravelFault(Run):
    def __init__(self,mode):
        super().__init__('runmap_point')
        self.mode=mode
        self.fn='unit'
        self.halts=[]
        self.moves=0
        loc=self.s['TTL_Emm_V5_Stop_Now']&~1
        self.u.hook_add(UC_HOOK_CODE,self.on,'TTL_Emm_V5_Stop_Now',begin=loc,end=loc)
    def on(self,u,addr,size,n):
        a=u.reg_read(UC_ARM_REG_R0)
        if n=='TTL_Emm_V5_Stop_Now':
            self.halts.append(a)
            return answer(u)
        if n=='ttl_send_locked':self.moves+=1
        if n in ('TTL_read_pos','TTL_read_transfer_pos') and a==self.mode:
            return answer(u,(-999999 if a!=2 else -4000))
        assert n not in ('claw_start_close','claw_close_confirmed','claw_release_small','tower_place_lower','tower_lift_move_monitored')
        return super().on(u,addr,size,n)
def travel_faults():
    for axis in [1,2,3]:
        r=TravelFault(axis)
        assert not call(r,'tower_travel_pose',(1,))
        print('travel fault',axis,r.moves,r.halts,r.ms)
        if axis==2:assert not r.moves
        else:assert r.moves==2 and r.halts==[1,3] and r.ms<2800

class Travel(Run):
    def on(self,u,addr,size,n):
        if n=='goto_xy_ops' and self.get('v61_transit'):
            assert abs(self.axis[1]+410*65536/360)<100 and abs(self.axis[3]-299.5*65536/360)<100
            assert not self.axis[2]
        if n in ('BSP_VISION_RequestQR','RawTrack_Stage3Grab','S4_Calibrate'):assert not self.axis[1]
        if n in ('claw_start_close','claw_close_confirmed','claw_release_small'):
            assert not self.get('v61_transit')
        return super().on(u,addr,size,n)

if __name__=='__main__':
    free()
    feedback()
    wire()
    rpm_test()
    travel_faults()
    lines()
    r=Travel('runmap_point').simulate()
    complete(r)
    print('PASS upper tray travel pose, no grip on transfer, original station entry')
