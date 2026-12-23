from bench import *
from regress import complete,dflt
def answer(u,r=1):
    u.reg_write(UC_ARM_REG_R0,r & 0xffffffff)
    u.reg_write(UC_ARM_REG_PC,u.reg_read(UC_ARM_REG_LR))
class Joint(Run):
    def __init__(self,key,x,y,delta,no_line=False,offset=0.,period=40):
        self.xerr=x;self.yerr=y;self.delta=delta;self.no_line=no_line;self.offset=offset;self.period=period
        self.controls=[];self.last=-1000;self.gyro=0.;self.states={};self.out=None
        super().__init__(key,code=dflt)
    def on(self,u,addr,size,n):
        ph=self.get('app_dbg_map_phase')
        if ph not in (4,5):return super().on(u,addr,size,n)
        if n=='S4_Calibrate':
            self.x=self.y=0.
            self.base=(0.,-820.) if ph==4 else (-820.,0.)
            self.nom=flt(u.reg_read(UC_ARM_REG_S0))
            self.goal=self.nom if self.no_line else self.nom-self.delta
            self.pos(*self.base,self.nom+self.delta if self.no_line else self.nom)
            self.start=self.ms
        if n=='S4_Reacquire':
            print('reacquire',self.ms,self.x,self.y,self.head, self.controls[-1:] or None)
            raise AssertionError('no second camera session expected: '+str(u.reg_read(UC_ARM_REG_R0)))
        if n=='Motor_Stop':self.gyro=0.
        if n=='get_yaw_rate':
            u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<f',self.gyro))
            return answer(u)
        if n=='BSP_VISION_PnPRead':
            self.states[self.ms]=(self.x,self.y,self.head)
            if self.ms-self.last < self.period:return answer(u,0)
            self.last=self.ms
            self.frame+=1
            x,y,h=self.states.get(self.ms-40,(self.x,self.y,self.head))
            a=math.radians(h);co=math.cos(a);si=math.sin(a);at=math.radians(self.goal)
            dx=self.xerr-x+self.offset*(math.cos(at)-co)
            dy=self.yerr-y+self.offset*(math.sin(at)-si)
            uf,vl=-(dx*co+dy*si),-dx*si+dy*co
            lt=round((h-self.goal)*10) if not self.no_line else 0
            u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,round(10*uf),0,0,round(10*vl),0,lt,2,self.frame%256,38,0 if self.no_line else 3))
            return answer(u)
        if n=='base_control':
            f,l,w=[flt(u.reg_read(UC_ARM_REG_S0+i)) for i in (0,1,2)]
            self.controls.append((self.ms,f,l,w))
            assert math.hypot(f,l)<120.01 and abs(w)<.401
            angle=math.radians(self.head)
            self.x+=(f*math.cos(angle)-l*math.sin(angle))*.01
            self.y+=(f*math.sin(angle)+l*math.cos(angle))*.01
            self.gyro=w
            self.pos(self.base[0]+self.x,self.base[1]+self.y,self.head+math.degrees(w*.01))
            return answer(u)
        if n=='APP_StationaryTransfer_RunFixed':
            dt=self.ms-self.start
            a=math.radians(self.head);at=math.radians(self.goal)
            xy=math.hypot(self.xerr-self.x+self.offset*(math.cos(at)-math.cos(a)),self.yerr-self.y+self.offset*(math.sin(at)-math.sin(a)))
            yaw=abs(self.head-self.goal)
            self.out=(dt,xy,yaw)
            assert xy<=1.42 and yaw<=.61 and self.calls['BSP_VISION_PnPBegin']==1,self.out
            if abs(self.delta)>1 and math.hypot(self.xerr,self.yerr)>1:
                assert any(math.hypot(f,l)>1 and abs(w)>.01 for t,f,l,w in self.controls)
            self.stop()
            return
        return super().on(u,addr,size,n)
def joint():
    for args in [('runmap',0,0,0),('test4',0,0,-8),('test4',0,30,-5),('test5',0,30,-5),('test5',-28,44,6),('runmap',85,12,6),('runmap',57,-16,4,False),('runmap',33,-23,-3,False,150.,40)]:
        r=Joint(*args).simulate()
        print('PASS',args,'one calibration. sim ms, mm, yaw deg:',r.out)
class Encoder(Run):
    def __init__(self,case='',code=dflt,target='runmap'):
        self.case=case
        self.bases=[];self.packets=[];self.drops=[];self.stopped=[];self.ups=[];self.lift_pkts=[]
        self.when=0
        super().__init__(target,code=code)
        for n in ('TTL_Emm_V5_Stop_Now','TTL_read_arrived','TTL_EmmV5_QueryPosition','TTL_Emm_V5_Pos_Control_Angle','tower_planar_wait_delay'):
            if n in self.s:
                a=self.s[n]&~1
                self.u.hook_add(UC_HOOK_CODE,self.on,n,begin=a,end=a)
    def on(self,u,addr,size,n):
        ph=self.get('app_dbg_map_phase');a,b,c,d=[u.reg_read(UC_ARM_REG_R0+i) for i in range(4)]
        step=self.get('app_dbg_transfer_step') if 'app_dbg_transfer_step' in self.s else 0
        if n=='tower_planar_wait_delay':
            assert ph not in (4,5)
            return
        if n=='TTL_Emm_V5_Stop_Now':
            self.stopped.append(a)
            return answer(u)
        if n=='ttl_send_locked':
            dat=bytes(u.mem_read(a,b))
            if b==18 and dat[5]==0xfd:
                axis=dat[4];rpm=int.from_bytes(dat[7:9],'big');acc=dat[9]
                # The travel pose uses the same rotary/push pair outside the three handling stages.
                if not self.get('v61_transit'):
                    self.packets.append((ph,step,axis,rpm,acc))
                if ph in (4,5) and axis==1 and not self.get('v61_transit'):
                    self.when=self.ms
                    self.bases.append((step,self.ms))
        if n=='TTL_read_transfer_pos' and not self.get('v61_transit') and ph in (4,5) and a in (1,3) and step in (1,2,5,6):
            elapsed=self.ms-self.when
            delay=95 if self.case!='late' else 920
            if self.case=='disconnect'+str(a):return answer(u,-999999)
            if self.case=='gap' and 65<=elapsed<180:return answer(u,-999999)
            if a==1:
                diff=10.20 if self.case=='jam1' or elapsed<delay else 9.80
                return answer(u,self.axis[1]+round(diff*65536/360)*(-1 if len(self.bases)%2 else 1))
            if a==3 and (self.case=='jam3' or (self.case=='slowpush' and elapsed<240)):
                return answer(u,self.axis[3]+round(15*65536/360))
        if n in ('tower_lift_move_monitored','tower_lift_move_calibrated_with_poll','tower_grasp_recover_to_top','tower_place_lower'):return
        if n=='TTL_EmmV5_Query' and b==0x3a:
            u.mem_write(c,bytes([a,b,5,107]))
            return answer(u)
        if n=='TTL_read_arrived':return answer(u)
        if n=='TTL_EmmV5_QueryPosition':return answer(u,self.axis[a])
        if n=='TTL_Emm_V5_Pos_Control_Angle':
            mag=flt(u.reg_read(UC_ARM_REG_S0));assert a==2
            self.axis[2]=round(mag*65536/360)*(-1 if b else 1)
            self.lift_pkts.append((ph,step,b,c,d,round(mag,1)))
            self.put('ttl_pos_tx_status',0)
            if ph in (3,4,5):
                assert (c,d)==((380 if ph==3 and mag>800 and self.fn=="unit" and len(self.lift_pkts)==3 else 320) if b else 300,200),(ph,step,b,c,d,mag)
                if ph in (4,5) and b:
                    self.drops.append((step,self.ms-self.when))
            return answer(u)
        return super().on(u,addr,size,n)
def encoders():
    for case,exp in [('',95),('late',920),('slowpush',240),('gap',180),('disconnect1',0),('disconnect3',0),('jam1',0),('jam3',0)]:
        t=Encoder(case).simulate()
        if not exp:
            assert not t.drops and t.stopped==[1,2,3] and t.get('app_dbg_map_fail',4)==1 and t.nav[-1][0]==4 and len(t.nav)==t.get('app_dbg_map_idx',4)
            assert t.get('app_dbg_transfer_fault')==(7 if case.startswith('disconnect') else int(case[-1]))
            print('PASS',case,'no lowering, 3 stop commands')
            continue
        complete(t)
        assert t.drops==[(st,exp) for st in [1,2]*3+[5,6]*3+[1,2]*3],t.drops
        assert all(rpm==(80 if ax==1 else 130) and acc==100 for p,step,ax,rpm,acc in t.packets if p in (3,4,5) and (ax==1 or acc!=200))
        assert {p for p,st,ax,rpm,acc in t.packets if ax==1 and rpm==80 and acc==100}=={3,4,5}
        assert {p for p,st,ax,rpm,acc in t.packets if ax==3 and rpm==130 and acc==100}=={3,4,5}
        assert {(p,b,c) for p,st,b,c,d,mag in t.lift_pkts if p in (3,4,5)}=={(3,1,320),(4,1,320),(3,0,300),(4,0,300),(5,1,320),(5,0,300)}
        print('PASS',case or 'early','18 descents after',exp,'ms; equal XY and lift commands, S4/S5 matched.')
    for case in ('disconnect1','disconnect3','jam1','jam3'):
        t=Encoder(case,target='test5').simulate()
        assert not t.drops and t.stopped==[1,2,3] and t.get('app_dbg_map_fail',4)==1
        assert t.get('app_dbg_transfer_fault')==(7 if case.startswith('disconnect') else int(case[-1]))
    print('PASS independent S5 base/push jams and loss of feedback: no lowering, all axes stopped.')
if __name__=='__main__':
    joint()
    encoders()

