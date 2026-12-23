"""ARM regressions for station-local guarding, measured return and live repairs."""
from test_plan import *
from recovery702 import Blind

# Last OPS pose of the E105/R24 event. Only the PnP observations below are synthetic.
X0,Y0,H0=-3.29735279,-890.26464844,4.228525
X1,Y1,H1=-5.74045563,-900.13140869,3.889

def guards():
    r=Run('runmap_point')
    inputs(r,(-1,-1))
    call(r,'v7_fixture')
    a=math.radians(H0)
    def guard(x=X0,y=Y0,h=a,f=-35*math.sin(a),l=-35*math.cos(a)):
        return call(r,'v7_guard',(),(x,y,h,f,l,0,.2))
    assert not guard()
    assert call(r,'v7_report_post',(19,))==1
    for phase in (2,3,4,5):
        call(r,'v7_station_work',(phase,))
        assert guard()==(phase==4)
        x,y,h=goals[phase-1]
        assert guard(x,y,math.radians(h),0,0)
        assert not guard(0,0,0,0,0)
        assert not guard(x,y,math.radians(h),math.nan,0)
    call(r,'v7_station_work',(4,))
    assert not guard(239,-820,0,40,0)
    assert not call(r,'v7_live_clear',(0,0),(X0,Y0,X0,Y1,H0))
    call(r,'v7_station_work',(0,))
    assert not guard() and call(r,'v7_changed')
    call(r,'v7_fixture')
    assert r.get('v7_blocked',4)&(1<<19) and not guard()
    print('PASS E105/R24 pose, reserved cell only, retained updates and normal guard outside work')

def starts():
    r=Run('runmap_point')
    inputs(r,(-1,-1))
    call(r,'v7_fixture')
    def repair(x,y,h,p=2):
        r.put('v7_len',0,4)
        assert call(r,'v7_repair',(p,),(x,y,h)),(x,y,h,r.get('v7_plan_error',4))
        rr=rows(r)
        assert all(w[8] in (0,1,2) for w in rr) and rr[-1][6]
        assert rr[-1][:3]==goals[p-1]
        return rr
    for h in (0,180):
        w=repair(85,0,h)[0]
        assert not w[5] and w[:3]==(960.,0.,h)
    for h in (90,270,37,315):
        w=repair(85,0,h)[0]
        assert w[5] and w[:3]==(85.,0.,0.)
    rr=repair(10,-820,180,4)
    assert len(rr)==1 and rr[0][5] and rr[0][2]==0
    for x in (-23,17,33):
        for y in (253,388,481,615,703):
            w=repair(x,y,90)[0]
            assert w[:3]==(0.,0.,90.) and w[8]==2
    assert not call(r,'v7_repair',(2,),(300.,300.,90))
    assert not call(r,'v7_repair',(2,),(math.nan,350.,90))
    print('PASS forward/reverse, left/right, single 180, interrupted pivot, 15 mid-lane stops')

class Replay(Run):
    def __init__(self,case):
        super().__init__('runmap_point')
        inputs(self,(-1,-1))
        self.case=case
        self.publish=Blind.publish.__get__(self)
        self.sent_post=False
        self.stops=[]
        self.depart=None
        self.count=Counter()
        self.start_return=None
        self.got_fix=None
        loc=self.s['v7_append']&~1
        self.u.hook_add(UC_HOOK_CODE,self.planning,None,begin=loc,end=loc)
    def planning(self,u,addr,size,_):
        if self.got_fix and u.reg_read(UC_ARM_REG_R0)==5:
            assert not self.get('v7_returning') and not self.get('local_phase',4)
            self.depart=tuple(flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3))
            assert math.dist(self.depart,self.pose())<.002
    def pose(self):
        return flt(self.get('ops_x',4)),flt(self.get('ops_y',4)),math.degrees(flt(self.get('ops_jiao',4)))
    def on(self,u,addr,size,n):
        ph=self.get('app_dbg_map_phase',4)
        ret=self.get('v7_returning')
        if n=='Motor_Stop' and ret:self.stops.append(self.ms)
        if n=='base_control' and ret:
            assert self.get('local_phase',4)==ph and not self.get('v61_transit')
            self.count[ph]+=1
            if ph==4:
                if self.start_return is None:self.start_return=self.pose()
                if self.case=='stuck':return answer(u)
                if self.case=='lost':self.ops=0
                if self.case=='during' and self.count[4]==15:
                    self.publish([(-480.,-960.)])
                    self.sent_post=self.ms
        if ph==4 and n=='S4_Calibrate':
            self.pos(X0,Y0,H0)
            self.last=-1000
        if ph==4 and n=='BSP_VISION_PnPRead':
            assert self.get('local_phase',4)==4
            if self.case=='queued' and not self.sent_post:
                self.publish([(-480.,-960.)])
                self.sent_post=self.ms
            if self.ms-self.last<40:return answer(u,0)
            self.last=self.ms
            self.frame+=1
            x,y,h=self.pose()
            dx,dy=X1-x,Y1-y
            c,s=math.cos(math.radians(h)),math.sin(math.radians(h))
            u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,
                round(10*(-dx*c-dy*s)),0,0,round(10*(-dx*s+dy*c)),0,
                round(10*(h-H1)),2,self.frame%256,10,3))
            return answer(u)
        if ph==4 and n=='base_control' and not ret:
            assert self.get('local_phase',4)==4
            f,l,w=[flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3)]
            x,y,h=self.pose()
            c,s=math.cos(math.radians(h)),math.sin(math.radians(h))
            self.pos(x+.01*(f*c-l*s),y+.01*(f*s+l*c),h+math.degrees(.01*w))
            return answer(u)
        if ph==4 and n=='APP_StationaryTransfer_RunFixed':
            self.got_fix=self.pose()
            assert math.dist(self.got_fix[:2],(X1,Y1))<1.45 and abs(self.head-H1)<.61,self.got_fix
        return super().on(u,addr,size,n)

def replay():
    for case in ('during','queued','stuck','lost'):
        r=Replay(case).simulate()
        stage=r.get('app_dbg_map_stage',4)
        print(case,'stage',stage,'PnP',r.got_fix,'depart',r.depart,'counts',r.count,flush=True)
        assert not r.get('local_phase',4) and not r.get('v7_returning')
        assert r.got_fix and r.start_return and r.attempts[4]==1 and r.qr==1 and len(r.grabs)==3
        if case in ('stuck','lost'):
            assert stage==118 and not r.depart and r.get('v7_leg_detail',4)==6
            assert len(r.batches)==1
        else:
            complete(r)
            x,y,h=r.depart
            assert abs(x-10)<=3 and abs(y+820)<=3 and abs(h)<=.6
            assert r.depart!=goals[3] and r.sent_post and r.get('v613_recovery_count',4)
            if case=='during':assert 0<=min(t for t in r.stops if t>=r.sent_post)-r.sent_post<=10
            assert posts(r)==[(-480.,-960.)] and r.get('v7_blocked',4)&(1<<19)
            assert len(r.batches)==2
    print('PASS queued and mid-return reports, real stop coordinates, stale/stalled stops, no repeated transfers')

class Interrupt(Blind):
    """Inject one post on launch, during a turn, or in the middle of a lane."""
    def __init__(self,case):
        super().__init__(case,15,'runmap_point')
        self.repairs=[]
        self.turns=[]
        self.cut=0
        loc=self.s['v7_repair']&~1
        self.u.hook_add(UC_HOOK_CODE,self.repair,None,begin=loc,end=loc)
    def repair(self,u,addr,size,_):
        xyz=tuple(flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3))
        assert math.dist(xyz,(self.x,self.y,self.h))<.01
        self.repairs.append((self.ms,*xyz))
    def on(self,u,addr,size,n):
        phase=self.get('app_dbg_map_phase',4)
        if n=='turn_to_head':self.turns.append((phase,self.h,flt(u.reg_read(UC_ARM_REG_S0))))
        if self.seen is None and n in ('yaw_rate_cached','get_yaw_rate','osDelay','base_pose_delay'):
            axis=self.get('v7_drive_axis',4)
            if self.case=='launch' and phase==2 and axis==4 and self.y<1010:
                self.seen=(self.ms,self.x,self.y,self.h)
                self.publish([(960.,480.),(0.,0.)])
            if self.case=='pivot' and phase==3 and 110<self.h<150:
                self.seen=(self.ms,self.x,self.y,self.h)
                self.publish([(480.,875.)])
            if self.case=='lane' and phase==4 and axis==2 and 345<self.y<389 and abs(self.x)<20:
                self.cut=len(self.path)
                self.x+=17
                self.pos(self.x,self.y,self.h)
                self.seen=(self.ms,self.x,self.y,self.h)
                self.publish([(0.,0.)])
        return Trial.on(self,u,addr,size,n)

def dynamic():
    for case in ('launch','pivot','lane'):
        r=Interrupt(case).simulate()
        print(case,'trigger',r.seen,'repaired from',r.repairs,'stage',r.get('app_dbg_map_stage',4),'R',r.get('v701_last_error',4),flush=True)
        assert r.seen and r.repairs and r.repairs[0][0]-r.seen[0]>=250,r.turns
        complete(r)
        assert r.qr==1 and len(r.grabs)==3 and len(r.batches)==2
        assert not r.get('v7_escaping',4)
        if case=='pivot':
            assert 110<r.repairs[0][3]<160
            assert any(p==3 and 110<h<160 and dest==90 for p,h,dest in r.turns),r.turns
        if case=='lane':
            assert r.repairs[0][1]>20 and 300<r.repairs[0][2]<400
            assert not any(abs(x)<240 and abs(y)<240 for _,x,y,h in r.path[r.cut:])
    print('PASS dynamic inputs at launch, during a pivot and mid-lane; no task replay')

def sweep():
    """Rejoin every normal lane (including home approaches, excluding final dock shifts)."""
    r=Run('runmap_point')
    count=0
    for pair in [(-1,-1),(3,7),(11,17),(12,3)]:
        inputs(r,pair)
        call(r,'v7_fixture')
        r.put('v7_len',0,4)
        for phase in range(2,7):
            assert call(r,'v7_append',(phase,),goals[phase-2])
        sx,sy,_=goals[0]
        for w in rows(r):
            X,Y,h=w[:3]
            phase,axis=w[7:9]
            if axis in (1,2) and not (phase==6 and X==1035):
                for off in (0,16,-13):
                    for frac in (.1,.4,.66,.85):
                        x=sx+(X-sx)*frac+off*(axis==2)
                        y=sy+(Y-sy)*frac+off*(axis==1)
                        assert call(r,'v7_clear',(round(h/90),0),(x,y,x,y))
                        r.put('v7_len',0,4)
                        assert call(r,'v7_repair',(phase,),(x,y,h)),(pair,w,x,y,r.get('v7_plan_error',4))
                        rr=rows(r)
                        assert rr[-1][:3]==goals[phase-1] and not r.get('v7_visited',4)&r.get('v7_blocked',4)
                        assert all(q[8] in (0,1,2) or (q[8]==3 and phase==6 and q[1]==875) for q in rr)
                        count+=1
            sx,sy=X,Y
    assert count==588,count
    print('PASS 588 measured starts on four map layouts, stages 2 to 6, nominal/+16/-13 mm')

class BlockExit(Blind):
    def __init__(self):
        super().__init__('two',15,'runmap_point')
    def on(self,u,addr,size,n):
        # After leaving the raw station, report 12 and then 13 as it retreats
        # north. The new report must also be respected before exiting 12.
        phase=self.get('app_dbg_map_phase',4)
        if n=='yaw_rate_cached' and phase==4 and self.x<50:
            if self.seen is None and self.y<237:
                self.seen=self.y
                self.publish([(0.,0.)])
            if self.get('v7_escaping',4) and not self.interrupt:
                self.interrupt=True
                self.publish([(0.,480.)])
        return Trial.on(self,u,addr,size,n)

def blocked_exit():
    r=BlockExit().simulate()
    assert r.interrupt and r.get('app_dbg_map_stage',4)==118 and r.get('v701_last_error',4)==19
    assert not any(r.cmdv) and not r.get('v7_escaping',4) and not r.batches
    print('PASS newly blocked retreat, brake on second post, E118 R19, no repeated job')

if __name__=='__main__':
    guards()
    starts()
    replay()
    dynamic()
    sweep()
    blocked_exit()
