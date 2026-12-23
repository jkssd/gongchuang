"""Fault injection into the linked V7 image with V6.1.4 station calibration."""
from v6_drive import *
from test_plan import raw_x

class Approach(Drive):
    def __init__(self,deg,tau):
        self.deg=deg
        self.injected=False
        self.first=None
        self.east=[]
        self.trim=0
        super().__init__(tau,'runmap')
    def on(self,u,addr,size,n):
        i=self.get('app_dbg_map_idx',4)
        if i and self.get('app_dbg_map_phase',4)==3 and abs(self.x-raw_x)<10 and abs(self.y-875)<10:
            if n=='base_pose_delay' and not self.injected and u.reg_read(UC_ARM_REG_R0)==150:
                result=super().on(u,addr,size,n)
                self.injected=True
                self.h=self.deg
                self.pos(self.x,self.y,self.h)
                return result
            if n=='turn_to_head':
                assert not self.grabs and self.injected and self.cmdv==(0.,0.,0.)
                self.trim+=1
            if n=='RawTrack_Stage3Grab' and self.first is None:
                self.first=self.h
                assert self.cmdv==(0.,0.,0.)
        result=super().on(u,addr,size,n)
        if self.get('app_dbg_map_phase',4)==6 and abs(self.x)<550 and n=='car_vel_out.constprop.0':
            self.east.append(self.cmdv)
        return result

class Pair(Run):
    def __init__(self,case):
        self.case=case
        self.depart=self.fixed=None
        self.counts=Counter()
        super().__init__('runmap')
    def on(self,u,addr,size,n):
        phase=self.get('app_dbg_map_phase',4)
        if n=='S4_Calibrate':
            # Unknown common tool offset. S4 at (14,-812) predicts S5 (-812,-14).
            if phase==4:self.pos(14.,-812.,0.)
            else:self.pos(-800.,-21.,270.)
            if phase==5 and self.case=='large':self.pos(-750.,-21.,270.)
            if phase==5 and self.case=='gap':self.put('dropped_windows',1,4)
        if n=='BSP_VISION_PnPRead':
            self.counts[phase]+=1
            if self.case in ('pnp','tilt'):
                du,dv=(6,8) if phase==4 else (-4,5)
                line=5 if phase==4 and self.case=='tilt' else 0
                u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,du,0,0,dv,0,line,2,self.counts[phase]%256,10,3))
                return answer(u)
            if phase==5:
                if self.case=='outage':return answer(u,0)
                if self.case=='retry' and self.attempts[phase]<3:return answer(u,0)
                if self.case=='second_lost' and self.counts[phase]>18:return answer(u,0)
                if self.case=='no_line':
                    u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,0,0,0,0,0,0,2,self.counts[phase]%256,10,0))
                    return answer(u)
        if n=='base_control' and phase==5 and self.get('v7_returning') and self.fixed is None:
            self.fixed=tuple(flt(self.get(k,4)) for k in ('ops_x','ops_y'))
        if n=='goto_xy_ops' and phase==6 and self.depart is None:
            self.depart=tuple(flt(self.get(k,4)) for k in ('ops_x','ops_y'))
        return super().on(u,addr,size,n)

if __name__=='__main__':
    for case,mask in [('valid',7),('pnp',7),('tilt',7),('retry',7),('no_line',1),('second_lost',1),('large',3),('gap',3),('outage',1)]:
        r=Pair(case).simulate()
        print('pair',case,r.get('v614_fix_mask'),r.depart,r.counts,r.attempts,flush=True)
        assert r.get('v614_fix_mask')==mask
        if case=='outage':
            assert not r.depart and r.attempts[5]==3 and len(r.batches)==1 and r.get('app_dbg_map_stage',4)==105
            continue
        complete(r)
        assert [p for p,_,_ in r.batches]==[4,5] and len(r.grabs)==3 and r.qr==1
        if case in ('pnp','tilt'):
            # Captured residuals in body coordinates, not absolute car positions.
            from cmath import rect
            arm=(complex(0,-1125)-complex(13.4,-811.2))*rect(1,math.radians(-.5 if case=='tilt' else 0))
            expected_xy=complex(-1125,0)+1j*arm-complex(.5,-.4)
            assert abs(complex(*r.fixed)-expected_xy)<.01,(r.fixed,expected_xy)
        else:
            assert math.dist(r.fixed,(-812.,-14.) if mask==7 else (-750.,-21.) if case=='large' else (-800.,-21.))<.01
        assert abs(r.depart[0]+820)<=3.01 and abs(r.depart[1]-48)<=3.01,r.depart
        assert r.attempts[5]==(3 if case=='retry' else 1)
    for angle,tau in [(186.,15),(-185.,30),(179.6,0)]:
        r=Approach(angle,tau).simulate()
        complete(r)
        peak=max(f for f,l,w in r.east)*60/251.327408
        print('P3 yaw',angle,'->',r.first,'P6 forward peak rpm',peak,'lateral peak mm/s',max(abs(l) for f,l,w in r.east),flush=True)
        assert r.injected and r.trim==int(angle!=179.6) and abs(math.remainder(r.first-180.,360.))<=.6
        assert r.east and all(f>=-1e-5 and abs(l)<12. and abs(w)<.1 for f,l,w in r.east)
        assert all(abs(math.remainder(h,360.))<1 and min(abs(y-875),abs(y),abs(y+830))<10 for i,x,y,h in r.path if i==r.get('app_dbg_map_idx',4)-3 and abs(x)<550)
        assert 255<peak<260.1
    print('PASS P3 pre-grab yaw, P6 forward transit, two-frame-group R2 fixes, bounded retry and fallback.')
