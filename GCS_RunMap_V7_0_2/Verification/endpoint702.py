"""Run the real drive loop, inject heading noise on an open straight."""
from test_plan import *

class Cruise(Trial):
    def __init__(self,key):
        super().__init__(15,key,(3,7))
        self.in_leg=False
        self.current=None
        self.legs=[]
        self.spins=[]
        self.noise=0
        self.route_stops=[]
    def on(self,u,addr,size,n):
        k=self.get('app_dbg_map_idx',4)
        axis=self.get('v7_drive_axis',4)
        if n=='turn_to_head' and self.get('v61_transit'):
            self.spins.append(k)
        if n=='goto_xy_ops' and axis in (1,2,4):
            self.in_leg=True
            self.current=(k,axis,[])
            self.legs.append(self.current)
        if self.in_leg and n=='yaw_rate_cached' and axis==2 and self.get("app_dbg_map_phase",4)==2 and abs(self.x)<25 and abs(self.y)<600:
            self.noise+=1
            self.put('ops_jiao',u32(math.radians(self.h+(4 if self.noise%2 else -4))),4)
        if self.in_leg and n=='Motor_Stop':
            self.route_stops.append((k,self.x,self.y))
            self.in_leg=False
        if self.in_leg and n=='car_vel_out.constprop.0':
            f,l,w=[flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3)]
            self.current[2].append((self.x,self.y,f,l,w))
        return super().on(u,addr,size,n)

for key in ['runmap_point','runmap_point_route']:
    r=Cruise(key).simulate()
    complete(r)
    plan=rows(r)
    assert r.noise>30 and r.get('v7_plans',4)==5 and not r.get('v613_recovery_count',4)
    assert r.spins==[i for i,w in enumerate(plan,1) if w[5]],r.spins
    assert [k for k,a,s in r.legs]==[i for i,w in enumerate(plan,1) if w[8] in (1,2,4)]
    assert len(r.route_stops)==len(r.legs)
    for (k,axis,cmd),(j,x,y) in zip(r.legs,r.route_stops):
        X,Y,H,_,_,_,_,phase,_=plan[k-1]
        assert k==j and cmd and all(abs(w)<.451 for _,_,f,l,w in cmd)
        assert all(abs(f)+abs(l)>0 for _,_,f,l,_ in cmd[1:]),k
        if axis!=4:
            # Every update while steering must still progress in the commanded direction.
            forward=(X-cmd[0][0])*math.cos(math.radians(H))+(Y-cmd[0][1])*math.sin(math.radians(H))
            assert all(f*forward>0 for _,_,f,l,w in cmd[1:]), (k,forward)
            assert all(abs(l)<.35*abs(f)+1 for _,_,f,l,w in cmd)
            assert abs((x-X) if axis==1 else (y-Y))<6,(k,x,y,X,Y)
        else:
            lateral=[a for a in cmd if abs(a[3])>.35*abs(a[2])+1]
            assert lateral and all(math.hypot(f,l)<=140.1 for _,_,f,l,_ in lateral)
            assert math.hypot(X-x,Y-y)<=8,(k,X,Y,x,y)
            assert phase==2 and k==1 and X==960 and Y==875
            print(key,'single launch',x,y)
    print(key,'+/-4 degree noise samples',r.noise,'translations',len(r.legs),
          'turns',len(r.spins),'recovery count',r.get('v613_recovery_count',4),flush=True)
print('PASS bounded line control, continuous, same-sign progress on every axial leg')

# A new lock on 12 interrupts the axial leg to the raw station.
from recovery702 import Blind,inputs
class BlockInbound(Blind):
    def __init__(self):
        super().__init__('raw',15,'runmap_point')
        inputs(self,(3,7))
    def on(self,u,addr,size,n):
        if n=='yaw_rate_cached' and self.get('app_dbg_map_phase',4)==3 and self.get('v7_drive_axis',4)==2 and self.seen is None and abs(self.x)<25 and -235<self.y<0:
            self.seen=(self.x,self.y)
            self.publish([(0.,0.)])
        if n=='goto_xy_ops' and self.get('v7_escaping',4):
            self.back.append((flt(u.reg_read(UC_ARM_REG_S0)),flt(u.reg_read(UC_ARM_REG_S1))))
        return Trial.on(self,u,addr,size,n)

r=BlockInbound().simulate()
print('12 blocked on raw approach',r.seen,'retreat',r.back,'stage',r.get('app_dbg_map_stage',4))
complete(r)
assert r.seen and len(r.back)==1 and abs(r.back[0][1]+480)<1
assert r.qr==1 and len(r.grabs)==3
print('PASS station approach interrupted by new post, retrace to 11 and replan')
