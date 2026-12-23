"""Run linked STM32 code with inputs only. No Python route generator."""
from v6_drive import *
from itertools import combinations
def call(r,name,args=(),floats=()):
    u=r.u
    for i,v in enumerate(args): u.reg_write(UC_ARM_REG_R0+i,int(v)&0xffffffff)
    for i,v in enumerate(floats):u.reg_write(UC_ARM_REG_S0+i,u32(v))
    u.reg_write(UC_ARM_REG_SP,0x2001fff0)
    u.reg_write(UC_ARM_REG_LR,0x807f001)
    u.emu_start(r.s[name]|1,0x807f000,count=(6000000 if name=='goto_xy_ops' else 2000000))
    assert u.reg_read(UC_ARM_REG_PC)==0x807f000,name
    return u.reg_read(UC_ARM_REG_R0)
def inputs(r,z):
    r.u.mem_write(r.s['v7_zones'],pack('<ii',*z))
def posts(r):
    return [struct.unpack('<ff',r.u.mem_read(r.s['v7_map']+8*i,8)) for i in range(struct.unpack('<I',r.u.mem_read(r.s['v7_map']+200,4))[0])]
import re
# RAW X is adjusted on the practice field. Compare the ELF to the current header.
cfg=(Path(__file__).resolve().parents[1]/'gcs/Application/Inc/v7_config.h').read_text('utf8')
raw_x=float(re.search(r'(?m)^#define\s+V7_RAW_X\s+\(?([-+\d.]+)',cfg)[1])
goals=[(1035,1042.5,90),(960,0,90),(raw_x,875,180),(10,-820,0),(-820,48,270),(1035,1042.5,90)]
def rows(r):
    return [struct.unpack('<4f5B3x',r.u.mem_read(r.s['route']+24*i,24)) for i in range(r.get('v7_len',4))]
def check(r,seq):
    x,y,h=goals[0]
    for X,Y,H,bend,drift,spin,job,phase,axis in rows(r):
        assert not drift and axis in (0,1,2,3,4)
        assert not bend
        if spin: assert x==X and y==Y and H!=h
        else:
            assert h==H and (x,y)!=(X,Y)
            if axis!=4:assert (x==X)!=(y==Y)
            assert H%90==0
            if axis==4:
                assert phase==2 and (x,y,h)==goals[0] and H==90
                assert X==960 and Y in (875,960) and call(r,'v7_launch_clear',(1,),(x,y,X,Y))
                assert min(min(clearance(x+(X-x)*k/8,y+(Y-y)*k/8,H)) for k in range(9))>0
            elif axis==3:
                assert phase in (2,6) and min(X,Y,x,y)>=720 and Y==y and H==90 and abs(X-x)<=75
            else:
                assert abs((X-x)*math.sin(math.radians(h))-(Y-y)*math.cos(math.radians(h)))<0.1
        if not spin and axis!=3:assert math.hypot(X-x,Y-y)>=40
        if job: assert (X,Y,H)==goals[phase-1]
        x,y,h=X,Y,H
    assert (x,y,h)==goals[seq-1]
def connected(a,b):
    # Independent reachability oracle on the 5x5 contest grid.
    required={0,2,4,10,14,22}
    wall={6,8,16,18}|({a,b}-required)
    def zone(i,j):return 5*i+(4-j if i%2 else j)
    seen={(0,4)}
    todo=list(seen)
    while todo:
        i,j=todo.pop()
        for x,y in ((i+1,j),(i-1,j),(i,j-1),(i,j+1)):
            if 0<=x<5 and 0<=y<5 and (x,y) not in seen and zone(x,y) not in wall:
                todo.append((x,y));seen.add((x,y))
    return required-{0} <= {zone(*q) for q in seen}

def pairs():
    r=Run()
    for k in range(25):
        b=k//5
        assert call(r,'v7_zone',(),((2-b)*480,((4-k%5 if b%2 else k%5)-2)*480))==k
    counts=Counter()
    for a,b in combinations(range(25),2):
        inputs(r,(a,b));call(r,'v7_fixture');r.put('v7_len',0,4)
        for phase in range(2,7):
            before=r.get('v7_len',4)
            if not call(r,'v7_append',(phase,),goals[phase-2]):
                assert before==r.get('v7_len',4)
                counts['blocked']+=1;break
            visited=r.get('v7_visited',4)
            assert not visited&r.get('v7_blocked',4)
            check(r,phase)
        else:
            assert connected(a,b),(a,b,'unsafe')
            counts['ok']+=1
            continue
        if connected(a,b):
            print('MISSED',a,b,phase,r.get('v7_plan_error',4),flush=True)
            counts['miss']+=1
        else:print('Disconnected',a,b,flush=True)
    print('ARM search across all 300 distinct zone pairs, including goal/permanent zones:',counts,flush=True)
    assert sum(counts.values())==300 and not counts['miss']
    inputs(r,(-1,-1));call(r,'v7_fixture')
    # Nearby column in adjacent cell can hit an edge despite disjoint cell IDs.
    assert call(r,'v7_clear',(1,0),(0.,0.,0.,480.))
    assert not call(r,'v7_clear',(1,1),(0.,480.,0.,480.))
    assert not call(r,'v7_clear',(1,0),(0.,0.,1.,480.))
    assert not call(r,'v7_clear',(0,0),(0.,0.,0.,1000.))
    r.u.mem_write(r.s['v7_map'],pack('<ff',0.,260.));r.u.mem_write(r.s['v7_map']+200,pack('<I',1))
    assert not call(r,'v7_clear',(1,0),(0.,0.,0.,100.))
    assert call(r,'v7_clear',(1,0),(0.,0.,0.,40.))
    print('PASS spin, projection, diagonal rejection, obstacle near zone boundary')
class Trial(Drive):
    def __init__(self,tau,key,z=None,inject=False):
        super().__init__(tau,key)
        if z is not None: inputs(self,z)
        self.inject=inject;self.dropped=False
        self.go=[]
    def on(self,u,addr,size,n):
        if n=='goto_xy_ops':
            X,Y,H=[flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3)]
            sx,sy=flt(self.get('ops_x',4)),flt(self.get('ops_y',4))
            if self.get('v7_drive_axis',4)==4:
                ph=self.get('app_dbg_map_phase',4)
                assert ph in (2,3,4,5,6) and H%90==0
            else:assert abs(sx-X)<.001 or abs(sy-Y)<.001
            if self.get('v7_bay_shift',4):
                assert min(self.x,self.y,X,Y)>=720 and self.get('app_dbg_map_phase',4) in (2,6)
                assert abs(sx-X)<=75.01 and abs(sy-Y)<.001
            assert abs(math.remainder(self.h-H,360))<1.
            self.go.append((X,Y,H))
        if n=='car_vel_out.constprop.0' and self.get('v61_transit'):
            f,l,w=[flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3)]
            axis=self.get('v7_drive_axis',4)
            if l and axis in (1,2,4):
                assert abs(w)<=.451
                if abs(l)>.35*abs(f)+1:
                    assert axis==4 and math.hypot(f,l)<=140.1
                    assert abs(self.y)>790 or abs(self.x)>790
                assert min(clearance(self.x,self.y,self.h))>0
            elif l:
                assert self.get('v7_bay_shift',4) and self.get('app_dbg_map_phase',4) in (2,6)
                assert min(self.x,self.y)>=720 and not f and not w and abs(l)<=80.01
        if n=='yaw_rate_cached' and self.inject and self.get('app_dbg_map_phase',4)==4 and not self.dropped and any(self.cmdv):
            self.dropped=True
            return answer(u,0)
        return super().on(u,addr,size,n)
def drive(z,tau,key='runmap',inject=False):
    r=Trial(tau,key,z,inject).simulate()
    print(key,z,tau,'W',r.get('app_dbg_map_idx',4),'stage',r.get('app_dbg_map_stage',4),r.path[-1] if r.path else None,flush=True)
    complete(r)
    assert r.get('v7_plans',4)==5 and r.dropped==inject
    if inject:assert r.get('v613_recovery_count',4)==1
    if key=='runmap':assert len(r.grabs)==3 and [p for p,_,_ in r.batches]==[4,5] and r.qr==1
    else:assert not r.grabs and not r.batches and not r.qr
    ps=posts(r)
    def margin(x,y,h):
        a=math.radians(h);c,s=math.cos(a),math.sin(a)
        return min((math.hypot(max(0,abs((u-x)*c+(v-y)*s)-152.5),max(0,abs((v-y)*c-(u-x)*s)-140))-25 for u,v in ps),default=9999)
    mins=[min(v) for v in zip(*[(*clearance(x,y,h),margin(x,y,h)) for _,x,y,h in r.path])]
    print('min island / field / post mm',*(round(m,2) for m in mins),flush=True)
    moving=min(clearance(x,y,h)[1] for _,x,y,h in r.path if not docking(x,y))
    print('field outside dock',round(moving,2),flush=True)
    assert min(mins)>0 and moving>=25 and mins[2]>15
    return r
if __name__=='__main__':
    pairs()
    for z in [(3,5)]:
        r=Run();inputs(r,z);r.simulate()
        assert not r.nav and not r.grabs and r.get('app_dbg_map_stage',4)==117
    for z in [(-1,-1),(11,17),(12,3),(12,7),(13,21),(3,7)]:drive(z,15)
    for tau in (0,15,30):
        for k in ['runmap','runmap_route']:drive(None,tau,k)
    drive(None,15,inject=True)
    print('PASS planner, full batch and bounded navigation retry')
