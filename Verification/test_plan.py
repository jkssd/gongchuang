"""Run linked STM32 code with inputs only. No Python route generator."""
from v6_drive import *
from itertools import combinations
def call(r,name,args=(),floats=()):
    u=r.u
    for i,v in enumerate(args): u.reg_write(UC_ARM_REG_R0+i,int(v)&0xffffffff)
    for i,v in enumerate(floats):u.reg_write(UC_ARM_REG_S0+i,u32(v))
    u.reg_write(UC_ARM_REG_SP,0x2001fff0)
    u.reg_write(UC_ARM_REG_LR,0x807f001)
    u.emu_start(r.s[name]|1,0x807f000,count=2000000)
    assert u.reg_read(UC_ARM_REG_PC)==0x807f000,name
    return u.reg_read(UC_ARM_REG_R0)
def inputs(r,z):
    r.u.mem_write(r.s['v7_zones'],pack('<ii',*z))
def posts(r):
    return [struct.unpack('<ff',r.u.mem_read(r.s['v7_map']+8*i,8)) for i in range(struct.unpack('<I',r.u.mem_read(r.s['v7_map']+200,4))[0])]
goals=[(1035,1042.5,90),(960,0,90),(124,925,180),(10,-790,0),(-810,48,270),(1035,1042.5,90)]
def rows(r):
    return [struct.unpack('<4f5B3x',r.u.mem_read(r.s['route']+24*i,24)) for i in range(r.get('v7_len',4))]
def check(r,seq):
    x,y,h=goals[0]
    for X,Y,H,bend,drift,spin,job,phase,axis in rows(r):
        assert not bend and not drift and axis in (0,1,2)
        assert (x==X and y==Y and H!=h) if spin else ((x==X)!=(y==Y) and h==H)
        if X-x>300: assert h==0
        if job: assert (X,Y,H)==goals[phase-1]
        x,y,h=X,Y,H
    assert (x,y,h)==goals[seq-1]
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
        else:counts['ok']+=1
    print('ARM search across all 300 distinct zone pairs, including goal/permanent zones:',counts,flush=True)
    assert sum(counts.values())==300 and counts['ok']>90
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
            assert abs(self.x-X)<.001 or abs(self.y-Y)<.001,(self.x,self.y,X,Y)
            assert abs(math.remainder(self.h-H,360))<1.
            self.go.append((X,Y,H))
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
    assert min(mins)>0 and mins[2]>15
    return r
if __name__=='__main__':
    pairs()
    for z in [(4,-1),(2,7),(3,5)]:
        r=Run();inputs(r,z);r.simulate()
        assert not r.nav and not r.grabs and r.get('app_dbg_map_stage',4)==117
    for z in [(-1,-1),(11,17),(12,7),(13,21)]:drive(z,15)
    for tau in (0,15,30):
        for k in ['runmap','runmap_route']:drive(None,tau,k)
    drive(None,15,inject=True)
    print('PASS planner, full batch and bounded navigation retry')
