"""Simulated pose bias at launch; measured heading and wheel scale are separate."""
from test_plan import Trial,Run,call,complete,clearance
from v6_drive import docking

class Startup(Trial):
    def __init__(self,yaw,scale=1.,tau=15,jitter=0,key="runmap"):
        super().__init__(tau,key,(3,7))
        self.h+=yaw
        self.scale=scale
        self.jitter=jitter
        self.sampled=False
        self.origin=self.x,self.y
    def pos(self,x,y,h):
        if self.t0 and self.get('app_dbg_map_running',4):
            X,Y=self.origin
            x=X+(x-X)*self.scale
            y=Y+(y-Y)*self.scale
        super().pos(x,y,h)
    def on(self,u,addr,size,n):
        if n=='ops_pose_fresh' and not self.go and self.get('app_dbg_map_running',4):
            self.pos(self.x,self.y,self.h)
        if n=='yaw_rate_cached' and self.go and self.jitter and not self.sampled:
            self.pos(self.x+self.jitter,self.y,self.h)
            self.sampled=True
        return super().on(u,addr,size,n)

if __name__=='__main__':
    r=Run()
    call(r,'v7_fixture')
    assert call(r,'v7_clear',(1,0),(1035.,1042.5,1035.,875.))
    assert not call(r,'v7_clear',(1,1),(1035.,1042.5,1035.,1042.5))
    assert call(r,'v7_clear',(1,1),(960.,875.,960.,875.))
    assert not call(r,'v7_clear',(1,0),(1035.,-500.,1035.,-500.))
    assert not call(r,'v7_live_clear',(1,1),(1035.,1042.5,1035.,1042.5,4.))
    for x,y in [(1040,0),(-1040,0),(0,1030),(0,-1030)]:
        assert not call(r,'v7_clear',(1,0),(x,y,x,y))
    for angle,scale,jitter in [(2,1.,0),(-1.8,1.,0),(.7,1.,0),(0,.995,0),(-1.2,1.005,0),(0,1.,.2)]:
        r=Startup(angle,scale,jitter=jitter).simulate()
        a,b=map(min,zip(*(clearance(x,y,h) for _,x,y,h in r.path)))
        outside=min((clearance(x,y,h)[1] for _,x,y,h in r.path if not docking(x,y)),default=-1)
        print('yaw',angle,'jitter',jitter,'non-dock edge',round(outside,2),'wheel scale',scale,'stage',r.get('app_dbg_map_stage',4),
              'reason',r.get('v701_last_error',4),'detail',r.get('v7_leg_detail',4),
              'trims',r.get('v7_yaw_corrections',4),'min wall/edge',round(a,2),round(b,2),flush=True)
        complete(r)
        assert a>0 and b>0 and outside>=25
        if jitter:assert r.sampled and not r.get('v613_recovery_count',4)
        if angle:assert r.get('v7_yaw_corrections',4)>0
    print('PASS field limit, 03+07 startup trim, simulated wheel scale')
    for angle,scale,jitter in [(2,1.,0),(-2,1.,0),(0,.995,0),(0,1.005,0)]:
        r=Startup(angle,scale,jitter=jitter,key='runmap_point').simulate()
        print('OPS point yaw',angle,'wheel scale',scale,'stage',r.get('app_dbg_map_stage',4),
              'reason',r.get('v701_last_error',4),'home offset flag',r.get('v701_home_offset'),
              'last xyz',r.path[-1],flush=True)
        complete(r)
        assert all(max(abs(x),abs(y))<=1175 for _,x,y,h in r.path)
    print('PASS OPS point startup yaw and simulated wheel scale')
