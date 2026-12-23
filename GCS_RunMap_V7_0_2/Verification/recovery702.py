"""Late obstacle tests on the real ARM planner and simulated drive."""
from test_plan import docking,Trial,call,inputs,Run,complete,clearance,posts
import math,struct

def low_level():
    r=Run()
    inputs(r,(-1,-1))
    def report(z,x=0,y=0):return call(r,'v7_report_post',(z,),(x,y))
    for z in [0,2,4,6,8,10,14,16,18,22]:assert report(z)==0
    assert report(-1,math.nan,1)==0xffffffff and report(25)==0xffffffff
    assert report(-1,960,480)==1 and report(3)==0 and report(12)==1
    assert call(r,'v7_changed')
    call(r,'v7_fixture')
    assert not call(r,'v7_changed')
    assert posts(r)==[(960.,480.),(0.,0.)]
    def back(y=707):return call(r,'v7_prepare_escape',(),(960.,y,90.))
    assert back()==0xffffffff
    call(r,'v7_trace_begin',(1,),(960.,967.,960.,0.))
    assert back()==1
    assert struct.unpack('<ff',r.u.mem_read(r.s['v7_return_point'],8))==(960.,875.)
    assert not call(r,'v7_clear',(1,0),(960.,707.,960.,875.))
    assert call(r,'v7_escape_clear',(1,),(960.,707.,960.,875.,0.))
    assert not call(r,'v7_escape_clear',(1,),(960.,707.,960.,600.,0.))
    assert not call(r,'v7_escape_clear',(1,),(960.,700.,960.,875.,0.))
    assert back(650)==0xffffffff # physical post envelope intersects
    # A merged horizontal crossing must not jump over a blocked predecessor.
    assert report(15)==1
    call(r,'v7_fixture')
    call(r,'v7_trace_begin',(2,),(960.,875.,-820.,875.))
    assert call(r,'v7_prepare_escape',(),(-252.,875.,180.))==1
    assert struct.unpack('<ff',r.u.mem_read(r.s['v7_return_point'],8))==(0.,875.)
    assert report(5)==1
    assert not call(r,'v7_escape_clear',(2,),(-252.,875.,0.,875.,0.))
    call(r,'v7_fixture')
    assert report(13)==1
    call(r,'v7_fixture')
    call(r,'v7_trace_begin',(1,),(0.,875.,0.,-820.))
    assert call(r,'v7_prepare_escape',(),(0.,228.,90.))==0xffffffff
    print('PASS immutable posts, live escape guard, merged leg, blocked predecessor and clearance rejects',flush=True)

class Blind(Trial):
    def __init__(self,case,tau=15,key='runmap'):
        super().__init__(tau,key,(-1,-1))
        self.case=case
        self.seen=None
        self.back=[]
        self.speed=[]
        self.interrupt=False
    def publish(self,points):
        # Emulate single-producer publish from a sensor task. The API itself
        # is tested above; avoid recursively invoking Unicorn in an IRQ hook.
        i=self.get('published',4)
        for x,y in points:
            self.u.mem_write(self.s['reports']+8*i,struct.pack('<ff',x,y))
            i+=1
        self.put('published',i,4)
    def on(self,u,addr,size,n):
        active=self.get('v7_escaping',4)
        if n=='goto_xy_ops' and active:
            self.back.append((self.x,self.y,struct.unpack('<ff',u.mem_read(self.s['v7_return_point'],8))))
        if n=='yaw_rate_cached' and self.get('app_dbg_map_phase',4)==2:
            case=self.case
            detect=self.x<980 and self.y<{'early':835,'late':718,'contact':665}.get(case,718)
            if case=='bay':detect=self.x>1000 and self.get("v7_bay_shift",4) and self.x<1020
            if self.seen is None and detect:
                self.seen=(self.x,self.y,len(self.path))
                self.publish([(0,0),(960,480)] if case!='trapped' else [(480,875),(960,480)])
            if active and case=='second' and self.y>755 and not self.interrupt:
                self.interrupt=True
                self.publish([(-480,0)])
        result=super().on(u,addr,size,n)
        if n=='car_vel_out.constprop.0' and active:self.speed.append(self.cmdv[0])
        return result
def test(case,tau=15,key='runmap'):
    r=Blind(case,tau,key).simulate()
    stage=r.get('app_dbg_map_stage',4)
    print(case,tau,key,'stage',stage,'trigger',r.seen,'retrace',r.back,'plans',r.get('v7_plans',4),flush=True)
    assert r.seen and not r.get('v7_escaping',4)
    if case in ('trapped','contact'):
        assert stage==118 and not r.qr and not r.grabs and not any(r.cmdv)
        if case=='contact':assert not r.back
        if case=='trapped':assert len(r.back)==1 and r.y>850
        return
    complete(r)
    if case=='second':
        assert r.interrupt and r.back and len(posts(r))==3
    else:assert r.get('v7_escape_count',4)==len(r.back)==int(case=='late')
    if case=='late':
        assert r.back[0][1]<720 and abs(r.back[0][2][1]-875)<3
        assert r.speed and min(r.speed)>=0 and max(r.speed)<=140.1
    if key=='runmap':
        assert r.qr==1 and len(r.grabs)==3 and [p for p,_,_ in r.batches]==[4,5]
    assert any(x<-800 and y>850 for _,x,y,h in r.path)
    assert any(x<-800 and y<-800 for _,x,y,h in r.path)
    assert any(x>930 and y<-800 for _,x,y,h in r.path)
    exited=False
    ps=posts(r)
    for _,x,y,h in r.path[r.seen[2]:]:
        if y>800 and (case!='late' or r.back):exited=True
        if exited:assert not (x>=720 and 240<=y<720)
        assert min(clearance(x,y,h))>0 and (docking(x,y) or clearance(x,y,h)[1]>=25)
        a=math.radians(h);c,s=math.cos(a),math.sin(a)
        for X,Y in ps:
            assert math.hypot(max(0,abs((X-x)*c+(Y-y)*s)-152.5),max(0,abs((Y-y)*c-(X-x)*s)-140))>40
    assert exited
class Side(Blind):
    def __init__(self):
        super().__init__('side')
    def on(self,u,addr,size,n):
        if self.seen is None and n=='yaw_rate_cached' and self.get('app_dbg_map_phase',4)==3 and self.x<718:
            self.seen=(self.x,self.y)
            self.publish([(480.,875.)])
        return Trial.on(self,u,addr,size,n)

if __name__=='__main__':
    low_level()
    for case in ['contact','second','trapped','early','bay','late']:test(case)
    test('late',30)
    test('late',15,'runmap_route')
    r=Side().simulate()
    complete(r)
    assert r.get('v7_escape_count',4)==r.qr==1
    print('PASS X axis return after QR',r.seen)
    print('PASS late and ahead obstacles, safe stop and no replay')
