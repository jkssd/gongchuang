# Run the linked ARM navigation controllers against a synthetic holonomic chassis.
from bench import *
from checks import answer
from regress import complete
import csv
class Drive(Run):
    def __init__(self,tau=0,key='runmap_route'):
        super().__init__(key)
        self.tau=tau
        self.x,self.y,self.h=1035.,1042.5,90.
        self.vel=self.cmdv=(0.,0.,0.)
        self.path=[];self.moving=set();self.spinning=set()
        for n in ['yaw_rel','yaw_rate_cached','car_vel_out.constprop.0']:
            loc=self.s[n]&~1
            self.u.hook_add(UC_HOOK_CODE,self.on,n,begin=loc,end=loc)
    def on(self,u,addr,size,n):
        if n=='qi_dian':self.put('yaw_ready',1)
        if n in ('goto_xy_ops','turn_to_head'):
            self.nav.append(n)
            return
        if n=='yaw_rel':
            u.reg_write(UC_ARM_REG_S0,u32(self.h-90))
            return answer(u)
        if n=='yaw_rate_cached':
            u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<f',self.vel[2]))
            return answer(u)
        if n in ('car_vel_out.constprop.0','base_control'):
            self.cmdv=tuple(flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3))
            if self.get('v61_transit'):
                f,l,w=self.cmdv
                i=self.get('app_dbg_map_idx',4)
                if f or l:self.moving.add(i)
                if w and not (f or l):self.spinning.add(i)
                if w and (f or l):
                    assert self.get('v7_drive_axis',4) in (1,2,4) and abs(w)<=.451
                if self.get('v7_drive_axis',4) in (1,2,4):
                    limit=(100 if self.get('v6_slow_route') else 260)*251.327408/60
                    assert abs(f)+abs(l)+176.7*abs(w)<=limit+.1,(i,self.cmdv,limit)
            return answer(u)
        if n=='Motor_Stop':self.cmdv=(0.,0.,0.)
        if n in ('base_pose_delay','osDelay') and self.t0 and self.get('app_dbg_map_running',4):
            ms=u.reg_read(UC_ARM_REG_R0)
            while ms>0:
                dt=min(5,ms);ms-=dt
                k=1-math.exp(-dt/self.tau) if self.tau else 1.
                self.vel=tuple(a+k*(b-a) for a,b in zip(self.vel,self.cmdv))
                f,l,w=self.vel
                a=math.radians(self.h)+w*dt/2000
                self.x+=(f*math.cos(a)-l*math.sin(a))*dt/1000
                self.y+=(f*math.sin(a)+l*math.cos(a))*dt/1000
                self.h+=math.degrees(w)*dt/1000
                self.pos(self.x,self.y,self.h)
                self.path.append((self.get('app_dbg_map_idx',4),self.x,self.y,self.h))
        return super().on(u,addr,size,n)
import json
from pathlib import Path
field=json.loads(Path(__file__).with_name('field.json').read_text(encoding='utf8'))
def docking(x,y):
    return ((abs(x-1035)<=8 and y>=863) or (abs(y-875)<=12 and 952<=x<=1043))

def clearance(x,y,h,length=305,width=280):
    # Signed separating-axis margins; non-positive implies contact or overlap.
    a=math.radians(h);c,s=math.cos(a),math.sin(a)
    f,l=length/2,width/2
    ex,ey=f*abs(c)+l*abs(s),f*abs(s)+l*abs(c)
    margins=[]
    for x0,y0,x1,y1,name in field['blocks']:
        dx,dy=x-(x0+x1)/2,y-(y0+y1)/2
        hx,hy=(x1-x0)/2,(y1-y0)/2
        margins.append(max(abs(dx)-hx-ex,abs(dy)-hy-ey,
                abs(dx*c+dy*s)-f-hx*abs(c)-hy*abs(s),
                abs(dy*c-dx*s)-l-hx*abs(s)-hy*abs(c)))
    return min(margins),min(1200-abs(x)-ex,1200-abs(y)-ey)
