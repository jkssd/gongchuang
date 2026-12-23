"""Read and execute the planning functions in the shipped STM32 ELF. No hardware I/O."""
from pathlib import Path
import json, math, struct, sys
from dataclasses import dataclass

ROOT = Path(__file__).resolve().parents[1]
sys.path.append(str(ROOT.parent/'tmp'/'s4test'))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_SP, UC_ARM_REG_LR,
    UC_ARM_REG_PC, UC_ARM_REG_S0, UC_ARM_REG_R0)

FIELD = json.loads((ROOT/'Verification/field.json').read_text(encoding='utf8'))
WALL = set(FIELD['zones']['permanent'])
WORK = {4:'启停 1',2:'扫码',14:'原料',10:'粗加工',22:'暂存',0:'启停 2'}
NAMES = ['出发','扫码','原料','粗加工','暂存','回库']
FREE = set(range(25))-WALL-WORK.keys()
@dataclass
class Step:
    phase:int
    zone:int
    x:float
    y:float
    yaw:float
    action:str
    distance:float
    job:bool=False
    via:tuple=()
    retreat:bool=False

class Engine:
    def __init__(self,point=True):
        self.point=point
        self.u=u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        u.mem_map(0x08000000,0x80000)
        u.mem_map(0x20000000,0x20000)
        image='V7_OPS_FirstBatch.elf' if point else 'V7_Zones_FirstBatch.elf'
        with (ROOT/'Firmware'/image).open('rb') as f:
            elf=ELFFile(f)
            self.s={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
            for s in elf.iter_sections():
                if s['sh_flags']&2 and s['sh_type']!='SHT_NOBITS':
                    u.mem_write(s['sh_addr'],s.data())
        self.cells={}
        self.points={}
        xs=self.read('Xs','5f')
        ys=self.read('Ys','5f')
        for j,y in enumerate(reversed(ys)):
            for i,x in enumerate(xs):
                z=self.call('v7_zone',0,x,y)
                self.cells[i,j]=z
                self.points[z]=x,y
        self.default=set(self.read('v7_zones','ii')) & FREE
        if len(self.points)!=25: raise ValueError('分区表不匹配')
        self.start=self.read('goal','ffi',48)
        self.ram=bytes(u.mem_read(0x20000000,0x20000))
        self.goals=[self.read('goal','ffi',i*12) for i in range(5)]
    def read(self,name,fmt,offset=0):
        return struct.unpack('<'+fmt,self.u.mem_read(self.s[name]+offset,struct.calcsize('<'+fmt)))
    def call(self,name,arg=0,*values):
        u=self.u
        u.reg_write(UC_ARM_REG_R0,arg)
        for i,v in enumerate(values):
            u.reg_write(UC_ARM_REG_S0+i,struct.unpack('<I',struct.pack('<f',v))[0])
        u.reg_write(UC_ARM_REG_SP,0x2001fff0)
        u.reg_write(UC_ARM_REG_LR,0x807f001)
        u.emu_start(self.s[name]|1,0x807f000,count=3000000)
        if u.reg_read(UC_ARM_REG_PC)!=0x807f000: raise RuntimeError('ARM 调用未返回')
        return u.reg_read(UC_ARM_REG_R0)
    def _suffix(self,prev,phase,repair=False):
        before=self.read('v7_len','I')[0]
        if not self.call('v7_repair' if repair else 'v7_append',phase,prev.x,prev.y,prev.yaw):
            return [],self.read('v7_plan_error','I')[0]
        count=self.read('v7_len','I')[0]
        if not before<count<=128: raise RuntimeError('固件路点数量异常')
        rows=[]
        for i in range(before,count):
            x,y,h,lead,drift,spin,job,p,axis=self.read('route','4f5B',24*i)
            if drift or p!=phase:raise RuntimeError('固件路点格式不匹配')
            dx,dy=x-prev.x,y-prev.y
            zone=self.call('v7_zone',0,x,y)
            if (dx and dy and axis!=4) or h%90:
                raise RuntimeError('路点含斜线')
            theta=math.radians(h)
            forward=dx*math.cos(theta)+dy*math.sin(theta)
            action='前进' if forward>=0 else '倒退'
            if spin:
                turn=(h-prev.yaw)%360
                action={90:'左转90°',180:'转向180°',270:'右转90°'}[turn]
            if axis==3:
                if phase not in (2,6) or prev.zone!=4 or zone!=4 or dy or abs(dx)>75:
                    raise RuntimeError('库内横移超出限制')
                action='库内左移' if dx<0 else '库内右移'
            via=()
            distance=math.hypot(dx,dy)
            if axis==4:
                if (not self.point or phase!=2 or i!=0 or prev.zone!=4 or zone!=4 or
                        not self.call('v7_launch_clear',int(h/90),prev.x,prev.y,x,y)):
                    raise RuntimeError('仅允许出库第一段在 04 内斜移')
                action='出库斜移'
            prev=Step(p,zone,x,y,h,action,distance,bool(job),via)
            rows.append(prev)
        return rows,0

    def crossed(self,a,b):
        """All crossed cell IDs including intermediate cells with no stop."""
        xy={v:k for k,v in self.cells.items()}
        x,y=xy[a.zone];X,Y=xy[b.zone]
        if x!=X and y!=Y: raise RuntimeError('跨格斜向运动')
        dx=(X>x)-(X<x);dy=(Y>y)-(Y<y)
        return [self.cells[x+i*dx,y+i*dy] for i in range(abs(x-X)+abs(y-Y)+1)]

    def _hit(self,a,b,zones,mode):
        # Simulate a new report on the first crossed grid boundary. The
        # chosen point is the stopped pose, not a model of sensor latency.
        if b.via:
            first=a
            for pt in (*b.via,(b.x,b.y)):
                dest=Step(b.phase,self.call('v7_zone',0,*pt),*pt,b.yaw,b.action,math.dist((first.x,first.y),pt))
                hit=self._hit(first,dest,zones,mode)
                if hit:return hit
                first=dest
            return
        self.trace=((a.x,a.y),(b.x,b.y))
        if not b.distance or (a.x!=b.x and a.y!=b.y):return
        ux,uy=(b.x-a.x)/b.distance,(b.y-a.y)/b.distance
        for edge in ([-720,-240,240,720] if ux+uy>0 else [720,240,-240,-720]):
            d=(edge-a.x)*ux+(edge-a.y)*uy
            if not 0<d<b.distance:continue
            z=self.call('v7_zone',0,a.x+ux*(d+.1),a.y+uy*(d+.1))
            if z not in zones:continue
            dist=max(0,d-100) if mode==1 else min(b.distance,d+12)
            x,y=a.x+ux*dist,a.y+uy*dist
            return Step(b.phase,self.call('v7_zone',0,x,y),x,y,b.yaw,f'发现{z:02}',dist)

    def plan(self,selected,mode=0):
        zones=sorted(set(selected))
        if not set(zones)<=FREE: raise ValueError('不能封锁工位或禁行格')
        self.u.mem_write(0x20000000,self.ram)
        self.event=''
        self.u.mem_write(self.s['v7_zones'],struct.pack('<ii',-1,-1))
        def publish():
            for z in zones:
                if self.call('v7_report_post',z,0.,0.)!=1:raise RuntimeError('动态输入异常')
            self.call('v7_fixture')
        if mode:self.call('v7_fixture')
        else:publish()
        x,y,h=self.start
        steps=[Step(1,4,x,y,h*90,'起点',0)]
        for phase in range(2,7):
            rows,err=self._suffix(steps[-1],phase)
            if mode and not self.event and not err:
                for j,b in enumerate(rows):
                    a=rows[j-1] if j else steps[-1]
                    stop=self._hit(a,b,zones,mode)
                    if not stop:continue
                    steps.extend(rows[:j])
                    for pt in b.via:
                        if pt==self.trace[1]:break
                        start=steps[-1]
                        steps.append(Step(phase,self.call('v7_zone',0,*pt),*pt,b.yaw,'连续通过',math.dist((start.x,start.y),pt)))
                    steps.append(stop)
                    self.event=f'{stop.action}  ·  停于 {stop.zone:02} 区'
                    self.call('v7_trace_begin',round(b.yaw/90)%4,*self.trace[0],*self.trace[1])
                    publish()
                    self.u.mem_write(self.s['v7_len'],bytes(4))
                    rows,err=self._suffix(stop,phase,True)
                    if err==2 and stop.zone in zones:
                        if self.call('v7_prepare_escape',0,stop.x,stop.y,stop.yaw)!=1:
                            return steps,'原路退出净空不足，保护停车'
                        x,y=self.read('v7_return_point','ff')
                        z=self.call('v7_zone',0,x,y)
                        theta=math.radians(b.yaw)
                        along=(x-stop.x)*math.cos(theta)+(y-stop.y)*math.sin(theta)
                        motion='前进' if along>0 else '倒退'
                        steps.append(Step(phase,z,x,y,b.yaw,f'{motion}回{z:02}',math.hypot(x-stop.x,y-stop.y),retreat=True))
                        self.event+=f'  →  {motion}回到 {z:02} 区'
                        rows,err=self._suffix(steps[-1],phase,True)
                    else:self.event+='  →  原地重算'
                    break
            if err:
                why={1:'输入无效',2:'起终点封锁',3:'通道不连通或转向空间不足',4:'无法接入车道',5:'路径段检查失败',6:'工位或回库净空不足'}
                return steps if self.event else [],f'{NAMES[phase-2]} → {NAMES[phase-1]}  ·  '+why.get(err,'规划失败')
            steps.extend(rows)
        if mode and not self.event:self.event='原路线未进入所选格，没有触发恢复'
        return steps,''
