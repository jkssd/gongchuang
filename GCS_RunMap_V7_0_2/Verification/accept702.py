"""Pure host tests against the rebuilt V7.0.2 ARM image. No I/O."""
from checks import Joint,answer
from bench import *
from pathlib import Path
import ast,time
from test_plan import call,inputs,goals,rows
from home_wire import WireHome

class Home(WireHome):
    def __init__(self,case):
        super().__init__(None,2)
        self.case=case
        self.status={1:3,3:3}
        if case=='busy':self.status[3]=7
    def on(self,u,addr,size,n):
        a=u.reg_read(UC_ARM_REG_R0)
        if n=='osThreadExit' and self.fn=='APP_TowerTask': return self.stop()
        if n=='HAL_UART_Transmit' and self.case=='retry' and '039a02006b' in self.wire:
            self.ack[3]=2
        if n=='TTL_EmmV5_Query':
            b=u.reg_read(UC_ARM_REG_R1)
            assert b in (0x3a,0x3b)
            u.mem_write(u.reg_read(UC_ARM_REG_R2),bytes([a,b,self.status[a] if b==59 else 3,107]))
            return answer(u,int(self.case!='silent'))
        if n=='TTL_read_pos': return answer(u,5000 if self.case=='offset' else 0)
        return super().on(u,addr,size,n)

class Align(Joint):
    def __init__(self,cmd):
        super().__init__('test4',22,-16,0)
        self.hint=cmd
        self.read_during_move=0
        self.ref=0
        self.motion=False
        self.good_from=None
    def on(self,u,addr,size,n):
        if n=='Motor_Stop': self.motion=False
        if n=='base_control':
            self.motion=True
            assert self.good_from is not None and self.ms-self.good_from>=70
            assert self.get('claw_bus_dbg_last_position',2)==80
        if n=='BSP_VISION_PnPBegin':self.ref+=1
        if n=='BSP_VISION_PnPRead':
            if self.ms-self.start<260:
                if self.ms-self.last<25:return answer(u,0)
                self.last=self.ms
                self.frame+=1
                u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,0,0x5334,0,0,self.hint,0,0,self.frame%256,12,0))
                return answer(u)
            if self.good_from is None:self.good_from=self.ms
            if self.motion and self.ms-self.start>350:self.read_during_move+=1
        if n=='APP_StationaryTransfer_RunFixed':
            assert self.ref==1 and self.read_during_move>0
            assert math.hypot(self.x-self.xerr,self.y-self.yerr)<1.42
            assert 's4_search_moves' not in self.s
            self.out=self.ms-self.start
            return self.stop()
        return super().on(u,addr,size,n)

class MissingR2(Run):
    """Feed the actual failed observation format. No R2 mask, hint only."""
    def __init__(self,hint,phase=4):
        super().__init__('runmap_point')
        self.hint=hint
        self.phase=phase
        self.previous=-1000
        self.started=False
        self.moves=[]
    def on(self,u,addr,size,n):
        if self.get('app_dbg_map_phase',4)==self.phase:
            if n=='S4_Calibrate':
                self.pos(-.02581,-822.90881,-.06362) if self.phase==4 else self.pos(-820.,48.,270.)
                self.started=True
            if self.started and n=='BSP_VISION_PnPRead':
                if self.ms-self.previous<40:return answer(u,0)
                self.previous=self.ms
                self.frame+=1
                u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,0,0x5334,0,0,self.hint,0,0,self.frame%256,30,0))
                return answer(u)
            if self.started and n=='base_control':
                f,l,w=[flt(u.reg_read(UC_ARM_REG_S0+i)) for i in range(3)]
                self.moves.append((self.ms,f,l,w))
                x,y,h=[flt(self.get(q,4)) for q in ('ops_x','ops_y','ops_jiao')]
                self.pos(x+.01*(math.cos(h)*f-math.sin(h)*l),y+.01*(math.sin(h)*f+math.cos(h)*l),math.degrees(h+.01*w))
                return answer(u)
        return super().on(u,addr,size,n)

def camera():
    import numpy as np
    src=(Path(__file__).resolve().parents[1]/'MaixVision/main.py').read_text(encoding='utf8')
    compile(src,'main.py','exec')
    methods=['_s4p_packet','stage4_reply','_s4p_line']
    env=dict(_s4p_CMD=0x12,pytime=time,math=math,_uart=None,_arm_relative=lambda *a:None)
    for node in ast.parse(src).body:
        if isinstance(node,ast.FunctionDef) and node.name in methods:
            exec(ast.get_source_segment(src,node),env)
    class Uart:
        def write(self,b):self.data=b
    uart=env['_uart']=Uart()
    for xs in ([],[450],[80],[280,440],[180,340],[160,480],[160,320,480]):
        boxes=[dict(s4_ring=True,cx=x,w=100,label='circle2') for x in xs]
        line=env['_s4p_line']([(np.array([x,230]),50) for x in xs])
        for valid in (False,True):
            obs={2:((1.,2.),0.,0)} if valid else {}
            env['stage4_reply'](obs,2,5,time.monotonic(),line,boxes)
            d=uart.data
            assert len(d)==20 and sum(d[1:-2])%256==d[-2] and d[4]==(2 if valid else 0)
            assert d[14:18]==bytes(4) and (not valid or d[10:14]==bytes([0,10,0,20]))
    print('PASS R2 packet independent of side-edge visibility, no search command')

if __name__=='__main__':
    camera()
    for case in ['retry','lost','busy','offset','silent']:
        r=Home(case)
        r.run('APP_PoseTask');r.run('APP_TowerTask')
        print('home',case,r.wire,r.get('app_dbg_tower_home'),r.ms)
        assert r.wire.count('039a02006b')==(1 if case=='busy' else 2)
        assert r.wire.count('019a01006b')==1
        assert r.get('app_dbg_tower_home')==(1 if case in ['retry','lost'] else 2)
    for cmd in [1,2,3]:
        r=Align(cmd).simulate()
        assert r.out and r.controls
        print('PASS no motion from initial hint, continuous vision after R2',cmd,r.out)
    for phase in (4,5):
        for cmd in (1,2,3):
            r=MissingR2(cmd,phase).simulate()
            assert r.started and not r.moves and r.attempts[phase]==3
            assert r.get('app_dbg_map_stage',4)==105 and r.get('app_dbg_stage4_fault')==22
            assert len(r.batches)==phase-4 and not r.get('app_stage4_chassis_parked')
            print('PASS no valid R2, stationary incl. retries, no release',phase,cmd)
    r=Run('runmap',failure='reacquire4').simulate()
    assert r.get('app_dbg_map_stage',4)==9 and r.attempts[4]==2
    assert len(r.grabs)==3 and len(r.batches)==2
    print('PASS transient camera outage does not replay jobs')

    class Update(Run):
        def on(self,u,addr,size,n):
            if n=='goto_xy_ops' and self.get('app_dbg_map_phase')==4 and not self.injected:
                self.injected=1
                inputs(self,(15,11))
                return answer(u,0)
            return super().on(u,addr,size,n)
    r=Update()
    inputs(r,(11,17))
    r.simulate()
    print('changed',r.injected,r.get('app_dbg_map_stage',4),r.get('v7_plans',4),r.qr,len(r.grabs),len(r.batches))
    assert r.injected and r.get('app_dbg_map_stage',4)==9 and r.get('v7_plans',4)>5
    assert len(r.grabs)==3 and len(r.batches)==2 and r.qr==1
