"""Replay the actual NavTask, intercept screen commands only. No COM I/O."""
from bench import Run, UC_ARM_REG_R0
from checks import answer

class Panel(Run):
    def show(self):
        self.frames=[]
        self.ops=1
        self.put('app_dbg_tower_home',1)
        for k,v in [('app_dbg_map_running',1),('app_dbg_map_stage',4),
                    ('app_dbg_map_phase',2),('app_dbg_map_idx',3)]:
            self.put(k,v,4)
        self.pos(1035,1042.5,90)
        self.run('APP_NavTask')
    def on(self,u,addr,size,n):
        a=u.reg_read(UC_ARM_REG_R0)
        if n=='BSP_SCREEN_SendCmd':
            cmd=bytes(u.mem_read(a,48)).split(b'\0')[0].decode('ascii')
            if '.txt=' in cmd:self.frames.append(cmd)
            return answer(u,1)
        if n=='osDelay' and self.frames:
            i=getattr(self,'i',0)
            if i<6:assert a==80,a
            self.i=i+1
            if i==0:self.pos(-819.7,47.6,270)
            elif i==1:pass  # Unchanged coordinates must not be transmitted twice.
            elif i==2:self.ops=0
            elif i==3:
                self.ops=1
                self.put('v7_escaping',1,4)
                self.pos(960,708,90)
            elif i==4:
                self.put('v7_escaping',0,4)
                self.put('v613_retry',1)
                self.put('v613_last_reason',6)
            elif i==5:
                self.put('v613_retry',0)
                self.put('v7_returning',1)
                self.put('app_dbg_map_phase',4,4)
                self.pos(-3,-890,4.2)
            elif i==6:self.ops=0
            elif i==7:
                self.put('v7_returning',0)
                self.put('app_dbg_map_stage',118,4)
                self.put('app_dbg_map_fail',1,4)
                self.put('v701_last_error',6,4)
                self.put('v7_leg_detail',5,4)
            else:return self.stop()
        return super().on(u,addr,size,n)
for key in ('runmap_point','runmap_point_route','runmap','runmap_route'):
    p=Panel(key)
    p.show()
    values=[s.split('"')[1] for s in p.frames]
    print(key,values)
    assert values[:4]==['P2 W3 mm','X1035 Y1043','X-820 Y48','OPS STALE']
    assert values[4].startswith('BACK Z') and values[5:]==['X960 Y708','RETRY1 R6','RETURN P4','X-3 Y-890','OPS STALE','STOP P4','E118 R6 D5']
print('PASS live OPS, signs and rounding, duplicate suppression, stale, retrace, retry and fault priority')
