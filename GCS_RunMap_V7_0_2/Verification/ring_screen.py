"""Replay ring status pages using the firmware display formatter."""
from v614 import *

class Screen(Pair):
    def on(self,u,addr,size,n):
        if self.fn=='APP_NavTask':
            if n=='BSP_SCREEN_SendCmd':
                self.lines.append(bytes(u.mem_read(u.reg_read(UC_ARM_REG_R0),48)).split(b'\0')[0])
                return answer(u)
            if n=='osDelay' and self.lines:return self.stop()
        return super().on(u,addr,size,n)

r=Screen('valid').simulate()
for ph,step,mask,expect in [(4,4,0,b'RETRY'),(4,5,1,b'XY REF'),(5,5,7,b'XY:-12,+7'),(5,5,3,b'LOCAL')]:
    r.put('app_dbg_map_running',1,4)
    r.put('app_dbg_map_stage',104 if step==4 else 108,4)
    r.put('app_dbg_map_phase',ph,4)
    r.put('app_dbg_stage4_step',step)
    r.put('app_dbg_stage4_fault',22 if step==4 else 0)
    r.put('app_stage4_chassis_parked',int(step==5))
    r.put('v614_fix_mask',mask)
    r.lines=[]
    r.run('APP_NavTask')
    print(r.lines[-2:])
    assert expect in r.lines[-1]
print('PASS ring status formatting.')
