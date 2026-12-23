from checks import *
class Raw(Encoder):
    def lift(self,fun,angle=None):
        u=self.u
        u.reg_write(UC_ARM_REG_SP,0x2001fff0);u.reg_write(UC_ARM_REG_LR,0x0807f001)
        if angle is not None:u.reg_write(UC_ARM_REG_S0,u32(angle))
        u.emu_start(self.s[fun]|1,0x0807f000,count=250000)
        assert u.reg_read(UC_ARM_REG_PC)==0x0807f000 and u.reg_read(UC_ARM_REG_R0)==1,fun
    def check(self):
        self.put('app_dbg_map_phase',3,4)
        self.fn='unit'
        self.lift('tower_grasp_pre_lower_begin',-140.)
        self.lift('tower_grasp_pre_lower_update',-650.)
        self.lift('tower_grasp_update_lower',-820.6)
        self.lift('tower_grasp_recover_to_top')
        self.lift('tower_grasp_drop_begin')
        self.lift('tower_grasp_recover_to_top')
        self.lift('tower_place_lower')
        self.lift('tower_grasp_recover_to_top')
        got=[(b,c,d,mag) for ph,st,b,c,d,mag in self.lift_pkts]
        assert got==[(1,320,200,140.),(1,320,200,580.),(1,380,200,820.6),(0,300,200,0.),(1,320,200,820.6),(0,300,200,0.),(1,320,200,510.),(0,300,200,0.)],got
        print('PASS S3 actual commands: prelower, update, final moving grasp, direct drop, tray, recover',got)
class BadR2(Run):
    def __init__(self,case):
        super().__init__('test4')
        self.case=case;self.why=None
    def on(self,u,addr,size,n):
        if n=='S4_Calibrate':
            self.pos(0,0,0)
            u.reg_write(UC_ARM_REG_S0,u32(0))
        if n=='S4_Reacquire':
            self.why=u.reg_read(UC_ARM_REG_R0)
            self.stop();return
        if n=='BSP_VISION_PnPRead':
            self.frame+=1
            x=0 if self.case=='empty' else 2200 if self.case=='range' else -410
            if self.case=='jump' and self.frame>=23:x=630
            mask=0 if self.case=='empty' else 2
            u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,x,0,0,0,0,0,mask,self.frame%256,10,3))
            if self.case=='loss' and self.frame>=23:return answer(u,0)
            return answer(u)
        if n=='base_control':return answer(u)
        return super().on(u,addr,size,n)
Raw().check()
for case,want in [('empty',22),('range',24),('jump',25),('loss',21),('stall',26)]:
    t=BadR2(case).simulate()
    assert t.why==want and not t.batches and not t.get('app_stage4_chassis_parked'),(case,t.why)
    print('PASS R2 anomaly:',case,'-> stopped before batch, recovery code',want)
from checks import Joint
import io,contextlib
ok=0
for period in (40,80,100):
 for offset in (0,150,270):
  for angle in (3,6,-6):
   with contextlib.redirect_stdout(io.StringIO()) as f:
    try:
     r=Joint("runmap",30,-14,angle,False,offset,period).simulate()
     result=tuple(round(i,3) for i in r.out)
     ok+=1
    except Exception as e:
     result='fail '+str(e)[:75]
   if type(result)==str: print(period,offset,angle,result)
print('passed',ok,'of 27');assert ok==27
