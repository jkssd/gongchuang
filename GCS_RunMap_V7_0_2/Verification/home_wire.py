"""Provincial polling driver at the HAL boundary, including real screen formatting."""
from bench import *
class WireHome(Run):
    def __init__(self,q=2,d=2):
        super().__init__()
        self.ack={3:q,1:d}
        self.screen=[]
    def on(self,u,addr,size,n):
        a=u.reg_read(UC_ARM_REG_R0)
        def answer(v):
            u.reg_write(UC_ARM_REG_R0,v)
            u.reg_write(UC_ARM_REG_PC,u.reg_read(UC_ARM_REG_LR))
        if n=='BSP_SCREEN_SendCmd':
            self.screen.append(bytes(u.mem_read(a,48)).split(b'\x00')[0].decode())
            return answer(1)
        if n=='osDelay' and self.fn=='APP_NavTask' and a==200:return self.stop()
        super().on(u,addr,size,n)
    def start(self,expected,display=None):
        self.run('APP_PoseTask');self.run('APP_TowerTask')
        triggers=['039a02006b','019a01006b']
        if not expected:
            triggers += [triggers[i] for i,k in enumerate((3,1))
                         if self.ack[k]!=2 and not self.status.get(k,0)&12]
        assert [x for x in self.wire if x[2:4]=='9a']==triggers
        assert self.get('app_dbg_tower_home')==(1 if expected else 2),(self.ack,self.get('app_dbg_tower_home'),self.wire[:14])
        assert self.get('app_dbg_stage4_home_warning')==(0 if expected else 7)
        if display is not None:
            self.run('APP_NavTask')
            diag='/'.join('%02X'%self.status[k] if k in self.status else '--' for k in (3,1))
            assert 'page0.t0.txt="HOME FAIL S:'+diag+'"' in self.screen,self.screen
            assert 'page0.t1.txt="WARN:7 '+display+'"' in self.screen,self.screen
        assert self.queries==([] if expected else [3,1]*2)
        before=self.wire[:]
        self.run('APP_TowerTask')
        assert self.queries==([] if expected else [3,1]*2)
        assert before==self.wire and self.get('app_dbg_tower_home')==(1 if expected else 2)
        print('GO' if expected else 'HOLD',self.ack,self.screen[-1:])
if __name__=='__main__':
    WireHome().start(True)
    for status in ({1:3},{3:3,1:3},{3:7,1:3}):
        r=WireHome(None,2);r.status=status;r.start(False,'Q:-- D:02')
    WireHome(bytes.fromhex('01f3026b019a026b039a026b')).start(True)
    WireHome(0xe2,2).start(False,'Q:E2 D:02')
    WireHome(2,0xee).start(False,'Q:02 D:EE')
    WireHome(None,2).start(False,'Q:-- D:02')
    WireHome(None,0xe2).start(False,'Q:-- D:E2')
    WireHome(0x9f,0x12).start(False,'Q:9F D:12')
    WireHome(2,-1).start(False,'Q:02 D:--')
    for pkt in ('019a026b','039a026a','03f3026b','039a02'):
        WireHome(bytes.fromhex(pkt)).start(False,'Q:-- D:02')
    print('PASS USART3 polling, stale, missing and malformed replies, latched home, screen.')
