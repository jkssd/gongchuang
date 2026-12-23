from bench import *
from regress import complete
from build import root, OUT
import re
class TestClaw(Run):
    restore_as=None
    def on(self,u,addr,size,n):
        if n=='claw_bus_last_target' and self.restore_as is not None:
            # Test an alternate last command without introducing a servo reply.
            self.put('claw_bus_dbg_last_position', self.restore_as,2)
        return super().on(u,addr,size,n)
def until_transfer(r):
    entry=next(i for i,a in enumerate(r.timeline) if a[1]=='APP_StationaryTransfer_RunFixed')
    return r.timeline[:entry+1]
def check(key,failure='',custom=None):
    r=TestClaw(key,failure)
    r.restore_as=custom
    r.simulate()
    complete(r)
    assert [(p,ms,cmd) for _,ph,p,ms,cmd in r.sent if ph==0]==[(450,100,'5555010701c2016400cf')]*2
    assert {cmd for _,ph,p,ms,cmd in r.sent if p==570}=={'55550107013a02640056'}
    expected=450 if custom is None else custom
    window=until_transfer(r)
    extra_tx = bool(failure)
    assert [n for t,n,p in window]==['claw_bus_last_target','TX','S4_Calibrate','BSP_VISION_PnPBegin']+((['TX'] if extra_tx else [])+['S4_Reacquire','BSP_VISION_PnPBegin'] if failure else [])+['TX','APP_StationaryTransfer_RunFixed'],window
    assert [p for t,n,p in window]==[expected]+[80]*(len(window)-3)+[expected,expected]
    assert window[2][0]-window[1][0]==100 and window[-1][0]-window[-2][0]==100
    assert [ph for t,ph,p,ms,cmd in r.sent if p==80]==([4]*(1+int(extra_tx))+[5]*(1+int(extra_tx)) if key=='runmap' else [int(key[-1])]*(1+int(extra_tx)))
    assert [cmd for t,ph,p,ms,cmd in r.sent if p==80]==['55550107015000640042']*(2+2*int(extra_tx) if key=='runmap' else 1+int(extra_tx))
    if custom is None:assert [cmd for t,ph,p,ms,cmd in r.sent if ph in (4,5) and p==450][0]=='5555010701c2016400cf'
    print('PASS',key,failure or 'normal',expected,'-> 80 ->',expected,'before first transfer, TX only')
for key in ('runmap','test4','test5'):
    for failure in ('','reacquire'):
        for custom in (None,655,0):check(key,failure,custom)
    for fault in ('enter','restore','enter-once','restore-once'):
        r=TestClaw(key);r.tx_fault=fault;r.simulate()
        if fault.endswith('once'):
            complete(r)
            assert r.injected==1
        else:
            assert r.injected==6 and not r.batches
            assert r.get('app_dbg_stage4_fault')==11 and r.get('app_dbg_map_stage',4)==105 and not r.get('app_grab_vision_owned')
            assert r.calls['S4_Calibrate']==int(fault=='restore')
            assert r.get('claw_bus_dbg_last_position',2)==(450 if fault=='enter' else 80)
        print('PASS',key,fault,'local TX retry or controlled stop')
for key in ('test2','test3'):
    r=Run(key).simulate()
    complete(r)
    assert 80 not in [p for t,ph,p,ms,cmd in r.sent] and not r.calls['claw_bus_last_target']
for key in ('runmap','test2','test3','test4','test5'):
    r=Run(key)
    assert not {'bus_servo_read_pos','bus_servo_read_angle','hdma_usart6_rx'} & r.s.keys()
    assert 'hdma_usart6_tx' in r.s
    u=r.u;r.fn='init'
    u.reg_write(UC_ARM_REG_SP,0x2001fff0)
    u.reg_write(UC_ARM_REG_LR,0x0807f001)
    u.emu_start(r.s['MX_USART6_UART_Init']|1,0x0807f000,count=10000)
    assert u.reg_read(UC_ARM_REG_PC)==0x0807f000 and r.calls['HAL_UART_Init']==1
print('PASS all five firmware images: USART6 TX only at 115200, no RX or servo read. No 80 command in tests 2/3.')

