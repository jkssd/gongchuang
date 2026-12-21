"""Simulate a busy motor bus. The guard interval is a stimulus, not a measured driver limit."""
from home_wire import WireHome
from bench import UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2
class BusyBus(WireHome):
    def __init__(self,guard):
        super().__init__()
        self.guard=guard
        self.tx=[]
    def on(self,u,addr,size,n):
        if n=='HAL_UART_Transmit' and u.reg_read(UC_ARM_REG_R0)==self.s['huart3']:
            packet=bytes(u.mem_read(u.reg_read(UC_ARM_REG_R1),u.reg_read(UC_ARM_REG_R2)))
            if self.tx and packet[1]==0x9a and self.ms-self.tx[-1][0]<self.guard:
                self.ack[packet[0]]=None
            self.tx.append((self.ms,packet.hex()))
        return super().on(u,addr,size,n)
if __name__=='__main__':
    for guard in [0,1,10,20,25]:
        r=BusyBus(guard)
        r.run('APP_PoseTask');r.run('APP_TowerTask')
        if not r.get('app_dbg_tower_ack'):r.run('APP_NavTask')
        print('Model busy window',guard,'ms',r.tx,r.screen)
        assert r.get('app_dbg_tower_home')==1 and r.get('app_dbg_tower_ack')==1
        assert r.wire==['03f3ab01006b','01f3ab01006b','039a02006b','019a01006b']
        if guard==25:assert all(b[0]-a[0]>=25 for a,b in zip(r.tx,r.tx[1:]))
    print('PASS no lost first trigger in synthetic busy-window tests.')
