"""Test an isolated RPM configuration against the actual ARM code, never flashed."""
from build import *
from bench import *
from checks import answer
from regress import complete
class Velocities(Run):
    def __init__(self):
        super().__init__('runmap_speeds')
        self.rpm=[]
        for n in ('TTL_read_arrived','TTL_EmmV5_QueryPosition','TTL_Emm_V5_Pos_Control_Angle'):
            a=self.s[n]&~1
            self.u.hook_add(UC_HOOK_CODE,self.on,n,begin=a,end=a)
    def on(self,u,addr,size,n):
        ph=self.get('app_dbg_map_phase')
        step=self.get('app_dbg_transfer_step')
        a,b,c,d=[u.reg_read(UC_ARM_REG_R0+i) for i in range(4)]
        if n in ('tower_lift_move_monitored','tower_lift_move_calibrated_with_poll','tower_grasp_recover_to_top','tower_place_lower'):return
        if n=='TTL_read_arrived':return answer(u)
        if n=='TTL_EmmV5_QueryPosition':return answer(u,self.axis[a])
        if n=='TTL_Emm_V5_Pos_Control_Angle':
            mag=flt(u.reg_read(UC_ARM_REG_S0));assert a==2
            self.axis[2]=round(mag*65536/360)*(-1 if b else 1)
            self.put('ttl_pos_tx_status',0)
            self.rpm.append((ph,step,2,c,d))
            assert c==(280 if b else 260) and d==200,(ph,b,c,d,mag)
            return answer(u)
        if n=='ttl_send_locked':
            data=bytes(u.mem_read(a,b))
            if b==18 and data[5]==0xfd:
                axis=data[4];rpm=int.from_bytes(data[7:9],'big');acc=data[9]
                ticks=int.from_bytes(data[10:14],'big')
                if axis==1:assert rpm==(71 if ticks==7289 else 76)
                if axis==3:assert rpm==112
                self.rpm.append((ph,step,axis,rpm,acc))
        return super().on(u,addr,size,n)
if __name__=='__main__':
    original=(root/'gcs/BSP/Inc/chassis/tower_lite.h').read_text('utf8')
    t=original
    for name,v in [('TL_TRAY_RETURN_RPM',71),('TL_VEL_DIZUO',76),('TL_VEL_QIANHOU',112),('TL_VEL_SHENG',260),('TL_LIFT_DOWN_RPM',280)]:
        t,n=re.subn(r'(#define '+name+r'\s+)\w+',r'\g<1>'+str(v)+'U',t)
        assert n==1
    inc=OUT/'tower_test_override.h'
    inc.write_text(t,'utf8')
    objects=[]
    for s in sources:
        obj=OUT/(s.stem+'.o')
        if s.stem in ('app_stationary_transfer','tower_lite'):
            obj=OUT/(s.stem+'_speeds.o')
            build_unit(s,obj,('-include',inc))
        objects.append(obj)
    exe=OUT/'runmap_speeds.elf'
    call('arm-none-eabi-gcc','-T',lds,'-nostartfiles',*objects,*ldflags,'-o',exe)
    r=Velocities().simulate()
    complete(r)
    for ph in (3,4,5):
        assert {(a,v) for p,st,a,v,acc in r.rpm if p==ph}=={(1,71),(1,76),(3,112),(2,260),(2,280)}
    assert (root/'gcs/BSP/Inc/chassis/tower_lite.h').read_text('utf8')==original
    print('PASS: separate tray and ring rpm, push, lift up/down commands all follow test header in S3/S4/S5. Original unchanged.')
