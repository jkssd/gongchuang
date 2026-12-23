from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import hashlib, zipfile, subprocess, re, os, sys, struct, shutil
import xml.etree.ElementTree as ET
root = Path(__file__).resolve().parents[1]
OUT = root / 'Verification' / '_build'
OUT.mkdir(exist_ok=True)
from elftools.elf.elffile import ELFFile
mdk=root/'gcs/MDK-ARM'
pr=ET.parse(mdk/'gcs.uvprojx')
sources = [Path(i.text) for i in pr.iter('FilePath')]
cc = pr.find('.//Carm/VariousControls')
common = cc.findtext('MiscControls').split() + ['-D'+x for x in cc.findtext('Define').split(',')] + ['-I'+x for x in cc.findtext('IncludePath').split(';')]
aflags = pr.findtext('.//Aarm/VariousControls/MiscControls').split()
ldflags = pr.findtext('.//LDarm/Misc').split()
lds=pr.findtext('.//LDarm/ScatterFile')
assert pr.findtext('.//Device')=='STM32F407VETx' and len(sources)==len(set(s.stem.lower() for s in sources))
def call(*args,check=True):
    r=subprocess.run(list(map(str,args)),cwd=mdk,capture_output=True)
    msg=(r.stdout+r.stderr).decode(errors='replace')
    if check and r.returncode:
        raise RuntimeError(msg)
    return msg
def build_unit(src,out=None,more=()):
    out=out or OUT/(src.stem+'.o')
    flags=common+['-Wall','-Wextra','-fstack-usage'] if src.suffix=='.c' else aflags
    return call('arm-none-eabi-gcc',*flags,*more,'-c',src,'-o',out)
def link(key,appobj,obs):
    target=OUT/key
    objects=[appobj if p.stem=='app_chassis_task' else p for p in obs]
    result=call('arm-none-eabi-gcc','-T',lds,'-nostartfiles','-Wl,--print-memory-usage,-Map='+str(target)+'.map',*objects,*ldflags,'-o',str(target)+'.elf')
    for ext,fmt in [('hex','ihex'),('bin','binary')]:
        call('arm-none-eabi-objcopy','--gap-fill','0x00','-O',fmt,str(target)+'.elf',str(target)+'.'+ext)
    print(key, result.strip(),flush=True)
    validate(target)
def syms_of(exe):
    with open(exe,'rb') as f:
        elf=ELFFile(f)
        sym=elf.get_section_by_name('.symtab')
        syms={s.name:s['st_value'] for s in sym.iter_symbols()}
        assert elf['e_entry']==syms['Reset_Handler']
        assert not [s.name for s in sym.iter_symbols() if s['st_shndx']=='SHN_UNDEF' and s.name and s['st_info']['bind']!='STB_WEAK']
        ranges=[(s['sh_addr'],s.data()) for s in elf.iter_sections() if s['sh_flags']&2 and s['sh_type']!='SHT_NOBITS']
        return syms,ranges
def validate(target):
    syms,_=syms_of(str(target)+'.elf')
    b=Path(str(target)+'.bin').read_bytes()
    vectors=re.findall(r'\bDCD\s+(\w+)',(mdk/'startup_stm32f407xx.s').read_text(encoding='utf8'))
    assert len(vectors)==98 and vectors[:2]==['__initial_sp','Reset_Handler']
    vectors[0]='_estack'
    table=struct.unpack_from('<98I',b)
    for name,word in zip(vectors,table):
        assert word==(syms[name] if name!='0' else 0),(name,hex(word))
        if name not in ('0','_estack'): assert word&1 and 0x08000000<=word<0x08000000+len(b)
    assert table[0]==0x20020000 and len(b)<=0x20000
    active=re.findall(r'^void\s+(\w+Handler)\s*\(', (root/'gcs/Core/Src/stm32f4xx_it.c').read_text(encoding='latin1'),re.M)+['SVC_Handler','PendSV_Handler','SysTick_Handler','Reset_Handler']
    assert all(v in vectors and syms[v]!=syms['Default_Handler'] for v in active)
    if target.name=='ops_free':
        assert {'Motor_Release','APP_PoseTask','APP_NavTask','ops_get_cal_counts'}<=syms.keys()
        assert not {'Motor_Enable','APP_MapTask','APP_TowerTask','tower_axis_home','goto_xy_ops',
                    'turn_to_head','Emm_V5_MMCL_Vel_Control','Emm_V5_En_Control'}&syms.keys()
    elif target.name=='radar_bench':
        assert {'USART1_IRQHandler','USART2_IRQHandler','v7_bench','v7_append','link_decoder_feed'}<=syms.keys()
        assert not {'Motor_Enable','APP_MapTask','APP_TowerTask','tower_axis_home','goto_xy_ops','turn_to_head'}&syms.keys()
    else: assert 'tower_axis_home' in syms and 'tower_lite_home_submit' not in syms and 'tower_lite_wait_home' not in syms
    lines=Path(str(target)+'.hex').read_text().splitlines()
    base=0; pos=0x08000000; out=bytearray()
    for l in lines:
        x=bytes.fromhex(l[1:])
        assert l.startswith(':') and sum(x)%256==0 and len(x)==5+x[0]
        t=x[3];d=x[4:-1]
        if t==4: base=int.from_bytes(d,'big')<<16
        elif t==0:
            assert base+int.from_bytes(x[1:3],'big')==pos
            pos+=len(d);out.extend(d)
        elif t==5: assert int.from_bytes(d,'big')==syms['Reset_Handler']
        else: assert t==1 and l==lines[-1]
    assert out==b and lines[-1]==':00000001FF'
    if target.name=='runmap':
        assert {'BSP_VISION_RequestQR','RawTrack_Stage3Grab','S4_Calibrate','S4_Reacquire','APP_StationaryTransfer_RunFixed','turn_to_head','goto_xy_ops'}<=syms.keys()
    print('  PASS',len(vectors),'vectors,',len(active),'active handlers, ELF & HEX,',len(b),'bytes thru',hex(pos-1),flush=True)
def execute():
    print('Toolchain',call('arm-none-eabi-gcc','--version').splitlines()[0],flush=True)
    print('Building',len(sources),'source files based on uvprojx',flush=True)
    with ThreadPoolExecutor(max_workers=5) as pool:
        msgs=list(pool.map(build_unit,sources))
    log=''.join(msgs)
    (OUT/'compile.log').write_text(log,encoding='utf8')
    print('extra diagnostics:',log.count('warning:'),flush=True)
    obs=[OUT/(s.stem+'.o') for s in sources]
    # Ship guarded and centre-only variants separately, from the same C file.
    nav=next(i for i,s in enumerate(sources) if s.stem=='v7_nav')
    points=obs.copy()
    for mode,objects in ((0,obs),(1,points)):
        objects[nav]=OUT/f'nav_mode{mode}.o'
        msg=build_unit(sources[nav],objects[nav],(f'-DV7_CENTER_ONLY={mode}',))
        (OUT/f'nav_mode{mode}.log').write_text(msg,encoding='utf8')
    link("runmap_point",OUT/'app_chassis_task.o',points)
    link("runmap",OUT/'app_chassis_task.o',obs)
    diag=build_unit(root/'gcs/Application/Src/app_chassis_task.c',OUT/'route_only.o',('-DV6_ROUTE_ONLY=1',))
    (OUT/'route_only.log').write_text(diag,encoding='utf8')
    link('runmap_point_route',OUT/'route_only.o',points)
    link('runmap_route',OUT/'route_only.o',obs)
    # Separate throwaway compile, no config-file edit or calibration image in Firmware.
    free=points.copy()
    for name in ['freertos','app_chassis_task','Base_motor']:
        i=next(i for i,s in enumerate(sources) if s.stem==name)
        free[i]=OUT/('free_'+name+'.o')
        msg=build_unit(sources[i],free[i],('-DV7_OPS_CALIBRATION=1',))
        (OUT/('free_'+name+'.log')).write_text(msg,encoding='utf8')
    link('ops_free',OUT/'free_app_chassis_task.o',free)
    bench=obs.copy()
    for name in ['freertos','v7_port']:
        i=next(i for i,s in enumerate(sources) if s.stem==name)
        bench[i]=OUT/('bench_'+name+'.o')
        msg=build_unit(sources[i],bench[i],('-DV7_RADAR_BENCH=1',))
        (OUT/('bench_'+name+'.log')).write_text(msg,encoding='utf8')
    link('radar_bench',OUT/'app_chassis_task.o',bench)
    original=(root/'gcs/Application/Src/app_chassis_task.c').read_bytes()
    for phase in [2,3,4,5]:
        src=OUT/f'test{phase}.c'
        edit,n=re.subn(b'(#define APP_STAGE'+str(phase).encode()+br'_TEST\s+)0\b',br'\g<1>1',original)
        assert n==1
        src.write_bytes(edit)
        diag=build_unit(src)
        (OUT/f'test{phase}.log').write_text(diag,encoding='utf8')
        link('test'+str(phase),src.with_suffix('.o'),obs)
if __name__=="__main__": execute()
