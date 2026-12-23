"""Synthetic camera + actual linked ARM application, no board or motion."""
from checks import Joint,answer
from test_plan import *
import ast
import numpy as np
import cv2

def camera():
    path=Path(__file__).resolve().parents[1]/'MaixVision/main.py'
    src=path.read_text('utf-8')
    compile(src,str(path),'exec')
    names={'_s4p_K','_s4p_DIST','RAW_REF_X_640','RAW_REF_Y_640','_S4_REF','_S4_BAD_FIT',
           'CMD_TABLE','_s4p_pose','_table_measure','_table_packet'}
    e=dict(cv2=cv2,math=math,np=np)
    for k in ast.parse(src).body:
        key=k.name if isinstance(k,ast.FunctionDef) else (getattr(k.targets[0],'id',None) if isinstance(k,ast.Assign) else None)
        if key in names:exec(ast.get_source_segment(src,k),e)
    measure=e['_table_measure']
    img=np.full((480,640,3),50,np.uint8)
    assert measure(img) is None
    assert measure(img[:240]) is None
    cv2.circle(img,(320,240),76,(240,240,240),-1)
    assert measure(img) is None
    def project(dx,dy,z):
        img=np.full((480,640,3),50,np.uint8)
        angle=np.linspace(0,2*math.pi,512)
        rim=np.stack((150*np.cos(angle),150*np.sin(angle),0*angle),axis=-1)
        pose=e['_S4_REF']*z+[dx,dy,0]
        pts=cv2.projectPoints(rim,np.zeros(3),pose,e['_s4p_K'],e['_s4p_DIST'])[0]
        cv2.fillPoly(img,[np.rint(pts).astype('i')],(223,223,223))
        for p in [(250,290),(355,145),(450,300)]:cv2.circle(img,p,30,(20,35,150),-1)
        result=measure(img)
        assert result is not None,(dx,dy,z)
        u,v,Z=result
        print('table synthetic XYZ',dx,dy,z,'measured',tuple(round(a,2) for a in result))
        assert math.hypot(u-dx,v-dy)<2.0 and abs(Z-z)<4.
        return result
    hit=project(-15.,12.,390.)
    project(8.,-6.,345.)
    pkt=e['_table_packet'](hit,55,8,33)
    assert len(pkt)==20 and pkt[:6]==bytes([102,19,55,8,2,33]) and pkt[18]==sum(pkt[1:18])%256
    assert struct.unpack('>3h',pkt[10:16])==tuple(round(x*10) for x in hit)
    assert not e['_table_packet'](None,55,8,33)[4]
    print('PASS solvePnP platter, no rim / wrong dimensions, isolated 0x13 frame')
    return pkt

class Pickup(Run):
    def __init__(self,case):
        self.case=case
        self.sessions=0
        self.positions=[]
        super().__init__('runmap_point')
    def on(self,u,addr,size,n):
        if n=='BSP_VISION_TableBegin':
            self.sessions+=1
        if n=='base_pose_delay' and u.reg_read(UC_ARM_REG_R0)==70 and self.sessions==1:
                self.pos(133,869,181 if self.case=='yaw' else 180)
                if self.case=='gap':self.put('dropped_windows',1,4)
        if n=='BSP_VISION_TableRead':
            self.frame+=1
            age=205 if self.case=='old' else 20
            mask=0 if self.case=='lost' else 2
            # A constant nonzero optical offset must cancel. In the second
            # image +2 mm u, +1 mm v at 180 deg gives +2 X and -1 Y.
            du,dv=(20,10) if self.sessions==2 else (0,0)
            if self.case=='jump' and self.sessions==2:du=800
            if self.case=='scatter' and self.frame%2:du+=80
            u.mem_write(u.reg_read(UC_ARM_REG_R0),pack('<I7h4B',self.ms,0,310+du,3200,0,225+dv,0,0,mask,self.frame%256,age,0))
            return answer(u)
        if n=='RawTrack_Stage3Grab':
            self.positions.append((flt(self.get('ops_x',4)),flt(self.get('ops_y',4)),self.get('v7_fix_status')))
            if len(self.positions)==2:return self.stop()
        return super().on(u,addr,size,n)

class Ring(Joint):
    def __init__(self):
        super().__init__('runmap_point',45.,-13.,0)
    def on(self,u,addr,size,n):
        if n=='base_control' and self.get('app_dbg_map_phase')==4:
            super().on(u,addr,size,n)
            # The wheel reports 12 percent more travel than the camera.
            self.pos(self.base[0]+1.12*self.x,self.base[1]+1.12*self.y,self.head)
            return
        if n=='APP_StationaryTransfer_RunFixed':
            error=(flt(self.get('ops_x',4))-self.base[0]-self.x,flt(self.get('ops_y',4))-self.base[1]-self.y)
            shift=struct.unpack('<ff',u.mem_read(self.s['v7_slip_mm']+8,8))
            print('S4 wheel 1.12 correction',shift,'residual',error)
            assert math.hypot(*error)<.25 and shift[0]<-4 and self.get('v7_fix_status',2)>>8==1
        return super().on(u,addr,size,n)

if __name__=='__main__':
    camera()
    for case,status in [('good',1),('jump',4),('yaw',3),('old',2),('gap',2),('scatter',2),('lost',2)]:
        q=Pickup(case).simulate()
        X,Y,flag=q.positions[-1]
        print('S3',case,X,Y,flag)
        assert flag==status
        x,y=(122,876) if case=='good' else (133,869)
        assert math.hypot(X-x,Y-y)<.05
    r=Ring().simulate()
    assert r.out
    print('PASS independent stationary observations, position and yaw, rejection and bounded timeouts')
