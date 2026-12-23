from build import *
from bench import Run
from itertools import permutations
dflt=(1,5,6,1,2,3,5,1,6,2,3,1)
def complete(r):
    assert r.t0 and r.get('app_dbg_map_stage',4)==9 and r.get('app_dbg_map_fail',4)==0
    assert not r.get('app_dbg_map_running',4) and not r.get('app_grab_vision_owned')
    assert r.get('app_dbg_tower_ack')==1 and r.get('app_dbg_tower_home')==1
    assert r.boot[-6:]==[('enable',3,1,0), ('enable',1,1,0),'039a02006b','019a01006b',('enable',2,1,0),'open']
    assert r.wire==['03f3ab01006b','01f3ab01006b','039a02006b','019a01006b']
