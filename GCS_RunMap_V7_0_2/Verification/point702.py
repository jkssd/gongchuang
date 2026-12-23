"""Body-checked axial lanes and only a single diagonal launch. Run linked ARM code without board I/O."""
from test_plan import (Run, Trial, call, check, clearance, complete, inputs,
                       combinations, connected, goals, rows)
from recovery702 import Blind

def links():
    r=Run('runmap_point')
    inputs(r,(-1,-1))
    call(r,'v7_fixture')
    assert not call(r,'v7_clear',(1,1),(1035.,1042.5,1035.,1042.5))
    assert not call(r,'v7_clear',(1,0),(1176.,0.,1176.,0.))
    assert not call(r,'v7_clear',(1,0),(0.,0.,1.,1.))
    # Same road, away from the grid centre. No round trip to the centre.
    for x,h in [(40,90),(-45,270),(80,180),(125,0)]:
        r.put('v7_len',0,4)
        assert call(r,'v7_append',(2,),(x,0,h))
        rr=rows(r)
        assert [s[:2] for s in rr if not s[5]]==[(960.,0.)]
        if h%180:assert rr[0][:2]==(x,0) and rr[0][5]
        else:assert not rr[0][5]
    print('PASS direct turn or straight from measured pose, no return to centre',flush=True)
    ok=0
    for a,b in combinations(range(25),2):
        inputs(r,(a,b))
        call(r,'v7_fixture')
        r.put('v7_len',0,4)
        for phase in range(2,7):
            before=r.get('v7_len',4)
            if not call(r,'v7_append',(phase,),goals[phase-2]):
                assert not connected(a,b) and r.get('v7_len',4)==before,(a,b,phase)
                break
            assert not r.get('v7_blocked',4)&r.get('v7_visited',4)
            check(r,phase)
            if phase==2 and (a,b)==(3,7):
                rr=rows(r)
                assert rr[0][:3]==(960,875,90) and rr[0][8]==4
                assert rr[1][5] and len(rr)==9 and rr[2][8]==1
        else:
            assert connected(a,b)
            ok+=1
    print('PASS all 300 zone pairs. Connected',ok,'blocked',300-ok,flush=True)
    assert ok==299

def drive():
    for key,z in [('runmap_point',(3,7)),('runmap_point_route',(3,7)),
                  ('runmap_point',(11,17)),('runmap_point',(12,3))]:
        r=Trial(15,key,z).simulate()
        print(key,z,'stage',r.get('app_dbg_map_stage',4),'steps',len(rows(r)),
              'body vs wall/field (diagnostic, mm)',*[round(min(g),2) for g in
              zip(*(clearance(x,y,h) for _,x,y,h in r.path))],flush=True)
        complete(r)
        assert r.get('v7_plans',4)==5
        assert min(min(clearance(x,y,h)) for _,x,y,h in r.path)>0
        if key=='runmap_point':assert r.qr==1 and len(r.grabs)==3
        else:assert not r.qr and not r.grabs
    for case in ['late','early','trapped']:
        r=Blind(case,15,'runmap_point').simulate()
        print('dynamic',case,'stage',r.get('app_dbg_map_stage',4),'retrace',r.back,flush=True)
        assert r.seen
        if case=='trapped':
            assert r.get('app_dbg_map_stage',4)==118 and not any(r.cmdv)
        else:
            complete(r)
            assert len(r.back)==(case=='late')
            assert r.qr==1 and len(r.grabs)==3
    print('PASS point-mode controllers and live replanning, no physical motion')
if __name__=='__main__':
    links()
    drive()
