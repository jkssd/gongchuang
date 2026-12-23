"""Run both compiler images with the same board stimuli. No board connection."""
from bench import *
from itertools import product, permutations
import unittest

class StationTests(unittest.TestCase):
    def test_storage_uses_80_before_same_pnp(self):
        r=Run().simulate()
        self.assertEqual([(s,p,d) for t,s,p,d,cmd in r.sent if p==80],[(4,80,100),(5,80,100)])
        self.assertEqual([a for a in r.actions if a[1] in ('S4_Calibrate','settle')],[(4,'S4_Calibrate'),(5,'S4_Calibrate')])
        self.assertEqual([h for t,n,h in r.events if n=='S4_Calibrate'],[0.,270.])
        self.assertEqual(r.calls["BSP_VISION_PnPBegin"],2)
        self.assertEqual(r.calls["BSP_VISION_RequestRing2"],0)

    def test_all_six_orders_share_the_entire_placement(self):
        for order in permutations([1,2,3]):
            r=Run(code=(4,5,2)+order+(2,5,4,3,1,2)).simulate()
            self.assertEqual(r.get('app_dbg_map_stage',4),9)
            self.assertEqual(r.batches,[(ph,(4,5,2),order) for ph in (4,5)])
            movements=lambda p:[(step,axis,d,ticks) for ph,step,axis,d,ticks in r.cmd if ph==p and step in (1,2)]
            self.assertEqual(len(movements(4)),12)
            self.assertEqual(movements(5),movements(4))
            self.assertEqual(sum(ph==4 and s in (5,6) for ph,s,*_ in r.cmd),12)
            self.assertFalse(any(ph==5 and s in (5,6) for ph,s,*_ in r.cmd))
            lifts=lambda p:[h for ph,act,h in (a for a in r.actions if len(a)==3) if ph==p and act=='lift']
            self.assertEqual(lifts(5),[0]+[510,0,1560,0]*3+[0])
            self.assertEqual(lifts(5)[:-1],lifts(4)[:13])
            traj=lambda p:[(pos,ms) for t,ph,pos,ms,cmd in r.sent if ph==p]
            self.assertEqual(traj(5),[(80,100),(450,100)]+([(450,100)]+[(570,100)]*4+[(450,100)])*3)
            self.assertEqual(traj(4)[:len(traj(5))],traj(5))
            self.assertEqual([x[2] for x in r.actions if x[:2]==(5,'index')][:3],[i-1 for i in order])
            self.assertEqual(r.get('app_dbg_transfer_step'),3)
            self.assertFalse(r.get('app_grab_vision_owned'))

    def test_storage_reacquire_keeps_claw_at_80(self):
        r=Run('test5','reacquire5').simulate()
        self.assertEqual([p for t,n,p in r.timeline[:9]],[450,80,80,80,80,80,80,450,450])
        self.assertEqual(r.calls['S4_Reacquire'],1)
        self.assertEqual(r.get('app_dbg_map_stage',4),9)
        self.assertEqual(r.timeline[2][0]-r.timeline[1][0],100)
        self.assertEqual(r.timeline[4][1],"TX")
        self.assertEqual(r.timeline[5][0]-r.timeline[4][0],100)
        self.assertEqual(r.timeline[8][0]-r.timeline[7][0],100)

class HomeTests(unittest.TestCase):
    def test_only_failed_axis_retried(self):
        for q,d in product((2,None,0x12,0x9f,0xe2),repeat=2):
            r=Run();r.ack={3:q,1:d};r.simulate()
            ok=q==d==2
            sent=['03f3ab01006b','01f3ab01006b','039a02006b','019a01006b']
            if q!=2:sent+=['03f3ab01006b','039a02006b']
            if d!=2:sent+=['01f3ab01006b','019a01006b']
            self.assertEqual(r.wire,sent)
            self.assertEqual((r.get('app_dbg_tower_home'),r.get('app_dbg_stage4_home_warning'),r.qr),
                             (1,0,1) if ok else (2,7,0))
            if not ok:self.assertFalse(r.nav or r.actions or r.t0)

if __name__=='__main__':unittest.main(verbosity=2)
