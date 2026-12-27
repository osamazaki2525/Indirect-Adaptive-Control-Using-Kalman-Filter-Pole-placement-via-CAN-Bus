"""v1.7 regression tests, no hardware access."""
import math,unittest
from pathlib import Path
import numpy as np
from node1.estimation.shadow import Shadow
from node1.control.discrete_pi import design_optimized,poles,TS,OPTIMIZED_METHOD
from common.mode_policy import manual_pair,ADAPTIVE_MODE,FIXED_MODE
from simulation.adaptive_sim import RA0,KE0
from simulation.virtual_adaptive import run
from tests.selftest_v16 import physical_snap
from node1.communication.interactive_backend import Controller
from simulation.validate_v17 import uncertain_radius

class Optimization(unittest.TestCase):
    def test_exact_poles_and_wire(self):
        for k,t in [(11313,.09711),(11644,.12153),(11631,.170936),(11800,.2)]:
            d=design_optimized(k,t)
            desired=sorted((math.exp(-2.8*TS), math.exp(-1.1*TS/t)))
            actual=sorted(p.real for p in poles(k,t,d.kp,d.ki))
            np.testing.assert_allclose(actual,desired,atol=1e-10)
            self.assertTrue(manual_pair((d.kp_wire,d.ki_wire)))
            self.assertTrue(all(abs(p)<1 for p in poles(k,t,*d.quantized)))
    def test_proportional_gain_varies(self):
        self.assertNotEqual(design_optimized(11600,.10).kp_wire,design_optimized(11600,.13).kp_wire)
        self.assertGreater(design_optimized(11600,.10).kp,1e-5)
    def test_bad_plant(self):
        for k,t in [(math.nan,.1),(11600,0),(0,.1),(11600,1),(1e8,.01),(.001,.2)]:
            with self.assertRaises(ValueError):design_optimized(k,t)
    def test_rolling_history_and_reset(self):
        s=Shadow('TEST',optimized=True)
        self.assertEqual(s.filter.hist.maxlen,100)
        for n in range(500):
            rpm=2000 if (n//30)%2 else 3000;i=.17 if (n//50)%2 else .10
            s.ingest(dict(sample_seq=n,timestamp_ms=n*20,rpm_filtered=rpm,motor_v=RA0*i+KE0*rpm*math.pi/30,supply_a=i,armature_a='',validity=0x26f))
        self.assertGreater(len(s.filter.hist),25)
        row=s.ingest(dict(sample_seq=500,timestamp_ms=10000,validity=0x67))
        self.assertEqual(row['status'],'BLOCKED');self.assertEqual(row['candidate_kp'],'');self.assertFalse(s.filter.hist)
    def test_collinear_still_blocked(self):
        s=Shadow('TEST',optimized=True)
        for n in range(1500):
            r=s.ingest(dict(sample_seq=n,timestamp_ms=n*20,rpm_filtered=2000,motor_v=3.1,supply_a=.1,armature_a='',validity=0x26f))
            self.assertFalse(r['kf_update']);self.assertEqual(r['candidate_kp'],'')
    def test_new_method_required(self):
        c=Controller(True,optimized=True);c.phase='RUN';c.mode=ADAPTIVE_MODE;c.session=7;c.boot=12;c.target=c.sent_target=2500;c.first_seq=2;c.pulse=10
        s=physical_snap();d=design_optimized(11600,.11)
        p=dict(status='EXP_CANDIDATE',kf_update=1,sample_seq=50,timestamp_ms=1000,candidate_kp=d.quantized[0],candidate_ki=d.quantized[1],design_method='DISCRETE_SCHEDULED',model_gain_rpm_per_duty=11600,model_tau_s=.11)
        self.assertFalse(c.propose_auto(p,s,10,(12,7,ADAPTIVE_MODE)))
        p['design_method']=OPTIMIZED_METHOD
        self.assertTrue(c.propose_auto(p,s,10,(12,7,ADAPTIVE_MODE)))
    def test_illustrative_uncertainty(self):
        d=design_optimized(11600,.11)
        for k in (9000,11600,14000):
            for t in (.09,.13,.17,.22):
                for n in (0,1,2):self.assertLess(uncertain_radius(k,t,*d.quantized,n),1)
    def test_commissioning_virtual(self):
        rows,events,m=run(ADAPTIVE_MODE,scheduled=True,commissioning=True,optimized=True)
        self.assertGreater(m['confirmed'],20);self.assertEqual(m['accepted'],m['confirmed']);self.assertEqual(m['rejected'],0);self.assertEqual(m['invalid_updates'],0);self.assertEqual(m['fault_samples'],0);self.assertTrue(m['stop_confirmed']);self.assertEqual(m['final_duty'],0)
        self.assertTrue(all(manual_pair((round(r['kp']*1e8),round(r['ki']*1e8))) for r in rows))
if __name__=='__main__':unittest.main()
