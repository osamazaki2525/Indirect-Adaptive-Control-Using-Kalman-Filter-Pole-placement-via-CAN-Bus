"""v1.9 pole placement and profile-routing regression tests. No real CAN or GPIO."""
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
from node1.control.discrete_pi import TS, design_v19, design_optimized, poles, V19_METHOD, OPTIMIZED_METHOD
from common.mode_policy import ADAPTIVE_MODE, FIXED_MODE, manual_pair
from node1.estimation.shadow import Shadow
from simulation.adaptive_sim import RA0,KE0
from node1.communication.interactive_backend import Interactive,Controller
from tests.selftest_v16 import physical_snap
from simulation.virtual_adaptive import run
from simulation.validate_v17 import uncertain_radius

class V19(unittest.TestCase):
    def test_exact_poles_unconstrained(self):
        for k,t in [(11458,.1043),(11688,.13),(11799,.1497)]:
            d=design_v19(k,t)
            desired=sorted((math.exp(-2.1*TS), math.exp(-1.375*TS/t)))
            np.testing.assert_allclose(sorted(p.real for p in poles(k,t,d.kp,d.ki)),desired,atol=1e-10)
            self.assertTrue(manual_pair((d.kp_wire,d.ki_wire)))
            self.assertTrue(all(abs(p)<1 for p in poles(k,t,*d.quantized)))
            old=design_optimized(k,t)
            self.assertGreater(d.kp,old.kp);self.assertLess(d.ki,old.ki)
    def test_cap_redesign_both_gains(self):
        k,t=11688,.25;d=design_v19(k,t);a=math.exp(-TS/t);b=k*(1-a)
        slow=math.exp(-2.1*TS); fast=(a-b*5.5e-5)/slow
        self.assertEqual(d.kp_wire,5500)
        self.assertAlmostEqual(d.ki,(1-slow)*(1-fast)/(b*TS),places=12)
        np.testing.assert_allclose(sorted(p.real for p in poles(k,t,d.kp,d.ki)),sorted((slow,fast)),atol=1e-10)
        self.assertTrue(all(abs(p)<1 for p in poles(k,t,*d.quantized)))
    def test_invalid_inputs(self):
        for k,t in [(0,.1),(math.nan,.1),(11688,0),(11688,math.inf),(.001,.2),(1e8,.01)]:
            with self.assertRaises(ValueError):design_v19(k,t)
    def test_estimator_unchanged(self):
        base=Shadow('TEST',optimized=True,design_profile='v18');new=Shadow('TEST',optimized=True,design_profile='v19');count=0
        for n in range(1600):
            rpm=2000 if (n//30)%2 else 3000;i=.17 if (n//50)%2 else .10
            row=dict(sample_seq=n,timestamp_ms=n*20,rpm_filtered=rpm,motor_v=RA0*i+KE0*rpm*math.pi/30,supply_a=i,armature_a='',validity=0x26f)
            a,b=base.ingest(row),new.ingest(row)
            for field in ('kf_update','ra_hat_ohm','ke_hat_vs_rad','sigma_ra_ohm','sigma_ke_vs_rad'):
                self.assertEqual(a[field],b[field])
            if b['status']=='EXP_CANDIDATE':
                count+=1;self.assertEqual(b['design_method'],V19_METHOD)
                self.assertEqual(a['design_method'],OPTIMIZED_METHOD)
        self.assertGreater(count,0)
    def test_controller_rejects_wrong_design(self):
        c=Controller(True,optimized=True,design_profile='v19');c.phase='RUN';c.mode=ADAPTIVE_MODE;c.session=7;c.boot=12;c.target=c.sent_target=2500;c.first_seq=2;c.pulse=10
        s=physical_snap();d=design_v19(11600,.11)
        p=dict(status='EXP_CANDIDATE',kf_update=1,sample_seq=50,timestamp_ms=1000,candidate_kp=d.quantized[0],candidate_ki=d.quantized[1],design_method=OPTIMIZED_METHOD,model_gain_rpm_per_duty=11600,model_tau_s=.11)
        self.assertFalse(c.propose_auto(p,s,10,(12,7,ADAPTIVE_MODE)))
        p['design_method']=V19_METHOD
        self.assertTrue(c.propose_auto(p,s,10,(12,7,ADAPTIVE_MODE)))
    def test_real_backend_profile_consistent(self):
        with TemporaryDirectory() as tmp:
            for profile,method in [('v18',OPTIMIZED_METHOD),('v19',V19_METHOD)]:
                b=Interactive('can0',Path(tmp),commissioning=True,design_profile=profile)
                self.assertEqual(b.control.design_method,method)
                self.assertEqual(b.estimator._shadow.design_method,method)
    def test_linear_grid_examples(self):
        for k,t in [(11458,.1043),(11688,.13),(11799,.1497),(11688,.25)]:
            d=design_v19(k,t)
            for plant_k in (9000,11600,22000):
                for plant_tau in (.09,.266,.46):
                    for delay in (0,1,2):self.assertLess(uncertain_radius(plant_k,plant_tau,*d.quantized,delay),1)
    def test_virtual_full_loop(self):
        rows,events,m=run(ADAPTIVE_MODE,scheduled=True,commissioning=True,optimized=True,design_profile='v19')
        self.assertGreater(m['confirmed'],20);self.assertEqual(m['accepted'],m['confirmed']);self.assertEqual(m['rejected'],0);self.assertEqual(m['invalid_updates'],0);self.assertEqual(m['fault_samples'],0);self.assertTrue(m['stop_confirmed']);self.assertEqual(m['final_duty'],0)
        self.assertEqual(sum(r['candidate_status']=='DESIGN_BLOCKED' for r in rows),0)
        self.assertLessEqual(m['max_kp'],5.5e-5)
    def test_fixed_unchanged(self):
        _,_,a=run(FIXED_MODE,scheduled=True,commissioning=True,optimized=True,design_profile='v18')
        _,_,b=run(FIXED_MODE,scheduled=True,commissioning=True,optimized=True,design_profile='v19')
        self.assertEqual(a,b);self.assertEqual(a['accepted'],0)
if __name__=='__main__':unittest.main()
