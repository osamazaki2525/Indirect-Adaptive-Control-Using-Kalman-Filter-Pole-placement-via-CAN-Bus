import csv,math,unittest
from pathlib import Path
from node1.control.discrete_pi import design,poles,TS,KP_MIN
from node2.control.control_core import PI
from node1.estimation.shadow import Shadow
from simulation.adaptive_sim import RA0,KE0,model
from simulation.virtual_adaptive import run
from node1.communication.interactive_backend import Controller
from node2.communication.persistent_remote import PersistentRemote
from common.mode_policy import ADAPTIVE_MODE
from tests.selftest_interactive import snap

class DesignChecks(unittest.TestCase):
    def test_exact_poles(self):
        for k,t in [(11631.2,.170936),(11910.53,.118236),(11778.2,.120375),(11668.2,.184437)]:
            d=design(k,t)
            self.assertGreaterEqual(d.kp,KP_MIN);self.assertGreater(d.ki,0)
            for p in poles(k,t,d.kp,d.ki):self.assertAlmostEqual(abs(p-d.pole),0,places=6)
            self.assertTrue(all(abs(p)<1 for p in poles(k,t,*d.quantized)))
    def test_negative_legacy_case(self):
        d=design(11778.2,.1155);self.assertGreaterEqual(d.kp,KP_MIN);self.assertGreater(d.wn,4)
    def test_bad_plant(self):
        for k,t in [(0,.17),(12000,0),(math.nan,.17),(12000,math.inf),(1e8,.01),(.001,.2)]:
            with self.assertRaises(ValueError):design(k,t)
    def test_pi_integrates_before_output(self):
        k,t=model(RA0,KE0); d=design(k,t);kp,ki=d.quantized; pi=PI(kp,ki);pi.integral=.25+.001
        y=2500+10; u,*_=pi.step(2500,y,TS); a=math.exp(-TS/t);b=k*(1-a)
        self.assertAlmostEqual(u-.25,.001-(kp+ki*TS)*10)
        self.assertAlmostEqual(a*10+b*(u-.25),(a-b*(kp+ki*TS))*10+b*.001)
    def test_recorded_candidate_results(self):
        with (Path(__file__).parent/'fixtures'/'candidate_comparison.csv').open() as f: rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),106)
        for r in rows:
            d=design(float(r['model_k']),float(r['model_tau_s']));self.assertEqual(d.quantized,(float(r['new_kp']),float(r['new_ki'])))
            self.assertEqual(r['within_manual_range'],'1');self.assertLess(float(r['pole_radius']),1)
    def test_live_experimental_output(self):
        s=Shadow('TEST'); candidates=[]
        for n in range(600):
            rpm=2000 if (n//30)%2 else 3000;i=.17 if (n//50)%2 else .10
            row=s.ingest(dict(sample_seq=n,timestamp_ms=n*20,rpm_filtered=rpm,motor_v=RA0*i+KE0*rpm*math.pi/30,supply_a=i,armature_a='',validity=0x26f))
            if row['status']=='EXP_CANDIDATE': candidates.append(row)
        self.assertGreater(len(candidates),0)
        self.assertTrue(all(r['design_method']=='DISCRETE_SCHEDULED' and r['candidate_kp']>=KP_MIN for r in candidates))
    def test_physical_lock(self):
        self.assertFalse(Controller().start(2000,snap(1),1,ADAPTIVE_MODE));self.assertFalse(PersistentRemote().virtual_adaptive)
    def test_virtual_scheduled_handoff(self):
        rows,events,m=run(scheduled=True);self.assertGreater(m['confirmed'],20);self.assertEqual(m['accepted'],m['confirmed']);self.assertEqual(m['rejected'],0);self.assertEqual(m['invalid_updates'],0);self.assertEqual(m['fault_samples'],0);self.assertTrue(m['stop_confirmed']);self.assertEqual(m['final_duty'],0)
if __name__=='__main__':unittest.main()
