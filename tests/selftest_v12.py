"""Offline tests of estimator integration. No physical device access."""
import tempfile,time,unittest,csv
from pathlib import Path
from node1.estimation.estimator_worker import EstimatorWorker
from node1.estimation.shadow import REQUIRED
from simulation.verify_estimator import replay,synthetic_frames
from node1.communication.interactive_backend import Controller
from tests.selftest_interactive import snap
from common.mode_policy import ADAPTIVE_MODE
from node1.ui.touch_ui import InteractiveModel,scene

def sample(n,flags=REQUIRED):
    return dict(sample_seq=n,timestamp_ms=n*20,rpm_filtered=2500,motor_v=4,armature_a=.1,validity=flags)

class Checks(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup); self.p=Path(self.temp.name)
    def wait(self,pred):
        end=time.monotonic()+2
        while time.monotonic()<end:
            if pred(): return
            time.sleep(.002)
        self.fail('worker condition timeout')
    def test_worker_missing(self):
        w=EstimatorWorker(self.p/'worker.csv'); w.start(); self.addCleanup(w.close)
        w.offer(sample(0,0x67),time.monotonic(),(1,1,0));self.wait(lambda:w.snapshot()['status']=='BLOCKED')
        self.assertEqual(w.snapshot()['candidate_kp'],'');w.close()
        with w.path.open() as f: self.assertEqual(len(list(csv.DictReader(f))),1)
    def test_overflow_resets_epoch(self):
        w=EstimatorWorker(self.p/'worker.csv',capacity=2)
        for n in range(3): w.offer(sample(n),time.monotonic(),(1,1,0))
        self.assertEqual(w.snapshot()['queue_drops'],2);self.assertEqual(w.snapshot()['queue_depth'],1)
        w.offer(sample(3),time.monotonic(),(2,1,0));self.assertEqual(w.snapshot()['queue_drops'],3);self.assertEqual(w.snapshot()['queue_depth'],1)
    def test_stale(self):
        clock=[1.]; w=EstimatorWorker(self.p/'worker.csv',clock=lambda:clock[0]);w.start();self.addCleanup(w.close)
        w.offer(sample(0),1.,(1,1,0));self.wait(lambda:w.snapshot()['processed']==1)
        clock[0]=1.36;self.assertEqual(w.snapshot()['status'],'STALE');self.assertNotIn('candidate_kp',w.snapshot())
    def test_stop_clears(self):
        w=EstimatorWorker(self.p/'worker.csv');w.start();self.addCleanup(w.close)
        w.offer(sample(0),time.monotonic(),(1,1,0));self.wait(lambda:w.snapshot()['processed']==1)
        w.invalidate();self.assertEqual(w.snapshot()['status'],'WAITING');self.assertNotIn('candidate_kp',w.snapshot())
    def test_log_error_visible(self):
        path=self.p/'exists.csv';path.touch();w=EstimatorWorker(path);w.start();self.addCleanup(w.close)
        self.wait(lambda:w.snapshot()['status']=='ERROR');self.assertFalse(w.offer(sample(0),time.monotonic(),(1,1,0)))
    def test_wire_replay(self):
        m,r=replay(synthetic_frames(),'SYNTHETIC',self.p/'wire.csv');self.assertEqual(m['samples'],3500);self.assertGreater(m['candidates'],0);self.assertGreater(m['outside_v09_limits'],0)
        self.assertTrue(all(x['status']=='BLOCKED' and x['candidate_kp']=='' for x in r[2000:2400]));self.assertTrue(any(x['status']=='CANDIDATE' for x in r[2400:]))
    def test_physical_adaptive_still_locked(self):
        c=Controller();self.assertFalse(c.start(2000,snap(1),1,ADAPTIVE_MODE))
    def test_page_no_gain_edit_or_apply(self):
        class B:
            def request(self,*a): raise AssertionError('No command allowed in this test')
        m=InteractiveModel(B());m.remote_state='DISABLED';m.action('Gains');m.action('mode:1');m.action('Estimator');m.last_seen=time.monotonic()
        m.estimator={'status':'CANDIDATE','candidate_kp':.00007,'candidate_ki':.00023,'ra_hat_ohm':3.3,'ke_hat_vs_rad':.0137}
        hits=[h[-1] for h in scene(m).hits]; self.assertIn('stop',hits);self.assertNotIn('gain_apply',hits);self.assertNotIn('start',hits)
        m.action('Gains');m.action('start');m.action('gain_apply')
if __name__=='__main__':unittest.main()
