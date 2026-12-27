"""Virtual integration verification only; never opens a device."""
import unittest
from unittest.mock import patch
from simulation.virtual_adaptive import VirtualMaster,VirtualRemote,Wire,run
from node1.communication.interactive_backend import Controller
from node2.communication.persistent_remote import PersistentRemote
from tests.selftest_interactive import snap
from common.mode_policy import ADAPTIVE_MODE,FIXED_MODE
from node1.estimation.shadow import REQUIRED
from node2.control.control_core import PI
from common.can_protocol import *

class Handoff(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows,cls.events,cls.summary=run()
        cls.fixed,_,cls.fixed_summary=run(FIXED_MODE)
    def setUp(self):
        self.c=VirtualMaster();c=self.c;c.phase='RUN';c.mode=ADAPTIVE_MODE;c.session=7;c.boot=12;c.target=c.sent_target=2500;c.first_seq=2
        self.s=snap(10,7,3,2500,2,duty=.25);self.s['status'][1]['mode']=ADAPTIVE_MODE
        self.s['latest'][1].update(sample_seq=50,timestamp_ms=1000,validity=REQUIRED,rpm_filtered=2490)
        self.s['gains']=(10,dict(session=7,update=0,kp_scaled=3000,ki_scaled=17000))
        self.e=(12,7,ADAPTIVE_MODE);self.p=dict(status='CANDIDATE',kf_update=1,sample_seq=50,timestamp_ms=1000,candidate_kp=.00006732,candidate_ki=.00029531)
    def propose(self,now=10):return self.c.propose_auto(self.p,self.s,now,self.e)
    def test_above_old_range(self):
        self.assertTrue(self.propose());self.assertEqual(self.c.gain_pending['pair'],(6732,29531));self.assertFalse(self.propose())
    def test_live_locked(self):
        c=Controller();self.assertFalse(c.start(2500,snap(10),10,ADAPTIVE_MODE));self.assertFalse(c.propose_auto(self.p,self.s,10,self.e))
        r=PersistentRemote();w=Wire();w.send(0x101,7,1,1,0,1,0);w.send(0x101,7,2,2,1,1,0);r.poll(w);self.assertEqual(r.replies[-1][1][3],2)
    def test_manual_not_adaptive(self): self.assertFalse(self.c.propose_gain((3300,17000),self.s,10))
    def test_wrong_epoch(self):
        self.e=(12,8,ADAPTIVE_MODE);self.assertFalse(self.propose())
    def test_invalid(self):
        self.s['latest'][1]['validity']=0x67;self.assertFalse(self.propose())
    def test_stale(self): self.assertFalse(self.propose(10.36))
    def test_wrong_sample(self):
        self.p['sample_seq']=49;self.assertFalse(self.propose())
    def test_wire_overflow(self):
        self.p['candidate_kp']=.0007;self.assertFalse(self.propose())
    def test_unstable_target(self):
        self.s['latest'][1]['rpm_filtered']=2000;self.assertFalse(self.propose())
    def test_stop_cancels(self):
        self.assertTrue(self.propose());self.c.stop(10.01);self.assertIsNone(self.c.gain_pending)
    def test_complete_handoff(self):
        m=self.summary;self.assertGreater(m['confirmed'],20);self.assertEqual(m['accepted'],m['confirmed']);self.assertEqual(m['accepted']+m['rejected'],m['proposals']);self.assertEqual(m['malformed'],0);self.assertEqual(m['fault_samples'],0);self.assertTrue(m['stop_confirmed']);self.assertEqual(m['final_duty'],0)
        self.assertGreater(m['max_kp'],.00006)
    def test_invalid_hold(self):
        bad=[r for r in self.rows if 40<=r['time_s']<48];self.assertEqual(len(set((r['kp'],r['ki']) for r in bad)),1);self.assertEqual(self.summary['invalid_updates'],0)
        self.assertTrue(any(r['changed'] for r in self.rows if 48<=r['time_s']<70))
    def test_fixed_unchanged(self):
        self.assertEqual(self.fixed_summary['proposals'],0);self.assertEqual(set((r['kp'],r['ki']) for r in self.fixed),{(3e-5,1.7e-4)})
    def test_min_interval(self):
        ts=[r['time_s'] for r in self.rows if r['changed']];self.assertTrue(all(b-a>=1-1e-8 for a,b in zip(ts,ts[1:])))
if __name__=='__main__':unittest.main()
