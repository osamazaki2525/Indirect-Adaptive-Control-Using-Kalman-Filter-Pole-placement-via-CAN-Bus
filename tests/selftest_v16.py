"""Commissioning-specific offline tests: no socket, GPIO or physical output."""
import unittest
from unittest.mock import patch
from pathlib import Path
from common.can_protocol import *
from common.mode_policy import *
from node1.communication.interactive_backend import Controller
from node2.communication.persistent_remote import PersistentRemote, RUNNING, DISABLED
from node2.control.control_core import PI
from node1.estimation.estimator_worker import EstimatorWorker
from tests.selftest_interactive import snap
from simulation.virtual_adaptive import Wire
from node1.ui.touch_ui import InteractiveModel, scene, TEST


def physical_snap(t=10):
    s=snap(t,7,3,2500,2,duty=.25)
    s['status'][1]['mode']=ADAPTIVE_MODE
    s['health'][0x203][1]['patch']=1
    s['latest'][1].update(sample_seq=50,timestamp_ms=1000,validity=EXPERIMENTAL_REQUIRED,rpm_filtered=2490,supply_v=12.6,supply_a=.11,motor_v=3.85)
    s['gains']=(t,dict(session=7,update=0,kp_scaled=3000,ki_scaled=17000))
    return s

class Commissioning(unittest.TestCase):
    def setUp(self):
        c=self.c=Controller(True);c.phase='RUN';c.mode=ADAPTIVE_MODE;c.session=7;c.boot=12;c.target=c.sent_target=2500;c.first_seq=2;c.pulse=10
        self.s=physical_snap();self.e=(12,7,ADAPTIVE_MODE)
        self.p=dict(status='EXP_CANDIDATE',kf_update=1,sample_seq=50,timestamp_ms=1000,candidate_kp=.00001,candidate_ki=.00026,design_method='DISCRETE_SCHEDULED',model_gain_rpm_per_duty=11600,model_tau_s=.11)
        r=self.r=PersistentRemote(True);r.session=7;r.mode=ADAPTIVE_MODE;r.state=RUNNING;r.ref=2500;r.seq=2;r.last=10;r.experimental_ready=True
        self.pi=PI();self.w=Wire()
    def propose(self,t=10):return self.c.propose_auto(self.p,self.s,t,self.e)
    def test_explicit_start_and_peer(self):
        c=Controller(True);s=snap(10);s['latest'][1]['validity']=EXPERIMENTAL_ELECTRICAL
        self.assertFalse(c.start(2000,s,10,ADAPTIVE_MODE));s['health'][0x203][1]['patch']=1
        self.assertTrue(c.start(2000,s,10,ADAPTIVE_MODE));self.assertFalse(Controller().start(2000,s,10,ADAPTIVE_MODE))
    def test_start_requires_live_ads(self):
        s=snap(10);s['health'][0x203][1]['patch']=1;s['latest'][1]['validity']=0x46
        self.assertFalse(Controller(True).start(2000,s,10,ADAPTIVE_MODE))
    def test_automatic_only(self):
        self.assertFalse(self.c.propose_gain((3000,18000),self.s,10));self.assertTrue(self.propose())
        self.assertEqual(self.c.gain_pending['pair'],(2250,21250));self.assertEqual(self.c.gain_pending['desired'],(1000,26000))
    def test_full_handoff(self):
        self.assertTrue(self.propose());self.c.step(self.s,10,self.w.send)
        with patch('node2.communication.persistent_remote.time.monotonic',return_value=10.02):
            self.r.poll(self.w);self.assertTrue(self.r.apply_pending(self.pi,2490,.25,True,10.02))
        self.assertAlmostEqual(self.pi.kp*10+self.pi.integral,.25)
        for i,a in self.r.replies:
            if i==0x185:self.c.receive_ack(decode(i,encode(i,*a)))
        self.s['gains']=(10.02,dict(session=7,update=self.r.applied_update,kp_scaled=gain_to_wire(self.pi.kp),ki_scaled=gain_to_wire(self.pi.ki)))
        self.c.step(self.s,10.02,self.w.send);self.assertIn('applied + confirmed',self.c.gain_message);self.assertIsNone(self.c.gain_pending)
    def test_wrong_epoch(self):
        self.e=(12,8,ADAPTIVE_MODE);self.assertFalse(self.propose())
    def test_stale(self):self.assertFalse(self.propose(10.36))
    def test_wrong_sample(self):self.p['sample_seq']=49;self.assertFalse(self.propose())
    def test_missing_live_sensor(self):self.s['latest'][1]['validity']=0x67;self.assertFalse(self.propose())
    def test_invalid_supply(self):self.s['latest'][1]['supply_a']=float('nan');self.assertFalse(self.propose())
    def test_out_of_range(self):self.p['candidate_kp']=.000067;self.assertFalse(self.propose())
    def test_fixed_mode_locked(self):self.c.mode=FIXED_MODE;self.assertFalse(self.propose())
    def test_stop_cancels(self):self.assertTrue(self.propose());self.c.stop(10.01);self.assertIsNone(self.c.gain_pending)
    def test_sample_changes_before_transmit(self):
        self.assertTrue(self.propose());self.s['latest'][1]['sample_seq']=51
        sent=[];self.c.step(self.s,10,lambda *a:sent.append(a));self.assertFalse(any(x[0]==0x110 for x in sent))
    def test_node2_invalid_sensor(self):
        self.r.experimental_ready=False;self.assertEqual(self.r.propose(dict(session=7,update=1,kp_scaled=2250,ki_scaled=21250)),7)
    def test_node2_rechecks_sensor(self):
        self.assertIsNone(self.r.propose(dict(session=7,update=1,kp_scaled=2250,ki_scaled=21250)));self.r.experimental_ready=False
        self.assertFalse(self.r.apply_pending(self.pi,2490,.25,True,10.02));self.assertEqual(self.pi.kp,3e-5)
    def test_node2_step_envelope(self):
        self.assertIsNone(self.r.propose(dict(session=7,update=1,kp_scaled=1000,ki_scaled=26000)))
        self.assertFalse(self.r.apply_pending(self.pi,2490,.25,True,10.02));self.assertEqual(self.pi.kp,3e-5)
    def test_worker_generation(self):
        w=EstimatorWorker(Path('unused'),clock=lambda:10);w.epoch=self.e;w.latest=(9.98,self.p)
        self.assertIsNotNone(w.candidate(10));self.assertIsNone(w.candidate(10.2));w.invalidate();self.assertIsNone(w.candidate(10))
    def test_ui_lock_manual_edit(self):
        class B:
            control=Controller(True)
            def request(self,*a):return True
        m=InteractiveModel(B());m.remote_state='DISABLED';m.action('mode:1');self.assertEqual(m.mode,TEST);m.page='Gains'
        self.assertFalse(any(h[-1] in ('kp','ki','gain_apply') for h in scene(m).hits));m.page='Control';self.assertTrue(any(h[-1]=='start' for h in scene(m).hits))
    def test_stage_rounding(self):
        self.assertEqual(staged_pair((1000,26000),(1001,25001)),(1000,26000));self.assertTrue(gain_step_ok(staged_pair((1000,34000),(2251,21251)),(2251,21251)))
if __name__=='__main__':unittest.main()
