"""Offline v0.8b tests; no GPIO, CAN interface or physical motor is accessed."""
import unittest, time, threading
from unittest.mock import patch
from common.can_protocol import *
from node2.control.control_core import PI
from node2.communication.persistent_remote import PersistentRemote, DISABLED, RUNNING
from node1.communication.interactive_backend import Controller
from tests.selftest_interactive import snap
from tests.selftest_integration import Fake
from node1.communication.live_monitor import Receiver
from node1.ui.touch_ui import InteractiveModel, scene, TEST, FIXED, MANUAL
from node2.communication.telemetry_worker import TelemetryWorker
from node2.communication.cycle_pacing import CycleBudgetError

class GainTests(unittest.TestCase):
    def setUp(self):
        self.r=PersistentRemote(); self.s=Fake(); self.pi=PI()
        p=patch('node2.communication.persistent_remote.time.monotonic',return_value=1.); self.clock=p.start(); self.addCleanup(p.stop)
    def put(self,i,*a): self.s.put(i,*a); self.r.poll(self.s)
    def arm(self):
        self.put(0x101,7,1,1,0,1,0); self.put(0x101,7,2,2,2,1,0)
        self.assertEqual(self.r.mode,2)
        self.put(0x100,7,1,0,1,1); self.put(0x100,7,2,3000,1,1)
        self.assertEqual(self.r.state,RUNNING)
    def test_gain_application_and_bumpless(self):
        self.arm(); self.put(0x110,7,1,3300,15300)
        self.assertIsNotNone(self.r.pending)
        self.assertTrue(self.r.apply_pending(self.pi,2995,.28,True,1.))
        self.assertAlmostEqual(self.pi.kp*5+self.pi.integral,.28)
        self.assertEqual(self.r.replies[-1][1][3],0)
        self.assertEqual(self.r.applied_update,1)
        self.put(0x110,7,2,2700,18700); self.assertEqual(self.r.replies[-1][1][3],5)
        self.put(0x110,7,3,9000,18700); self.assertEqual(self.r.replies[-1][1][3],3)
        self.put(0x110,7,1,3300,15300); self.assertEqual(self.r.replies[-1][1][3],7)
    def test_stop_cancels_pending_and_retires_mode(self):
        self.arm(); self.put(0x110,7,1,3300,15300); self.put(0x080,7,9,0,1,0)
        self.assertEqual((self.r.state,self.r.mode,self.r.session,self.r.pending),(DISABLED,0,0,None))
        self.assertFalse(self.r.apply_pending(self.pi,3000,.28,True,1.))
    def test_mode_locked_running(self):
        self.arm(); self.put(0x101,7,4,2,0,1,0); self.assertEqual(self.r.replies[-1][1][3],7); self.assertEqual(self.r.mode,2)
    def test_invalid_feedback_rejects(self):
        self.arm(); self.put(0x110,7,1,3300,15300); self.assertFalse(self.r.apply_pending(self.pi,3000,.28,False,1.)); self.assertEqual(self.r.replies[-1][1][3],7)

class MasterTests(unittest.TestCase):
    def setUp(self): self.c=Controller(); self.sent=[]
    def s(self,t,session=0,state=1,target=0,mode=0):
        d=snap(t,session,state,target,self.c.seq); d['status'][1]['mode']=mode; d['gains']=(t,dict(session=session,update=0,kp_scaled=3000,ki_scaled=17000)); return d
    def step(self,t,s): self.c.pulse=t; self.c.step(s,t,lambda *a:self.sent.append(a))
    def ack(self,op,result=0,req=None): self.c.receive_ack(dict(session=self.c.session,request=self.c.request if req is None else req,operation=op,result=result))
    def run_manual(self):
        self.assertTrue(self.c.start(3000,self.s(1),1,2)); sid=self.c.session
        self.step(1,self.s(1)); self.ack(1); self.step(1.05,self.s(1.05,sid)); self.assertEqual(self.sent[-1][3:5],(2,2)); self.ack(2)
        self.step(1.1,self.s(1.1,sid,mode=2)); self.assertEqual(self.sent[-1][3],0)
        self.step(1.2,self.s(1.2,sid,2,mode=2)); self.assertEqual(self.c.phase,'RUN'); self.assertEqual(self.sent[-1][3],3000); return sid
    def test_ack_and_report_both_required(self):
        sid=self.run_manual(); s=self.s(1.3,sid,3,3000,2)
        self.assertTrue(self.c.propose_gain((3300,15300),s,1.3)); self.step(1.3,s); self.assertEqual(self.sent[-1][0],0x110)
        self.ack(6,req=1); self.step(1.31,self.s(1.31,sid,3,3000,2)); self.assertIsNotNone(self.c.gain_pending)
        s=self.s(1.32,sid,3,3000,2); s['gains']=(1.32,dict(session=sid,update=1,kp_scaled=3300,ki_scaled=15300)); self.step(1.32,s)
        self.assertIsNone(self.c.gain_pending); self.assertIn('confirmed',self.c.gain_message)
    def test_timeout_disables(self):
        sid=self.run_manual(); s=self.s(1.3,sid,3,3000,2); self.c.propose_gain((3300,15300),s,1.3); self.step(1.3,s)
        self.step(2.81,self.s(2.81,sid,3,3000,2)); self.assertEqual(self.c.phase,'STOPPING'); self.assertEqual(self.sent[-1][0],0x080)
    def test_reject_retains_run(self):
        sid=self.run_manual(); s=self.s(1.3,sid,3,3000,2); self.c.propose_gain((3300,15300),s,1.3); self.step(1.3,s); self.ack(6,5,1)
        self.step(1.31,self.s(1.31,sid,3,3000,2)); self.assertEqual(self.c.phase,'RUN'); self.assertIn('rejected',self.c.gain_message)

class GraphTests(unittest.TestCase):
    def setUp(self): self.r=Receiver()
    def group(self,seq,t,sp,rpm,duty,valid):
        for i,v in [(0x180,(seq,rpm,sp,duty)),(0x181,(seq,12700,40,2300)),(0x182,(seq,UNAVAILABLE,UNAVAILABLE,rpm)),(0x184,(seq,seq*20,valid))]:
            row=self.r.feed(pack_frame(i,encode(i,*v)),t)
        return row
    def test_start_stop_no_edge_graph_and_validity(self):
        rows=[self.group(0,1,0,0,0,0x46),self.group(1,1.02,1000,0,1000,0x46),self.group(2,1.04,1000,900,1800,0x67),self.group(3,1.06,0,800,0,0x67),self.group(4,1.08,0,150,0,0x46),self.group(5,1.10,0,0,0,0x46)]
        self.assertEqual([r['display_rpm'] for r in rows],[0,0,900,800,150,0]); self.assertIsNone(rows[-1]['rpm_filtered']); self.assertEqual(rows[-1]['speed_quality'],'NO_EDGE_ESTIMATE')
        m=InteractiveModel(None); m.page='Data'; m.ingest(dict(self.r.snapshot(True),error='',local={},phase='STOPPED',control_message=''),1.10)
        ops=scene(m).ops; self.assertTrue(any(op[0]=='text' and op[3]=='~0' for op in ops)); self.assertTrue(any(op[0]=='line' and op[2]=='#ffcb79' for op in ops))
        m.ingest(dict(self.r.snapshot(True),error='',local={},phase='STOPPED',control_message=''),3.0); self.assertIsNone(m.display_rpm)
    def test_running_loss_not_zero(self):
        self.group(0,1,0,0,0,0x46); self.group(1,1.02,1000,900,1800,0x67); row=self.group(2,1.04,1000,0,1800,0x46); self.assertIsNone(row['display_rpm'])
    def test_sequence_gap_breaks_line(self):
        self.group(0,1,0,0,0,0x46); self.group(2,1.04,0,0,0,0x46); self.assertIsNone(self.r.trend[-2][1]); self.assertIsNone(self.r.trend[-2][2])
    def test_gain_page_stop_and_presets(self):
        m=InteractiveModel(None); m.remote_state='DISABLED'; m.action('Gains'); m.action('gain_mode'); self.assertEqual(m.mode,MANUAL); m.action('preset:B'); self.assertEqual((m.kp,m.ki),(.000033,.000153)); self.assertTrue(any(h[-1]=='stop' for h in scene(m).hits)); m.phase='RUN'; m.action('gain_mode'); self.assertEqual(m.mode,MANUAL)

class WorkerTests(unittest.TestCase):
    def test_paced_batch(self):
        sent=[]; w=TelemetryWorker(lambda i,*v:sent.append((i,time.monotonic())),1.5)
        try:
            w.submit([(i,()) for i in range(4)],time.monotonic()+.2); self.assertTrue(w.done.wait(.2)); w.check(); self.assertEqual([a[0] for a in sent],list(range(4))); self.assertTrue(all(b[1]-a[1]>=.0013 for a,b in zip(sent,sent[1:])))
        finally: self.assertTrue(w.close())
    def test_backlog_rejected(self):
        gate=threading.Event(); w=TelemetryWorker(lambda *a:gate.wait(.15),1.5)
        try:
            w.submit([(1,())],time.monotonic()+.2)
            with self.assertRaises(CycleBudgetError): w.submit([(2,())],time.monotonic()+.2)
        finally: gate.set(); self.assertTrue(w.close())
    def test_expired_batch_fault(self):
        w=TelemetryWorker(lambda *a:self.fail('late send'),1.5)
        try:
            w.submit([(1,())],time.monotonic()-.01); self.assertTrue(w.done.wait(.2))
            with self.assertRaises(CycleBudgetError): w.check()
        finally: self.assertTrue(w.close())
