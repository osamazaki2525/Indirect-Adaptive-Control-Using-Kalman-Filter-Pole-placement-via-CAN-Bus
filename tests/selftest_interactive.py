import unittest
from unittest.mock import patch
from common.can_protocol import *
from node2.communication.persistent_remote import PersistentRemote, DISABLED, ARMED, RUNNING, FAULT
from node1.communication.interactive_backend import Controller
from tests.selftest_integration import Fake
from node1.ui.touch_ui import InteractiveModel, scene

class RemoteTests(unittest.TestCase):
    def setUp(self):
        self.r=PersistentRemote(); self.s=Fake(); self.clock=patch('node2.communication.persistent_remote.time.monotonic',return_value=1); self.now=self.clock.start(); self.addCleanup(self.clock.stop)
    def put(self,i,*args): self.s.put(i,*args); self.r.poll(self.s)
    def arm(self,sid=7):
        self.put(0x101,sid,1,1,0,1,0); self.assertEqual(self.r.replies[-1][1][3],0)
        self.put(0x100,sid,1,0,1,1); self.assertEqual(self.r.state,ARMED)
        self.put(0x100,sid,2,1000,1,1); self.assertEqual(self.r.state,RUNNING)
    def test_stop_restart_new_session(self):
        self.arm(); self.put(0x080,7,9,0,1,0)
        self.assertEqual((self.r.state,self.r.ref,self.r.session,self.r.last),(DISABLED,0,0,None)); self.assertEqual(self.r.replies[-1][1],(7,9,5,0,0,1))
        self.r.stop=False # after physical output off and telemetry in main loop
        self.put(0x100,7,3,2000,1,1); self.assertEqual(self.r.ref,0)
        self.put(0x101,7,10,1,0,1,0); self.assertEqual(self.r.replies[-1][1][3],7)
        self.arm(8); self.assertEqual(self.r.ref,1000)
    def test_fault_latched(self):
        self.arm(); self.now.return_value=1.51; self.r.poll(self.s); self.assertEqual(self.r.state,FAULT)
        self.put(0x080,7,10,0,1,0); self.assertEqual(self.r.state,FAULT); self.assertEqual(self.r.ref,0)
    def test_limit(self):
        self.arm(); self.put(0x100,7,3,3001,1,1); self.assertEqual(self.r.state,FAULT)
    def test_reject_gain(self):
        self.arm(); self.put(0x110,7,3,3300,15300); self.assertEqual(self.r.replies[-1][1][3],2)
    def test_zero_before_run_and_fresh_sequence(self):
        self.put(0x101,7,1,1,0,1,0); self.put(0x100,7,1,1000,1,1); self.assertEqual(self.r.state,DISABLED)
        self.put(0x100,7,2,0,1,1); self.put(0x100,7,3,1000,1,1); self.put(0x100,7,3,2000,1,1); self.assertEqual(self.r.ref,1000)
    def test_stop_preempts_queued_commands(self):
        self.arm(); self.s.put(0x080,7,8,0,1,0); self.s.put(0x100,7,3,2500,1,1); self.r.poll(self.s); self.assertEqual(self.r.ref,0); self.r.stop=False; self.r.poll(self.s); self.assertEqual(self.r.ref,0)

def snap(t,session=0,state=1,target=0,seq=0,faults=0,boot=12,duty=0):
    return dict(status=(t,dict(session=session,state=state,command_seq=seq,faults=faults,mode=0)),latest=(t,dict(active_target_rpm=target,duty_fraction=duty)),health={0x203:(t,dict(protocol_version=1,major=1,minor=6,patch=0,boot_id=boot))})

class ControllerTests(unittest.TestCase):
    def setUp(self): self.c=Controller(); self.sent=[]
    def step(self,t,s): self.c.step(s,t,lambda *a:self.sent.append(a))
    def ack(self,op,result=0): self.c.receive_ack(dict(session=self.c.session,request=self.c.request,operation=op,result=result))
    def arm(self):
        self.assertTrue(self.c.start(1000,snap(1),1)); sid=self.c.session
        self.step(1,snap(1)); self.assertEqual(self.sent[-1][0],0x101)
        self.ack(1); self.step(1.05,snap(1.05,sid)); self.assertEqual(self.sent[-1][0:1],(0x100,)); self.assertEqual(self.sent[-1][3],0)
        self.step(1.1,snap(1.1,sid,2)); self.assertEqual(self.sent[-1][3],1000); self.assertEqual(self.c.phase,'RUN'); return sid
    def test_start_change_stop(self):
        sid=self.arm(); self.c.pulse=1.2; self.step(1.21,snap(1.21,sid,3,1000,self.c.seq)); self.assertIn('confirmed',self.c.message)
        self.assertTrue(self.c.change(2000)); self.step(1.32,snap(1.32,sid,3,1000,self.c.seq)); self.assertEqual(self.sent[-1][3],2000)
        self.c.stop(1.33); self.step(1.33,snap(1.33,sid,3,2000,self.c.seq)); self.assertEqual(self.sent[-1][0],0x080)
        self.ack(5); self.step(1.4,snap(1.4)); self.assertEqual(self.c.phase,'STOPPED'); self.assertTrue(self.c.start(1000,snap(1.41),1.41)); self.assertNotEqual(self.c.session,sid)
    def test_ui_lease_stops(self):
        sid=self.arm(); self.step(1.46,snap(1.46,sid,3,1000,self.c.seq)); self.assertEqual(self.sent[-1][0],0x080); self.assertEqual(self.c.phase,'STOPPING')
    def test_stale_data_stops(self):
        sid=self.arm(); self.c.pulse=1.5; self.step(1.5,snap(1.1,sid,3,1000,self.c.seq)); self.assertEqual(self.c.phase,'STOPPING')
    def test_stop_requires_ack_and_fresh_state(self):
        sid=self.arm(); self.c.stop(1.2); self.step(1.2,snap(1.2)); self.assertEqual(self.c.phase,'STOPPING'); self.ack(5); self.step(1.3,snap(1.1)); self.assertEqual(self.c.phase,'STOPPING'); self.step(2.21,snap(2.21)); self.assertEqual(self.c.phase,'LOCKED'); self.assertFalse(self.c.start(1000,snap(2.21),2.21))
    def test_invalid_start(self):
        self.assertFalse(self.c.start(3001,snap(1),1)); self.assertFalse(self.c.start(1000,snap(1,session=5),1)); self.assertFalse(self.c.start(1000,snap(1),2)); self.assertEqual(self.sent,[])
    def test_wrong_ack(self):
        self.c.start(1000,snap(1),1); self.c.receive_ack(dict(session=self.c.session,request=(self.c.request+1)%65536,operation=1,result=0)); self.step(1,snap(1,self.c.session)); self.assertEqual(self.c.phase,'SESSION')
    def test_peer_reboot_stops(self):
        sid=self.arm(); self.step(1.2,snap(1.2,sid,3,1000,self.c.seq,boot=13)); self.assertEqual(self.c.phase,'STOPPING')

class UITests(unittest.TestCase):
    def test_limits_and_stop_on_all_pages(self):
        class B:
            def request(self,*a): return True
        m=InteractiveModel(B()); m.target=3000; m.action('plus'); self.assertEqual(m.target,3000)
        m.action('target'); m.edit_value='3001'; m.action('key:OK'); self.assertTrue(m.edit_error); self.assertEqual(m.target,3000)
        m.action('stop'); self.assertIsNone(m.edit_key)
        for p in ('Control','Status','Data'):
            m.page=p; self.assertTrue(any(hit[-1]=='stop' for hit in scene(m).hits))
        m.action('system'); self.assertTrue(any(hit[-1]=='stop' for hit in scene(m).hits))

if __name__=='__main__': unittest.main()
