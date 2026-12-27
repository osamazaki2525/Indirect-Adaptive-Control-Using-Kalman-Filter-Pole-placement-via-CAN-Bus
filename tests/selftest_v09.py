"""Offline regression and policy tests. No physical motor or CAN interface."""
import unittest
from unittest.mock import patch
from tests.selftest_integration import Fake
from tests.selftest_interactive import snap
from node2.communication.persistent_remote import PersistentRemote, DISABLED, RUNNING, FAULT
from node2.control.control_core import PI
from common.mode_policy import *
from node1.communication.interactive_backend import Controller
from node1.ui.touch_ui import InteractiveModel, scene, MANUAL, TEST, FIXED, field_error

class Modes(unittest.TestCase):
    def setUp(self):
        self.r=PersistentRemote(); self.s=Fake(); self.pi=PI()
        p=patch('node2.communication.persistent_remote.time.monotonic',return_value=1.); self.clock=p.start(); self.addCleanup(p.stop)
    def put(self,i,*a): self.s.put(i,*a); self.r.poll(self.s)
    def arm(self,mode=2):
        self.put(0x101,7,1,1,0,1,0); self.put(0x101,7,2,2,mode,1,0)
        self.put(0x100,7,1,0,1,1); self.put(0x100,7,2,3000,1,1)
    def test_manual_wider_gain(self):
        self.arm(); self.put(0x110,7,1,3600,20000)
        self.assertTrue(self.r.apply_pending(self.pi,2995,.28,True,1.))
        self.assertAlmostEqual(self.pi.kp*5+self.pi.integral,.28)
        self.assertEqual(self.r.applied_update,1)
    def test_adaptive_reserved(self):
        self.put(0x101,7,1,1,0,1,0); self.put(0x101,7,2,2,1,1,0)
        self.assertEqual(self.r.replies[-1][1][3],2); self.assertEqual(self.r.mode,0)
        self.r.mode=1; self.r.state=RUNNING; self.put(0x110,7,1,3300,15300)
        self.assertEqual(self.r.replies[-1][1][3],2)
    def test_max_relative_step(self):
        self.arm(); self.put(0x110,7,1,6000,34000)
        self.assertFalse(self.r.apply_pending(self.pi,3000,.28,True,1.)); self.assertEqual(self.r.replies[-1][1][3],3)
        self.assertEqual(self.pi.kp,.00003)
    def test_bad_pair(self):
        self.arm(); self.put(0x110,7,1,999,17000); self.assertEqual(self.r.replies[-1][1][3],3)
    def test_fault_reset_requires_safe_and_no_restart(self):
        self.arm(); self.clock.return_value=1.51; self.r.poll(self.s)
        self.assertEqual((self.r.state,self.r.ref,self.r.session,self.r.faults),(FAULT,0,0,1))
        self.put(0x101,0,12,3,0,1,0); self.assertEqual(self.r.replies[-1][1][3],7)
        self.r.reset_safe=True; self.put(0x101,0,13,3,0,1,0); self.assertEqual(self.r.replies[-1][1][3],0)
        self.assertEqual((self.r.state,self.r.ref,self.r.session,self.r.faults),(DISABLED,0,0,0))
        self.put(0x100,7,3,3000,1,1); self.assertEqual(self.r.ref,0)
        self.r.fail(0); self.put(0x101,0,13,3,0,1,0); self.assertEqual(self.r.faults,1)
    def test_hard_fault_not_reset(self):
        self.r.fail(2); self.r.reset_safe=True; self.put(0x101,0,12,3,0,1,0); self.assertEqual(self.r.faults,4)
    def test_master_reset_confirm(self):
        c=Controller(); c.phase='LOCKED'; sent=[]; s=snap(1,state=4,faults=1)
        self.assertTrue(c.reset_fault(s,1)); c.step(s,1,lambda *a:sent.append(a)); self.assertEqual(sent[-1][0:2],(0x101,0))
        c.receive_ack(dict(session=0,request=c.request,operation=3,result=0)); c.step(snap(1.1),1.1,lambda *a:sent.append(a)); self.assertEqual(c.phase,'STOPPED'); self.assertEqual(c.target,0)
        self.assertFalse(any(x[0]==0x100 for x in sent))
    def test_master_adaptive_start_blocked(self):
        c=Controller(); self.assertFalse(c.start(3000,snap(1),1,ADAPTIVE_MODE))
    def test_ui_modes(self):
        class B:
            def __init__(self): self.calls=[]
            def request(self,*a): self.calls.append(a); return True
        b=B(); m=InteractiveModel(b); m.remote_state='DISABLED'; m.action('Gains'); m.action('mode:2'); self.assertEqual(m.mode,MANUAL)
        m.action('kp'); m.edit_value='0.000040'; m.action('key:OK'); self.assertEqual(m.kp,.00004)
        m.action('mode:1'); self.assertEqual(m.mode,TEST); m.action('kp'); m.action('preset:B'); m.action('gain_apply'); m.action('start'); self.assertEqual(b.calls,[])
        self.assertFalse(any(h[-1] in ('kp','ki','gain_apply') for h in scene(m).hits))
        m.action('mode:0'); self.assertEqual(m.mode,FIXED); m.page='Faults'; self.assertTrue(any(h[-1]=='stop' for h in scene(m).hits))
    def test_ranges(self):
        self.assertTrue(manual_pair((1000,34000))); self.assertFalse(manual_pair((0,17000)))
        self.assertFalse(field_error('kp',.00006,MANUAL)); self.assertTrue(field_error('kp',.00006001,MANUAL)); self.assertTrue(field_error('ki',.0002,TEST))
if __name__=='__main__': unittest.main()
