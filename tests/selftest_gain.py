import unittest
from unittest.mock import patch
from common.can_protocol import *
from node2.control.control_core import PI
from node2.communication.remote_base import Remote, DISABLED, RUNNING, FAULT
from tests.selftest_integration import Fake
from common.gain_test import BASE, PLAN, PAIR_B, PAIR_C
from common.can_init import initialize_can

class GainTests(unittest.TestCase):
    def setUp(self):
        self.r=Remote(True); self.s=Fake(); self.pi=PI()
        self.pi.integral=.28
        self.clock=patch('node2.communication.remote_base.time.monotonic',return_value=1.)
        self.now=self.clock.start(); self.addCleanup(self.clock.stop)
        self.r.session=7
    def put(self,i,*args):
        self.s.put(i,*args); self.r.poll(self.s)
    def ack(self): return self.r.replies[-1][1][3]
    def enable(self):
        self.put(0x101,7,3,2,1,1,0); self.assertEqual(self.ack(),0)
        self.put(0x100,7,1,0,1,1)
        self.put(0x100,7,2,3000,1,1)
        self.assertEqual(self.r.state,RUNNING)
    def test_mode_requires_opt_in(self):
        self.r.gain_test=False
        self.put(0x101,7,3,2,1,1,0); self.assertEqual(self.ack(),2)
        self.assertEqual(self.r.mode,0)
    def test_full_gain_schedule(self):
        self.put(0x110,7,99,*BASE); self.assertEqual(self.ack(),2)
        self.enable()
        last=BASE
        for seq,(t,request,pair,expected) in enumerate(PLAN,3):
            self.now.return_value=t
            # Refresh heartbeat just before polling, as during the actual continuous test.
            self.r.last=t-.01
            self.put(0x100,7,seq,3000,1,1)
            n=len(self.r.replies)
            self.put(0x110,7,request,*pair)
            if expected==0:
                self.assertEqual(len(self.r.replies),n) # no premature success ACK
                self.assertTrue(self.r.apply_pending(self.pi,2990,.28,True,t))
                self.assertAlmostEqual(self.pi.kp*10+self.pi.integral,.28,places=12)
                self.assertEqual(self.r.applied_update,request)
                last=pair
            else:
                self.assertIsNone(self.r.pending)
                self.assertFalse(self.r.apply_pending(self.pi,2990,.28,True,t))
            self.assertEqual(self.ack(),expected)
            self.assertEqual((gain_to_wire(self.pi.kp),gain_to_wire(self.pi.ki)),last)
    def test_invalid_session(self):
        self.enable(); self.put(0x110,8,100,*PAIR_B); self.assertEqual(self.ack(),6)
        self.assertIsNone(self.r.pending)
    def test_unsafe_speed_or_feedback(self):
        self.enable(); self.put(0x110,7,100,*PAIR_B)
        self.assertFalse(self.r.apply_pending(self.pi,2500,.28,True,1))
        self.assertEqual(self.ack(),7)
        self.put(0x110,7,101,*PAIR_C)
        self.assertFalse(self.r.apply_pending(self.pi,3000,.28,False,1))
        self.assertEqual(self.ack(),7)
        self.assertEqual((gain_to_wire(self.pi.kp),gain_to_wire(self.pi.ki)),BASE)
    def test_stop_cancels_pending_application(self):
        self.enable(); self.put(0x110,7,100,*PAIR_B)
        self.put(0x080,7,2,0,1,0)
        self.assertFalse(self.r.apply_pending(self.pi,3000,.28,True,1))
        self.assertTrue(self.r.stop)
        self.assertEqual((gain_to_wire(self.pi.kp),gain_to_wire(self.pi.ki)),BASE)
    def test_watchdog_cancels_pending(self):
        self.enable(); self.put(0x110,7,100,*PAIR_B)
        self.now.return_value=1.51; self.r.poll(self.s)
        self.assertEqual(self.r.state,FAULT)
        self.assertIsNone(self.r.pending)
        self.assertFalse(self.r.apply_pending(self.pi,3000,.28,True,1.51))
    def test_gain_test_speed_cap(self):
        self.enable(); self.put(0x100,7,3,4000,1,1)
        self.assertEqual(self.r.state,FAULT); self.assertEqual(self.r.ref,0)
    def test_integral_infeasible_rejected(self):
        self.assertFalse(self.pi.retune(.000033,.000153,1000,.001))
        self.assertAlmostEqual(self.pi.integral,.28)
        self.assertEqual((gain_to_wire(self.pi.kp),gain_to_wire(self.pi.ki)),BASE)

class InitTests(unittest.TestCase):
    GOOD='3: can0: <NOARP,UP,LOWER_UP,ECHO> mtu 16\n can state ERROR-ACTIVE restart-ms 100\n bitrate 500000 sample-point 0.750\n'
    BAD='3: can0: <NOARP,ECHO> mtu 16\n can state STOPPED restart-ms 0\n bitrate 100000 sample-point 0.850\n'
    @patch('common.can_init.shutil.which',return_value='/usr/sbin/ip')
    @patch('common.can_init.subprocess.run')
    @patch('common.can_init.subprocess.check_output')
    def test_already_configured(self,inspect,run,_):
        inspect.return_value=self.GOOD; initialize_can(); run.assert_not_called()
    @patch('common.can_init.os.geteuid',return_value=1000)
    @patch('common.can_init.shutil.which',return_value='/usr/sbin/ip')
    @patch('common.can_init.subprocess.run')
    @patch('common.can_init.subprocess.check_output')
    def test_configure_and_verify(self,inspect,run,*_):
        inspect.side_effect=[self.BAD,self.GOOD]; initialize_can()
        self.assertEqual(run.call_count,3)
        self.assertEqual(run.call_args_list[1].args[0],['sudo','/usr/sbin/ip','link','set','can0','type','can','bitrate','500000','loopback','off','listen-only','off','restart-ms','100'])
    @patch('common.can_init.subprocess.run')
    @patch('common.can_init.subprocess.check_output')
    def test_failed_verification(self,inspect,run):
        inspect.return_value=self.BAD
        with self.assertRaises(RuntimeError): initialize_can()

if __name__=='__main__': unittest.main()
