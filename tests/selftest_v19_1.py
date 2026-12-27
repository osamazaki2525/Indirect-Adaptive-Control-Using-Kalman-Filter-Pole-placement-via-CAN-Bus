"""Deterministic regression of optional telemetry admission and unchanged fail-fast path."""
import unittest,time
from unittest.mock import patch
from node2.communication.cycle_pacing import Pacer,CycleBudgetError
from node2.communication.telemetry_worker import TelemetryWorker,HEALTH_OPTIONAL
from tests.selftest_pacing import Clock

class TimingTests(unittest.TestCase):
    def test_skip_health_before_sleep(self):
        c=Clock(); p=Pacer(1.5,c.now,c.sleep); p.begin(.005); sent=[]
        p.send(sent.append,0x184)
        self.assertFalse(p.send(sent.append,0x200,optional=True))
        self.assertEqual(sent,[0x184]); self.assertEqual(c.t,0)
        self.assertTrue(p.send(sent.append,0x185))
    def test_health_skip_after_oversleep(self):
        c=Clock(); p=Pacer(1.5,c.now,lambda dt:c.sleep(dt+.004)); p.begin(.008); sent=[]
        p.send(sent.append,0x184)
        self.assertFalse(p.send(sent.append,0x200,optional=True)); self.assertEqual(sent,[0x184])
    def test_mandatory_oversleep_faults(self):
        c=Clock(); p=Pacer(1.5,c.now,lambda dt:c.sleep(dt+.02)); p.begin(.020); sent=[]
        p.send(sent.append,0x184)
        with self.assertRaises(CycleBudgetError): p.send(sent.append,0x185)
        self.assertEqual(sent,[0x184])
    def test_late_enqueue_still_faults(self):
        c=Clock(); p=Pacer(1.5,c.now,c.sleep); p.begin(.010)
        with self.assertRaises(CycleBudgetError): p.send(lambda:c.sleep(.011),optional=True)
    def test_only_diagnostics_optional(self):
        self.assertEqual(HEALTH_OPTIONAL,{0x200,0x201,0x202,0x204,0x205,0x206})
        self.assertFalse(HEALTH_OPTIONAL & {0x090,0x180,0x181,0x182,0x183,0x184,0x185,0x186,0x203})
    def test_worker_optional_skip_and_diagnostic(self):
        sent=[]; w=TelemetryWorker(lambda i,*v:sent.append(i),1.5)
        try:
            # Artificially return False on the health frame, while recording admission flag.
            with patch.object(w.pacer,'send',side_effect=lambda fn,i,*v,optional=False: False if optional else (fn(i,*v) or True)):
                w.submit([(0x184,()),(0x200,())],time.monotonic()+.2)
                self.assertTrue(w.done.wait(.2)); w.check()
            self.assertEqual(sent,[0x184]); self.assertEqual(w.optional_skips,1)
            w.submit([(0x185,())],time.monotonic()-.01)
            self.assertTrue(w.done.wait(.2))
            with self.assertRaises(CycleBudgetError): w.check()
            self.assertEqual(w.last_failure['frame_id'],'0x185'); self.assertEqual(w.last_failure['frames_sent'],0)
        finally: self.assertTrue(w.close())
