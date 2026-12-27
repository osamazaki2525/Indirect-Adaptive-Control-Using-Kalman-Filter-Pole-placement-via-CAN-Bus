import unittest
from node2.communication.cycle_pacing import Pacer, CycleBudgetError, trim_startup_integral
from node2.control.control_core import PI
from scripts.can_diagnostics import delta
from node1.ui.touch_ui import InteractiveModel

class Clock:
    def __init__(self): self.t=0.
    def now(self): return self.t
    def sleep(self,dt): self.t+=dt

class Tests(unittest.TestCase):
    def test_spacing(self):
        c=Clock(); p=Pacer(1.5,c.now,c.sleep); p.begin(.020); times=[]
        for i in range(8): p.send(lambda x:times.append(c.t),i)
        for a,b in zip(times,times[1:]): self.assertAlmostEqual(b-a,.0015)
        self.assertAlmostEqual(times[-1],.0105)
    def test_deadline(self):
        c=Clock(); p=Pacer(1.5,c.now,c.sleep); p.begin(.003); sent=[]
        for i in range(2): p.send(sent.append,i)
        with self.assertRaises(CycleBudgetError): p.send(sent.append,2)
        self.assertEqual(sent,[0,1]); p.send(sent.append,9,urgent=True); self.assertEqual(sent,[0,1,9])
    def test_oversleep(self):
        c=Clock(); p=Pacer(1.5,c.now,lambda dt:c.sleep(dt+.020)); p.begin(.020); p.send(lambda:None)
        with self.assertRaises(CycleBudgetError): p.send(lambda:self.fail('late send'))
    def test_no_pacing(self):
        c=Clock(); p=Pacer(0,c.now,c.sleep); p.begin(.020); p.send(lambda:None); p.send(lambda:None); self.assertEqual(c.t,0)
    def test_trim_only_on_first_valid_feedback_at_1000(self):
        pi=PI(); pi.integral=.23
        self.assertEqual(trim_startup_integral(pi,1000,True,False),0)
        self.assertEqual(trim_startup_integral(pi,1000,False,True),0)
        self.assertEqual(trim_startup_integral(pi,2000,True,True),0)
        self.assertAlmostEqual(trim_startup_integral(pi,1000,True,True),.05)
        self.assertEqual(pi.integral,.18)
        self.assertEqual(trim_startup_integral(pi,1000,True,True),0)
    def test_counter_unknown_or_reset(self):
        self.assertEqual(delta({'a':2,'b':5,'c':None},{'a':3,'b':1,'c':0}),{'a':1,'b':None,'c':None})
    def test_ui_label(self):
        self.assertEqual(InteractiveModel(None).settings_label(),'FIXED PI / LIVE CONTROL')
