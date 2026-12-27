"""Deterministic headless scheduler tests, including actual CAN state machines.
No physical GPIO, SocketCAN, threads or wall-clock waiting in these tests.
"""
import unittest
from unittest.mock import patch
from tempfile import TemporaryDirectory
from scripts.automated_test import Runner, plan, PROFILE, COOLDOWN, MAX_REPORT_LATE
from node1.communication.interactive_backend import Interactive, Controller
from node2.communication.persistent_remote import PersistentRemote
from common.mode_policy import *
from node1.communication.live_monitor import Receiver
from simulation.virtual_adaptive import Wire
from common.can_protocol import *


class Loopback:
    """20 ms emulated Node 2 with real protocol/handshake and scripted speed.
    Not a plant-response simulation; tests timing, sessions and STOP logic.
    """
    def __init__(self):
        self.now=1.;self.next_sample=1.;self.next_master=1.;self.n=0
        self.c=Controller(True,optimized=True);self.r=PersistentRemote(True)
        self.rx=Receiver();self.w=Wire();self.boundary=None
        self.starts=[];self.changes=[];self.stops=[];self.error='';self.inject_stop_at=None
        self.inject_fault_at=None;self.late_next=False;self.refuse_change=False
        self.advance(0.)
    def clock(self):return self.now
    def emit(self,t,i,*a):
        raw=pack_frame(i,encode(i,*a));self.rx.feed(raw,t)
        if i==0x185:self.c.receive_ack(decode(i,encode(i,*a)))
    def advance(self,seconds):
        end=self.now+seconds
        while min(self.next_sample,self.next_master)<=end:
            t=min(self.next_sample,self.next_master); self.now=t
            if self.next_sample<=t:
                with patch('node2.communication.persistent_remote.time.monotonic',return_value=t):self.r.poll(self.w)
                if self.inject_fault_at is not None and t>=self.inject_fault_at:self.r.fail(2)
                for i,a in self.r.replies:self.emit(t,i,*a)
                self.r.replies.clear()
                if self.n%100==0 or self.r.version_requested:self.emit(t,0x203,*COMMISSIONING_PEER_VERSION,1234);self.r.version_requested=False
                if self.n%5==0 or self.r.stop:self.emit(t,0x186,*self.r.status())
                self.emit(t,0x183,self.r.session,0,*BASE_WIRE)
                ref=self.r.ref;flags=EXPERIMENTAL_ELECTRICAL|(0x21 if ref else 0)
                self.emit(t,0x180,self.n%65536,ref,ref,2000 if ref else 0)
                self.emit(t,0x181,self.n%65536,12600,100,2300)
                self.emit(t,0x182,self.n%65536,3000 if ref else 0,UNAVAILABLE,ref)
                self.emit(t,0x184,self.n%65536,round((t-1)*1000),flags)
                self.r.stop=False;self.n+=1;self.next_sample+=.02
            if self.next_master<=t:
                if self.inject_stop_at is not None and t>=self.inject_stop_at:
                    self.c.stop(t,'Injected STOP');self.inject_stop_at=None
                self.c.step(self.rx.snapshot(),t,self.w.send);self.next_master+=.003
        self.now=end
    def sleep(self,seconds):
        if self.late_next:self.late_next=False;seconds+=.1
        self.advance(seconds)
    def test_tick(self):
        self.c.pulse=self.now
        return dict(self.rx.snapshot(),phase=self.c.phase,control_message=self.c.message,session=self.c.session,mode=self.c.mode,gain_pending=self.c.gain_pending is not None,error=self.error)
    def set_test_boundary(self,deadline):self.boundary=deadline
    def scheduled_change(self,target):
        if self.refuse_change:return False
        if not self.c.change(target):return False
        self.c.next_tx=self.now;self.changes.append((self.now,target));return True
    def request(self,action,target=0,mode=0):
        if action=='start':
            ok=self.c.start(target,self.rx.snapshot(),self.now,mode)
            if ok:self.starts.append((self.now,mode,self.c.session))
            return ok
        if action=='stop':self.c.stop(self.now);self.stops.append(self.now);return True
        return False

class Automated(unittest.TestCase):
    def make(self,profile=((2000,3),(2500,3),(1500,3))):
        b=Loopback(); events=[];r=Runner(b,events.append,b.clock,b.sleep,profile);return b,events,r
    def test_profile(self):
        rows,d=plan();self.assertEqual(d,140);self.assertEqual(len(rows),13)
        self.assertEqual(rows[7],(75.,2500,10));self.assertEqual(rows[-1],(125.,2000,15))
    def test_invalid_profiles(self):
        for profile in ([],[(3001,10)],[(0,10)],[(2000,2)],[(2000,10),(2000,10)]):
            with self.assertRaises(ValueError):plan(profile)
    def test_real_state_machine_two_trials(self):
        b,e,r=self.make();r.run((FIXED_MODE,ADAPTIVE_MODE))
        self.assertEqual(len(r.results),2);self.assertNotEqual(b.starts[0][2],b.starts[1][2]);self.assertEqual([x[1] for x in b.starts],[0,1])
        self.assertEqual(b.c.phase,'STOPPED');self.assertEqual(b.r.ref,0);self.assertFalse(b.r.faults)
        self.assertGreaterEqual(b.starts[1][0]-b.stops[0],COOLDOWN)
        for m in ('Fixed','Adaptive'):
            confirmed=[x for x in e if x['mode']==m and x['event']=='TARGET_CONFIRMED']
            self.assertEqual([x['planned_s'] for x in confirmed],[3,6])
            self.assertTrue(all(0<=x['request_late_ms']<=50 and 0<=x['report_late_ms']<=150 for x in confirmed))
            stop=[x for x in e if x['mode']==m and x['event']=='STOP_CONFIRMED'][0];self.assertEqual(stop['planned_s'],9)
            self.assertLess(abs(stop['observed_s']-9),.15)
    def test_reverse_order(self):
        b,e,r=self.make();r.run((ADAPTIVE_MODE,FIXED_MODE));self.assertEqual([x['mode'] for x in r.results],['Adaptive','Fixed'])
    def test_unexpected_stop_never_restarts(self):
        b,e,r=self.make();b.inject_stop_at=8.
        with self.assertRaisesRegex(RuntimeError,'Unexpected controller state'):r.run((FIXED_MODE,ADAPTIVE_MODE))
        self.assertEqual(len(b.starts),1);self.assertFalse(r.results)
    def test_fault_never_restarts(self):
        b,e,r=self.make();b.inject_fault_at=8.
        with self.assertRaisesRegex(RuntimeError,'fault|FAULT'):r.run((FIXED_MODE,ADAPTIVE_MODE))
        self.assertEqual(len(b.starts),1)
    def test_refused_transition_aborts(self):
        b,e,r=self.make();b.refuse_change=True
        with self.assertRaisesRegex(RuntimeError,'Scheduled target refused'):r.run((FIXED_MODE,ADAPTIVE_MODE))
        self.assertEqual(len(b.starts),1)
    def test_missed_deadline(self):
        b,e,r=self.make();r.stationary(.05);b.request('start',2000,FIXED_MODE);sid=b.c.session
        r.confirm(2000,sid,FIXED_MODE,b.clock(),first=True)
        with self.assertRaisesRegex(RuntimeError,'deadline missed'):r.wait_boundary(b.clock()-.1,sid,FIXED_MODE)
    def test_headless_backend_preserves_pending_interlock(self):
        with TemporaryDirectory() as d:
            b=Interactive('can0',d,True);self.assertIsNone(b.test_boundary)
            b.set_test_boundary(13.);self.assertEqual(b.test_boundary,13.)
            self.assertTrue(b.auto_window_open(11.39));self.assertFalse(b.auto_window_open(11.4));self.assertFalse(b.auto_window_open(13.))
            b.set_test_boundary(None);self.assertTrue(b.auto_window_open(13.))
            b.control.phase='RUN';b.control.gain_pending={};b.receiver.latest=(10.,{});b.receiver.status=(10.,{})
            with patch('node1.communication.interactive_backend.time.monotonic',return_value=10.):
                self.assertFalse(b.scheduled_change(2500));b.control.gain_pending=None
                self.assertTrue(b.scheduled_change(2500));self.assertEqual(b.control.next_tx,10.)
                s=b.test_tick();self.assertEqual(b.control.pulse,10.);self.assertEqual(s['phase'],'RUN')
    def test_preflight_requires_real_sensors_and_baseline(self):
        b,e,r=self.make();s=b.test_tick();self.assertTrue(r.ready(s,b.clock()))
        s['latest'][1]['validity']=0x46;self.assertFalse(r.ready(s,b.clock()))
        s['latest'][1]['validity']=EXPERIMENTAL_ELECTRICAL;s['gains'][1]['ki_scaled']=26000;self.assertFalse(r.ready(s,b.clock()))

if __name__=='__main__':unittest.main()
