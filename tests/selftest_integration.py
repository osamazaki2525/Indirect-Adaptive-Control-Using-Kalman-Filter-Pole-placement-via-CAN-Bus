import unittest
from unittest.mock import patch
from collections import deque
from common.can_protocol import *
from node2.communication.remote_base import Remote,DISABLED,ARMED,RUNNING,FAULT
from node1.communication.measurement_groups import Groups
from node2.control.control_core import PI
class Fake:
    def __init__(self): self.q=deque()
    def put(self,i,*args): self.q.append(pack_frame(i,encode(i,*args)))
    def recv(self,n):
        if not self.q: raise BlockingIOError
        return self.q.popleft()
class Tests(unittest.TestCase):
    def test_remote(self):
        r=Remote(); s=Fake()
        with patch('node2.communication.remote_base.time.monotonic',return_value=1):
            s.put(0x100,5,1,2000,1,1); r.poll(s); self.assertEqual(r.state,DISABLED)
            s.put(0x101,5,1,1,0,1,0); r.poll(s); self.assertEqual(r.replies[-1][1][3],0)
            s.put(0x100,5,1,2000,1,1); r.poll(s); self.assertEqual(r.state,DISABLED)
            s.put(0x100,5,1,0,1,1); r.poll(s); self.assertEqual(r.state,ARMED)
            s.put(0x100,5,2,2000,1,1); r.poll(s); self.assertEqual(r.state,RUNNING)
            s.put(0x100,5,2,6000,1,1); r.poll(s); self.assertEqual(r.ref,2000)
            s.put(0x100,6,3,6000,1,1); r.poll(s); self.assertEqual(r.ref,2000)
            s.put(0x110,5,1,5000,18000); r.poll(s); self.assertEqual(r.replies[-1][1][3],2)
        with patch('node2.communication.remote_base.time.monotonic',return_value=1.51):
            s.put(0x100,5,3,2000,1,1); r.poll(s); self.assertEqual(r.state,FAULT); self.assertEqual(r.ref,0)
    def test_stop(self):
        r=Remote(); s=Fake(); s.put(0x080,99,2,0,1,0); r.poll(s); self.assertTrue(r.stop); self.assertEqual(r.ref,0)
    def test_groups(self):
        g=Groups()
        for seq in (65535,0,2):
            for i,vals in [(0x180,(seq,3000,3000,2800)),(0x181,(seq,12600,130,2200)),(0x182,(seq,UNAVAILABLE,UNAVAILABLE,3000)),(0x184,(seq,100,0x67))]:
                result=g.add(i,decode(i,encode(i,*vals)),1)
            self.assertIsNotNone(result)
        self.assertEqual(g.complete,3); self.assertEqual(g.gaps,1)
    def test_pi(self):
        p=PI()
        for _ in range(1000): self.assertLessEqual(p.step(6000,0,.02)[0],.65)
        self.assertEqual(p.step(0,0,.02)[0],0); self.assertEqual(p.integral,0)
if __name__=='__main__': unittest.main()
