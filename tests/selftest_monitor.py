import unittest, csv
from node1.communication.live_monitor import Receiver
from common.can_protocol import *
from tests.legacy_monitor_ui import MonitorModel, scene

def feed(r,i,vals,t): return r.feed(pack_frame(i,encode(i,*vals)),t)
def group(r,seq,t,valid=0x46):
    for i,vals in [(0x180,(seq,0,0,0)),(0x181,(seq,12600,60,2200)),(0x182,(seq,UNAVAILABLE,UNAVAILABLE,0)),(0x184,(seq,seq*20,valid))]:
        row=feed(r,i,vals,t)
    return row

def snap(r): return dict(r.snapshot(),error='',local={})

class Tests(unittest.TestCase):
    def test_validity(self):
        r=Receiver(); row=group(r,1,1)
        self.assertIsNone(row['rpm_filtered']); self.assertIsNone(row['motor_v']); self.assertIsNone(row['armature_a']); self.assertEqual(row['supply_v'],12.6)
        self.assertIsNone(group(r,2,1.02,0)['supply_v'])
    def test_groups_and_restart(self):
        r=Receiver(); feed(r,0x203,(1,1,1,0,123),1); group(r,100,1.02); group(r,102,1.04); self.assertEqual(r.groups.gaps,1)
        feed(r,0x203,(1,1,1,0,456),1.06); self.assertIsNotNone(group(r,0,1.08)); self.assertEqual(r.groups.gaps,0)
    def test_stale(self):
        r=Receiver(); group(r,1,1); feed(r,0x186,(0,0,0,1,0),1); feed(r,0x183,(0,0,3000,17000),1)
        m=MonitorModel(); m.ingest(snap(r),1.1); self.assertEqual(m.supply_v,12.6); self.assertEqual(m.remote_state,'DISABLED'); self.assertEqual(m.active['kp'],.00003)
        m.ingest(snap(r),3); self.assertIsNone(m.supply_v); self.assertIsNone(m.active); self.assertEqual(m.remote_state,'UNKNOWN')
    def test_no_commands(self):
        m=MonitorModel()
        for a in ('start','stop','apply','target','plus','mode','kp','confirm:poweroff','confirm:restart'):
            m.action(a); self.assertIsNone(m.pending); self.assertIsNone(m.system_request); self.assertEqual(m.target,0)
        for p in ('Control','Status','Data'):
            m.page=p; self.assertTrue(scene(m).ops)
    def test_invalid_and_master_frames(self):
        r=Receiver(); r.feed(b'bad',1); self.assertEqual(r.bad,1)
        feed(r,0x100,(1,1,3000,1,1),1); self.assertEqual(r.rx,0)
    def test_sequence_wrap(self):
        r=Receiver(); group(r,65535,1); group(r,0,1.02); self.assertEqual(r.groups.gaps,0)
if __name__=='__main__': unittest.main()
