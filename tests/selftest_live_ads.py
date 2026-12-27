import unittest, math
from node2.sensors.sensor_live import *
from node1.communication.live_monitor import Receiver
from common.can_protocol import pack_frame, encode
from node1.estimation.shadow import Shadow, REQUIRED
class Tests(unittest.TestCase):
    def test_grounded(self):
        self.assertEqual(motor_fields(0,False,True),(-32768,0))
        self.assertFalse(ads_ok(2,False))
    def test_live(self):
        self.assertEqual(motor_fields(3.91,True,True),(3910,0x208))
        self.assertTrue(ads_ok(3.91,True))
        self.assertEqual(motor_fields(15,True,True),(-32768,0))
        self.assertEqual(motor_fields(3.91,True,False),(-32768,0))
        self.assertFalse(ads_ok(math.nan,True))
    def test_wire_proxy(self):
        rx=Receiver(); est=Shadow('TEST'); result=None
        for n in range(600):
            rpm=2000 if (n//30)%2 else 3000
            i=.17 if (n//50)%2 else .10
            v=3.337619*i+.013674*rpm*math.pi/30
            mv,flags=motor_fields(v,True,True)
            for k,(cid,vals) in enumerate([(0x180,(n,rpm,rpm,3000)),(0x181,(n,12600,round(i*1000),2300)),(0x182,(n,mv,-32768,rpm)),(0x184,(n,n*20,flags|0x67))]):
                row=rx.feed(pack_frame(cid,encode(cid,*vals)),n*.02+k*.001)
            self.assertIsNone(row['armature_a']); self.assertIsNotNone(row['motor_v'])
            result=est.ingest(row)
            self.assertNotEqual(result['status'],'CANDIDATE')
        self.assertGreater(est.total_updates,0)
        self.assertGreater(est.counts['EXP_CANDIDATE'],0)
    def test_missing_current(self):
        row=dict(sample_seq=0,timestamp_ms=0,validity=0x249,rpm_filtered=2000,motor_v=4,supply_a=.1)
        self.assertEqual(Shadow('TEST').ingest(row)['status'],'BLOCKED')
if __name__=='__main__': unittest.main()
