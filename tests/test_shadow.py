import unittest
from node1.estimation.shadow import Shadow, REQUIRED, demo_rows

class Checks(unittest.TestCase):
    def sample(self,n,flags=REQUIRED,**kw):
        r=dict(sample_seq=n&65535,timestamp_ms=(20*n)&0xffffffff,rpm_filtered=2500,motor_v=4,armature_a=.1,validity=flags);r.update(kw);return r
    def test_missing_electrical(self):
        s=Shadow('TEST');r=s.ingest(self.sample(0,0x67));self.assertEqual(r['status'],'BLOCKED');self.assertEqual(r['candidate_kp'],'');self.assertEqual(r['ra_hat_ohm'],'')
    def test_proxy_not_accepted(self):
        s=Shadow('TEST');self.assertEqual(s.ingest(self.sample(0,(REQUIRED&~128)|256))['status'],'BLOCKED')
    def test_invalid_numeric(self):
        for val in ('nan','',None,-32.768):
            self.assertEqual(Shadow('TEST').ingest(self.sample(0,motor_v=val))['status'],'BLOCKED')
    def test_gap(self):
        s=Shadow('TEST');s.ingest(self.sample(0));r=s.ingest(self.sample(2));self.assertEqual(r['status'],'BLOCKED');self.assertEqual(len(s.filter.block),0)
    def test_wrap(self):
        s=Shadow('TEST');s.ingest(self.sample(65535,timestamp_ms=2**32-10));r=s.ingest(self.sample(65536,timestamp_ms=10));self.assertEqual(r['eligible'],1)
    def test_collinear(self):
        s=Shadow('TEST');self.assertTrue(all(not s.ingest(self.sample(n))['kf_update'] for n in range(400)))
    def test_stale(self):
        s=Shadow('TEST');s.ingest(self.sample(0));r=s.stale();self.assertEqual(r['status'],'STALE');self.assertEqual(r['candidate_kp'],'');self.assertEqual(len(s.filter.block),0)
    def test_demo_candidates_and_dropout(self):
        s=Shadow('SYNTHETIC'); rows=[s.ingest(r) for r in demo_rows()]; candidates=[r for r in rows if r['status']=='CANDIDATE'];self.assertGreater(len(candidates),0);self.assertTrue(any(r['within_v09_limits']==0 for r in candidates));self.assertTrue(all(r['status']=='BLOCKED' and r['candidate_kp']=='' and not r['kf_update'] for r in rows[2000:2400]));self.assertTrue(any(r['status']=='CANDIDATE' for r in rows[2400:]))
    def test_reboot_resets_estimate(self):
        s=Shadow('TEST');s.ingest(self.sample(100));s.last_estimate=(3,.01,.1,.001);r=s.ingest(self.sample(0));self.assertEqual(r['ra_hat_ohm'],'')
