"""Release-specific integration checks, offline; no CAN or GPIO access."""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from config import home
from common.mode_policy import BASE_WIRE, manual_pair
from node1.communication.interactive_backend import Controller, MAX_TARGET as MASTER_LIMIT
from node2.communication.persistent_remote import MAX_TARGET as REMOTE_LIMIT
from node2.control.control_core import PI, PPR, TS
from node1.ui.touch_ui import InteractiveModel, scene, TEST, MANUAL, FIXED
from node1.control.discrete_pi import V19_METHOD
from scripts.automated_test import plan
from scripts.analyze_run import analyze

ROOT=Path(__file__).resolve().parents[1]
class Release(unittest.TestCase):
    def cli(self, module,*args):
        return subprocess.run([sys.executable,'-m',module,*args],cwd=ROOT,capture_output=True,text=True,timeout=10)
    def test_home_parameters_and_limits(self):
        self.assertEqual(MASTER_LIMIT,REMOTE_LIMIT);self.assertEqual(MASTER_LIMIT,3000)
        self.assertEqual((PPR,TS,home.OVERSPEED,home.MAX_DUTY),(11,.02,4000,.65))
        p=PI();self.assertEqual(tuple(round(x*1e8) for x in (p.kp,p.ki)),BASE_WIRE)
        self.assertTrue(manual_pair(BASE_WIRE))
    def test_university_rejected_before_hardware(self):
        self.assertFalse(json.loads((ROOT/'config/university.json').read_text())['deployable'])
        for module in ('node1.main','node2.main','scripts.automated_test'):
            r=self.cli(module,'--hardware-profile','university');self.assertEqual(r.returncode,2);self.assertIn('not commissioned',r.stderr)
    def test_help_without_hardware(self):
        for module in ('node1.main','node2.main','scripts.automated_test'):
            r=self.cli(module,'--help');self.assertEqual(r.returncode,0,r.stderr)
    def test_default_plan_does_not_open_can(self):
        r=self.cli('scripts.automated_test');self.assertEqual(r.returncode,0);self.assertIn('Plan only: no CAN or motor access',r.stdout)
        stages,seconds=plan();self.assertEqual(len(stages),13);self.assertEqual(seconds,140)
    def test_ui_modes_and_stop_reachable(self):
        requests=[]; b=SimpleNamespace(control=Controller(True,optimized=True,design_profile='v19'),request=lambda *a:requests.append(a) or True)
        m=InteractiveModel(b);m.remote_state='DISABLED'
        self.assertEqual(b.control.design_method,V19_METHOD)
        for code,mode in ((0,FIXED),(2,MANUAL),(1,TEST)):
            m.action('mode:'+str(code));self.assertEqual(m.mode,mode)
            m.action('start');self.assertEqual(requests[-1],('start',1000,code))
            m.action('stop');self.assertEqual(requests[-1][0],'stop')
        for page in ('Control','Status','Data','Gains','Estimator','Faults'):
            m.page=page;self.assertTrue(any(hit[-1]=='stop' for hit in scene(m).hits),page)
        m.action('kp');self.assertIsNone(m.edit_key)
    def test_physical_evidence_reproducible(self):
        result=analyze(ROOT/'data/evidence/v19_1_fixed_first')
        self.assertEqual(result['trials']['Adaptive']['confirmed_gain_pairs'],80)
        self.assertEqual(result['missed_slots'],0)
        self.assertAlmostEqual(result['trials']['Adaptive']['rmse_after_30s_rpm'],120.11252,places=4)
        self.assertLess(result['trials']['Adaptive']['rmse_after_30s_rpm'],result['trials']['Fixed']['rmse_after_30s_rpm'])
if __name__=='__main__':unittest.main()
