#!/usr/bin/env python3
"""Offline synthetic indirect adaptive PI test. No GPIO, CAN, or hardware commands.
Nominal model anchored to prior home motor local PWM fit, not a physical identification.
Requires numpy; standard library for CSV and tests.
"""
import argparse, csv, math, unittest
from pathlib import Path
from collections import deque
import numpy as np
from node1.estimation.motor_model import *

def scenario(t):
    # Synthetic parameter steps, repeating reference steps and external load pulses.
    ra,ke=(RA0,KE0) if t<20 else ((1.2*RA0,.92*KE0) if t<45 else (.95*RA0,1.03*KE0))
    ref=2500. if int(t//5)%2==0 else 3000.
    load=.0008 if int(t//3)%2 else 0.
    valid=not (40<=t<48)
    return ra,ke,ref,load,valid

def simulate(mode,seed=71):
    rng=np.random.default_rng(seed);f=Filter();g=BASE.copy() if mode=='baseline' else NOM.copy()
    w=2500/RPM;ref=2500.;v=(RA0/KE0)*((B+KE0**2/RA0)*w+TF);d=.25+(v-V0)/KV;integ=d
    last_update=-1.;rows=[]
    # voltage and current from same pre-update plant state and previous duty
    for n in range(3500):
        t=round(n*DT,8);ra,ke,ref,load,valid=scenario(t)
        v=max(0.,V0+KV*(d-.25));i=(v-ke*w)/ra
        ym=w*RPM+rng.normal(0,2.);vm=v+rng.normal(0,.025);im=i+rng.normal(0,.003)
        updated=f.ingest(t,vm,im,ym/RPM,valid)
        ra_hat,ke_hat=f.x*np.array([RA0,KE0]);candidate=gains(ra_hat,ke_hat)
        old=d;err=ref-ym;applied=False;decision="fixed" if mode not in ("adaptive", "unrestricted") else ("invalid" if not valid else "waiting")
        if mode in ('adaptive','unrestricted') and updated and f.ready and t-last_update>=1.-1e-9:
            proposed=candidate.copy() if mode=="unrestricted" else limited(g,candidate)
            decision="out_of_range" if proposed is None else "unchanged_or_infeasible"
            if proposed is not None and (mode=="unrestricted" or np.max(np.abs(proposed-g))>=1e-8):
                new_integ=d-proposed[0]*err
                if 0<=new_integ<=MAX_D:
                    g=proposed;integ=new_integ;applied=True;last_update=t;decision="applied"
        if not applied:
            trial_i=integ+g[1]*err*DT;trial=g[0]*err+trial_i
            if not ((trial>MAX_D and err>0) or (trial<0 and err<0)):integ=float(np.clip(trial_i,0,MAX_D))
            d=float(np.clip(g[0]*err+integ,0,MAX_D))
        rows.append(dict(mode=mode,time_s=t,reference_rpm=ref,speed_rpm=w*RPM,duty=d,ra_true=ra,ke_true=ke,ra_hat=ra_hat,ke_hat=ke_hat,kp=g[0],ki=g[1],gain_update=int(applied),gain_decision=decision,duty_jump_on_update=d-old if applied else 0.,valid=int(valid),kf_update=int(updated),excitation_ratio=f.ratio,estimator_ready=int(f.ready),load_Nm=load,voltage_v=v,current_a=i,candidate_kp=candidate[0],candidate_ki=candidate[1]))
        # Exact integration with piecewise-constant duty/parameters/load.
        vnew=max(0.,V0+KV*(d-.25));c=B+ke*ke/ra;tau=J/c;ss=(ke*vnew/ra-TF-load)/c
        w=max(0.,ss+(w-ss)*math.exp(-DT/tau))
    return rows

def metrics(rows):
    e=np.array([r['speed_rpm']-r['reference_rpm'] for r in rows]);tail=rows[-1];u=[r for r in rows if r['gain_update']]
    return dict(mode=tail['mode'],rmse_rpm=float(np.sqrt(np.mean(e**2))),mae_rpm=float(np.mean(abs(e))),changed_region_rmse=float(np.sqrt(np.mean(e[1000:]**2))),gain_updates=len(u),kalman_updates=sum(r['kf_update'] for r in rows),invalid_gain_updates=sum(r['gain_update'] for r in rows if not r['valid']),out_of_range_proposals=sum(r['gain_decision']=='out_of_range' for r in rows),max_bumpless_duty_jump=max([abs(r['duty_jump_on_update']) for r in u] or [0]),final_ra=tail['ra_hat'],final_ke=tail['ke_hat'],final_ra_error_pct=100*(tail['ra_hat']/tail['ra_true']-1),final_ke_error_pct=100*(tail['ke_hat']/tail['ke_true']-1),min_duty=min(r['duty'] for r in rows),max_duty=max(r['duty'] for r in rows))

def write(path,rows):
    with open(path,'w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

class Checks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.rows=simulate('adaptive')
    def test_nominal_anchor(self):np.testing.assert_allclose(model(RA0,KE0),(K0,TAU0))
    def test_poles(self):
        kp,ki=gains(RA0,KE0);np.testing.assert_allclose(np.roots([TAU0,1+K0*kp,K0*ki]),[-4,-4],atol=1e-6)
    def test_collinear(self):
        f=Filter()
        for n in range(400):f.ingest(n*DT,4.,.1,250.,True)
        self.assertEqual(f.count,0)
    def test_invalid_hold(self):
        bad=[r for r in self.rows if not r['valid']];self.assertTrue(all(not r['gain_update'] and not r['kf_update'] for r in bad));self.assertEqual(len(set((r['kp'],r['ki'],r['ra_hat'],r['ke_hat']) for r in bad)),1)
    def test_gain_guards(self):
        old=NOM;last=-1.
        for r in self.rows:
            new=np.array([r['kp'],r['ki']]);self.assertTrue(np.all(new>=LO)&np.all(new<=HI))
            if r['gain_update']:
                self.assertGreaterEqual(r['time_s']-last,1-1e-9);self.assertTrue(np.all(abs(new/old-1)<=.25000001));self.assertEqual(r['duty_jump_on_update'],0);last=r['time_s']
            old=new
        self.assertGreater(last,48)
    def test_final_estimation(self):
        m=metrics(self.rows);self.assertLess(abs(m['final_ra_error_pct']),8);self.assertLess(abs(m['final_ke_error_pct']),2)
    def test_fixed(self):
        for mode in ('baseline','nominal'):
            self.assertEqual(len(set((r['kp'],r['ki']) for r in simulate(mode))),1)
    def test_out_of_range(self):
        self.assertIsNone(limited(NOM,np.array([7e-5,2e-4])))
        self.assertTrue(any(r['gain_decision']=='out_of_range' for r in self.rows))
    def test_first_parameter_change(self):
        r=self.rows[1999];self.assertLess(abs(r['ra_hat']/r['ra_true']-1),.05);self.assertLess(abs(r['ke_hat']/r['ke_true']-1),.02)
    def test_duty_limit(self):self.assertTrue(all(0<=r['duty']<=MAX_D for r in self.rows))

class UnrestrictedChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.rows=simulate('unrestricted')
    def test_all_eligible_proposals_applied_exactly(self):
        last=-1.; count=0
        for r in self.rows:
            eligible=r['kf_update'] and r['estimator_ready'] and r['time_s']-last>=1.-1e-9
            self.assertEqual(bool(r['gain_update']),bool(eligible))
            if eligible:
                self.assertEqual(r['kp'],r['candidate_kp']);self.assertEqual(r['ki'],r['candidate_ki'])
                self.assertEqual(r['duty_jump_on_update'],0);last=r['time_s'];count+=1
        self.assertGreater(count,0)
    def test_exceeds_original_gain_limits(self):
        self.assertGreater(max(r['kp'] for r in self.rows),HI[0])
    def test_invalid_hold(self):
        bad=[r for r in self.rows if not r['valid']]
        self.assertTrue(all(not r['gain_update'] and not r['kf_update'] for r in bad))
        self.assertEqual(len(set((r['kp'],r['ki'],r['ra_hat'],r['ke_hat']) for r in bad)),1)
    def test_finite_and_saturation(self):
        self.assertTrue(all(0<=r['duty']<=MAX_D and np.isfinite(r['speed_rpm']) for r in self.rows))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--selftest',action='store_true');p.add_argument('--out',default='results');a=p.parse_args()
    if a.selftest:unittest.main(argv=['selftest'],verbosity=2);return
    out=Path(a.out);out.mkdir(parents=True,exist_ok=True);results=[]
    for mode in ('baseline','nominal','adaptive','unrestricted'):
        rows=simulate(mode);write(out/(mode+'.csv'),rows);results.append(metrics(rows))
    write(out/'metrics.csv',results)
    print('Nominal K,tau:',model(RA0,KE0),'J_eff, Kv, Tf:',J,KV,TF,'PI:',NOM)
    for r in results:print(r)
if __name__=='__main__':main()
