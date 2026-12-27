#!/usr/bin/env python3
"""Offline v1.9 investigation. Raw data files are supplied by the experimenter.
Requires numpy, pandas and scipy (offline only); never opens CAN or GPIO.
Fit PWM-to-speed model on FIXED transitions; validate on ADAPTIVE transitions.
Local model simulations are not a physical performance or safety guarantee.
"""
import argparse, csv, itertools, json, math
from pathlib import Path
from collections import Counter
import numpy as np
import pandas as pd
from scipy.optimize import least_squares
from node1.control.discrete_pi import design_optimized, design_v19, poles, TS
from node1.estimation.shadow import Shadow
from simulation.virtual_adaptive import run, write
from common.mode_policy import ADAPTIVE_MODE,FIXED_MODE
from simulation.validate_v17 import uncertain_radius

ALPHA = -math.expm1(-2*math.pi*10*TS)

def windows(motor,schedule,mode):
    out=[]
    for r in schedule[(schedule.event=='TARGET_CONFIRMED') & (schedule['mode']==mode)].itertuples():
        t=r.node2_timestamp_ms
        pre=motor[(motor.timestamp_ms>=t-1000)&(motor.timestamp_ms<t)]
        sub=motor[(motor.timestamp_ms>=t)&(motor.timestamp_ms<t+3000)]
        if len(pre)!=50 or len(sub)!=150 or sub.session.nunique()!=1 or int(sub.session.iloc[0])!=r.session:
            raise ValueError(f'Incomplete transition window: {mode}, stage {r.stage}')
        if not (pre.encoder_valid.eq(1).all() and sub.encoder_valid.eq(1).all()):
            raise ValueError('Invalid encoder observation in transition window')
        duty0=float(pre.pwm_applied_percent.median()/100); speed0=float(pre.rpm_filtered.median())
        out.append(dict(u=sub.pwm_applied_percent.to_numpy()/100-duty0,y=sub.rpm_filtered.to_numpy()-speed0,
                        stage=int(r.stage),rpm=int(r.target_rpm),previous=int(pre.target_rpm.iloc[-1]),duty0=duty0))
    return out

def prediction(params,u):
    k,tu,td=params; y=yf=0.; result=[]
    for duty in u:
        result.append(yf); target=k*duty; tau=tu if target>=y else td
        y+=(target-y)*(-math.expm1(-TS/tau)); yf+=ALPHA*(y-yf)
    return np.array(result)

def rmse(e): return float(np.sqrt(np.mean(np.square(e))))

def fit_model(motor,schedule):
    train=windows(motor,schedule,'Fixed'); valid=windows(motor,schedule,'Adaptive')
    fit=least_squares(lambda p:np.concatenate([prediction(p,w['u'])-w['y'] for w in train]),
                      [19000,.15,.15],bounds=([5000,.02,.02],[35000,1,1]),loss='soft_l1',f_scale=40)
    if not fit.success: raise RuntimeError(fit.message)
    stages=[]
    for name,ws in [('Fixed_train',train),('Adaptive_holdout',valid)]:
        for w in ws: stages.append(dict(split=name,stage=w['stage'],target_rpm=w['rpm'],n=len(w['y']),rmse_rpm=rmse(prediction(fit.x,w['u'])-w['y'])))
    return fit.x,train,dict(k_rpm_per_duty=float(fit.x[0]),tau_up_s=float(fit.x[1]),tau_down_s=float(fit.x[2]),
                           fixed_train_rmse_rpm=rmse(np.concatenate([prediction(fit.x,w['u'])-w['y'] for w in train])),
                           adaptive_holdout_rmse_rpm=rmse(np.concatenate([prediction(fit.x,w['u'])-w['y'] for w in valid])),
                           windows_each=len(train),samples_each=sum(len(w['u']) for w in train)),stages

def sweep(params,train,est):
    # Illustrative grid around empirical fit, including distinct acceleration/deceleration lags.
    # Only actual scheduled speed transitions; initial duty from each Fixed operating point.
    k0,tu0,td0=params
    nominal=est[(est.status=='EXP_CANDIDATE') & est.model_tau_s.notna()]
    khat=float(nominal.model_gain_rpm_per_duty.median())
    th=np.quantile(nominal.model_tau_s,[0,.5,1])
    cases=np.array([(k,tu,td,tau,w['rpm']-w['previous'],w['duty0']) for k,tu,td,tau,w in itertools.product(
        [k0*.9,k0,k0*1.1],[tu0*.82,tu0,tu0*1.2],[td0*.82,td0,td0*1.18],th,train)])
    k,tu,td,tau,ref,u0=cases.T; a=np.exp(-TS/tau);b=khat*(1-a)
    def evaluate(name,slow=None,fast=None,cap=None):
        if slow is None: kp=np.ones(len(k))*3e-5;ki=np.ones(len(k))*1.7e-4
        else:
            r1=np.exp(-slow*TS);r2=np.exp(-fast*TS/tau)
            if cap is not None:r2=np.maximum(r2,(a-b*cap)/r1)
            if np.any((r2<=0)|(r2>=1)):return None
            kp=np.round((a-r1*r2)/b*1e8)/1e8;ki=np.round((1-r1)*(1-r2)/(b*TS)*1e8)/1e8
        if np.any((kp<1e-5)|(kp>6e-5)|(ki<5e-5)|(ki>3.4e-4)):return None
        y=np.zeros(len(k));yf=y.copy();integ=u0.copy();ys=[]
        for n in range(250):
            ys.append(yf.copy()); e=ref-yf;p=kp*e;candidate=integ+ki*e*TS;trial=p+candidate
            integ=np.where(((trial>.65)&(e>0))|((trial<0)&(e<0)),integ,np.clip(candidate,0,.65))
            duty=np.clip(p+integ,0,.65);equilibrium=k*(duty-u0);tc=np.where(equilibrium>=y,tu,td)
            y+=(equilibrium-y)*(-np.expm1(-TS/tc));yf+=ALPHA*(y-yf)
        yy=np.array(ys);e=yy-ref;ov=np.maximum(0,(e*np.sign(ref)).max(axis=0))
        reached=yy*np.sign(ref)>=.9*abs(ref);rise=np.where(reached.any(axis=0),reached.argmax(axis=0)*TS,5.)
        # 2% OF THE STEP amplitude (not final absolute RPM); floor at 20 RPM.
        settle=np.max(np.where(abs(e)>np.maximum(20,.02*abs(ref)),np.arange(len(yy))[:,None]*TS,0),axis=0)+TS
        return dict(design=name,slow_rate=slow,fast_factor=fast,cases=len(k),rmse_rpm=rmse(e),mean_overshoot_rpm=float(ov.mean()),worst_overshoot_rpm=float(ov.max()),mean_response_s=float(rise.mean()),mean_settling_s=float(settle.mean()),kp_min=float(kp.min()),kp_max=float(kp.max()),ki_min=float(ki.min()),ki_max=float(ki.max()))
    rows=[evaluate('Fixed'),evaluate('v18',2.8,1.1),evaluate('v19',2.1,1.375,5.5e-5)]
    for slow,fast in itertools.product((1.4,1.6,1.8,2.,2.1,2.2,2.4,2.6,2.8,3.),(1.05,1.1,1.15,1.2,1.25,1.3,1.35,1.375,1.4,1.45)):
        r=evaluate('alternative',slow,fast,5.5e-5)
        if r: rows.append(r)
    return rows

def replay(samples,est,motor):
    # Exact estimator epochs and identical measured observations, no speed counterfactual.
    keys=lambda r:(int(r['sample_seq']),int(r['timestamp_ms']))
    by={keys(r):r for r in samples.to_dict('records')}; nodes={keys(r):r for r in motor.to_dict('records')}
    if len(by)!=len(samples) or len(nodes)!=len(motor):raise ValueError('duplicate sample key')
    report={};out=[]
    for profile in ('v18','v19'):
        gen=None; rows=[]; mismatch=0; mismatched_estimates=0
        for old in est.to_dict('records'):
            if gen!=old['generation']:
                gen=old['generation']; sh=Shadow('MATCHED_REPLAY',optimized=True,design_profile=profile)
            r=sh.ingest(by[keys(old)]);r['generation']=gen;mode=int(nodes[keys(old)]['mode']);r['mode']=mode
            if profile=='v18':
                mismatch+=int(r['status']!=old['status'] or r['kf_update']!=old['kf_update'])
                if r['kf_update']:
                    mismatched_estimates+=int(not math.isclose(r['ra_hat_ohm'],old['ra_hat_ohm'],abs_tol=1e-10) or not math.isclose(r['ke_hat_vs_rad'],old['ke_hat_vs_rad'],abs_tol=1e-12))
            rows.append(r)
        a=[r for r in rows if r['mode']==1]; c=[r for r in a if r['status']=='EXP_CANDIDATE']; u=[r for r in a if r['kf_update']]
        start=int(motor[(motor['mode']==1)&(motor.state==3)].timestamp_ms.min())
        report[profile]=dict(records=len(a),updates=len(u),candidates=len(c),design_blocked=sum(r['status']=='DESIGN_BLOCKED' for r in a),
                            first_candidate_delay_s=(c[0]['timestamp_ms']-start)/1000,
                            kp_range=[min(r['candidate_kp'] for r in c),max(r['candidate_kp'] for r in c)],
                            ki_range=[min(r['candidate_ki'] for r in c),max(r['candidate_ki'] for r in c)],
                            final_ra=u[-1]['ra_hat_ohm'],final_ke=u[-1]['ke_hat_vs_rad'],
                            max_local_pole_radius=max(max(abs(p) for p in poles(r['model_gain_rpm_per_duty'],r['model_tau_s'],r['candidate_kp'],r['candidate_ki'])) for r in c))
        if profile=='v18':report[profile].update(baseline_status_mismatches=mismatch,baseline_estimate_mismatches=mismatched_estimates)
        for r in c:out.append(dict(profile=profile,timestamp_ms=r['timestamp_ms'],ra=r['ra_hat_ohm'],ke=r['ke_hat_vs_rad'],k=r['model_gain_rpm_per_duty'],tau=r['model_tau_s'],kp=r['candidate_kp'],ki=r['candidate_ki'],method=r['design_method']))
    return report,out

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('motor','schedule','samples','estimator','out'):p.add_argument('--'+name,required=True,type=Path)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    m,s,c,e=[pd.read_csv(x) for x in (a.motor,a.schedule,a.samples,a.estimator)]
    params,train,fit,fit_stages=fit_model(m,s);write(a.out/'fit_stages.csv',fit_stages)
    sweeps=sweep(params,train,e);write(a.out/'pole_sweep.csv',sweeps)
    rep,candidates=replay(c,e,m);write(a.out/'candidate_replay.csv',candidates)
    virt=[]
    for seed in (71,13,101):
        for name,mode,profile in [('Fixed',FIXED_MODE,'v18'),('v18',ADAPTIVE_MODE,'v18'),('v19',ADAPTIVE_MODE,'v19')]:
            rows,events,metrics=run(mode,seed=seed,scheduled=True,commissioning=True,optimized=True,design_profile=profile)
            virt.append(dict(design=name,seed=seed,design_blocked=sum(r['candidate_status']=='DESIGN_BLOCKED' for r in rows),**metrics))
    write(a.out/'virtual_metrics.csv',virt)
    # Broader *linearized* stability grid includes prior physical-model assumptions,
    # empirical fit neighborhood, feedback filter and extra command delay.
    pairs=set((r['kp'],r['ki']) for r in candidates if r['profile']=='v19')
    radii=[uncertain_radius(k,t,kp,ki,d) for (kp,ki),k,t,d in itertools.product(pairs,(9000,11600,18000,20096,22000),(.09,.17,.266,.39,.46),(0,1,2))]
    result=dict(fit=fit,transition_simulation=sweeps[:3],alternative_designs_evaluated=len(sweeps)-3,replay=rep,
                virtual=virt,linear_grid=dict(cases=len(radii),unstable=sum(r>=1 for r in radii),max_radius=max(radii)),
                limitations='Fixed fit on 3 s transitions, checked on Adaptive recorded duty; uses baseline speed/duty at each transition. Not a calibrated physical plant. Robust loss, all window samples included in reported RMSE. Local simulations start from steady operating points, hold model estimates constant per step, do not replay physical response under new gains. Grid is illustrative, not a confidence interval. Live physical experiment required.')
    (a.out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
