#!/usr/bin/env python3
"""Offline replay and synthetic tests; never opens CAN, GPIO or hardware."""
import argparse,csv,json,math
from pathlib import Path
from collections import Counter
import numpy as np
from node1.estimation.shadow import Shadow,FIELDS
from simulation.virtual_adaptive import run,write
from simulation.replay_commissioning import run as handoff
from common.mode_policy import FIXED_MODE,ADAPTIVE_MODE
from node1.control.discrete_pi import TS,poles

def load(p):
    with open(p,newline='') as f:return list(csv.DictReader(f))

def uncertain_radius(k,tau,kp,ki,delay):
    """Linearized plant with 10 Hz measured-speed LPF and optional command delay."""
    a=math.exp(-TS/tau); b=k*(1-a); alpha=1-math.exp(-2*math.pi*10*TS)
    def step(x):
        y,yf,integ=x[:3]; integ-=ki*TS*yf; u=integ-kp*yf
        yn=a*y+b*(x[3] if delay else u); fn=(1-alpha)*yf+alpha*yn
        return np.array([yn,fn,integ]+(list(x[4:])+[u] if delay else []))
    return float(max(abs(np.linalg.eigvals(np.column_stack([step(x) for x in np.eye(3+delay)])))))

def replay(samples,estimator,motor,out):
    rows=load(samples); original=load(estimator); nodes=load(motor)
    keys=lambda r:(r['sample_seq'],r['timestamp_ms'])
    by={keys(r):r for r in rows}; motorby={keys(r):r for r in nodes}
    if len(by)!=len(rows) or len(motorby)!=len(nodes):raise ValueError('duplicate sample key')
    start=min(int(r['timestamp_ms']) for r in nodes if r['mode']=='1' and int(r['target_rpm'])>0)
    subset=[r for r in rows if int(r['timestamp_ms'])>=start-1000]
    write(out/'adaptive_samples.csv',subset)
    result={}
    for name,opt in [('v16',False),('v17',True)]:
        gen=None; replayed=[]; candidates=[]; adaptive=[]; mismatches=0
        for old in original:
            if gen!=old['generation']:gen=old['generation'];sh=Shadow('MATCHED_REPLAY',optimized=opt)
            row=sh.ingest(by[keys(old)]); replayed.append(dict(row,generation=gen))
            if not opt and (int(old['kf_update'])!=row['kf_update'] or old['status']!=row['status']):mismatches+=1
            if motorby[keys(old)]['mode']=='1':
                adaptive.append(row)
                if row['status']=='EXP_CANDIDATE':candidates.append(row)
        write(out/(name+'_replay.csv'),replayed)
        updates=[r for r in adaptive if r['kf_update']]
        if not candidates:raise ValueError('No candidates')
        events,hs=handoff(out/'adaptive_samples.csv',out/(name+'_replay.csv'),optimized=opt)
        write(out/(name+'_handoff.csv'),events)
        radii=[]
        # Illustrative grid, not a measured plant uncertainty interval.
        for pair in set((r['candidate_kp'],r['candidate_ki']) for r in candidates):
            for k in (9000,11600,14000):
                for tau in (.09,.13,.17,.22):
                    for d in (0,1,2):radii.append(uncertain_radius(k,tau,*pair,d))
        result[name]=dict(adaptive_start_s=start/1000,adaptive_estimator_records=len(adaptive),kalman_updates=len(updates),candidates=len(candidates),first_candidate_s=candidates[0]['timestamp_ms']/1000,first_candidate_delay_s=(candidates[0]['timestamp_ms']-start)/1000,kp_range=[min(r['candidate_kp'] for r in candidates),max(r['candidate_kp'] for r in candidates)],ki_range=[min(r['candidate_ki'] for r in candidates),max(r['candidate_ki'] for r in candidates)],final_ra=updates[-1]['ra_hat_ohm'],final_ke=updates[-1]['ke_hat_vs_rad'],status_counts=dict(Counter(r['status'] for r in adaptive)),old_replay_mismatches=mismatches if not opt else None,max_candidate_pole_radius=max(max(abs(p) for p in poles(r['model_gain_rpm_per_duty'],r['model_tau_s'],r['candidate_kp'],r['candidate_ki'])) for r in candidates),uncertainty_grid_cases=len(radii),uncertainty_grid_max_radius=max(radii),uncertainty_grid_unstable=sum(r>=1 for r in radii),emulated_handoff=hs)
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--samples',required=True,type=Path);p.add_argument('--estimator',required=True,type=Path);p.add_argument('--motor',required=True,type=Path);p.add_argument('--out',required=True,type=Path);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    r=replay(a.samples,a.estimator,a.motor,a.out);v=[]
    for seed in (71,13,101):
        for name,mode,opt in [('fixed',FIXED_MODE,False),('v16',ADAPTIVE_MODE,False),('v17',ADAPTIVE_MODE,True)]:
            rows,events,m=run(mode,seed=seed,scheduled=True,commissioning=True,optimized=opt);v.append(dict(design=name,seed=seed,**m))
            if seed==71:write(a.out/(name+'_virtual.csv'),rows);write(a.out/(name+'_virtual_events.csv'),events)
    write(a.out/'virtual_metrics.csv',v);summary={'replay':r,'virtual':v,'limits':'Replay holds recorded speed/duty fixed; handoff timing emulated. Synthetic plant is idealized; grid illustrative, no physical stability guarantee.'}
    (a.out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
