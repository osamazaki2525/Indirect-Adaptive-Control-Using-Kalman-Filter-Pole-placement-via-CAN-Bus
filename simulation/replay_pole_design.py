#!/usr/bin/env python3
"""Recalculate recorded candidates and replay the matching original CAN groups.
Offline only. Uses the actual v1.4 estimator log to preserve the session boundaries.
"""
import argparse,csv,json,math
from pathlib import Path
from collections import Counter
from node1.control.discrete_pi import design,poles
from node1.estimation.shadow import Shadow,FIELDS
from node1.communication.live_monitor import Receiver
from simulation.verify_estimator import recorded_frames
from simulation.virtual_adaptive import run,write
from common.mode_policy import ADAPTIVE_MODE,FIXED_MODE


def compare(estimator_path,frames_path,out):
    with open(estimator_path,newline='') as f: logged=list(csv.DictReader(f))
    # The worker logs only the samples offered in running sessions, not all CAN groups.
    rx=Receiver(); samples={}; duplicates=set()
    for t,raw in recorded_frames(frames_path):
        row=rx.feed(raw,t)
        if row is not None:
            key=(int(row['sample_seq']),int(row['timestamp_ms']))
            if key in samples: duplicates.add(key)
            samples[key]=row
    result=[]; comparison=[]; est=None; gen=None; counts=Counter(); maxdiff=0.; candidate_mismatch=0; estimate_mismatch=0
    for old in logged:
        key=(int(old['sample_seq']),int(old['timestamp_ms']))
        if key not in samples or key in duplicates: raise ValueError(f'Cannot uniquely match recorded sample {key}')
        if old['generation']!=gen: est=Shadow('MATCHED_CAN_REPLAY'); gen=old['generation']
        r=est.ingest(samples[key]); result.append(r); counts[r['status']]+=1
        if int(old['kf_update'])!=r['kf_update']: estimate_mismatch+=1
        if old['ra_hat_ohm'] and r['ra_hat_ohm']!='':
            maxdiff=max(maxdiff,abs(float(old['ra_hat_ohm'])-r['ra_hat_ohm']),abs(float(old['ke_hat_vs_rad'])-r['ke_hat_vs_rad']))
        if bool(old['candidate_kp'])!=bool(r['candidate_kp']!=''): candidate_mismatch+=1
        if not old['candidate_kp']: continue
        k,tau=map(float,(old['model_gain_rpm_per_duty'],old['model_tau_s'])); d=design(k,tau); p,i=d.quantized; a,b=poles(k,tau,p,i)
        comparison.append(dict(sample_seq=key[0],timestamp_ms=key[1],ra=float(old['ra_hat_ohm']),ke=float(old['ke_hat_vs_rad']),model_k=k,model_tau_s=tau,old_kp=float(old['candidate_kp']),old_ki=float(old['candidate_ki']),new_kp=p,new_ki=i,wn_rad_s=d.wn,pole_radius=max(abs(a),abs(b)),within_manual_range=int(1e-5<=p<=6e-5 and 5e-5<=i<=3.4e-4)))
    write(out/'candidate_comparison.csv',comparison); write(out/'matched_can_replay.csv',result)
    summary=dict(complete_can_groups=len(samples),malformed_can_frames=rx.bad,matched_estimator_rows=len(result),old_candidates=len(comparison),old_negative_kp=sum(r['old_kp']<0 for r in comparison),old_outside_manual=sum(not (1e-5<=r['old_kp']<=6e-5 and 5e-5<=r['old_ki']<=3.4e-4) for r in comparison),new_negative_kp=sum(r['new_kp']<0 for r in comparison),new_outside_manual=sum(not r['within_manual_range'] for r in comparison),new_kp_range=[min(r['new_kp'] for r in comparison),max(r['new_kp'] for r in comparison)],new_ki_range=[min(r['new_ki'] for r in comparison),max(r['new_ki'] for r in comparison)],wn_range=[min(r['wn_rad_s'] for r in comparison),max(r['wn_rad_s'] for r in comparison)],max_quantized_pole_radius=max(r['pole_radius'] for r in comparison),replayed_status=dict(counts),replay_candidate_mismatches=candidate_mismatch,replay_update_mismatches=estimate_mismatch,max_combined_estimate_abs_difference=maxdiff)
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--estimator',required=True,type=Path);p.add_argument('--frames',required=True,type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--virtual',action='store_true'); a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    summary=compare(a.estimator,a.frames,a.out)
    if a.virtual:
        results={}
        for name,mode,scheduled in [('fixed',FIXED_MODE,False),('legacy_adaptive',ADAPTIVE_MODE,False),('scheduled_adaptive',ADAPTIVE_MODE,True)]:
            rows,events,m=run(mode,scheduled=scheduled); write(a.out/(name+'.csv'),rows);write(a.out/(name+'_events.csv'),events);results[name]=m
        summary['virtual']=results
    (a.out/'summary.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2))
if __name__=='__main__': main()
