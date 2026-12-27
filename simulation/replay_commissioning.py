#!/usr/bin/env python3
"""Offline handoff replay on recorded v1.5 samples/estimates, never opens CAN/GPIO.
Recorded speed/duty are exogenous, not a closed-loop response to the new gains.
Status and ACK scheduling is simulated (one status/report per 20 ms record).
"""
import argparse,csv,json,math
from pathlib import Path
from unittest.mock import patch
from common.can_protocol import *
from common.mode_policy import *
from node2.control.control_core import PI
from node1.communication.interactive_backend import Controller
from node2.communication.persistent_remote import PersistentRemote, DISABLED, RUNNING
from simulation.virtual_adaptive import Wire

def run(samples,estimator,optimized=False):
    with open(samples,newline='') as f: rows=list(csv.DictReader(f))
    with open(estimator,newline='') as f:
        candidates={(int(x['sample_seq']),int(x['timestamp_ms'])):dict(x,kf_update=int(x['kf_update']),sample_seq=int(x['sample_seq']),timestamp_ms=int(x['timestamp_ms'])) for x in csv.DictReader(f) if x['status']=='EXP_CANDIDATE'}
    c=Controller(True, optimized=optimized);r=PersistentRemote(True);pi=PI();wire=Wire();boot=123;events=[];previous_duty=0.;last_message='';applied=0;rejected=0;confirmed=0;max_jump=0.;faults=0;start_done=False;applied_times=[];seen=set()
    for n,x in enumerate(rows):
        row=dict(x)
        for k in ('sample_seq','timestamp_ms','validity','active_target_rpm'): row[k]=int(row[k])
        for k in ('rpm_filtered','duty_fraction','motor_v','supply_a','supply_v'): row[k]=float(row[k]) if row[k] else None
        now=1+row['timestamp_ms']/1000;ref=row['active_target_rpm'];rpm=row['rpm_filtered'] or 0.;valid=row['validity']&EXPERIMENTAL_REQUIRED==EXPERIMENTAL_REQUIRED
        r.experimental_ready=bool(valid)
        with patch('node2.communication.persistent_remote.time.monotonic',return_value=now):
            r.poll(wire)
            if r.stop or r.faults or not r.ref:
                pi.reset()
                if r.state==DISABLED and not r.session: pi.kp,pi.ki=3e-5,1.7e-4
            changed=r.apply_pending(pi,rpm,previous_duty,valid,now)
        if changed:
            applied+=1;applied_times.append(now)
            jump=abs(pi.kp*(r.ref-rpm)+pi.integral-previous_duty);max_jump=max(max_jump,jump)
            assert valid and jump<1e-10
        for i,a in r.replies:
            if i==0x185:
                d=decode(i,encode(i,*a));c.receive_ack(d)
                if d['operation']==6:
                    rejected+=int(d['result']!=0);events.append(dict(time_s=now-1,event='ACK',session=d['session'],update=d['request'],result=d['result'],desired_kp='',desired_ki='',kp=pi.kp,ki=pi.ki,sample_seq=row['sample_seq']))
        r.replies.clear()
        status=decode(0x186,encode(0x186,*r.status()))
        g=decode(0x183,encode(0x183,r.session,r.applied_update,gain_to_wire(pi.kp),gain_to_wire(pi.ki)))
        ver=decode(0x203,encode(0x203,*COMMISSIONING_PEER_VERSION,boot))
        row["active_target_rpm"]=r.ref  # emulated controller command confirmation, not original fixed target
        s=dict(status=(now,status),latest=(now,row),gains=(now,g),health={0x203:(now,ver)})
        if not start_done and n+1<len(rows) and int(rows[n+1]['active_target_rpm'])>0:
            assert c.start(int(rows[n+1]['active_target_rpm']),s,now,ADAPTIVE_MODE);start_done=True
        c.pulse=now
        if start_done and c.phase=='RUN':
            if ref and ref!=c.target: c.change(ref)
            elif not ref and n>0 and int(rows[n-1]['active_target_rpm'])>0: c.stop(now)
        key=(row['sample_seq'],row['timestamp_ms']);p=candidates.get(key)
        if p:
            seen.add(key)
            if c.propose_auto(p,s,now,(boot,r.session,r.mode)):
                q=c.gain_pending;events.append(dict(time_s=now-1,event='PROPOSAL',session=c.session,update=q['id'],result='',desired_kp=wire_to_gain(q['desired'][0]),desired_ki=wire_to_gain(q['desired'][1]),kp=wire_to_gain(q['pair'][0]),ki=wire_to_gain(q['pair'][1]),sample_seq=row['sample_seq']))
        c.step(s,now,wire.send)
        if c.gain_message!=last_message and 'applied + confirmed' in c.gain_message:
            confirmed+=1;events.append(dict(time_s=now-1,event='CONFIRMED',session=r.session,update=r.applied_update,result=0,desired_kp='',desired_ki='',kp=pi.kp,ki=pi.ki,sample_seq=row['sample_seq']))
        last_message=c.gain_message;r.stop=False;previous_duty=row['duty_fraction'];faults+=bool(r.faults)
    proposals=[e for e in events if e['event']=='PROPOSAL']
    m=dict(recorded_samples=len(rows),recorded_candidates=len(candidates),matched_candidates=len(seen),proposed=len(proposals),applied=applied,rejected=rejected,confirmed=confirmed,max_bumpless_duty_jump=max_jump,min_applied_interval_s=min((b-a for a,b in zip(applied_times,applied_times[1:])),default=None),fault_samples=faults,stop_confirmed=c.phase=='STOPPED',final_remote_state=r.state,final_target=r.ref,final_gains=[pi.kp,pi.ki],note='Recorded speed/duty from the original controller; emulated session/ACK/report timing; no motor response predicted.')
    return events,m

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--samples',required=True);p.add_argument('--estimator',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    events,m=run(a.samples,a.estimator)
    with (a.out/'handoff_events.csv').open('w',newline='') as f:
        if events:
            w=csv.DictWriter(f,fieldnames=list(events[0]));w.writeheader();w.writerows(events)
    (a.out/'handoff_summary.json').write_text(json.dumps(m,indent=2));print(json.dumps(m,indent=2))
if __name__=='__main__':main()
