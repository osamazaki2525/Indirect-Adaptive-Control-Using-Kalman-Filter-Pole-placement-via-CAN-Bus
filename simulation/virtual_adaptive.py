#!/usr/bin/env python3
"""Virtual-only integration: real wire codec, receiver, master/remote state machines,
PI and Kalman code. No GPIO, sockets, real-time scheduling or physical output."""
import argparse,csv,json,math
from pathlib import Path
from collections import deque
from unittest.mock import patch
import numpy as np
from simulation.adaptive_sim import DT,RPM,RA0,KE0,B,J,KV,V0,TF,scenario
from common.can_protocol import *
from node2.control.control_core import PI
from node1.communication.live_monitor import Receiver
from node1.communication.interactive_backend import Controller
from node2.communication.persistent_remote import PersistentRemote, RUNNING, DISABLED
from common.mode_policy import ADAPTIVE_MODE, FIXED_MODE
from node1.estimation.shadow import Shadow, REQUIRED

class VirtualMaster(Controller):
    virtual_adaptive=True
class VirtualRemote(PersistentRemote):
    virtual_adaptive=True
class Wire:
    def __init__(self): self.queue=deque()
    def send(self,i,*a): self.queue.append(pack_frame(i,encode(i,*a)))
    def recv(self,n):
        if not self.queue: raise BlockingIOError
        return self.queue.popleft()

def run(mode=ADAPTIVE_MODE,seed=71,scheduled=False,commissioning=False,optimized=False,design_profile='v18'):
    c=Controller(True, optimized=optimized,design_profile=design_profile) if commissioning else VirtualMaster();r=PersistentRemote(True) if commissioning else VirtualRemote();pi=PI();rx=Receiver();wire=Wire();est=Shadow('VIRTUAL_ONLY',schedule_qualified=scheduled,optimized=optimized,design_profile=design_profile);rng=np.random.default_rng(seed)
    boot=1234; duty=0.; w=0.; rows=[]; events=[]; confirmations=0; prev_message=''; old_target=None
    def emit(now,i,*a):
        raw=pack_frame(i,encode(i,*a))
        row=rx.feed(raw,now)
        if i==0x185:
            d=decode(i,encode(i,*a)); c.receive_ack(d)
            if d['operation']==6: events.append(dict(time_s=now-1,event='ACK',update=d['request'],result=d['result'],kp=pi.kp,ki=pi.ki))
        return row
    for n in range(3550):
        t=round(n*DT,8);now=1+t; ra,ke,ref,load,valid=scenario(t); ref=int(ref)
        if t>=70: ref=0
        with patch('node2.communication.persistent_remote.time.monotonic',return_value=now):
            r.poll(wire)
            old=duty
            if r.stop or r.faults or not r.ref:
                duty=0.;pi.reset()
                if r.state==DISABLED and not r.session: pi.kp,pi.ki=3e-5,1.7e-4
            v=max(0.,V0+KV*(duty-.25)); i=(v-ke*w)/ra
            rpm=max(0,round(w*RPM+rng.normal(0,2)))
            r.experimental_ready = bool(valid and rpm>0 and i>0)
            changed=r.apply_pending(pi,rpm,duty,rpm>0 and valid,now)
            if r.ref and not r.faults and not r.stop and not changed: duty=pi.step(r.ref,rpm,DT)[0]
            if changed: assert duty==old
            for ident,args in r.replies: emit(now,ident,*args)
            r.replies.clear()
            if n%50==0 or r.version_requested:
                emit(now,0x203,*c.expected_peer,boot);r.version_requested=False
            emit(now,0x186,*r.status())
            emit(now,0x183,r.session,r.applied_update,gain_to_wire(pi.kp),gain_to_wire(pi.ki))
            flags=(REQUIRED|0x26) if valid else 0x67
            if commissioning:
                from common.mode_policy import EXPERIMENTAL_ELECTRICAL
                flags=(EXPERIMENTAL_ELECTRICAL|0x20|1) if valid else 0x67
            if rpm==0: flags &= ~1
            emit(now,0x180,n,rpm,r.ref,round(duty*10000));emit(now,0x181,n,12600,round(i*1000) if commissioning else 100,2300)
            emit(now,0x182,n,round((v+rng.normal(0,.025))*1000) if valid else UNAVAILABLE,round((i+rng.normal(0,.003))*1000) if valid and not commissioning else UNAVAILABLE,rpm)
            row=emit(now,0x184,n,n*20,flags); s=rx.snapshot()
            candidate={}
            if n==0: assert c.start(ref,s,now,mode)
            c.pulse=now
            if t>=70 and c.phase not in ('STOPPING','STOPPED','LOCKED'): c.stop(now)
            elif c.phase=='RUN' and ref and ref!=c.target: c.change(ref)
            if r.state==RUNNING and c.phase=='RUN':
                candidate=est.ingest(row)
                if c.propose_auto(candidate,s,now,(boot,r.session,r.mode)):
                    p=c.gain_pending;events.append(dict(time_s=t,event='PROPOSAL',update=p['id'],result='',kp=p['pair'][0]/1e8,ki=p['pair'][1]/1e8))
            c.step(s,now,wire.send)
            if c.gain_message!=prev_message and 'applied + confirmed' in c.gain_message:
                confirmations+=1;events.append(dict(time_s=t,event='CONFIRMED',update=r.applied_update,result=0,kp=pi.kp,ki=pi.ki))
            prev_message=c.gain_message
            rows.append(dict(time_s=t,reference_rpm=ref,active_target=r.ref,speed_rpm=w*RPM,duty=duty,valid=int(valid),state=r.state,phase=c.phase,kp=pi.kp,ki=pi.ki,changed=int(changed),ra_hat=candidate.get('ra_hat_ohm',''),ke_hat=candidate.get('ke_hat_vs_rad',''),candidate_kp=candidate.get('candidate_kp',''),candidate_ki=candidate.get('candidate_ki',''),candidate_status=candidate.get('status',''),faults=r.faults))
            r.stop=False
            vnew=max(0.,V0+KV*(duty-.25)); coef=B+ke*ke/ra; tau=J/coef; ss=(ke*vnew/ra-TF-load)/coef
            w=max(0.,ss+(w-ss)*math.exp(-DT/tau))
    proposals=[e for e in events if e['event']=='PROPOSAL'];acks=[e for e in events if e['event']=='ACK'];applied=[e for e in acks if e['result']==0]
    errors=[x['speed_rpm']-x['reference_rpm'] for x in rows if 5<=x['time_s']<70]
    summary=dict(mode=mode,samples=len(rows),proposals=len(proposals),accepted=len(applied),rejected=len(acks)-len(applied),confirmed=confirmations,invalid_updates=sum(x['changed'] for x in rows if not x['valid']),max_kp=max(x['kp'] for x in rows),max_ki=max(x['ki'] for x in rows),rmse_rpm_5_to_70=float(np.sqrt(np.mean(np.square(errors)))),fault_samples=sum(bool(x['faults']) for x in rows),stop_confirmed=c.phase=='STOPPED',final_duty=duty,complete_groups=rx.groups.complete,malformed=rx.bad)
    return rows,events,summary

def write(path,rows):
    if not rows:return
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);p.add_argument('--design-profile',choices=('v18','v19'),default='v19');a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    results=[]
    for name,mode in [('fixed',FIXED_MODE),('adaptive',ADAPTIVE_MODE)]:
        rows,events,m=run(mode,scheduled=True,commissioning=True,optimized=True,design_profile=a.design_profile);write(a.out/(name+'.csv'),rows);write(a.out/(name+'_events.csv'),events);results.append(m)
    (a.out/'summary.json').write_text(json.dumps(results,indent=2));print(json.dumps(results,indent=2))
if __name__=='__main__':main()
