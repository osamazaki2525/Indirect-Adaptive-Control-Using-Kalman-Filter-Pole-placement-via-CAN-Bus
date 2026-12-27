"""Headless timed Fixed/Adaptive experiment; no GPIO or direct gain commands.
Default is plan-only. --execute explicitly arms the existing physical controller.
"""
import argparse
import csv
import json
import signal
import time
from pathlib import Path
from common.mode_policy import (FIXED_MODE, ADAPTIVE_MODE, BASE_WIRE,
                         COMMISSIONING_PEER_VERSION, EXPERIMENTAL_ELECTRICAL)

# First block repeats the v1.7 profile. Second block adds time for online adaptation.
PROFILE = ((2000,10),(2500,10),(1500,10),(2500,10),(1500,10),(3000,10),(2000,15),
           (2500,10),(1500,10),(2500,10),(1500,10),(3000,10),(2000,15))
MODE_NAMES = {FIXED_MODE:'Fixed', ADAPTIVE_MODE:'Adaptive'}
POLL = .005
MAX_REQUEST_LATE = .050
MAX_REPORT_LATE = .150
CONFIRM_TIMEOUT = .35
COOLDOWN = 30.
FIELDS = ['event','mode','stage','session','target_rpm','planned_s','request_s',
          'observed_s','node2_timestamp_ms','sample_seq','request_late_ms',
          'report_late_ms','note']


def plan(profile=PROFILE):
    start=0.
    rows=[]
    previous=None
    for rpm,duration in profile:
        if type(rpm) is not int or not 1<=rpm<=3000 or not 3<=duration<=60 or rpm==previous:
            raise ValueError('Unsafe or ambiguous profile stage')
        rows.append((start,rpm,duration)); start+=duration; previous=rpm
    if not rows: raise ValueError('Empty profile')
    return rows,start


class Runner:
    def __init__(self, backend, emit, clock=time.monotonic, sleep=time.sleep, profile=PROFILE):
        self.b=backend; self.emit=emit; self.clock=clock; self.sleep=sleep
        self.stages,self.duration=plan(profile); self.boot=None; self.results=[]

    def poll(self):
        s=self.b.test_tick(); now=self.clock()
        if s['error']: raise RuntimeError('CAN backend: '+s['error'])
        if s['phase']=='LOCKED': raise RuntimeError(s['control_message'])
        d=(s.get('status') or (0,{}))[1]
        if d.get('faults'): raise RuntimeError('Node 2 fault mask '+str(d['faults']))
        v=s.get('health',{}).get(0x203)
        if v:
            boot=v[1]['boot_id']
            if self.boot is not None and boot!=self.boot: raise RuntimeError('Node 2 rebooted')
            if self.boot is None: self.boot=boot
        return s,now

    @staticmethod
    def fresh(s,now):
        return all(s.get(k) and 0<=now-s[k][0]<=.35 for k in ('latest','status'))

    def ready(self,s,now):
        if not self.fresh(s,now) or s['phase'] not in ('IDLE','STOPPED'): return False
        d=s['status'][1]; r=s['latest'][1]
        v=s.get('health',{}).get(0x203); g=s.get('gains')
        if v and tuple(v[1][k] for k in ('protocol_version','major','minor','patch'))!=COMMISSIONING_PEER_VERSION:
            raise RuntimeError('Node 2 must launch with --experimental-adaptive')
        return bool(v and 0<=now-v[0]<=3 and g and 0<=now-g[0]<=2 and g[1]['session']==0
            and (g[1]['kp_scaled'],g[1]['ki_scaled'])==BASE_WIRE
            and d['state']==1 and not d['session'] and not d['faults'] and d['mode']==FIXED_MODE
            and r['active_target_rpm']==0 and r['duty_fraction']==0 and r.get('display_rpm') is not None
            and abs(r['display_rpm'])<=1 and r.get('validity',0)&EXPERIMENTAL_ELECTRICAL==EXPERIMENTAL_ELECTRICAL
            and r.get('motor_v') is not None and r.get('supply_a') is not None)

    def stationary(self,seconds):
        end=self.clock()+seconds+15; since=None
        while self.clock()<end:
            s,now=self.poll()
            if self.ready(s,now):
                if since is None: since=now
                if now-since>=seconds: return
            else: since=None
            self.sleep(POLL)
        raise RuntimeError('Stationary/baseline/live-sensor preflight did not pass')

    def active(self,s,now,sid,mode,starting=False):
        if s['session']!=sid or s['mode']!=mode or s['phase'] not in (('SESSION','MODE','ARM','RUN') if starting else ('RUN',)):
            raise RuntimeError('Unexpected controller state: '+s['control_message'])
        if not self.fresh(s,now): raise RuntimeError('Telemetry stale during scheduled trial')
        if not starting:
            d=s['status'][1]
            if d['session']!=sid or d['mode']!=mode or d['state']!=3:
                raise RuntimeError('Peer no longer running expected session/mode')

    def wait_boundary(self,deadline,sid,mode,expected_rpm=None):
        while True:
            s,now=self.poll(); self.active(s,now,sid,mode)
            if expected_rpm is not None and s['latest'][1]['active_target_rpm']!=expected_rpm:
                raise RuntimeError('Unexpected target during timed stage')
            if now>=deadline:
                if now-deadline>MAX_REQUEST_LATE: raise RuntimeError('Schedule deadline missed; abort rather than shift profile')
                return now
            self.sleep(min(POLL,deadline-now))

    def confirm(self,rpm,sid,mode,requested,first=False,planned=None):
        limit=requested+(3.5 if first else CONFIRM_TIMEOUT); observed=None
        while self.clock()<limit:
            s,now=self.poll(); self.active(s,now,sid,mode,starting=first)
            if s['phase']=='RUN' and s['latest'][0]>=requested and s['latest'][1]['active_target_rpm']==rpm:
                if observed is None: observed=s['latest']
                d=s['status'][1]
                if d['state']==3 and d['session']==sid and d['mode']==mode and s['control_message']==f'Target confirmed: {rpm} RPM':
                    if planned is not None and observed[0]-planned>MAX_REPORT_LATE:
                        raise RuntimeError('Target telemetry arrived too late; trial invalid')
                    return observed
            self.sleep(POLL)
        raise RuntimeError(f'Target {rpm} confirmation timed out')

    def event(self,event,mode,stage,sid,rpm,origin,planned,requested,observed=None,note=''):
        stamp,row=observed if observed else (None,{})
        self.emit(dict(event=event,mode=MODE_NAMES[mode],stage=stage,session=sid,target_rpm=rpm,
            planned_s=planned,request_s=None if requested is None else requested-origin,
            observed_s=None if stamp is None else stamp-origin,node2_timestamp_ms=row.get('timestamp_ms'),
            sample_seq=row.get('sample_seq'),request_late_ms=None if planned is None or requested is None else (requested-origin-planned)*1000,
            report_late_ms=None if planned is None or stamp is None else (stamp-origin-planned)*1000,note=note))

    def trial(self,mode):
        # Suppress new automatic proposals until first target confirmed.
        self.b.set_test_boundary(self.clock())
        requested=self.clock(); rpm=self.stages[0][1]
        if not self.b.request('start',rpm,mode): raise RuntimeError('START refused')
        s,_=self.poll(); sid=s['session']
        observed=self.confirm(rpm,sid,mode,requested,first=True)
        origin=observed[0]  # first observed target report, not time spent on session handshake
        self.event('START_CONFIRMED',mode,1,sid,rpm,origin,0.,None,observed,note=f'Handshake to report: {(origin-requested)*1000:.3f} ms')
        print(f'{MODE_NAMES[mode]}: session {sid}, 0.000 s -> {rpm} RPM',flush=True)
        for i,(offset,rpm,duration) in enumerate(self.stages):
            boundary=origin+offset+duration
            self.b.set_test_boundary(boundary)
            if i+1<len(self.stages):
                next_offset,next_rpm,_=self.stages[i+1]
                requested=self.wait_boundary(boundary,sid,mode,rpm)
                if not self.b.scheduled_change(next_rpm): raise RuntimeError('Scheduled target refused (pending gain or stale state)')
                self.event('TARGET_REQUEST',mode,i+2,sid,next_rpm,origin,next_offset,requested)
                observed=self.confirm(next_rpm,sid,mode,requested,planned=boundary)
                self.event('TARGET_CONFIRMED',mode,i+2,sid,next_rpm,origin,next_offset,requested,observed)
                print(f'{MODE_NAMES[mode]}: {next_offset:.0f} s -> {next_rpm} RPM (confirmed)',flush=True)
            else:
                requested=self.wait_boundary(boundary,sid,mode,rpm)
                if not self.b.request('stop'): raise RuntimeError('STOP request refused; use physical cutoff')
                self.event('STOP_REQUEST',mode,len(self.stages)+1,sid,0,origin,self.duration,requested)
                limit=requested+1.3; observed=None
                while self.clock()<limit:
                    s,now=self.poll(); r=s.get('latest')
                    if r and r[0]>=requested and r[1]['active_target_rpm']==0 and r[1]['duty_fraction']==0 and observed is None: observed=r
                    if s['phase']=='STOPPED' and observed is not None and self.fresh(s,now):
                        self.event('STOP_CONFIRMED',mode,len(self.stages)+1,sid,0,origin,self.duration,requested,observed)
                        if observed[0]-boundary>MAX_REPORT_LATE: raise RuntimeError('STOP report late; trial invalid')
                        self.results.append(dict(mode=MODE_NAMES[mode],session=sid,planned_duration_s=self.duration,observed_duration_s=observed[0]-origin))
                        print(f'{MODE_NAMES[mode]}: STOP confirmed',flush=True)
                        return
                    self.sleep(POLL)
                raise RuntimeError('STOP unconfirmed; use independent power cutoff')

    def run(self,order):
        self.stationary(5.)
        for i,mode in enumerate(order):
            if i:
                print(f'Cooling down: {COOLDOWN:.0f} s continuously stationary with baseline gains',flush=True)
                self.stationary(COOLDOWN)
            self.trial(mode)
        self.stationary(5.)


def main():
    from config.launch import home_only
    home_only()
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true',help='Explicitly enable physical motor experiment')
    p.add_argument('--interface',default='can0')
    p.add_argument('--log-dir',default='~/auto_v19_logs')
    p.add_argument('--design-profile',choices=('v18','v19'),default='v19',help='Adaptive pole placement design; Fixed unchanged')
    p.add_argument('--order',choices=('fixed-first','adaptive-first'),default='fixed-first')
    args=p.parse_args(); stages,duration=plan()
    order=(FIXED_MODE,ADAPTIVE_MODE) if args.order=='fixed-first' else (ADAPTIVE_MODE,FIXED_MODE)
    print('Adaptive design:',args.design_profile)
    print(' -> '.join(MODE_NAMES[m] for m in order),f'| {duration:.0f} s per mode | {COOLDOWN:.0f} s stationary between trials')
    for t,rpm,d in stages: print(f'{t:6.1f} s: {rpm:4d} RPM for {d} s')
    print(f'{duration:6.1f} s: STOP')
    if not args.execute:
        print('Plan only: no CAN or motor access. Add --execute to run.'); return
    from node1.communication.interactive_backend import Interactive
    from common.can_init import initialize_can
    from datetime import datetime
    import os
    directory=Path(args.log_dir).expanduser()/f'run_{datetime.now():%Y%m%d_%H%M%S}_{os.getpid()}'
    directory.mkdir(parents=True,exist_ok=False)
    print('Logs:',directory,flush=True)
    print('Physical motor will start automatically after stationary preflight. Ctrl+C aborts. Keep independent cutoff accessible.',flush=True)
    def interrupt(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    initialize_can(args.interface)
    b=Interactive(args.interface,directory,commissioning=True,design_profile=args.design_profile); b.start()
    outcome='ABORTED'; reason=''; final_phase='UNKNOWN'; runner=None
    try:
        with (directory/'test_schedule.csv').open('x',newline='') as f:
            w=csv.DictWriter(f,fieldnames=FIELDS); w.writeheader(); f.flush()
            def emit(row): w.writerow(row); f.flush()
            runner=Runner(b,emit)
            try:
                runner.run(order); outcome='COMPLETED'
            except BaseException as e:
                reason=str(e) or type(e).__name__
                b.request('stop')  # initiate STOP before disk/console logging
                emit(dict(event='ABORT',note=reason)); print('ABORT:',reason,flush=True)
    finally:
        try: b.close(); final_phase=b.snapshot()['phase']
        finally:
            summary=dict(design_profile=args.design_profile,outcome=outcome,reason=reason,final_phase=final_phase,order=[MODE_NAMES[m] for m in order],
                         profile=[dict(start_s=t,rpm=r,duration_s=d) for t,r,d in stages],cooldown_s=COOLDOWN,
                         trials=runner.results if runner else [])
            (directory/'test_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
            print('Result:',outcome,'| final state:',final_phase,'| logs:',directory,flush=True)
    if final_phase!='STOPPED': print('STOP not confirmed: use independent power cutoff.',flush=True)
    if outcome!='COMPLETED' or final_phase!='STOPPED': raise SystemExit(1)

if __name__=='__main__': main()
