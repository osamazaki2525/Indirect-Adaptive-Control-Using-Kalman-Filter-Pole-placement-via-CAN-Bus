"""Single socket worker: session handshake, UI lease, fixed PI commands, full logs."""
import csv, json, os, secrets, time, threading, struct, math
from common.can_protocol import *
from node1.communication.live_monitor import LiveMonitor, FIELDS
from common.mode_policy import *

from config.home import MAX_TARGET
class Controller:
    # Unrestricted virtual policy is separate from the bounded physical opt-in.
    virtual_adaptive = False
    def __init__(self, commissioning=False, optimized=False, design_profile='v18'):
        self.optimized=bool(optimized)
        from node1.control.discrete_pi import method_for
        self.design_method=method_for(self.optimized, design_profile)
        self.commissioning=bool(commissioning)
        self.expected_peer=COMMISSIONING_PEER_VERSION if self.commissioning else PEER_VERSION
        self.phase='IDLE'; self.message='Set RPM then START'; self.session=0; self.seq=0
        self.target=0; self.sent_target=None; self.deadline=0.; self.next_tx=0.; self.pulse=None
        self.request=0; self.used=set(); self.ack=None; self.first_seq=None; self.boot=None
        self.last_auto_at=None; self.mode=0; self.gain_id=0; self.gain_pending=None; self.gain_message="No gain request"
    def new_id(self): return secrets.randbelow(65535)+1
    def fresh(self,s,now):
        return all(s.get(k) is not None and 0<=now-s[k][0]<=.35 for k in ('latest','status'))
    def start(self,target,s,now,mode=0):
        if self.phase not in ('IDLE','STOPPED'): return False
        state=s.get('status'); version=s.get('health',{}).get(0x203)
        if mode not in ((FIXED_MODE,MANUAL_MODE,ADAPTIVE_MODE) if (self.virtual_adaptive or self.commissioning) else (FIXED_MODE,MANUAL_MODE)) or not isinstance(target,int) or not 1<=target<=MAX_TARGET or not self.fresh(s,now) or not state or state[1]['state']!=1 or state[1]['faults'] or state[1]['session']!=0 or not version or now-version[0]>3 or tuple(version[1][k] for k in ('protocol_version','major','minor','patch'))!=self.expected_peer:
            self.message='START blocked: matching disabled peer and 1-3000 RPM required'; return False
        if self.commissioning and mode==ADAPTIVE_MODE and s['latest'][1].get('validity',0)&EXPERIMENTAL_ELECTRICAL!=EXPERIMENTAL_ELECTRICAL:
            self.message='Adaptive START requires live experimental ADS + INA telemetry'; return False
        if len(self.used)>=65535: self.message='Restart both nodes: session IDs exhausted'; return False
        sid=self.new_id()
        while sid in self.used: sid=self.new_id()
        self.last_auto_at=None; self.mode=mode; self.gain_id=0; self.gain_pending=None; self.gain_message="Baseline on new session"
        self.used.add(sid); self.session=sid; self.seq=0; self.target=target; self.sent_target=None
        self.request=self.new_id(); self.ack=None; self.boot=version[1]['boot_id']; self.phase='SESSION'; self.deadline=now+1; self.next_tx=now; self.pulse=now
        self.message='Starting session'; return True
    def change(self,target):
        if self.phase!='RUN' or self.gain_pending is not None or not isinstance(target,int) or not 1<=target<=MAX_TARGET: return False
        self.target=target; self.first_seq=None; self.message='Target requested; waiting for report'; return True
    def propose_gain(self,pair,s,now):
        d=s.get('status'); row=s.get('latest')
        if self.phase!='RUN' or self.mode!=MANUAL_MODE or not self.fresh(s,now) or not d or d[1]['state']!=3 or d[1]['session']!=self.session or d[1]['mode']!=MANUAL_MODE or self.gain_pending is not None or self.sent_target!=self.target or row[1]['active_target_rpm']!=self.target:
            self.gain_message='Gain blocked: run in Manual PI, stable target'; return False
        if not manual_pair(pair):
            self.gain_message='Manual gain outside experimental limits'; return False
        g=s.get('gains')
        if not g or now-g[0]>2 or g[1]['session']!=self.session or not gain_step_ok(pair,(g[1]['kp_scaled'],g[1]['ki_scaled'])):
            self.gain_message='Need fresh gains; max 25% change per update'; return False
        if self.gain_id>=65535:
            self.gain_message='STOP and start a new session'; return False
        self.gain_id+=1
        self.gain_pending=dict(id=self.gain_id,pair=pair,deadline=now+1.5,sent=False,ack=None,reported=False)
        self.gain_message=f'Gain {self.gain_id}: awaiting ACK + report'; return True
    def propose_auto(self,candidate,s,now,epoch):
        """Estimator-only handoff; physical path explicitly enabled at launch."""
        if not (self.virtual_adaptive or self.commissioning) or self.mode!=ADAPTIVE_MODE or self.phase!='RUN' or not self.fresh(s,now) or self.gain_pending is not None:
            return False
        d=s['status'][1]; row=s['latest'][1]
        if epoch!=(self.boot,self.session,ADAPTIVE_MODE) or d['session']!=self.session or d['mode']!=ADAPTIVE_MODE or d['state']!=3 or d['faults']:
            return False
        if self.sent_target!=self.target or row['active_target_rpm']!=self.target or self.first_seq is None:
            return False
        if not (d['command_seq']==self.first_seq or is_newer(d['command_seq'],self.first_seq)):
            return False
        from node1.estimation.shadow import REQUIRED
        required=EXPERIMENTAL_REQUIRED if self.commissioning else REQUIRED
        status='EXP_CANDIDATE' if self.commissioning else 'CANDIDATE'
        if row.get('validity',0)&required!=required or candidate.get('status')!=status or candidate.get('kf_update')!=1 or candidate.get('sample_seq')!=row.get('sample_seq') or candidate.get('timestamp_ms')!=row.get('timestamp_ms'):
            return False
        # Wait for the same operating region required by Node 2; it rechecks at application.
        rpm=row.get('rpm_filtered'); duty=row.get('duty_fraction')
        if rpm is None or duty is None or not abs(self.target-rpm)<=150 or not .01<duty<.64: return False
        if self.last_auto_at is not None and now-self.last_auto_at<1.05: return False
        try:
            pair=tuple(gain_to_wire(float(candidate[k])) for k in ('candidate_kp','candidate_ki'))
        except (ValueError,TypeError,KeyError,OverflowError): return False
        if min(pair)<=0 or self.gain_id>=65535: return False
        g=s.get('gains')
        if not g or not 0<=now-g[0]<=2 or g[1]['session']!=self.session: return False
        desired=pair
        if self.commissioning:
            if candidate.get('design_method')!=self.design_method: return False
            try:
                if not (6<=float(row['supply_v'])<=13 and -2<=float(row['motor_v'])<=14 and math.isfinite(float(row['supply_a'])) and float(row['supply_a'])>0): return False
            except (ValueError,TypeError,KeyError,OverflowError): return False
            try:
                old=(g[1]['kp_scaled'],g[1]['ki_scaled'])
                pair=staged_pair(desired,old)
                if pair==old: return False
                from node1.control.discrete_pi import poles
                k,tau=float(candidate['model_gain_rpm_per_duty']),float(candidate['model_tau_s'])
                if not (math.isfinite(k) and math.isfinite(tau) and k>0 and tau>0): return False
                if not all(abs(p)<1 for p in poles(k,tau,*(wire_to_gain(v) for v in pair))): return False
            except (ValueError,TypeError,KeyError,OverflowError): return False
        self.gain_id+=1; self.last_auto_at=now
        self.gain_pending=dict(id=self.gain_id,pair=pair,desired=desired,sample_seq=row.get('sample_seq'),timestamp_ms=row.get('timestamp_ms'),deadline=now+1.5,sent=False,ack=None,reported=False)
        self.gain_message=f'Estimator gain {self.gain_id}: awaiting ACK + report'
        return True
    def reset_fault(self,s,now):
        d=s.get('status'); row=s.get('latest'); v=s.get('health',{}).get(0x203)
        if self.phase not in ('LOCKED','IDLE','STOPPED') or not self.fresh(s,now) or d[1]['state']!=4 or d[1]['faults']!=1 or d[1]['session']!=0 or row[1]['duty_fraction']!=0 or row[1]['active_target_rpm']!=0 or not v or now-v[0]>3 or tuple(v[1][k] for k in ('protocol_version','major','minor','patch'))!=self.expected_peer:
            self.message='Reset blocked: only fresh watchdog fault, zero output'; return False
        self.session=0; self.target=0; self.request=self.new_id(); self.ack=None; self.phase='RESET'; self.reset_started=now; self.deadline=now+1; self.next_tx=now; self.reset_boot=v[1]['boot_id']; self.message='Reset requested; output stays disabled'; return True
    def stop(self,now,reason='STOP requested'):
        if self.phase=='STOPPING': return
        self.gain_pending=None; self.gain_message='Gain request cancelled by STOP'
        self.phase='STOPPING'; self.target=0; self.request=self.new_id(); self.ack=None; self.deadline=now+1; self.next_tx=now; self.message=reason+'; awaiting confirmation'; self.stop_started=now
    def receive_ack(self,d):
        op=1 if self.phase=='SESSION' else 2 if self.phase=='MODE' else 5 if self.phase=='STOPPING' else 3 if self.phase=='RESET' else -1
        if d['session']==self.session and d['request']==self.request and d['operation']==op: self.ack=d['result']
        p=self.gain_pending
        if p and p['sent'] and d['session']==self.session and d['request']==p['id'] and d['operation']==6: p['ack']=d['result']
    def command(self,target,send):
        self.seq=(self.seq+1)&65535
        send(0x100,self.session,self.seq,target,1,VERSION)
        if self.sent_target!=target or self.first_seq is None: self.first_seq=self.seq; self.sent_target=target
    def step(self,s,now,send):
        state=s.get('status'); d=state[1] if state else {}; row=s.get('latest'); v=s.get('health',{}).get(0x203)
        if self.phase in ('SESSION','MODE','ARM','RUN'):
            if self.pulse is None or now-self.pulse>.45 or not self.fresh(s,now) or d.get('faults') or (v and v[1]['boot_id']!=self.boot) or (self.phase in ('MODE','ARM','RUN') and d.get('session')!=self.session):
                self.stop(now,'Link/UI lease/state failure')
            elif self.phase!='RUN' and now>=self.deadline: self.stop(now,'Startup timeout')
        if self.phase=='SESSION':
            if self.ack not in (None,0): self.stop(now,'Session rejected')
            elif self.ack==0 and d.get('session')==self.session and d.get('state')==1:
                if self.mode in (MANUAL_MODE,ADAPTIVE_MODE):
                    self.phase='MODE'; self.request=self.new_id(); self.ack=None; self.deadline=now+1; self.next_tx=now
                else:
                    self.phase='ARM'; self.deadline=now+.45; self.next_tx=now; self.message='Arming at zero speed'
            elif now>=self.next_tx:
                send(0x101,self.session,self.request,1,0,VERSION,0); self.next_tx=now+.1
        if self.phase=='MODE':
            if self.ack not in (None,0): self.stop(now,'Mode rejected')
            elif self.ack==0 and d.get('mode')==self.mode and d.get('state')==1:
                self.phase='ARM'; self.deadline=now+.45; self.next_tx=now; self.message='Arming at zero speed'
            elif now>=self.next_tx:
                send(0x101,self.session,self.request,2,self.mode,VERSION,0); self.next_tx=now+.1
        if self.phase=='ARM':
            if d.get('state')==2 and d.get('mode')==self.mode and row and row[1]['active_target_rpm']==0:
                self.phase='RUN'; self.next_tx=now; self.message='Armed; sending target'
            elif now>=self.next_tx: self.command(0,send); self.next_tx=now+.1
        if self.phase=='RUN':
            if d.get('state') not in (2,3) or d.get('mode')!=self.mode: self.stop(now,'Unexpected controller state')
            else:
                if now>=self.next_tx: self.command(self.target,send); self.next_tx=now+.1
                if self.first_seq is not None and d.get('state')==3 and (d['command_seq']==self.first_seq or is_newer(d['command_seq'],self.first_seq)) and row[1]['active_target_rpm']==self.target:
                    self.message=f'Target confirmed: {self.target} RPM'
        if self.phase=='RUN' and self.gain_pending:
            p=self.gain_pending; g=s.get('gains')
            if p['ack'] not in (None,0):
                self.gain_message=f"Gain {p['id']} rejected (code {p['ack']})"; self.gain_pending=None
            elif now>=p['deadline']:
                self.stop(now,'Gain confirmation timeout'); self.gain_message='Gain unconfirmed; STOP requested'
            elif not p['sent']:
                if self.commissioning and self.mode==ADAPTIVE_MODE and (row[1].get('validity',0)&EXPERIMENTAL_REQUIRED!=EXPERIMENTAL_REQUIRED or row[1].get('sample_seq')!=p['sample_seq'] or row[1].get('timestamp_ms')!=p['timestamp_ms']):
                    self.gain_message='Fresh estimator sample required; proposal cancelled'; self.gain_pending=None
                else:
                    send(0x110,self.session,p['id'],*p['pair']); p['sent']=True
            elif g and g[0]>=p['deadline']-1.5 and g[1]['session']==self.session and g[1]['update']==p['id'] and (g[1]['kp_scaled'],g[1]['ki_scaled'])==p['pair'] and p['ack']==0:
                self.gain_message=f"Gain {p['id']} applied + confirmed"; self.gain_pending=None
        if self.phase=='RESET':
            if self.ack not in (None,0) or now>=self.deadline or not self.fresh(s,now) or not v or v[1]['boot_id']!=self.reset_boot:
                self.phase='LOCKED'; self.message='Reset rejected/unconfirmed; check fault'; return
            if self.ack==0 and state[0]>=self.reset_started and row[0]>=self.reset_started and d.get('state')==1 and not d.get('faults') and d.get('session')==0 and row[1]['active_target_rpm']==0 and row[1]['duty_fraction']==0:
                self.phase='STOPPED'; self.mode=0; self.message='Fault reset confirmed; explicit START required'; return
            if now>=self.next_tx and self.ack is None:
                send(0x101,0,self.request,3,0,VERSION,0); self.next_tx=now+.1
        if self.phase=='STOPPING':
            if self.fresh(s,now) and d.get('state')==4 and d.get('faults') and d.get('session')==0 and row[1]['active_target_rpm']==0 and row[1]['duty_fraction']==0:
                self.phase='LOCKED'; self.message='FAULT: zero output reported; inspect fault'; return
            if now>=self.deadline:
                self.phase='LOCKED'; self.message='STOP UNCONFIRMED — use physical cutoff'; return
            if self.ack==0 and self.fresh(s,now) and state[0]>=self.stop_started and row[0]>=self.stop_started and d.get('state')==1 and not d.get('faults') and d.get('session')==0 and row[1]['active_target_rpm']==0 and row[1]['duty_fraction']==0:
                self.phase='STOPPED'; self.session=0; self.message='STOP confirmed: output disabled'; return
            if now>=self.next_tx:
                send(0x080,self.session,self.request,0,VERSION,0); self.next_tx=now+.1

class Interactive(LiveMonitor):
    def __init__(self,interface,directory,commissioning=False,design_profile='v19'):
        super().__init__(interface,directory); self.control=Controller(commissioning, optimized=True, design_profile=design_profile); self.closing=threading.Event()
        self.test_boundary=None  # GUI unchanged; runner reserves time before scheduled transitions.
        self.frame_path=self.path.with_name(self.path.name.replace('can_samples','can_frames'))
        self.auto_path=self.path.with_name(self.path.name.replace('can_samples','adaptive_handoff'))
        from node1.estimation.estimator_worker import EstimatorWorker
        self.estimator=EstimatorWorker(self.path.with_name(self.path.name.replace('can_samples','estimator')), optimized=True, design_profile=design_profile)
    def start(self):
        self.estimator.start()
        try: super().start()
        except BaseException:
            self.estimator.close(); raise
    def pulse(self):
        with self.lock: self.control.pulse=time.monotonic()
    def request(self,action,target=0,mode=0):
        with self.lock:
            if self.error: return False
            if action=='start': return self.control.start(target,self.receiver.snapshot(),time.monotonic(),mode)
            if action=='apply': return self.control.change(target)
            if action=='gain': return self.control.propose_gain(target,self.receiver.snapshot(),time.monotonic())
            if action=='reset': return self.control.reset_fault(self.receiver.snapshot(),time.monotonic())
            if action=='stop': self.estimator.invalidate(); self.control.stop(time.monotonic()); return True
            return False
    def test_tick(self):
        """Headless runner lease and lightweight snapshot, under the existing lock."""
        with self.lock:
            now=time.monotonic()
            self.control.pulse=now
            s=self.receiver.snapshot()
            s.update(phase=self.control.phase,control_message=self.control.message,
                     session=self.control.session,mode=self.control.mode,
                     gain_pending=self.control.gain_pending is not None,error=self.error)
            return s
    def set_test_boundary(self,deadline):
        with self.lock: self.test_boundary=deadline
    def auto_window_open(self,now):
        return self.test_boundary is None or now < self.test_boundary-1.6
    def scheduled_change(self,target):
        with self.lock:
            now=time.monotonic()
            if self.error or not self.control.fresh(self.receiver.snapshot(),now): return False
            if not self.control.change(target): return False
            self.control.next_tx=now  # next socket-worker cycle, not next 100 ms heartbeat
            return True
    def snapshot(self):
        with self.lock:
            s=self.receiver.snapshot(include_trend=True); s.update(phase=self.control.phase,control_message=self.control.message,gain_message=self.control.gain_message,gain_pending=self.control.gain_pending is not None,commissioning=self.control.commissioning)
        s.update(error=self.error,local=self.local.snapshot(),estimator=self.estimator.snapshot()); return s
    def run(self):
        try:
            with open_can(self.interface) as sock, self.path.open('x',newline='') as f, self.frame_path.open('x',newline='') as g, self.auto_path.open('x',newline='') as h:
                w=csv.DictWriter(f,fieldnames=FIELDS); w.writeheader(); q=csv.writer(g); q.writerow(['elapsed_s','direction','can_id','payload_hex']); start=last_flush=time.monotonic(); closing_started=None
                auto=csv.writer(h); auto.writerow(['elapsed_s','session','update','sample_seq','timestamp_ms','desired_kp_scaled','desired_ki_scaled','staged_kp_scaled','staged_ki_scaled'])
                def send(i,*vals):
                    p=encode(i,*vals)
                    if sock.send(pack_frame(i,p))!=16: raise OSError('Short CAN send')
                    q.writerow([time.monotonic()-start,'TX',f'{i:03X}',p.hex()])
                try:
                    while True:
                        for _ in range(256):
                            try: raw=sock.recv(16)
                            except BlockingIOError: break
                            now=time.monotonic()
                            with self.lock:
                                old_boot=self.receiver.boot
                                row=self.receiver.feed(raw,now)
                                if old_boot!=self.receiver.boot: self.estimator.invalidate()
                                try: i,p=unpack_frame(raw)
                                except (ValueError,struct.error): pass
                                else:
                                    q.writerow([now-start,'RX',f'{i:03X}',p.hex()])
                                    if i==0x185: self.control.receive_ack(decode(i,p))
                                    if i in (0x090,0x186) and (decode(i,p)['faults'] or decode(i,p)['state']!=3): self.estimator.invalidate()
                            if row is not None:
                                w.writerow(dict(row,elapsed_s=f'{now-start:.6f}'))
                                state=self.receiver.status
                                if state and 0<=now-state[0]<=.35 and not state[1]['faults'] and state[1]['state']==3 and self.receiver.boot is not None and self.control.phase=='RUN' and state[1]['session']==self.control.session and state[1]['mode']==self.control.mode:
                                    d=state[1]
                                    self.estimator.offer(row,now,(self.receiver.boot,d['session'],d['mode']))
                                else:
                                    # Do not train across STOP, fault, or unconfirmed sessions.
                                    self.estimator.invalidate()
                        now=time.monotonic()
                        with self.lock:
                            if self.closing.is_set() and closing_started is None:
                                closing_started=now; self.control.stop(now,'UI closing')
                            snap=self.receiver.snapshot()
                            if self.control.commissioning and self.control.phase=='RUN' and self.control.mode==ADAPTIVE_MODE:
                                item=self.estimator.candidate(now)
                                if self.estimator.error:
                                    self.control.stop(now,'Estimator worker failed')
                                elif item is not None and self.auto_window_open(now):
                                    candidate,epoch=item
                                    if self.control.propose_auto(candidate,snap,now,epoch):
                                        p=self.control.gain_pending
                                        auto.writerow([now-start,self.control.session,p['id'],p['sample_seq'],p['timestamp_ms'],*p['desired'],*p['pair']])
                            self.control.step(snap,now,send)
                            if self.control.phase!='RUN': self.estimator.invalidate()
                            if closing_started is not None and (self.control.phase in ('STOPPED','LOCKED') or now-closing_started>1.2): break
                        if now-last_flush>=.5: f.flush(); g.flush(); h.flush(); last_flush=now
                        time.sleep(.003)
                finally:
                    # No more enable frames, even if logging or socket fails.
                    if self.control.phase!='STOPPED':
                        try: sock.send(pack_frame(0x080,encode(0x080,self.control.session,self.control.new_id(),0,VERSION,0)))
                        except OSError: pass
                    f.flush(); g.flush(); h.flush(); os.fsync(f.fileno()); os.fsync(g.fileno()); os.fsync(h.fileno())
        except Exception as exc:
            self.error=str(exc); print('Interactive backend failed:',exc,flush=True)
    def close(self):
        self.closing.set(); self.thread.join(timeout=2); self.estimator.close(); self.local.__exit__(None,None,None)
        print('Final controller status:',self.snapshot()['control_message'],flush=True)
