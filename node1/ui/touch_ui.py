#!/usr/bin/env python3
"""480x320 Tkinter UI with receive-only, Fixed, Manual and experimental Adaptive PI modes.

Default: disconnected UI with real local metrics where available.
--demo: explicitly simulated readings/commands for touch testing.
--export-preview DIR: render the exact same canvas layout using Pillow.
"""
import argparse
import csv
import math
import os
import platform
import shutil
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

from common.mode_policy import *
BUILD = 'B06-v2.0-home'
FIXED = 'Fixed PI'
MANUAL = 'Manual PI'
TEST = 'Adaptive PI'
MODE_CODES = {FIXED: FIXED_MODE, MANUAL: MANUAL_MODE, TEST: ADAPTIVE_MODE}
MODE_NAMES = {v:k for k,v in MODE_CODES.items()}
BASE = (0.000030, 0.000170)
ALLOWED = {BASE, (0.000033, 0.000153), (0.000027, 0.000187)}


def speed_limit(mode):
    return 3000


def field_error(key, value, mode):
    if not math.isfinite(value):
        return 'Enter a finite number'
    if key == 'target':
        if not 0 <= value <= speed_limit(mode) or not value.is_integer():
            return f'Enter whole RPM: 0 to {speed_limit(mode)}'
    elif key == 'kd':
        if value != 0:
            return 'Kd must be zero (PI only)'
    elif key in ('kp', 'ki'):
        lo, hi = (tuple(v/1e8 for v in KP_RANGE) if key == 'kp' else tuple(v/1e8 for v in KI_RANGE))
        if not lo <= value <= hi:
            return f'Range: {lo:.6f} to {hi:.6f}'
        if abs(value*1e8-round(value*1e8))>1e-6:
            return 'Maximum 8 decimal places'
        if mode != MANUAL and value != BASE[0 if key == 'kp' else 1]:
            return 'Gains locked outside Manual PI'
    else:
        return 'Unknown setting'
    return ''


def settings_error(settings):
    mode = settings['mode']
    if mode not in MODE_CODES:
        return 'Invalid mode'
    for key in ('target', 'kp', 'ki', 'kd'):
        error = field_error(key, float(settings[key]), mode)
        if error:
            return error
    pair = (float(settings['kp']), float(settings['ki']))
    if mode==MANUAL and not manual_pair(tuple(round(v*1e8) for v in pair)):
        return 'Outside manual gain limits'
    return ''
BG = '#101b2c'
CARD = '#1b2b40'
FG = '#eff5fc'
MUTED = '#9bacc0'
BLUE = '#57bbff'
GREEN = '#4bd6a4'
RED = '#ff727d'


class Scene:
    def __init__(self):
        self.ops = []
        self.hits = []

    def rect(self, x, y, w, h, color, action=None):
        self.ops.append(('rect', x, y, w, h, color))
        if action:
            self.hits.append((x, y, x+w, y+h, action))

    def text(self, x, y, value, size=12, color=FG, bold=False, anchor='w'):
        self.ops.append(('text', x, y, str(value), size, color, bold, anchor))

    def line(self, points, color, width=2):
        self.ops.append(('line', points, color, width))

    def button(self, x, y, w, h, value, action, color=CARD, fg=FG, size=12):
        self.rect(x, y, w, h, color, action)
        self.text(x+w/2, y+h/2, value, size, fg, True, 'center')


class Model:
    STALE_AFTER = 1.5
    OFFLINE_AFTER = 3.0
    ACK_TIMEOUT = 2.0

    def __init__(self, demo=False):
        self.demo = demo
        self.page = 'Control'
        self.target = 1000 if demo else 0
        self.kp, self.ki = BASE
        self.kd = 0.0
        self.mode = FIXED
        self.active = None
        self.pending = None
        self.sequence = 0
        self.ack_status = 'NOT APPLIED'
        self.running = False if demo else None
        self.message = 'DEMO: Apply waits for simulated Node 2 ACK' if demo else 'No CAN backend; motor state UNKNOWN'
        self.modal = None
        self.edit_key = None
        self.edit_value = ''
        self.edit_error = ''
        self.start = time.monotonic()
        self.local_stats = {}
        self.history = deque(maxlen=150)
        self.rpm = self.rpm_raw = None
        self.motor_v = self.motor_v_raw = None
        self.supply_a = self.supply_a_raw = None
        self.duty = self.resistance = self.flux = None
        self.last_seen = self.start if demo else None
        self.last_state = self.start if demo else None
        self.last_motor = None
        self.demo_link = True
        self.system_request = None
        self.system_flow = None
        self.system_authorized = None
        self.recording = False
        self.log_name = 'Starting automatic log'
        self.events = deque(maxlen=100)
        self.event_number = 0

    def note(self, message):
        self.message = message
        self.event_number += 1
        self.events.append((self.event_number, time.monotonic(), message))

    def requested(self):
        return dict(target=self.target,kp=self.kp,ki=self.ki,kd=self.kd,mode=self.mode)

    def fresh(self, now=None):
        now = time.monotonic() if now is None else now
        return self.last_seen is not None and now-self.last_seen <= self.STALE_AFTER

    def connection(self, now=None):
        now = time.monotonic() if now is None else now
        if self.last_seen is None:
            return 'OFFLINE / no peer'
        age = now-self.last_seen
        if age > self.OFFLINE_AFTER:
            return f'OFFLINE {age:.1f}s'
        if age > self.STALE_AFTER:
            return f'STALE {age:.1f}s'
        return f'ONLINE {age:.1f}s'

    def data_label(self):
        if self.last_motor is None:
            return 'NO MOTOR DATA'
        age = time.monotonic()-self.last_motor
        return ('STALE ' if age > self.STALE_AFTER else 'Data ')+f'{age:.1f}s'

    def settings_label(self):
        if self.pending and self.pending['kind'] == 'apply':
            return f"PENDING ACK #{self.pending['seq']}"
        if self.active is None:
            return self.ack_status
        if self.active != self.requested():
            return 'EDITED / NOT APPLIED'
        return 'APPLIED' if self.fresh() else 'APPLIED / PEER STALE'

    @property
    def applied(self):
        return self.active is not None and self.active == self.requested() and self.fresh()

    def stopped_confirmed(self):
        return (self.fresh() and self.running is False and self.last_state is not None
                and time.monotonic()-self.last_state <= self.STALE_AFTER)

    def send(self, kind, payload=None):
        # A future transport must send this request and return a correlated ACK.
        # This prototype has no real CAN transport; never fabricate a live ACK.
        if not self.demo:
            self.note('NOT SENT: no CAN backend; motor state unconfirmed')
            return False
        if not self.fresh():
            self.note('Peer stale/offline: no command confirmation available')
            return False
        now = time.monotonic()
        self.sequence += 1
        self.pending = dict(seq=self.sequence,kind=kind,payload=payload,
                            deadline=now+self.ACK_TIMEOUT,demo_ack_at=now+0.4)
        self.note(f"DEMO {kind.upper()} pending ACK #{self.sequence}")
        return True

    def acknowledge(self, seq, kind, accepted=True, payload=None, now=None):
        now = time.monotonic() if now is None else now
        p = self.pending
        if p is None or p['seq'] != seq or p['kind'] != kind:
            return False
        if now > p['deadline']:
            self.pending = None
            self.system_flow = None
            self.ack_status = 'ACK TIMEOUT'
            self.note('Late ACK ignored; reapply or retry STOP')
            return False
        self.pending = None
        if not accepted:
            self.system_flow = None
            self.ack_status = 'REJECTED'
            self.note(f'Node 2 rejected {kind}; active values retained')
            return True
        self.last_seen = now
        if kind == 'apply':
            # Confirm exactly the settings acknowledged by the peer.
            keys = ('target','kp','ki','kd','mode')
            try:
                candidate = dict(p['payload'] if payload is None else payload)
                if set(candidate) != set(keys) or settings_error(candidate):
                    raise ValueError()
                for key in keys[:-1]: candidate[key] = float(candidate[key])
                candidate['target'] = int(candidate['target'])
            except (TypeError,ValueError):
                self.ack_status = 'INVALID ACK'
                self.note('Invalid settings ACK; active values retained')
                return True
            self.active = candidate
            self.ack_status = 'APPLIED'
            self.note('Node 2 acknowledged active settings')
        elif kind == 'start':
            self.running = True
            self.last_state = now
            self.note('Node 2 confirmed RUNNING')
        elif kind == 'stop':
            # A stop ACK must confirm STOPPED, not merely packet reception.
            if payload != 'STOPPED':
                self.system_flow = None
                self.note('STOP not confirmed; motor state remains unconfirmed')
                return True
            self.running = False
            self.last_state = now
            self.note('Node 2 confirmed STOPPED')
            if self.system_flow == 'restart':
                self.system_authorized = 'restart'
                self.system_request = 'restart'
                self.system_flow = None
            elif self.system_flow == 'poweroff':
                self.send('save_peer_logs')
        elif kind == 'save_peer_logs' and self.system_flow == 'poweroff':
            if payload != 'SAVED':
                self.system_flow = None
                self.note('Peer log save not confirmed; shutdown cancelled')
            else:
                self.send('shutdown_peer')
        elif kind == 'shutdown_peer' and self.system_flow == 'poweroff':
            if payload != 'SHUTDOWN_ACCEPTED':
                self.system_flow = None
                self.note('Peer shutdown not acknowledged; local shutdown cancelled')
            else:
                self.system_authorized = 'poweroff'
                self.system_request = 'poweroff'
                self.system_flow = None
                self.note('Peer accepted shutdown; local log save is next')
        return True

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        if self.demo and self.demo_link:
            self.last_seen = now
            self.last_state = now
        p = self.pending
        if p is not None:
            if now > p['deadline']:
                self.pending = None
                self.system_flow = None
                self.system_authorized = None
                self.ack_status = 'ACK TIMEOUT'
                self.note('ACK TIMEOUT: operation cancelled; STOP state not assumed')
            elif self.demo and self.demo_link and now >= p['demo_ack_at']:
                response = {'stop':'STOPPED','save_peer_logs':'SAVED',
                            'shutdown_peer':'SHUTDOWN_ACCEPTED'}.get(p['kind'])
                self.acknowledge(p['seq'],p['kind'],payload=response,now=now)
        if self.demo and self.demo_link:
            target = self.active['target'] if self.active and self.running else 0
            old = self.rpm or 0
            self.rpm = old+0.25*(target-old)
            self.rpm_raw = max(0,self.rpm+(10*math.sin(13*(now-self.start)) if self.running else 0))
            self.motor_v = 7.8 if self.running else 0.0
            self.motor_v_raw = self.motor_v+(0.05*math.sin(17*(now-self.start)) if self.running else 0)
            self.supply_a = .12 if self.running else .004
            self.supply_a_raw = self.supply_a+(.005*math.sin(11*(now-self.start)) if self.running else 0)
            self.duty = .20 if self.running else 0
            self.last_motor = now
        self.history.append(self.rpm if self.last_motor is not None
                            and now-self.last_motor<=self.STALE_AFTER else None)

    def command(self, name):
        if name == 'stop':
            # STOP preempts Apply/Start and a pending system operation.
            self.pending = None
            self.system_flow = None
            self.system_authorized = None
            self.system_request = None
            self.edit_key = None
            self.edit_error = ''
            self.send('stop')
            return
        if self.pending or self.system_flow:
            self.note('Wait for pending ACK or tap STOP')
            return
        if name == 'apply':
            if self.running is True:
                self.note('Stop before applying new settings')
            else:
                error = settings_error(self.requested())
                if error:
                    self.note('Rejected: '+error)
                else:
                    self.send('apply',self.requested())
        elif name == 'start':
            if not self.applied or self.target <= 0 or not self.stopped_confirmed():
                self.note('START blocked: fresh STOPPED state + applied target required')
            else:
                self.send('start')

    def begin_system(self, operation):
        self.modal = None
        self.system_authorized = None
        if not self.fresh() or not self.demo:
            self.note('BLOCKED: no fresh peer STOP acknowledgement available')
            return
        self.pending = None
        self.system_flow = operation
        if not self.send('stop'):
            self.system_flow = None

    def action(self, action):
        if action in ('Control','Status','Data'):
            self.page = action
        elif action in ('apply','start','stop'):
            self.command(action)
        elif action == 'demo_link':
            if self.demo:
                self.demo_link = not self.demo_link
                self.note('DEMO peer feed '+('resumed' if self.demo_link else 'paused; wait for STALE'))
        elif action == 'mode':
            if self.running is True or self.pending or self.system_flow:
                self.note('Stop and finish pending commands before editing')
            else:
                self.mode = {FIXED:MANUAL,MANUAL:TEST,TEST:FIXED}[self.mode]
                self.kp, self.ki = BASE
                self.target = min(self.target, speed_limit(self.mode))
                self.note('Mode changed; baseline gains; Apply required')
        elif action in ('target','kp','ki','kd','plus','minus'):
            if self.running is True or self.pending or self.system_flow:
                self.note('Stop and finish pending commands before editing')
            elif action == 'kd':
                self.note('Kd locked at zero (PI controller)')
            elif action in ('kp','ki') and self.mode != MANUAL:
                self.note('Gains locked; use Manual PI')
            elif action in ('plus','minus'):
                new = self.target+(50 if action == 'plus' else -50)
                self.target = max(0,min(speed_limit(self.mode),new))
                if new != self.target:
                    self.note(f'Speed limit: 0 to {speed_limit(self.mode)} RPM')
            else:
                self.edit_key,self.edit_value = action,''
                self.edit_error = ''
        elif action in ('versions','errors','latency','system'):
            self.modal = {'versions':'Software / Build IDs','errors':'Packet error definitions',
                          'latency':'Latency definitions','system':'System menu'}[action]
        elif action in ('reset','restart','poweroff'):
            self.modal = 'Confirm '+action
        elif action == 'confirm:reset':
            if self.running is True or self.pending or self.system_flow:
                self.note('Stop and finish pending commands before reset')
            else:
                self.target = 0
                self.kp,self.ki = BASE
                self.kd = 0.0
                self.mode = FIXED
                self.note('Requested parameters reset; active peer values retained')
            self.modal = None
        elif action in ('confirm:restart','confirm:poweroff'):
            self.begin_system(action.split(':')[1])
        elif action == 'close':
            self.modal = None
        elif action.startswith('key:'):
            key = action[4:]
            if not self.edit_key:
                return
            if key == 'Cancel':
                self.edit_key = None
                self.edit_error = ''
            elif key == 'Del':
                self.edit_value = self.edit_value[:-1]
                self.edit_error = ''
            elif key == 'OK':
                try:
                    value = float(self.edit_value)
                    self.edit_error = field_error(self.edit_key, value, self.mode)
                    if not self.edit_error:
                        if self.edit_key == 'target': value = int(value)
                        setattr(self,self.edit_key,value)
                        self.note('Requested value edited; Apply requires Node 2 ACK')
                        self.edit_key = None
                except ValueError:
                    self.edit_error = 'Enter a numeric value'
            elif key in ('0','00','1','2','3','4','5','6','7','8','9','.') and len(self.edit_value+key)<=12 and (key!='.' or '.' not in self.edit_value):
                self.edit_value += key
                self.edit_error = ''

    def metrics(self):
        if self.demo:
            return [
                ('CPU usage','24 %','38 %',None),
                ('RAM usage','196 / 448 MB','224 / 448 MB',None),
                ('Session on','01:24:12','01:23:48',None),
                ('Overall on','32h 15m','29h 42m',None),
                ('SD used/total','6.1 / 14.5 GB','5.8 / 14.5 GB',None),
                ('SW / Build',BUILD,'motor-demo-0.1','versions'),
                ('Connection','DEMO local',self.connection(),None),
                ('CPU temp.','47.2 °C','49.1 °C',None),
                ('Packet errors','0','2','errors'),
                ('One-way delay','2.4 ms → D2','3.1 ms → D1','latency')]
        s = self.local_stats
        return [('CPU usage',s.get('cpu','--'),'--',None),
                ('RAM usage',s.get('ram','--'),'--',None),
                ('Session on',s.get('session','--'),'--',None),
                ('Overall on','Collector pending','--',None),
                ('SD used/total',s.get('disk','--'),'--',None),
                ('SW / Build',BUILD,'--','versions'),
                ('Connection','No CAN backend',self.connection(),None),
                ('CPU temp.',s.get('temp','--'),'--',None),
                ('Packet errors','Not collected','--','errors'),
                ('One-way delay','N/A - no sync','N/A - no sync','latency')]


class MonitorModel(Model):
    """UI state is populated exclusively by received telemetry, never edits/ACKs."""
    def __init__(self):
        super().__init__(False)
        self.monitor = True
        self.page = 'Data'
        self.message = 'READ ONLY: no motor commands sent'
        self.supply_v = self.armature_a = self.validity = None
        self.remote_state = 'UNKNOWN'; self.remote_mode=None; self.faults = None
        self.health = {}; self.local_can = {}; self.counts = {}
        self.peer_build = None; self.rx_error = ''; self.sample_target = None
        self.target_history = deque(maxlen=150)
        self.trend=(); self.trend_now=0.; self.display_rpm=None; self.speed_quality='INVALID'
    def action(self, action):
        if action in ('Control','Status','Data','versions','errors','latency','system','close'):
            super().action(action)
        else:
            self.note('READ ONLY: command NOT SENT')
    def command(self, name):
        self.note('READ ONLY: command NOT SENT; use physical cutoff')
    def settings_label(self): return 'MONITOR ONLY'
    def ingest(self, snap, now=None):
        now=time.monotonic() if now is None else now
        self.trend=snap.get('trend',()); self.trend_now=now; self.display_rpm=None; self.speed_quality='INVALID'
        self.rx_error=snap['error']; self.last_seen=snap['last_seen'] if not self.rx_error else None
        self.counts={k:snap[k] for k in ('rx','bad','complete','gaps','incomplete')}
        def fresh(item, age=1.5): return item is not None and now-item[0]<=age and not self.rx_error
        self.health={i:d for i,(t,d) in snap['health'].items() if fresh((t,d),7 if i==0x201 else 3)}
        self.local_can=snap['local']
        self.peer_build=None
        if 0x203 in self.health:
            v=self.health[0x203]; self.peer_build=f"{v['major']}.{v['minor']}.{v['patch']}"
        state=snap['status']; gain=snap['gains']; latest=snap['latest']
        self.last_state=state[0] if fresh(state) else None
        self.remote_state='UNKNOWN'; self.remote_mode=None; self.faults=None; self.running=None; self.active=None
        if fresh(state):
            d=state[1]; self.faults=d['faults']; self.remote_state={0:'INIT',1:'DISABLED',2:'ARMED',3:'RUNNING',4:'FAULT'}.get(d['state'],'UNKNOWN')
            self.running=True if d['state']==3 else False if d['state'] in (1,2,4) else None
            self.remote_mode=MODE_NAMES.get(d['mode'])
        self.rpm=self.rpm_raw=self.supply_a=self.supply_v=self.motor_v=self.armature_a=self.duty=self.validity=self.sample_target=None
        self.motor_v_raw=self.supply_a_raw=None
        self.last_motor=latest[0] if latest else None
        if fresh(latest):
            row=latest[1]; self.rpm=row['rpm_filtered']; self.rpm_raw=row['raw_rpm']; self.supply_a=row['supply_a']; self.supply_v=row['supply_v']; self.motor_v=row['motor_v']; self.armature_a=row['armature_a']; self.duty=row['duty_fraction']; self.validity=row['validity']; self.sample_target=row['active_target_rpm']
            self.supply_a_raw=self.supply_a; self.motor_v_raw=self.motor_v
            self.display_rpm=row.get('display_rpm',self.rpm); self.speed_quality=row.get('speed_quality','MEASURED' if self.rpm is not None else 'INVALID')
        if fresh(state) and fresh(gain,3) and gain[1]['session']==state[1]['session']:
            d=gain[1]; self.active=dict(target=self.sample_target,kp=d['kp_scaled']/1e8,ki=d['ki_scaled']/1e8,kd=0.,mode=MODE_NAMES.get(state[1]['mode'],'UNKNOWN'))
        self.target_history.append(self.sample_target)
        if self.rx_error: self.message='CAN/LOG ERROR: '+self.rx_error
    def metrics(self):
        s=self.local_stats; h=self.health; n=h.get(0x200,{}); flags=n.get('health_flags',0); up=h.get(0x201,{}); e=h.get(0x202,{}); drop=h.get(0x204,{}); other=h.get(0x205,{})
        def fmt(i,k,bit,unit): return f"{i[k]/10:.1f}{unit}" if flags&bit and k in i else '--'
        def uptime(v): return f'{v//3600:02}:{v//60%60:02}:{v%60:02}' if v is not None else '--'
        local=self.local_can.get(0x202)
        return [('CPU usage',s.get('cpu','--'),fmt(n,'cpu_tenths_percent',1,'%'),None),
                ('RAM usage',s.get('ram','--'),fmt(n,'ram_tenths_percent',2,'%'),None),
                ('Boot uptime',s.get('session','--'),uptime(up.get('uptime_s')),None),
                ('Disk free',s.get('free','--'),f"{up['disk_free_mb']/1000:.2f} GB" if 'disk_free_mb' in up else '--',None),
                ('SW / Build',BUILD,self.peer_build or '--','versions'),
                ('Connection','CAN 500 kbit/s',self.connection(),None),
                ('CPU temp.',s.get('temp','--'),fmt(n,'temp_tenths_c',4,' C'),None),
                ('RX / TX errors',f'{local[0]} / {local[1]}' if local else '--',f"{e['rx_errors']} / {e['tx_errors']}" if e else '--','errors'),
                ('RX / TX drops','--',f"{drop['rx_dropped']} / {drop['tx_dropped']}" if drop else '--',None),
                ('Missed deadlines','--',str(other.get('missed_deadlines','--')),None)]


class InteractiveModel(MonitorModel):
    def settings_label(self): return self.mode.upper()+' / LIVE CONTROL'
    def __init__(self, backend):
        super().__init__(); self.interactive=True; self.backend=backend; self.page='Control'; self.phase='IDLE'; self.target=1000; self.kp,self.ki=BASE; self.gain_message='Select mode before START'; self.gain_pending=False; self.fault_history=deque(maxlen=10); self.last_fault=None; self.error_base=None; self.error_delta=None; self.estimator={}; self.commissioning=bool(getattr(getattr(backend,'control',None),'commissioning',False))
    def ingest(self,snap,now=None):
        super().ingest(snap,now); self.phase=snap['phase']; self.control_message=snap['control_message']; self.gain_message=snap.get('gain_message',''); self.gain_pending=snap.get('gain_pending',False)
        self.estimator=snap.get('estimator',{})
        local=self.local_can.get(0x202)
        if local is not None:
            if self.error_base is None or any(n<o for n,o in zip(local,self.error_base)): self.error_base=local
            self.error_delta=tuple(n-o for n,o in zip(local,self.error_base))
        if self.faults is not None and self.faults!=self.last_fault:
            if self.faults or self.last_fault:
                msg=f'Fault mask 0x{self.faults:04X}'; self.fault_history.append(msg); self.note(msg)
            self.last_fault=self.faults
    def command(self,name):
        if name=='stop':
            self.edit_key=None; self.modal=None
        if name=='start' and self.mode==TEST and not self.commissioning:
            self.note('Adaptive blocked: commissioning pending'); return
        ok=self.backend.request(name,self.target,MODE_CODES[self.mode]) if name=='start' else self.backend.request(name,self.target)
        if ok and name=='start': self.kp,self.ki=BASE
        self.note(('Requested ' if ok else 'Blocked ') + name.upper())
    def action(self,action):
        if action in ('start','stop','apply'): self.command(action)
        elif action=='Gains': self.page='Gains'
        elif action=='Estimator': self.page='Estimator'; self.modal=None
        elif action=='Faults': self.page='Faults'; self.modal=None
        elif action=='fault_reset':
            self.modal='Reset watchdog fault?'
        elif action=='confirm_fault_reset':
            self.modal=None; ok=self.backend.request('reset'); self.note('Fault reset requested' if ok else 'Reset blocked; inspect state')
        elif action=='gain_mode' or action.startswith('mode:'):
            if self.phase not in ('IDLE','STOPPED') or self.remote_state!='DISABLED': self.note('STOP and confirm disabled before mode change')
            else:
                self.mode=MODE_NAMES[int(action[-1])] if action.startswith('mode:') else {FIXED:MANUAL,MANUAL:TEST,TEST:FIXED}[self.mode]; self.kp,self.ki=BASE; self.note('Mode selected for next START')
        elif action.startswith('preset:'):
            if self.mode!=MANUAL or self.gain_pending: self.note('Select Manual PI; finish pending request')
            else: self.kp,self.ki={'A':BASE,'B':(.000033,.000153),'C':(.000027,.000187)}[action[-1]]
        elif action in ('kp','ki'):
            if self.mode!=MANUAL or self.gain_pending: self.note('Gain editing locked')
            else: self.edit_key=action; self.edit_value=''; self.edit_error=''
        elif action=='gain_apply':
            if self.mode!=MANUAL or not manual_pair((round(self.kp*1e8),round(self.ki*1e8))): self.note('Manual PI only; check gain limits')
            else:
                ok=self.backend.request('gain',(round(self.kp*1e8),round(self.ki*1e8)))
                self.note('Gain requested' if ok else 'Gain blocked; see status')
        elif action in ('plus','minus'): self.target=max(0,min(3000,self.target+(100 if action=='plus' else -100)))
        elif action=='target': self.edit_key='target'; self.edit_value=''; self.edit_error=''
        elif action=='key:OK' and self.edit_key=='target':
            try:
                value=float(self.edit_value)
                if not math.isfinite(value) or not value.is_integer() or not 0<=value<=3000: raise ValueError()
                self.target=int(value); self.edit_key=None; self.note('Requested RPM edited; START or APPLY to send')
            except ValueError: self.edit_error='Whole RPM: 0 to 3000'
        elif action.startswith('key:'):
            if self.edit_key in ('kp','ki') and self.mode!=MANUAL: self.edit_key=None; self.note('Gain editing locked')
            else: Model.action(self,action)
        else: super().action(action)


def scene(m):
    s = Scene()
    s.rect(0, 0, 480, 320, BG)
    s.text(12, 16, 'ADAPTIVE MOTOR CONTROL', 13, FG, True)
    s.text(248, 16, '● REC' if m.recording else 'LOG ERROR', 9,
           RED if m.recording else MUTED, True)
    s.text(421, 16, ('DEMO ' if m.demo else 'CAN ' if getattr(m,'interactive',False) else 'RX ' if getattr(m,'monitor',False) else '')+m.connection(), 9,
           GREEN if m.fresh() else RED, True, 'e')
    s.button(435, 1, 44, 29, '☰', 'system', '#2a405a', size=19)
    if m.page == 'Control' and getattr(m,'interactive',False):
        s.text(12,40,m.mode.upper()+' / MAX 3000 RPM',11,MUTED,True)
        s.button(325,30,143,23,m.remote_state+' / '+('--' if m.faults is None else f'{m.faults:04X}'),'Faults','#9d3542' if m.faults else CARD,size=10)
        s.rect(12,57,456,72,CARD)
        s.text(24,72,'REQUESTED RPM (edit then APPLY)',10,MUTED,True)
        s.button(24,85,220,35,f'{m.target} RPM  ✎','target',CARD,size=23)
        s.button(280,83,82,37,'−100','minus','#2a405a')
        s.button(373,83,82,37,'+100','plus','#2a405a')
        s.text(12,148,'Active target: '+str(m.sample_target if m.sample_target is not None else '--')+' RPM',13)
        s.text(12,171,'Applied Kp: '+(f"{m.active['kp']:.8f}" if m.active else '--')+'   Ki: '+(f"{m.active['ki']:.8f}" if m.active else '--'),12)
        s.button(365,138,103,39,'GAINS','Gains','#275888',size=12)
        s.button(12,192,145,43,'APPLY RPM','apply','#275888')
        s.button(167,192,145,43,'START LOCKED' if m.mode==TEST and not m.commissioning else 'START',None if m.mode==TEST and not m.commissioning else 'start','#445064' if m.mode==TEST and not m.commissioning else '#19664e',size=11 if m.mode==TEST else 12)
        s.button(322,192,146,43,'STOP','stop','#9d3542')
        s.text(12,247,getattr(m,'control_message',m.message)[:69],10,RED if m.phase in ('LOCKED','STOPPING') else MUTED)
        s.text(12,265,'Phase: '+m.phase+' | '+m.message[:42],10,MUTED)
    elif m.page=='Gains' and getattr(m,'interactive',False):
        for i,(label,code) in enumerate(((FIXED,0),(MANUAL,2),(TEST,1))):
            s.button(12+i*155,32,146,29,label,'mode:'+str(code),'#285a80' if m.mode==label else CARD,size=12)
        s.text(12,73,'N2: '+(m.remote_mode or '--')+' | STOP before mode change',10,MUTED)
        s.text(126,91,'CANDIDATE' if m.mode==TEST else 'REQUESTED',10,MUTED,True); s.text(315,91,'APPLIED (N2)',10,MUTED,True)
        for y,key in ((101,'kp'),(141,'ki')):
            s.text(15,y+16,key.upper(),14,FG,True)
            s.button(85,y,190,34,(f'{getattr(m,key):.8f}' if m.mode!=TEST else (f"{float(m.estimator['candidate_'+key]):.8f}" if m.estimator.get('candidate_'+key) not in (None,'') else '--'))+(' ✎' if m.mode==MANUAL else ' LOCK'),key if m.mode==MANUAL else None,CARD,size=13)
            s.text(315,y+17,f'{m.active[key]:.8f}' if m.active else '--',16,FG,True)
        if m.mode==MANUAL:
            for i,k in enumerate('ABC'): s.button(12+i*155,182,146,34,'PRESET '+k,'preset:'+k,'#2a405a')
            s.button(12,223,285,37,'APPLY GAINS','gain_apply','#275888')
        else:
            s.text(12,198,('Experimental adaptive / sensor proxy' if m.commissioning else 'Adaptive commissioning pending; START locked') if m.mode==TEST else 'Baseline gains locked',12,'#ffcb79')
            s.button(12,223,285,37,'ESTIMATOR','Estimator','#275888')
        s.button(306,223,162,37,'STOP','stop','#9d3542')
        s.text(12,270,(m.message if m.message.startswith(('Manual PI','Gain editing','STOP and','Mode selected','Select Manual')) else m.gain_message)[:75],10,MUTED)
    elif m.page=='Estimator' and getattr(m,'interactive',False):
        e=m.estimator if m.fresh() else {'status':'STALE','reason':'No fresh CAN telemetry'}
        status=e.get('status','WAITING')
        def fmt(key,form):
            val=e.get(key)
            return '--' if val in (None,'') else format(float(val),form)
        s.text(12,42,'ESTIMATOR / EXPERIMENTAL' if m.commissioning and m.mode==TEST else 'ESTIMATOR / READ ONLY',12,FG,True)
        s.text(468,42,status,11,GREEN if status in ('CANDIDATE','EXP_CANDIDATE') else '#ffcb79',True,'e')
        s.text(12,64,'LIVE ADS / Is proxy; provisional' if str(e.get('source','')).endswith('_ADS_SUPPLY_PROXY') else 'Provisional estimates',11,MUTED)
        for x,y,label,key,form in [(12,80,'Ra (ohm)','ra_hat_ohm','.4f'),(246,80,'Ke (V s/rad)','ke_hat_vs_rad','.6f'),(12,139,'Candidate Kp','candidate_kp','.8f'),(246,139,'Candidate Ki','candidate_ki','.8f')]:
            s.rect(x,y,222,52,CARD); s.text(x+9,y+12,label,10,MUTED); s.text(x+9,y+34,fmt(key,form),17,FG,True)
        s.text(12,205,'Updates: '+str(e.get('updates',0))+' | Queue drops: '+str(e.get('queue_drops',0))+(' | Wn: '+fmt('design_wn_rad_s','.2f') if e.get('design_method') in ('DISCRETE_SCHEDULED','DISCRETE_TWO_POLE','DISCRETE_TWO_POLE_V19') else ''),10,MUTED)
        reason=e.get('reason','Waiting for running motor data')
        import textwrap
        for i,line in enumerate(textwrap.wrap(reason,66)[:2]): s.text(12,221+i*15,line,10,'#ffcb79')
        s.button(12,250,222,26,'BACK TO GAINS','Gains','#275888',size=10)
        s.text(468,263,('AUTO ENABLED' if m.commissioning and m.mode==TEST else 'TX LOCKED'),10,MUTED,True,'e')
    elif m.page=='Faults' and getattr(m,'interactive',False):
        s.text(12,43,'FAULTS / RESET',13,FG,True)
        s.text(12,66,m.remote_state+' | '+('--' if m.faults is None else f'0x{m.faults:04X}'),13,RED if m.faults else GREEN)
        names=[name for bit,name in FAULT_NAMES.items() if (m.faults or 0)&(1<<bit)]
        for i,name in enumerate(names[:5]): s.text(12,88+i*18,name,12,RED)
        s.text(12,165,'Last: '+(m.fault_history[-1] if m.fault_history else 'No observed fault transition'),10,MUTED)
        s.text(12,185,'Only watchdog reset supported; others require inspection.',10,MUTED)
        s.text(12,205,(getattr(m,'control_message',m.message))[:70],10,MUTED)
        s.button(12,223,285,38,'RESET WATCHDOG','fault_reset','#275888')
        s.button(306,223,162,38,'STOP','stop','#9d3542')
    elif m.page == 'Control' and getattr(m,'monitor',False):
        s.text(12,42,'READ ONLY / MOTOR CONTROL LOCKED',12,'#ffcb79',True)
        s.rect(12,62,456,70,CARD)
        s.text(24,78,'REPORTED STATE',10,MUTED,True)
        s.text(24,104,m.remote_state,22,RED if m.faults else FG,True)
        s.text(456,104,'Faults: '+('--' if m.faults is None else f'0x{m.faults:04X}'),12,FG,False,'e')
        s.text(12,150,'Target: '+str(m.sample_target if m.sample_target is not None else '--')+' RPM',13)
        s.text(12,177,'Applied Kp: '+(f"{m.active['kp']:.8f}" if m.active else '--'),13)
        s.text(12,201,'Applied Ki: '+(f"{m.active['ki']:.8f}" if m.active else '--'),13)
        s.text(12,230,'No START, STOP or gain frames transmitted.',12,'#ffcb79')
        s.text(12,252,('ERROR: '+m.rx_error[:55]) if m.rx_error else 'Use independent motor power cutoff.',11,RED if m.rx_error else MUTED)
    elif m.page == 'Control':
        s.text(12, 41, 'CONTROL & SETTINGS', 11, MUTED, True)
        s.button(297, 29, 171, 27, m.mode+'  ▾', 'mode', size=11)
        s.rect(12, 64, 456, 68, CARD)
        s.text(25, 80, f'TARGET SPEED  (0–{speed_limit(m.mode)} RPM)', 10, MUTED, True)
        s.button(25, 91, 225, 32, f'{m.target} RPM  ✎', 'target', CARD, size=23)
        s.button(291, 77, 73, 43, '−', 'minus', '#2a405a', size=25)
        s.button(376, 77, 73, 43, '+', 'plus', '#2a405a', size=25)
        for x,key in ((12,'kp'),(168,'ki'),(324,'kd')):
            locked = key == 'kd' or m.mode == FIXED
            value = '0 (locked)' if key == 'kd' else f'{getattr(m,key):.6f}'
            s.button(x, 142, 144, 42, f'{key.capitalize()} {value}', key, size=12, fg=MUTED if locked else FG)
        s.button(12, 194, 152, 40, 'Apply settings', 'apply', '#275888', size=12)
        s.button(176, 194, 140, 40, 'START', 'start', '#19664e', size=15)
        s.button(328, 194, 140, 40, 'STOP', 'stop', '#9d3542', size=15)
        s.text(12, 248, m.message[:66], 10, MUTED)
        s.text(12, 267, 'Requested settings: '+m.settings_label(), 10,
               GREEN if m.applied else '#ffcb79', True)
    elif m.page == 'Status':
        s.text(12, 42, 'SYSTEM STATUS', 11, MUTED, True)
        s.text(218, 42, 'NODE 1 / UI', 11, BLUE, True, 'center')
        s.text(391, 42, 'NODE 2 / MOTOR', 11, GREEN, True, 'center')
        for i, (name, n1, n2, action) in enumerate(m.metrics()):
            y = 55+i*20
            s.rect(8, y, 464, 19, CARD if i%2 == 0 else BG, action)
            s.text(14, y+10, name, 10, MUTED)
            s.text(218, y+10, n1, 10, FG, False, 'center')
            s.text(391, y+10, n2, 10, FG, False, 'center')
        s.text(12, 265, ('DEMO examples | ' if m.demo else '')+m.data_label(), 9,
               MUTED if m.fresh() else RED)
    else:
        s.text(12, 42, 'MOTOR DATA  /  '+m.data_label(), 11,
               MUTED if m.fresh() else RED, True)
        monitor=getattr(m,'monitor',False)
        display=m.display_rpm if monitor else m.rpm
        rpm = '--' if display is None else ('~' if monitor and m.speed_quality=='NO_EDGE_ESTIMATE' else '')+f'{display:.0f}'
        shown_v=m.motor_v if monitor and (m.validity or 0)&0x200 else m.supply_v if monitor else m.motor_v
        voltage = '--' if shown_v is None else f'{shown_v:.2f}'
        current = '--' if m.supply_a is None else f'{m.supply_a:.3f}'
        for x,w,label,value,unit in [(12,150,'EST. SPEED' if monitor and m.speed_quality=='NO_EDGE_ESTIMATE' else 'ACTUAL SPEED',rpm,'RPM'),
                                     (171,145,'MOTOR V (RAW)' if monitor and (m.validity or 0)&0x200 else 'SUPPLY VOLTAGE' if monitor else 'MOTOR VOLTAGE',voltage,'V'),
                                     (325,143,'SUPPLY CURRENT',current,'A')]:
            s.rect(x, 54, w, 65, CARD)
            s.text(x+10, 68, label, 9, MUTED, True)
            s.text(x+10, 96, value, 23, FG, True)
            s.text(x+w-10, 100, unit, 10, MUTED, False, 'e')
        s.rect(12, 128, 456, 96, CARD)
        s.text(22, 142, 'Speed trend • last 30 s', 10, MUTED)
        target = m.sample_target if monitor else (m.active['target'] if m.active else None)
        s.text(456, 142, 'Confirmed target '+(str(target) if target is not None else '--'), 10, BLUE, False, 'e')
        for y in ((164,191,219) if monitor else (162,188,215)):
            s.line([(23,y),(456,y)], '#304258', 1)
        if monitor:
            # Timestamped 50 Hz samples, rendered at 5 Hz. No line across missing
            # groups or stale data. Amber = display-only no-edge filter estimate.
            now=m.trend_now; trend=[v for v in m.trend if 0<=now-v[0]<=30]
            maximum=max(100.,max((max(v[1] or 0,v[2] or 0) for v in trend),default=0)*1.1)
            s.text(42,155,'Speed',9,GREEN); s.text(104,155,'~ estimate',9,'#ffcb79'); s.text(183,155,'Target',9,BLUE)
            s.text(40,166,f'{maximum:.0f}',8,MUTED,False,'e'); s.text(40,219,'0',8,MUTED,False,'e')
            def pt(t,v): return (45+411*(1-(now-t)/30),219-min(1,max(0,v)/maximum)*55)
            for k,color in ((2,BLUE),(1,GREEN)):
                points=[]; old_quality=None; old=None
                def flush():
                    if len(points)>1: s.line(points,old_quality or color,1 if k==2 else 2)
                for v in trend:
                    if v[k] is None: flush(); points=[]; old=None; old_quality=None; continue
                    q=color if k==2 or v[3]=='MEASURED' else '#ffcb79'
                    if old_quality!=q:
                        flush(); points=[old] if old is not None else []
                    point=pt(v[0],v[k]); points.append(point); old=point; old_quality=q
                flush()
            if m.display_rpm is None:
                s.text(240,197,'Speed unavailable / stale' if m.validity is not None else 'Waiting for fresh motor data',11,MUTED,False,'center')
            elif m.speed_quality=='NO_EDGE_ESTIMATE':
                s.text(456,155,'No edges: estimated',9,'#ffcb79',False,'e')
        else:
            maximum = max(100.0, (target or 0)*1.2, max((v for v in m.history if v is not None), default=0)*1.1)
            if target is not None and not monitor:
                target_y = 219-min(1,target/maximum)*59
                s.line([(23,target_y),(456,target_y)], BLUE, 1)
            values = list(m.history)
            points = []
            for i,v in enumerate(values):
                if v is None:
                    if len(points)>1: s.line(points,GREEN,2)
                    points = []
                else:
                    points.append((23+i*433/149,219-min(1,max(0,v)/maximum)*59))
            if len(points)>1: s.line(points,GREEN,2)
            if monitor:
                pts=[]
                for i,v in enumerate(m.target_history):
                    if v is None:
                        if len(pts)>1: s.line(pts,BLUE,1)
                        pts=[]
                    else: pts.append((23+i*433/149,219-min(1,v/maximum)*59))
                if len(pts)>1: s.line(pts,BLUE,1)
            if m.rpm is None:
                s.text(240, 197, 'CAN/log error; see Control' if monitor and m.rx_error else 'Speed invalid / no fresh encoder edges' if monitor and m.validity is not None else 'Waiting for motor telemetry', 13, MUTED, False, 'center')
        s.text(12,234,((('Motor V* (raw): ' if (m.validity or 0)&0x200 else 'Motor V: ')+('--' if m.motor_v is None else f'{m.motor_v:.2f}')+' / Ia: '+('--' if m.armature_a is None else f'{m.armature_a:.3f}')+' | PWM ') if monitor else 'R est: -- Ω  |  Flux est: --  |  Duty ')+('--' if m.duty is None else f'{100*m.duty:.1f}%'),9,MUTED)
        gains = (f"Kp {m.active['kp']:.6f}  Ki {m.active['ki']:.6f}  Kd {m.active['kd']:.1f}") if m.active else 'Kp --  Ki --  Kd --'
        s.text(12, 250, 'Active '+gains, 10, MUTED)
        s.button(364, 244, 104, 29, 'VIEW LOG', 'logs', '#275888', size=10)
        s.text(12, 265, ('REC: ' if m.recording else 'Log: ')+m.log_name[:49], 8, RED if m.recording else MUTED)
    for i, page in enumerate(('Control', 'Status', 'Data')):
        s.button(i*120, 281, 119, 39, page.upper(), page,
                 '#285a80' if m.page == page else '#1c2b3c', size=12)
    s.button(360,281,120,39,'RX ONLY' if getattr(m,'monitor',False) and not getattr(m,'interactive',False) else 'STOP','stop','#445064' if getattr(m,'monitor',False) and not getattr(m,'interactive',False) else '#9d3542',size=12)
    if m.modal:
        s.hits.clear()
        s.rect(0, 0, 480, 320, BG)
        s.text(15, 25, m.modal, 18, FG, True)
        if m.modal=='Reset watchdog fault?' and getattr(m,'interactive',False):
            s.text(12,82,'Motor must be stationary; zero PWM confirmed.',13,MUTED)
            s.text(12,114,'Reset does not start motor. Inspect cause first.',13,MUTED)
            s.button(12,190,222,46,'CANCEL','close',CARD)
            s.button(246,190,222,46,'CONFIRM RESET','confirm_fault_reset','#275888')
            s.button(12,265,456,43,'STOP','stop','#9d3542'); return s
        if m.modal == 'System menu' and getattr(m,'monitor',False):
            s.button(12,58,456,42,'View log file','logs','#275888')
            if getattr(m,'interactive',False): s.button(12,105,456,38,'Fault details / reset','Faults','#275888')
            s.text(12,160,'OS restart/shutdown locked.' if getattr(m,'interactive',False) else 'Read-only monitor: system commands locked.',12,MUTED)
            s.button(12,265,330 if getattr(m,'interactive',False) else 456,43,'BACK','close','#285a80')
            if getattr(m,'interactive',False): s.button(354,265,114,43,'STOP','stop','#9d3542')
            return s
        if m.modal == 'System menu':
            for i,(label,action,color) in enumerate([
                ('View log file','logs','#275888'),
                ('Reset parameters','reset',CARD),
                ('Restart application','restart',CARD),
                ('Shut down system','poweroff','#9d3542')]):
                s.button(12, 58+i*47, 456, 38, label, action, color, size=13)
            s.button(12, 265, 330, 43, 'BACK', 'close', '#285a80')
            s.button(354,265,114,43,'RX ONLY' if getattr(m,'monitor',False) and not getattr(m,'interactive',False) else 'STOP','stop','#445064' if getattr(m,'monitor',False) and not getattr(m,'interactive',False) else '#9d3542',size=12)
            return s
        if m.modal.startswith('Confirm '):
            operation = m.modal.split(' ',1)[1]
            if operation == 'reset':
                lines = ['Reset target to zero and restore baseline PI?',
                         'Fixed PI mode; settings become unapplied.',
                         'Logs, uptime and error counters are retained.',
                         'This resets local UI settings only.']
            elif operation == 'restart':
                lines = ['Restart this display application?',
                         'First request STOP and require Node 2 STOPPED ACK.',
                         'Then save the log and restart the app.',
                         'No acknowledgement means no restart.']
            else:
                lines = ['Stop motor → confirm STOPPED → save logs.',
                         'Request Node 2 shutdown and require its ACK.',
                         'Then save local log and shut down Node 1.',
                         'Desktop/demo power-off is blocked.']
            for i,value in enumerate(lines):
                s.text(15, 80+i*31, value, 12, MUTED)
            s.button(12, 224, 222, 42, 'CANCEL', 'close', CARD)
            s.button(246, 224, 222, 42, 'CONFIRM', 'confirm:'+operation, '#9d3542')
            s.button(12,277,456,37,'STOP','stop','#9d3542',size=14)
            return s
        if m.modal.startswith('Software'):
            lines = ['NODE 1: '+BUILD, 'OS/kernel: '+platform.release()[:35],
                     'Python: '+platform.python_version(),
                     'NODE 2: motor-demo-0.1 (example)' if m.demo else 'NODE 2: '+(getattr(m,'peer_build',None) or 'version report pending'),
                     'Final reports: app, OS, kernel, Python, build ID.']
        elif m.modal.startswith('Packet') and getattr(m,'interactive',False):
            local=m.local_can.get(0x202); peer=m.health.get(0x202,{})
            lines=['Node 1 total RX/TX: '+str(local or 'N/A'), 'Node 1 since UI start RX/TX: '+str(m.error_delta or 'N/A'), 'Node 2 total RX/TX: '+str((peer['rx_errors'],peer['tx_errors']) if peer else 'N/A'), 'Incomplete / sequence gaps: '+str((m.counts.get('incomplete'),m.counts.get('gaps'))), 'Use can_diagnostics.py for RX overflow counters.']
        elif m.modal.startswith('Packet'):
            lines = ['Application packet errors: invalid ID / length / payload.',
                     'Keep separate counters for RX invalid and TX failures.',
                     'CAN bus errors, dropped frames and bus-off are separate.',
                     'No telemetry means unavailable, never assumed zero.']
        else:
            lines = ['D1 → D2 and D2 → D1 are ONE-WAY measurements.',
                     'They require synchronized clocks and timestamp rules.',
                     'Without clock sync: display N/A, not RTT / 2.',
                     'RTT must be measured and labelled separately.',
                     'Prototype example values are simulated, not measured.']
        for i, value in enumerate(lines):
            s.text(15, 70+i*29, value, 11, MUTED)
        if m.demo and m.modal == 'Latency definitions':
            s.button(12,216,456,34,'Pause demo peer' if m.demo_link else 'Resume demo peer',
                     'demo_link','#275888',size=12)
        s.button(12, 265, 330, 43, 'BACK', 'close', '#285a80')
        s.button(354,265,114,43,'RX ONLY' if getattr(m,'monitor',False) and not getattr(m,'interactive',False) else 'STOP','stop','#445064' if getattr(m,'monitor',False) and not getattr(m,'interactive',False) else '#9d3542',size=12)
    if m.edit_key:
        s.hits.clear()
        s.rect(0, 0, 480, 320, BG)
        s.text(12, 21, 'Set '+m.edit_key.upper(), 16, FG, True)
        s.text(468, 21, 'DEMO VALUES' if m.demo else 'EDIT ONLY' if getattr(m,'interactive',False) else 'NO CAN OUTPUT', 11, '#ffcb79', True, 'e')
        s.rect(12, 42, 456, 43, CARD)
        s.text(26, 58, m.edit_value or 'Enter a value', 20)
        hint = {'target': f'Whole RPM: 0 to {3000 if getattr(m,"interactive",False) else speed_limit(m.mode)}',
                'kp': 'Kp: 0.000010 to 0.000060',
                'ki': 'Ki: 0.000050 to 0.000340'}.get(m.edit_key,'Kd = 0')
        s.text(26, 77, m.edit_error or hint, 11, RED if m.edit_error else MUTED, True)
        rows = [('7','8','9','Del'), ('4','5','6','Cancel'),
                ('1','2','3','OK'), ('.','0','00','OK')]
        for r, keys in enumerate(rows):
            for c,key in enumerate(keys):
                s.button(12+c*117, 88+r*45, 105, 40, key, 'key:'+key,
                         '#19664e' if key == 'OK' else CARD, size=17)
        s.button(12,276,456,38,'STOP','stop','#9d3542',size=14)
    return s


def export_previews(directory):
    from PIL import Image, ImageDraw, ImageFont
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    images = []
    for page in ('Control', 'Status', 'Data', 'System'):
        m = Model(True)
        m.page = page if page != 'System' else 'Control'
        if page == 'System':
            m.modal = 'System menu'
        m.running = True
        m.active = m.requested()
        m.ack_status = 'APPLIED'
        m.recording = True
        m.log_name = 'ui_session_DEMO.csv'
        m.last_motor = time.monotonic()
        m.rpm, m.motor_v, m.supply_a = 998, 7.8, .12
        m.history = deque([1000*(1-math.exp(-i/15))+8*math.sin(i/3) for i in range(150)], maxlen=150)
        image = Image.new('RGB', (960,640), BG)
        draw = ImageDraw.Draw(image)
        for op in scene(m).ops:
            if op[0] == 'rect':
                _, x,y,w,h,color = op
                draw.rectangle((2*x,2*y,2*(x+w),2*(y+h)), fill=color)
            elif op[0] == 'text':
                _,x,y,value,size,color,bold,anchor = op
                font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf', size*2)
                draw.text((2*x,2*y), value, font=font, fill=color,
                          anchor={'w':'lm','center':'mm','e':'rm'}[anchor])
            else:
                _,points,color,width = op
                draw.line([(2*x,2*y) for x,y in points], fill=color, width=width*2)
        image.save(directory/(page.lower()+'.png'))
        images.append(image)
    composite = Image.new('RGB',(2020,1500),'#e9edf3')
    d = ImageDraw.Draw(composite)
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',32)
    d.text((40,18),'480 × 320 TOUCH UI — THREE PAGES + SYSTEM MENU',font=font,fill='#142438')
    for image, xy, title in zip(images,[(30,90),(1030,90),(30,785),(1030,785)],['CONTROL & SETTINGS','SYSTEM STATUS • BOTH NODES','MOTOR DATA & LOG ACCESS','SYSTEM ACTIONS • CONFIRM BEFORE EXECUTING']):
        composite.paste(image,xy)
        d.text((xy[0],xy[1]+648),title,font=font,fill='#142438')
    small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',26)
    d.text((40,58),'Example values only. Kd = 0 keeps PI behaviour. CAN/motor backend is not connected.',font=small,fill='#33465c')
    composite.save(directory/'Touch_UI_Overview.png')


def local_metrics(previous_cpu):
    stats = {}
    try:
        vals = [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
        total, idle = sum(vals), vals[3]+vals[4]
        if previous_cpu and total > previous_cpu[0]:
            stats['cpu'] = f'{100*(1-(idle-previous_cpu[1])/(total-previous_cpu[0])):.0f} %'
        previous_cpu = total,idle
        mem = dict((line.split(':')[0],int(line.split()[1])) for line in Path('/proc/meminfo').read_text().splitlines())
        used,total = (mem['MemTotal']-mem['MemAvailable'])/1024, mem['MemTotal']/1024
        stats['ram'] = f'{used:.0f} / {total:.0f} MB'
        seconds = int(float(Path('/proc/uptime').read_text().split()[0]))
        stats['session'] = f'{seconds//3600:02}:{seconds//60%60:02}:{seconds%60:02}'
    except (OSError,ValueError,KeyError):
        pass
    total, used, _ = shutil.disk_usage('/')
    stats['free'] = f'{(total-used)/1e9:.2f} GB'
    stats['disk'] = f'{used/2**30:.1f} / {total/2**30:.1f} GB'
    try:
        stats['temp'] = f"{int(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/1000:.1f} °C"
    except (OSError,ValueError):
        stats['temp'] = 'Unavailable'
    return stats,previous_cpu


def tail_log(path, limit=65536):
    """Bounded file read for the low-memory Pi; returns header + recent lines."""
    with Path(path).open('rb') as f:
        header = f.readline(4096)
        size = f.seek(0, 2)
        offset = max(0, size-limit)
        f.seek(offset)
        data = f.read(limit)
    if offset:
        data = data.partition(b'\n')[2]
        data = header+b'\n... RECENT FILE CONTENT ...\n'+data
    return data.decode('utf-8', errors='replace').replace('\x00', '')


def readable_log(path, limit=65536):
    """Compact recent session rows for a 480x320 display; retain raw CSV on disk."""
    with Path(path).open('rb') as f:
        header = f.readline(4096)
        head_end = f.tell()
        size = f.seek(0,2)
        offset = max(head_end,size-limit)
        f.seek(offset)
        if offset > head_end:
            f.readline()  # discard potentially incomplete first record
        data = f.read(limit)
    rows = csv.DictReader((header+data).decode('utf-8',errors='replace').splitlines())
    required = {'elapsed_s','kind','rpm_filtered','active_target_rpm','duty_fraction'}
    if not required.issubset(rows.fieldnames or []):
        return tail_log(path,limit)
    lines = deque(maxlen=150)
    def fmt(v,digits=0,mult=1):
        try: return f'{float(v)*mult:.{digits}f}'
        except (ValueError,TypeError): return '--'
    for row in rows:
        t = fmt(row.get('elapsed_s'),1)
        if row.get('kind') == 'event':
            lines.append(f'{t:>7}s EVENT {row.get("event", "")}')
        else:
            source = row.get('source','')
            rpm = fmt(row.get('rpm_filtered'))
            target = fmt(row.get('active_target_rpm'))
            pwm = fmt(row.get('duty_fraction'),1,100)
            lines.append(f'{t:>7}s {rpm:>6} {target:>6} {pwm:>6}  {source}')
    return ' Time       RPM Target  PWM%  Source\n'+'\n'.join(lines)


def is_raspberry_pi():
    try:
        return 'Raspberry Pi' in Path('/proc/device-tree/model').read_text()
    except OSError:
        return False


def poweroff_allowed(demo, opt_in, on_pi):
    return not demo and opt_in and on_pi


class SessionLog:
    def __init__(self, directory):
        directory = Path(directory).expanduser()
        directory.mkdir(parents=True,exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.path = directory/f'ui_session_{stamp}_{os.getpid()}_{time.time_ns()%1000000000:09d}.csv'
        self.file = self.path.open('x',newline='',buffering=1)
        self.writer = csv.writer(self.file)
        self.writer.writerow(['local_time','elapsed_s','source','kind','event',
            'requested_mode','requested_target_rpm','requested_kp','requested_ki','requested_kd',
            'active_mode','active_target_rpm','active_kp','active_ki','active_kd',
            'node2_running','connection','data_age_s','settings_state','pending_sequence','pending_kind',
            'rpm_raw','rpm_filtered','motor_v_raw','motor_v_filtered',
            'supply_a_raw','supply_a_filtered','duty_fraction','resistance_estimate_ohm',
            'flux_estimate_model_units','node2_packet_errors','node1_build','node2_build'])
        self.start = time.monotonic()

    def record(self, model, event='', kind='sample'):
        active = model.active or {}
        pending = model.pending or {}
        self.writer.writerow([time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            round(time.monotonic()-self.start,3),'DEMO' if model.demo else 'LIVE_CONTROL' if getattr(model,'interactive',False) else 'LIVE_RX' if getattr(model,'monitor',False) else 'LOCAL_DISCONNECTED',
            kind,event,model.mode,model.target,model.kp,model.ki,model.kd,
            active.get('mode'),active.get('target'),active.get('kp'),active.get('ki'),active.get('kd'),
            None if model.running is None else int(model.running),model.connection(),
            None if model.last_motor is None else round(time.monotonic()-model.last_motor,3),
            model.settings_label(),pending.get('seq'),pending.get('kind'),
            model.rpm_raw,model.rpm,model.motor_v_raw,model.motor_v,
            model.supply_a_raw,model.supply_a,model.duty,model.resistance,model.flux,
            2 if model.demo else None,BUILD,'motor-demo-0.1' if model.demo else getattr(model,'peer_build',None)])

    def sync(self):
        if not self.file.closed:
            self.file.flush()
            os.fsync(self.file.fileno())

    def close(self):
        if not self.file.closed:
            try:
                self.sync()
            finally:
                self.file.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--demo',action='store_true')
    p.add_argument('--live-monitor',action='store_true')
    p.add_argument('--live-control',action='store_true')
    p.add_argument('--experimental-adaptive',action='store_true',help='Opt in to experimental automatic gain application')
    p.add_argument('--interface',default='can0')
    p.add_argument('--design-profile',choices=('v18','v19'),default='v19')
    p.add_argument('--windowed',action='store_true')
    p.add_argument('--export-preview')
    p.add_argument('--log-dir',default=str(Path.home()/'motor_project_logs'))
    p.add_argument('--enable-poweroff',action='store_true',
                   help='Allow confirmed local power-off on a Raspberry Pi only; never in demo mode')
    args = p.parse_args()
    if args.experimental_adaptive and not args.live_control: p.error('Experimental adaptive requires live-control')
    if (args.live_monitor or args.live_control) and (args.demo or args.export_preview or (args.live_monitor and args.live_control)): p.error('Choose demo/preview OR live monitor')
    monitor=None
    if args.live_monitor or args.live_control:
        from common.can_init import initialize_can
        from node1.communication.live_monitor import LiveMonitor
        initialize_can(args.interface)
        if args.live_control:
            from node1.communication.interactive_backend import Interactive
            monitor=Interactive(args.interface,args.log_dir,args.experimental_adaptive,design_profile=args.design_profile)
        else: monitor=LiveMonitor(args.interface,args.log_dir)
    if args.export_preview:
        export_previews(args.export_preview)
        return
    import tkinter as tk
    root = tk.Tk()
    root.title('Adaptive motor control - '+BUILD)
    root.geometry('480x320')
    root.resizable(False,False)
    if not args.windowed:
        root.attributes('-fullscreen',True)
    canvas = tk.Canvas(root,width=480,height=320,bg=BG,highlightthickness=0)
    canvas.pack(anchor='nw')
    m = InteractiveModel(monitor) if args.live_control else MonitorModel() if monitor else Model(args.demo)
    if monitor: monitor.start()
    current = [None]
    cpu = [None]
    last_health = [0.0]
    last_log = [0.0]
    log_error = [None]
    recorder = None
    last_event = [0]

    def record(event='',kind='sample'):
        if m.recording and recorder is not None and not recorder.file.closed and log_error[0] is None:
            try:
                recorder.record(m,event,kind)
            except OSError as exc:
                log_error[0] = str(exc)
                m.recording = False
                m.note('Log write failed - storage unavailable')

    # Every application launch owns one session file; recording cannot be toggled.
    try:
        recorder = SessionLog(args.log_dir)
        m.recording = True
        m.log_name = recorder.path.name
        m.note('Automatic session recording started')
        record('application_started','event')
    except OSError as exc:
        log_error[0] = str(exc)
        m.recording = False
        m.log_name = 'LOG ERROR: storage unavailable'
        m.note('LOG ERROR: cannot create session file; check storage')
        print('Automatic logging failed:',exc, file=sys.stderr)

    log_panel = [None]

    def show_log():
        # Single root window: works without a window manager on bare X/VNC.
        if log_panel[0] is not None:
            return
        m.modal = None
        panel = tk.Frame(root,bg=BG)
        log_panel[0] = panel
        panel.place(x=0,y=0,width=480,height=320)
        panel.lift()
        selected = [recorder.path if recorder is not None else None]
        raw = [False]
        picker = [None]
        status = tk.Label(panel,text='',bg=BG,fg='#ffcb79',font=('DejaVu Sans',9),anchor='w')
        status.place(x=6,y=25,width=468,height=20)
        heading = tk.Label(panel,text='',bg=BG,fg=FG,font=('DejaVu Sans',10),anchor='w')
        heading.place(x=6,y=2,width=468,height=23)
        content = tk.Text(panel,wrap='none',bg=CARD,fg=FG,font=('DejaVu Sans Mono',10),borderwidth=0)
        content.place(x=6,y=48,width=446,height=181)
        scroll = tk.Scrollbar(panel,orient='vertical',command=content.yview)
        scroll.place(x=452,y=48,width=22,height=181)
        content.config(yscrollcommand=scroll.set)
        hscroll = tk.Scrollbar(panel,orient='horizontal',command=content.xview)
        hscroll.place(x=6,y=229,width=446,height=18)
        content.config(xscrollcommand=hscroll.set)

        def button(parent,x,y,w,h,title,cmd,red=False):
            widget = tk.Button(parent,text=title,command=cmd,bg='#9d3542' if red else '#275888',
                               fg=FG,font=('DejaVu Sans',10),padx=1,pady=0)
            widget.place(x=x,y=y,width=w,height=h)
            return widget

        def update_status():
            if log_panel[0] is panel and panel.winfo_exists():
                status.config(text=(m.connection()+' | '+m.message)[:75])
                panel.after(200,update_status)
        def refresh():
            heading.config(text=Path(selected[0]).name if selected[0] else 'LOG VIEWER')
            try:
                if recorder is not None and not recorder.file.closed:
                    recorder.file.flush()
                if selected[0] is None:
                    data = 'No session log available.\n'+str(log_error[0] or '')+'\nTap Open file.'
                elif raw[0] or Path(selected[0]).suffix.lower() != '.csv':
                    data = tail_log(selected[0])
                else:
                    data = readable_log(selected[0])
            except (OSError,ValueError,csv.Error) as exc:
                data = 'Cannot open file: '+str(exc)
            content.config(state='normal')
            content.delete('1.0','end')
            content.insert('1.0',data)
            content.config(state='disabled')
            content.see('end')
        def close():
            log_panel[0] = None
            panel.destroy()
            render()
        def stop_from_dialog():
            m.command('stop')
            record('STOP_from_log_view','event')
        def toggle():
            raw[0] = not raw[0]
            view_button.config(text='Summary' if raw[0] else 'Raw CSV')
            refresh()
        def browse():
            if picker[0] is not None:
                return
            choose_panel = tk.Frame(panel,bg=BG)
            picker[0] = choose_panel
            choose_panel.place(x=0,y=0,width=480,height=320)
            choose_panel.lift()
            tk.Label(choose_panel,text='Select a saved log',bg=BG,fg=FG,font=('DejaVu Sans',12)).place(x=6,y=4,width=468,height=28)
            listing = tk.Listbox(choose_panel,bg=CARD,fg=FG,font=('DejaVu Sans Mono',10),exportselection=False)
            listing.place(x=6,y=36,width=446,height=224)
            bar = tk.Scrollbar(choose_panel,orient='vertical',command=listing.yview)
            bar.place(x=452,y=36,width=22,height=224)
            listing.config(yscrollcommand=bar.set)
            try:
                files = sorted((p for p in Path(args.log_dir).expanduser().iterdir()
                                if p.is_file() and p.suffix.lower() in ('.csv','.txt','.log')),
                               key=lambda p:p.stat().st_mtime,reverse=True)[:100]
            except OSError:
                files = []
            for path in files: listing.insert('end',path.name)
            if files: listing.selection_set(0)
            def close_picker():
                picker[0] = None
                choose_panel.destroy()
            def choose():
                choice = listing.curselection()
                if choice:
                    selected[0] = files[choice[0]]
                    close_picker()
                    refresh()
            for x,title,cmd in [(6,'Up',lambda:listing.yview_scroll(-4,'units')),(100,'Down',lambda:listing.yview_scroll(4,'units')),
                                (194,'Open',choose),(288,'Back',close_picker),(382,'STOP',stop_from_dialog)]:
                button(choose_panel,x,270,90,44,'RX ONLY' if monitor and not args.live_control and title=='STOP' else title,cmd,title=='STOP' and (not monitor or args.live_control))
        for x,title,cmd in [(6,'Up',lambda:content.yview_scroll(-4,'units')),(100,'Down',lambda:content.yview_scroll(4,'units')),
                            (194,'Left',lambda:content.xview_scroll(-12,'units')),(288,'Right',lambda:content.xview_scroll(12,'units'))]:
            button(panel,x,250,90,28,title,cmd)
        view_button = button(panel,382,250,92,28,'Raw CSV',toggle)
        for x,title,cmd in [(6,'Open file',browse),(124,'Refresh',refresh),(242,'Back',close),(360,'STOP',stop_from_dialog)]:
            button(panel,x,282,114,34,'RX ONLY' if monitor and not args.live_control and title=='STOP' else title,cmd,title=='STOP' and (not monitor or args.live_control))
        refresh()
        update_status()

    def system_operation(operation):
        if m.system_authorized != operation or not m.stopped_confirmed():
            m.system_authorized = None
            m.note('BLOCKED: fresh Node 2 STOPPED acknowledgement required')
            return
        m.system_authorized = None
        if operation == 'restart':
            record('STOPPED_ACK_verified_application_restart','event')
            if recorder is not None:
                recorder.sync()
            try:
                os.execv(sys.executable,[sys.executable]+sys.argv)
            except OSError as exc:
                record('application_restart_failed: '+str(exc),'event')
                m.note('Restart failed; session recording continues')
                print('Restart failed:',exc)
        elif not poweroff_allowed(m.demo,args.enable_poweroff,is_raspberry_pi()):
            m.note('DEMO shutdown sequence checked; no OS power-off' if m.demo else 'Shutdown blocked: Pi opt-in required')
            record('poweroff_blocked','event')
        else:
            record('STOPPED_and_peer_logs_and_peer_shutdown_ACK_verified','event')
            if recorder is not None:
                recorder.sync()
            try:
                proc = subprocess.Popen(['systemctl','poweroff'],stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE,text=True)
                m.message = 'Node 1 shutdown requested'
                def check_result():
                    if proc.poll() is None:
                        root.after(100,check_result)
                    elif proc.returncode:
                        _,err = proc.communicate()
                        m.message = 'Shutdown failed - permissions/service error'
                        print('Shutdown failed:',err)
                        record('poweroff_failed: '+err[:200],'event')
                root.after(100,check_result)
            except OSError as exc:
                m.message = 'Shutdown command unavailable'
                record('poweroff_failed: '+str(exc),'event')
    def render():
        canvas.delete('all')
        current[0] = scene(m)
        for op in current[0].ops:
            if op[0] == 'rect':
                _,x,y,w,h,color = op
                canvas.create_rectangle(x,y,x+w,y+h,fill=color,outline=color)
            elif op[0] == 'text':
                _,x,y,value,size,color,bold,anchor = op
                canvas.create_text(x,y,text=value,fill=color,
                                   font=('DejaVu Sans',-size,'bold' if bold else 'normal'),anchor=anchor)
            else:
                _,points,color,width = op
                canvas.create_line(*[v for point in points for v in point],fill=color,width=width)
    def click(event):
        for x1,y1,x2,y2,action in reversed(current[0].hits):
            if x1<=event.x<=x2 and y1<=event.y<=y2:
                if action == 'logs':
                    show_log()
                else:
                    m.action(action)
                record(action,'event')
                if m.system_request:
                    request,m.system_request = m.system_request,None
                    system_operation(request)
                render()
                return
    def update():
        if monitor: m.ingest(monitor.snapshot())
        if args.live_control and m.recording: monitor.pulse()
        m.tick()
        if not m.demo and time.monotonic()-last_health[0]>=1:
            m.local_stats,cpu[0] = local_metrics(cpu[0])
            last_health[0] = time.monotonic()
        for number,stamp,message in list(m.events):
            if number>last_event[0]:
                record(message,'event')
                last_event[0] = number
        if m.system_request:
            request,m.system_request = m.system_request,None
            system_operation(request)
        if time.monotonic()-last_log[0]>=1:
            record()
            last_log[0] = time.monotonic()
        render()
        root.after(200,update)
    canvas.bind('<Button-1>',click)
    root.bind('<Escape>',lambda e:root.destroy())
    root.bind('<Control-q>',lambda e:root.destroy())
    update()
    try:
        root.mainloop()
    finally:
        if monitor: monitor.close()
        if recorder is not None:
            if not recorder.file.closed:
                record('application_closed','event')
            recorder.close()


if __name__ == '__main__':
    main()
