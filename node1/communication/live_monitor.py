"""Receive-only v1 telemetry adapter. No application frame transmission."""
import csv, threading, time, struct, os
from pathlib import Path
from collections import deque
from common.can_protocol import *
from node1.communication.measurement_groups import Groups, MEASURE
from common.health import Health

FIELDS=['elapsed_s','kind','source','sample_seq','timestamp_ms','rpm_filtered','raw_rpm','active_target_rpm','duty_fraction','supply_v','supply_a','motor_v','armature_a','validity','acquisition_us','group_span_ms','display_rpm','speed_quality']

class Receiver:
    def __init__(self):
        self.groups=Groups(); self.latest=None; self.status=None; self.gains=None; self.health={}; self.last_seen=None; self.boot=None; self.bad=0; self.rx=0; self.trend=deque(maxlen=1502); self.motion_seen=False; self.idle_seen=False; self.trend_seq=None
    def clear(self):
        self.groups=Groups(); self.latest=self.status=self.gains=None; self.health={}; self.last_seen=None; self.trend.clear(); self.motion_seen=False; self.idle_seen=False; self.trend_seq=None
    def feed(self,raw,now):
        try: i,p=unpack_frame(raw); d=decode(i,p)
        except (ValueError,struct.error): self.bad+=1; return
        if SCHEMA[i][0]!='2>1': return
        if self.last_seen is not None and now-self.last_seen>1.5: self.clear()
        if i==0x203:
            if self.boot is not None and d['boot_id']!=self.boot: self.clear()
            self.boot=d['boot_id']
        self.last_seen=now; self.rx+=1
        if i in (0x090,0x186): self.status=(now,d)
        elif i==0x183: self.gains=(now,d)
        elif i>=0x200: self.health[i]=(now,d)
        elif i in MEASURE:
            result=self.groups.add(i,d,now)
            if result:
                g,span=result; a,b,c,e=(g[k] for k in (0x180,0x181,0x182,0x184)); v=e['validity']
                def val(bit,value,scale=1,sentinel=False): return value/scale if v&(1<<bit) and (not sentinel or value!=UNAVAILABLE) else None
                row=dict(kind='sample',source='LIVE_RX',sample_seq=a['sample_seq'],timestamp_ms=e['timestamp_ms'],rpm_filtered=val(0,a['speed_rpm']),raw_rpm=val(5,c['raw_rpm']),active_target_rpm=a['target_rpm'],duty_fraction=a['pwm_centi_percent']/10000,supply_v=val(1,b['supply_mv'],1000),supply_a=val(2,b['supply_ma'],1000),motor_v=val(3,c['motor_mv'],1000,True),armature_a=val(4,c['armature_ma'],1000,True),validity=v,acquisition_us=val(6,b['acquisition_us']),group_span_ms=span*1000)
                # Display-only value: preserve invalid measurement fields for estimator.
                # At zero output, show the transmitted filter decay after no-edge timeout.
                # During initial breakaway, show its zero/decay estimate only if a fresh
                # idle period preceded this start; never replace loss during running.
                target=row['active_target_rpm']; idle=target==0 and row['duty_fraction']==0
                fault=bool(self.status and self.status[1]['faults'])
                if idle:
                    self.motion_seen=False; self.idle_seen=not fault
                elif row['rpm_filtered'] is not None:
                    self.motion_seen=True
                if row['rpm_filtered'] is not None and not fault:
                    display=row['rpm_filtered']; quality='MEASURED'
                elif not fault and (idle or (self.idle_seen and not self.motion_seen)) and v&0x40:
                    display=a['speed_rpm']; quality='NO_EDGE_ESTIMATE'
                else:
                    display=None; quality='INVALID'
                row.update(display_rpm=display,speed_quality=quality)
                seq=row['sample_seq']
                if self.trend and (self.trend_seq is None or ((seq-self.trend_seq)&65535)!=1 or now-self.trend[-1][0]>.1):
                    self.trend.append((now,None,None,'INVALID'))
                self.trend.append((now,display,target,quality)); self.trend_seq=seq
                self.latest=(now,row); return row
    def snapshot(self, include_trend=False):
        return dict(trend=tuple(self.trend) if include_trend else (),latest=self.latest,status=self.status,gains=self.gains,health=self.health.copy(),last_seen=self.last_seen,rx=self.rx,bad=self.bad,complete=self.groups.complete,gaps=self.groups.gaps,incomplete=self.groups.incomplete)

class LiveMonitor:
    def __init__(self,interface,directory):
        self.interface=interface; self.receiver=Receiver(); self.lock=threading.Lock(); self.stop=threading.Event(); self.error=''; self.directory=Path(directory).expanduser(); self.directory.mkdir(parents=True,exist_ok=True)
        self.path=self.directory/f'can_samples_{time.strftime("%Y%m%d_%H%M%S")}_{os.getpid()}.csv'; self.local=Health(interface)
    def start(self):
        self.local.__enter__(); self.thread=threading.Thread(target=self.run,daemon=True); self.thread.start()
    def run(self):
        try:
            with open_can(self.interface) as sock, self.path.open('x',newline='') as f:
                w=csv.DictWriter(f,fieldnames=FIELDS); w.writeheader(); f.flush(); start=last_flush=time.monotonic()
                while not self.stop.is_set():
                    for _ in range(256):
                        if self.stop.is_set(): break
                        try: raw=sock.recv(16)
                        except BlockingIOError: break
                        now=time.monotonic()
                        with self.lock: row=self.receiver.feed(raw,now)
                        if row is not None: w.writerow(dict(row,elapsed_s=f'{now-start:.6f}'))
                    if time.monotonic()-last_flush>=.5: f.flush(); last_flush=time.monotonic()
                    self.stop.wait(.003)
                f.flush(); os.fsync(f.fileno())
        except Exception as exc:
            self.error=str(exc); print('CAN monitor failed:',exc,flush=True)
    def snapshot(self):
        with self.lock: s=self.receiver.snapshot(include_trend=True)
        s.update(error=self.error,local=self.local.snapshot()); return s
    def close(self):
        self.stop.set(); self.thread.join(timeout=3); self.local.__exit__(None,None,None)
