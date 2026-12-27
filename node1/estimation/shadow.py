#!/usr/bin/env python3
"""Read-only Node 1 shadow estimator. Reads CSV only; no CAN/GPIO/control writes."""
import argparse
import csv
import json
import math
import os
import time
from collections import Counter
from pathlib import Path
import numpy as np
from node2.sensors.sensor_live import EXPERIMENTAL_V
from node1.control.discrete_pi import design, design_optimized, design_v19, method_for
from node1.estimation.motor_model import Filter, RA0, KE0, gains, model, LO, HI

REQUIRED = 0x01 | 0x08 | 0x10 | 0x40 | 0x80
INPUT = {'sample_seq','timestamp_ms','rpm_filtered','motor_v','armature_a','validity'}
FIELDS = ['source','sample_seq','timestamp_ms','status','reason','eligible','kf_update','updates','ra_hat_ohm','ke_hat_vs_rad','sigma_ra_ohm','sigma_ke_vs_rad','excitation_ratio','model_gain_rpm_per_duty','model_tau_s','candidate_kp','candidate_ki','within_v09_limits','processing_us','design_method','design_wn_rad_s','design_pole','legacy_kp','legacy_ki']

def integer(v, upper):
    hex_value = isinstance(v,str) and v.lower().startswith('0x')
    n = int(v,16) if hex_value else int(v)
    if n < 0 or n > upper or (not hex_value and float(n)!=float(v)):
        raise ValueError('integer outside range')
    return n

def number(v):
    n = float(v)
    if not math.isfinite(n): raise ValueError('nonfinite value')
    return n

class Shadow:
    def __init__(self, source, schedule_qualified=False, optimized=False, design_profile='v18'):
        self.optimized = bool(optimized)
        self.design_profile = design_profile
        self.design_method = method_for(self.optimized, design_profile)
        self.schedule_qualified = schedule_qualified
        self.source = self.base_source = source; self.experimental = None; self.filter = self.new_filter(); self.prev = None; self.t = 0.
        self.counts = Counter(); self.total_updates = 0; self.last_estimate = None
    def new_filter(self):
        return Filter(history_blocks=100 if self.optimized else 25)
    def invalidate(self):
        self.filter.ingest(self.t,0,0,0,False)
        self.prev = None
    def output(self, seq='', ms='', status='', reason='', eligible=0, updated=False, candidate=None, start=None, pi_design=None):
        f = self.filter
        row = dict.fromkeys(FIELDS,''); row.update(source=self.source,sample_seq=seq,timestamp_ms=ms,status=status,reason=reason,eligible=eligible,kf_update=int(updated),updates=self.total_updates,excitation_ratio=f.ratio)
        if self.last_estimate is not None:
            row.update(ra_hat_ohm=self.last_estimate[0],ke_hat_vs_rad=self.last_estimate[1],sigma_ra_ohm=self.last_estimate[2],sigma_ke_vs_rad=self.last_estimate[3])
        if candidate is not None:
            ra,ke=self.last_estimate[:2]; k,tau=model(ra,ke)
            row.update(model_gain_rpm_per_duty=k,model_tau_s=tau,candidate_kp=candidate[0],candidate_ki=candidate[1],within_v09_limits=int(np.all(candidate>=LO) and np.all(candidate<=HI)))
        if pi_design is not None:
            old = gains(*self.last_estimate[:2])
            row.update(design_method=self.design_method,design_wn_rad_s=pi_design.wn,design_pole=pi_design.pole,legacy_kp=old[0],legacy_ki=old[1])
        elif candidate is not None:
            row['design_method']='CONTINUOUS_LEGACY'
        row['processing_us']=(time.perf_counter_ns()-start)/1000 if start is not None else ''
        self.counts[status]+=1; self.counts['eligible_samples']+=eligible; self.counts['candidate_count']+=int(candidate is not None)
        return row
    def stale(self):
        self.invalidate()
        return self.output(status='STALE',reason='No fresh complete CSV rows; estimates held, no candidate')
    def ingest(self,r):
        start=time.perf_counter_ns(); seq=ms=''
        try:
            seq=integer(r['sample_seq'],65535); ms=integer(r['timestamp_ms'],2**32-1); flags=integer(r['validity'],65535)
        except (ValueError,TypeError,KeyError,OverflowError):
            self.invalidate(); return self.output(status='BLOCKED',reason='Malformed sequence, timestamp or validity',start=start)
        if self.prev is not None:
            oldseq,oldms=self.prev; dt=(ms-oldms)&0xffffffff; ds=(seq-oldseq)&0xffff
            if ds != 1 or not 15<=dt<=25:
                # Reset history and readiness at any discontinuity. A reset/reboot
                # also discards the old estimate rather than mixing two runs.
                self.invalidate()
                if dt>=2**31 or ds>=32768 or ds==0:
                    self.filter=self.new_filter(); self.last_estimate=None; self.t=0.
                self.prev=(seq,ms)
                return self.output(seq,ms,'BLOCKED','Sequence/time discontinuity',start=start)
            self.t+=dt/1000
        else:
            self.t+=.02
        self.prev=(seq,ms)
        experimental=bool(flags & EXPERIMENTAL_V)
        if self.experimental is not None and experimental != self.experimental:
            self.filter=self.new_filter(); self.last_estimate=None
        self.experimental=experimental
        self.source = self.base_source+"_ADS_SUPPLY_PROXY" if experimental else self.base_source
        missing=[]
        checks=[(1,"speed"),(8,"motor voltage"),(4,"supply current"),(64,"timing")] if experimental else [(1,"speed"),(8,"motor voltage"),(16,"armature current"),(64,"timing"),(128,"independent current")]
        for bit,name in checks:
            if not flags&bit: missing.append(name)
        if missing:
            self.filter.ingest(self.t,0,0,0,False)
            return self.output(seq,ms,'BLOCKED','Missing validity: '+', '.join(missing),start=start)
        try:
            rpm=number(r['rpm_filtered']); v=number(r['motor_v']); i=number(r['supply_a'] if experimental else r['armature_a'])
            if rpm<0 or v==-32.768 or i==-32.768 or (experimental and (not -2<=v<=14 or i<=0 or rpm<100)): raise ValueError('invalid measurement')
        except (ValueError,KeyError,TypeError,OverflowError):
            self.filter.ingest(self.t,0,0,0,False)
            return self.output(seq,ms,'BLOCKED','Missing, nonfinite or sentinel measurement',start=start)
        updated=self.filter.ingest(self.t,v,i,rpm*math.pi/30,True)
        if updated:
            self.total_updates+=1
            self.last_estimate=(*tuple(self.filter.x*np.array([RA0,KE0])),*tuple(np.sqrt(np.diag(self.filter.p))*np.array([RA0,KE0])))
        if updated and self.filter.ready:
            pi_design=None
            if experimental or self.schedule_qualified:
                try:
                    pi_design=(design_v19 if self.design_profile=='v19' else design_optimized if self.optimized else design)(*model(*self.last_estimate[:2]))
                    candidate=np.array(pi_design.quantized)
                except ValueError as exc:
                    return self.output(seq,ms,'DESIGN_BLOCKED',str(exc),1,updated,start=start)
            else:
                candidate=gains(*self.last_estimate[:2])
            if np.all(np.isfinite(candidate)):
                return self.output(seq,ms,'EXP_CANDIDATE' if experimental else 'CANDIDATE','ADS live / supply current proxy; provisional candidate' if experimental else 'Qualified-input candidate',1,updated,candidate,start,pi_design)
        reason = 'ADS live / supply proxy; awaiting excitation' if experimental else 'Awaiting fresh confident update / excitation'
        if self.optimized:
            if len(self.filter.hist)<10: reason='Waiting for 2 s excitation history'
            elif self.filter.ratio<.045: reason='Insufficient independent current/speed variation'
            elif self.last_estimate is None: reason='No accepted parameter estimate yet'
            elif updated: reason='Parameter covariance above readiness threshold'
            else: reason='Awaiting next 200 ms estimator update'
        return self.output(seq,ms,'ESTIMATING' if updated else 'COLLECTING',reason,1,updated,start=start)

def read_header(f):
    line=f.readline()
    if not line.endswith('\n'): raise ValueError('CSV header incomplete; start UI and retry')
    fields=next(csv.reader([line]))
    if not INPUT.issubset(fields): raise ValueError('Not a compatible v0.9 CAN sample CSV; missing '+str(INPUT-set(fields)))
    return fields

def rows_from_file(path, follow=False):
    with path.open('r',encoding='utf-8-sig',newline='') as f:
        fields=read_header(f)
        if follow:
            original=os.fstat(f.fileno())
            # Skip past complete historical rows; if EOF is mid-record discard its continuation.
            partial=False
            while True:
                line=f.readline()
                if not line: break
                partial=not line.endswith('\n')
            print('FOLLOW READY: waiting for newly appended rows',flush=True)
            last=time.monotonic(); stale=False; pending=''
            while True:
                line=f.readline()
                if not line:
                    current=path.stat()
                    if (current.st_dev,current.st_ino)!=(original.st_dev,original.st_ino) or current.st_size < f.tell():
                        raise RuntimeError('Input log replaced or truncated; restart shadow on new log')
                    if not stale and time.monotonic()-last>1.5:
                        stale=True; yield None
                    time.sleep(.05); continue
                if partial:
                    partial=not line.endswith('\n'); continue
                pending+=line
                if not pending.endswith('\n'): continue
                values=next(csv.reader([pending])); pending=''
                last=time.monotonic(); stale=False
                yield dict(zip(fields,values)) if len(values)==len(fields) else {}
        else:
            for values in csv.reader(f):
                yield dict(zip(fields,values)) if len(values)==len(fields) else {}

def demo_rows():
    from simulation.adaptive_sim import simulate
    for n,r in enumerate(simulate('unrestricted')):
        yield dict(sample_seq=n&65535,timestamp_ms=round(r['time_s']*1000),rpm_filtered=r['speed_rpm'],motor_v=r['voltage_v'],armature_a=r['current_a'],validity=REQUIRED if r['valid'] else 0x41)

def main():
    p=argparse.ArgumentParser(description=__doc__); g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--replay',type=Path); g.add_argument('--follow',type=Path); g.add_argument('--demo',action='store_true'); g.add_argument('--selftest',action='store_true')
    p.add_argument('--out',type=Path,default=Path('shadow_'+time.strftime('%Y%m%d_%H%M%S')+'.csv')); a=p.parse_args()
    if a.selftest:
        import unittest
        suite=unittest.defaultTestLoader.loadTestsFromName('tests.test_shadow'); result=unittest.TextTestRunner(verbosity=2).run(suite); raise SystemExit(not result.wasSuccessful())
    source='SYNTHETIC' if a.demo else 'CAN_LOG_LIVE' if a.follow else 'CAN_LOG_REPLAY'
    s=Shadow(source); rows=demo_rows() if a.demo else rows_from_file(a.follow or a.replay,bool(a.follow)); last_print=0
    print('READ ONLY /',source,'/ no gain transmission. Output:',a.out,flush=True)
    try:
        with a.out.open('x',newline='') as f:
            w=csv.DictWriter(f,fieldnames=FIELDS); w.writeheader()
            for r in rows:
                row=s.stale() if r is None else s.ingest(r); w.writerow(row)
                if a.follow and (time.monotonic()-last_print>=1 or r is None):
                    print(row['status'],row['reason'],'Ra:',row['ra_hat_ohm'],'Ke:',row['ke_hat_vs_rad'],'Kp:',row['candidate_kp'],'Ki:',row['candidate_ki'],flush=True); f.flush(); last_print=time.monotonic()
    except KeyboardInterrupt:
        print('Shadow stopped; motor controller unchanged.')
    finally:
        print(json.dumps(dict(s.counts),indent=2),flush=True)
if __name__=='__main__': main()
