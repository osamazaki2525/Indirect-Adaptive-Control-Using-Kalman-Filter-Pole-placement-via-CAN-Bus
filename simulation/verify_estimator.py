#!/usr/bin/env python3
"""Offline replay through the actual CAN wire codec and complete-group receiver.
No socket, GPIO, or control object is opened. Synthetic and real streams kept separate.
"""
import argparse,csv,json,math
from pathlib import Path
from collections import Counter
from common.can_protocol import encode,pack_frame
from node1.communication.live_monitor import Receiver
from node1.estimation.shadow import Shadow, FIELDS, demo_rows

def frame(i,*args): return pack_frame(i,encode(i,*args))

def synthetic_frames():
    yield 0.,frame(0x203,1,1,4,0,1234)
    for r in demo_rows():
        n=r['sample_seq']; ms=r['timestamp_ms']; t=ms/1000; v=r['validity']; rpm=round(r['rpm_filtered']); mv=round(r['motor_v']*1000); ma=round(r['armature_a']*1000)
        if not v&8: mv=-32768
        if not v&16: ma=-32768
        yield t+.001,frame(0x180,n,rpm,2500,2500)
        yield t+.0025,frame(0x181,n,12600,100,2300)
        yield t+.004,frame(0x182,n,mv,ma,rpm)
        yield t+.0055,frame(0x184,n,ms,v)

def recorded_frames(path):
    with open(path,newline='') as f:
        for r in csv.DictReader(f):
            if r['direction']=='RX':
                yield float(r['elapsed_s']),pack_frame(int(r['can_id'],16),bytes.fromhex(r['payload_hex']))

def replay(frames,source,out):
    rx=Receiver(); est=Shadow(source); count=Counter(); rows=[]; boot=None
    for t,raw in frames:
        row=rx.feed(raw,t)
        if boot!=rx.boot: est=Shadow(source); boot=rx.boot
        if row is not None:
            result=est.ingest(row); rows.append(result)
            count[result['status']]+=1; count['samples']+=1; count['updates']+=result['kf_update']; count['eligible']+=result['eligible']
            if result['status']=='CANDIDATE':
                count['candidates']+=1; count['outside_v09_limits']+=1-int(result['within_v09_limits'])
    with out.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=FIELDS); w.writeheader(); w.writerows(rows)
    count['received_frames']=rx.rx; count['malformed_frames']=rx.bad
    return dict(count),rows

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--recorded',type=Path); p.add_argument('--out',type=Path,required=True); a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    m,_=replay(synthetic_frames(),'SYNTHETIC_WIRE_REPLAY',a.out/'synthetic_wire.csv'); summary={'synthetic':m}
    if a.recorded:
        m,_=replay(recorded_frames(a.recorded),'RECORDED_WIRE_REPLAY',a.out/'recorded_wire.csv'); summary['recorded']=m
    with (a.out/'summary.json').open('x') as f: json.dump(summary,f,indent=2)
    print(json.dumps(summary,indent=2))
if __name__=='__main__': main()
