"""Render actual touch UI scene from a recorded run; no physical access."""
import argparse
import csv
import time
from pathlib import Path
from types import SimpleNamespace
from PIL import Image, ImageDraw, ImageFont
from common.can_protocol import pack_frame
from node1.communication.live_monitor import Receiver
from node1.communication.interactive_backend import Controller
from node1.ui.touch_ui import InteractiveModel, scene, TEST, BG


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,default=Path('data/evidence/v19_1_fixed_first'))
    p.add_argument('--out',type=Path,default=Path('docs/gui'))
    p.add_argument('--elapsed',type=float,default=280.)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    rx=Receiver();offset=time.monotonic()-a.elapsed
    with next(a.run.glob('can_frames_*.csv')).open() as f:
        for r in csv.DictReader(f):
            t=float(r['elapsed_s'])
            if t>a.elapsed: break
            if r['direction']=='RX':rx.feed(pack_frame(int(r['can_id'],16),bytes.fromhex(r['payload_hex'])),t+offset)
    s=rx.snapshot(include_trend=True)
    if not s['latest']:raise ValueError('No sample at requested time')
    ts=s['latest'][1]['timestamp_ms'];e={}
    with next(a.run.glob('estimator_*.csv')).open() as f:
        for r in csv.DictReader(f):
            if r['timestamp_ms'] and int(r['timestamp_ms'])<=ts and r['status']=='EXP_CANDIDATE':e=r
    b=SimpleNamespace(control=Controller(True,optimized=True,design_profile='v19'),request=lambda *args:False)
    m=InteractiveModel(b);m.mode=TEST;m.recording=True;m.log_name='REPLAY (offline preview)';m.target=s['latest'][1]['active_target_rpm']
    s.update(error='',local={},phase='RUN',control_message='Recorded experiment replay',gain_message='Recorded gains (offline)',gain_pending=False,estimator=e)
    m.ingest(s,offset+a.elapsed)
    for page in ('Control','Gains','Estimator','Data','Status','Faults'):
        m.page=page
        im=Image.new('RGB',(960,690),BG);d=ImageDraw.Draw(im)
        for op in scene(m).ops:
            if op[0]=='rect':
                _,x,y,w,h,c=op;d.rectangle((2*x,2*y,2*(x+w),2*(y+h)),fill=c)
            elif op[0]=='text':
                _,x,y,v,size,c,bold,anchor=op
                font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf',2*size)
                d.text((2*x,2*y),v,font=font,fill=c,anchor={'w':'lm','center':'mm','e':'rm'}[anchor])
            else:
                _,points,c,w=op;d.line([(2*x,2*y) for x,y in points],fill=c,width=w*2)
        d.rectangle((0,640,960,690),fill='#24364b')
        d.text((14,665),'OFFLINE REPLAY · 480 × 320 UI · recorded measurements, no motor access',font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',20),fill='white',anchor='lm')
        im.save(a.out/(page.lower()+'.png'))
    print('Rendered six offline pages:',a.out)
if __name__=='__main__':main()
