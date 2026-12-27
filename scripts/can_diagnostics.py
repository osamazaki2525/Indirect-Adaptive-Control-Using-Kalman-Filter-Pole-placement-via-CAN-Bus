"""Read-only CAN counter comparison; run with motor disabled, both nodes online."""
import argparse, subprocess, time, difflib, socket
from pathlib import Path

COUNTERS=('rx_packets','tx_packets','rx_errors','rx_over_errors','rx_fifo_errors','rx_missed_errors','rx_dropped','tx_errors','tx_dropped')
def counters(interface, root=Path('/sys/class/net')):
    data={}
    for key in COUNTERS:
        try: data[key]=int((root/interface/'statistics'/key).read_text())
        except (OSError,ValueError): data[key]=None
    return data

def delta(before,after):
    return {k: (after[k]-v if v is not None and after[k] is not None and after[k]>=v else None) for k,v in before.items()}

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--seconds',type=int,default=120); p.add_argument('--interface',default='can0'); a=p.parse_args()
    if a.seconds<1: p.error('Positive duration required')
    def read(): return subprocess.check_output(['ip','-details','-statistics','link','show',a.interface],text=True,timeout=5)
    base=read(); b=counters(a.interface); print('Captured initial counters; keep motor disabled throughout.',flush=True); time.sleep(a.seconds); end=read(); e=counters(a.interface)
    diff=''.join(difflib.unified_diff(base.splitlines(True),end.splitlines(True),fromfile='before',tofile='after'))
    d=delta(b,e); table='COUNTER | BEFORE | AFTER | DELTA\n'+'\n'.join(f'{k} | {b[k]} | {e[k]} | {d[k]}' for k in COUNTERS)+'\n'
    path=Path(f'can_diag_{socket.gethostname()}_{time.strftime("%Y%m%d_%H%M%S")}.txt')
    path.write_text('BEFORE\n'+base+'\nAFTER\n'+end+'\nDIFFERENCES\n'+diff+'\n'+table); print(diff); print(table); print('Saved:',path)
if __name__=='__main__': main()
