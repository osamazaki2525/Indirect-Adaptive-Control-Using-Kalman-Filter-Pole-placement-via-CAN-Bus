"""Best-effort Linux diagnostics; no filesystem or subprocess calls in control loop."""
import re, shutil, subprocess, threading, time
from pathlib import Path

def cpu():
    n=list(map(int,Path('/proc/stat').read_text().splitlines()[0].split()[1:9])); return sum(n),n[3]+n[4]

def read_health(interface, prev):
    data={}; flags=0; cpu_value=ram=temp=0
    try:
        cur=cpu(); delta=cur[0]-prev[0] if prev else 0
        if delta>0: cpu_value=round(1000*(1-(cur[1]-prev[1])/delta)); flags|=1
        prev=cur
    except Exception: pass
    try:
        m={k:int(v.split()[0]) for k,v in (line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())}
        ram=round(1000*(1-m['MemAvailable']/m['MemTotal'])); flags|=2
    except Exception: pass
    try: temp=round(int(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/100); flags|=4
    except Exception: pass
    try:
        up=int(float(Path('/proc/uptime').read_text().split()[0])); disk=shutil.disk_usage('/').free//1_000_000
        data[0x201]=(up,disk); flags|=8
    except Exception: pass
    try:
        base=Path('/sys/class/net')/interface/'statistics'
        stat=lambda k:int((base/k).read_text()) & 0xffffffff
        data[0x202]=(stat('rx_errors'),stat('tx_errors')); data[0x204]=(stat('rx_dropped'),stat('tx_dropped')); flags|=16
    except Exception: pass
    try:
        s=subprocess.check_output(['ip','-details','-statistics','link','show',interface],text=True,timeout=.4)
        state=re.search(r'can state\s+([A-Z-]+)',s).group(1)
        state_code={'ERROR-ACTIVE':0,'ERROR-WARNING':1,'ERROR-PASSIVE':2,'BUS-OFF':3,'STOPPED':4,'SLEEPING':5}[state]
        nums=re.search(r're-started\s+bus-errors\s+arbit-lost\s+error-warn\s+error-pass\s+bus-off\s*\n\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)',s)
        restart,_,_,warn,passive,off=map(int,nums.groups())
        data[0x205]=(off&0xffffffff,0); data[0x206]=(state_code,restart&65535,warn&65535,passive&65535); flags|=32
    except Exception: pass
    data[0x200]=(max(0,min(1000,cpu_value)),max(0,min(1000,ram)),temp,flags)
    return data,prev

class Health:
    def __init__(self,interface): self.interface=interface; self.data={}; self.stop=threading.Event()
    def run(self):
        prev=None
        while not self.stop.is_set():
            data,prev=read_health(self.interface,prev); self.data=data
            self.stop.wait(1)
    def snapshot(self): return self.data.copy()
    def __enter__(self):
        self.thread=threading.Thread(target=self.run,daemon=True); self.thread.start(); return self
    def __exit__(self,*_): self.stop.set(); self.thread.join(timeout=1)
