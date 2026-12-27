"""Fixed/manual and opt-in experimental adaptive state machine. Faults latch."""
import time, struct
from common.can_protocol import *
from node2.communication.remote_base import Remote, DISABLED, ARMED, RUNNING, FAULT, WATCHDOG
from common.mode_policy import *
from config.home import MAX_TARGET

class PersistentRemote(Remote):
    virtual_adaptive = False  # unrestricted virtual policy only
    def __init__(self, commissioning=False):
        super().__init__(True)
        self.commissioning=bool(commissioning); self.experimental_ready=False
        self.retired = set(); self.reset_safe=False; self.reset_ticket=None; self.reset_used=set(); self.fault_event=False
    def fail(self, bit):
        first=not self.faults
        super().fail(bit)
        if first:
            self.disarm(); self.fault_event=True
            self.reset_ticket=None
    def propose(self,d):
        if not self.session or d['session']!=self.session: return 6
        if self.faults: return 4
        # Physical adaptation is opt-in and uses the commissioning envelope.
        if self.mode!=MANUAL_MODE and not ((self.virtual_adaptive or self.commissioning) and self.mode==ADAPTIVE_MODE): return 2
        if self.state!=RUNNING or self.pending is not None: return 7
        if self.last_proposal is not None and not is_newer(d['update'],self.last_proposal): return 7
        self.last_proposal=d['update']
        if self.mode==MANUAL_MODE or self.commissioning:
            if not manual_pair((d['kp_scaled'],d['ki_scaled'])): return 3
        elif not all(0<v<=65535 for v in (d['kp_scaled'],d['ki_scaled'])): return 3
        if self.commissioning and self.mode==ADAPTIVE_MODE and not self.experimental_ready: return 7
        if self.last_update is not None and time.monotonic()-self.last_update<1.: return 5
        self.pending=d; return None
    def apply_pending(self,pi,rpm,duty,valid,now):
        if self.pending and self.commissioning and self.mode==ADAPTIVE_MODE and not self.experimental_ready:
            self.ack(self.pending['update'],6,7); self.pending=None; return False
        if self.pending and (self.mode==MANUAL_MODE or self.commissioning) and not gain_step_ok((self.pending['kp_scaled'],self.pending['ki_scaled']),(gain_to_wire(pi.kp),gain_to_wire(pi.ki))):
            self.ack(self.pending['update'],6,3); self.pending=None; return False
        return super().apply_pending(pi,rpm,duty,valid,now)
    def disarm(self):
        if self.session: self.retired.add(self.session)
        self.ref=0; self.session=0; self.seq=None; self.last=None; self.pending=None
        self.mode=0; self.last_update=None; self.last_proposal=None; self.applied_update=0
        self.state=FAULT if self.faults else DISABLED
        self.stop=True
    def poll(self,sock):
        if self.last is not None and time.monotonic()-self.last>=WATCHDOG:
            self.fail(0); return
        for _ in range(64):
            try: raw=sock.recv(16)
            except BlockingIOError: break
            try: i,p=unpack_frame(raw); d=decode(i,p)
            except (ValueError,struct.error): continue
            if i==0x080 and d['version']==VERSION and d['reserved']==0:
                self.disarm(); self.ack(d['request'],5,0,d['session']); return
            if i==0x101 and d['operation']==3:
                ticket=(d['session'],d['request'])
                result=7
                if d['version']!=VERSION or d['reserved']!=0 or d['session']!=0 or d['mode']!=0 or not d['request']: result=1
                elif not self.faults and self.state==DISABLED and ticket==self.reset_ticket: result=0
                elif self.faults==1 and self.reset_safe and ticket not in self.reset_used:
                    self.faults=0; self.disarm(); self.reset_ticket=ticket; self.reset_used.add(ticket); result=0
                self.ack(d['request'],3,result,d['session']); return
            if self.faults: continue
            if i==0x101:
                op=d['operation']; sid=d['session']; result=0
                if d['version']!=VERSION or d['reserved']!=0: result=1
                elif op==1:
                    if not sid or d['mode']!=0: result=1
                    elif self.state!=DISABLED or self.session not in (0,sid) or sid in self.retired: result=7
                    else: self.session=sid; self.version_requested=True
                elif sid!=self.session or not sid: result=6
                elif op==4: self.version_requested=True
                elif op==2:
                    if self.state!=DISABLED: result=7
                    elif d['mode'] not in ((FIXED_MODE,MANUAL_MODE,ADAPTIVE_MODE) if (self.virtual_adaptive or self.commissioning) else (FIXED_MODE,MANUAL_MODE)): result=2
                    else: self.mode=d['mode']
                else: result=7
                self.ack(d['request'],op,result,sid); continue
            if i==0x110:
                result=self.propose(d)
                if result is not None: self.ack(d['update'],6,result,d['session'])
                continue
            if i!=0x100 or d['version']!=VERSION or not self.session or d['session']!=self.session: continue
            flags,target,seq=d['flags'],d['target_rpm'],d['command_seq']
            if flags in (0,2,3): self.disarm(); return
            if flags!=1 or target>MAX_TARGET: self.fail(9); return
            if self.seq is not None and not is_newer(seq,self.seq): continue
            if self.state==DISABLED and target!=0: continue
            self.seq=seq; self.last=time.monotonic(); self.ref=target
            self.state=RUNNING if target else ARMED
        else: self.fail(9)
