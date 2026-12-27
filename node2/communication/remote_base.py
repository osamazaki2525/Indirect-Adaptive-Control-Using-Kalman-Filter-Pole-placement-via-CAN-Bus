#!/usr/bin/env python3
"""CAN v1 fixed PI and opt-in preselected gain test; no online estimator."""
import argparse, csv, math, secrets, signal, struct, time
from contextlib import closing
from datetime import datetime
from common.can_protocol import *
from node2.control.control_core import (Encoder, PI, PPR, GPIOCHIP, ENCODER, ENA, IN1, IN2,
                          PWM_HZ, TS, FC, KP, KI, MAX_SAMPLE_GAP, STARTUP_TIMEOUT)
from common.health import Health
from common.can_init import initialize_can
from common.gain_test import ALLOWED

DISABLED, ARMED, RUNNING, FAULT = 1, 2, 3, 4
WATCHDOG = .5

def u16(x): return max(0, min(65535, round(x)))
def i16(x): return max(-32767, min(32767, round(x)))

class Remote:
    def __init__(self, gain_test=False):
        self.gain_test=gain_test; self.mode=0; self.pending=None
        self.last_update=None; self.applied_update=0; self.last_proposal=None
        self.session = 0; self.seq = None; self.last = None
        self.ref = 0; self.state = DISABLED; self.faults = 0
        self.stop = False; self.replies = []; self.version_requested = False
    def ack(self, request, op, result, session=None):
        self.replies.append((0x185,(self.session if session is None else session,request,op,result,self.mode,self.state)))
    def fail(self, bit):
        self.faults |= 1 << bit; self.ref = 0; self.state = FAULT; self.pending=None
    def poll(self, sock):
        if self.last is not None and time.monotonic()-self.last >= WATCHDOG:
            self.fail(0); return
        for _ in range(64):
            try: raw = sock.recv(16)
            except BlockingIOError: break
            try: ident, payload = unpack_frame(raw); d = decode(ident,payload)
            except (ValueError,struct.error): continue
            if ident == 0x080 and d['version']==VERSION and d['reserved']==0:
                self.ref=0; self.state=DISABLED; self.stop=True
                self.ack(d['request'],5,0,d['session']); return
            if ident == 0x101:
                op=d['operation']; result=0
                if d['version']!=VERSION or d['reserved']!=0: result=1
                elif op==1:
                    if self.state!=DISABLED or self.session not in (0,d['session']): result=7
                    elif d['session']==0 or d['mode']!=0: result=1
                    else: self.session=d['session']; self.version_requested=True
                elif not self.session or d['session']!=self.session: result=6
                elif op==2:
                    if self.state!=DISABLED: result=7
                    elif d['mode'] not in (0,1) or (d['mode']==1 and not self.gain_test): result=2
                    else: self.mode=d['mode']
                elif op==4: self.version_requested=True
                else: result=7 # fault reset not implemented; restart process explicitly
                self.ack(d['request'],op,result,d['session']); continue
            if ident==0x110:
                result=self.propose(d)
                if result is not None: self.ack(d['update'],6,result,d['session'])
                continue
            if ident!=0x100 or d['version']!=VERSION or not self.session or d['session']!=self.session: continue
            flags=d['flags']; target=d['target_rpm']; seq=d['command_seq']
            if flags & 2:
                self.ref=0; self.state=DISABLED; self.stop=True; return
            if flags not in (0,1) or target>(3000 if self.gain_test else 6000): self.fail(9); return
            if self.seq is not None and not is_newer(seq,self.seq): continue
            if flags==0:
                self.ref=0; self.state=DISABLED; self.stop=True; return
            if self.state==DISABLED and target!=0: continue
            self.seq=seq; self.last=time.monotonic(); self.ref=target
            self.state=RUNNING if target else ARMED
        else: self.fail(9)
    def propose(self,d):
        if not self.session or d['session']!=self.session: return 6
        if self.faults: return 4
        if self.mode!=1 or not self.gain_test: return 2
        if self.state!=RUNNING or self.pending is not None: return 7
        if self.last_proposal is not None and not is_newer(d['update'],self.last_proposal): return 7
        self.last_proposal=d['update']
        if (d['kp_scaled'],d['ki_scaled']) not in ALLOWED: return 3
        if self.last_update is not None and time.monotonic()-self.last_update<1.: return 5
        self.pending=d; return None

    def apply_pending(self,pi,rpm,duty,valid,now):
        d=self.pending; self.pending=None
        if d is None: return False
        if (self.state!=RUNNING or self.faults or self.stop or not valid
            or abs(self.ref-rpm)>150 or not .01<duty<.64):
            self.ack(d['update'],6,7); return False
        if not pi.retune(wire_to_gain(d['kp_scaled']),wire_to_gain(d['ki_scaled']),self.ref-rpm,duty):
            self.ack(d['update'],6,7); return False
        self.applied_update=d['update']; self.last_update=now
        # ACK is queued here but transmitted only after the hardware output update.
        self.ack(d['update'],6,0)
        return True

    def status(self): return (self.session,self.seq or 0,self.faults,self.state,self.mode)

def send(sock,i,*vals):
    if sock.send(pack_frame(i,encode(i,*vals)))!=16: raise OSError('Short CAN write')

