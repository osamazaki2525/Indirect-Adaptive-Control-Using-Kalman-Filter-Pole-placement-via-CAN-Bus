"""Home local motor model and two-state Kalman filter, preserved from v1.9.1.
Parameters are provisional effective parameters. No hardware commands.
"""
import math
from collections import deque
import numpy as np
DT=.02; RPM=30/math.pi
from config.home import RA0, KE0, B, K0, TAU0
W0=2442.5262266666664/RPM; V0=3.8558349999999995
DEN0=RA0*B+KE0**2
J=TAU0*DEN0/RA0; KV=K0*DEN0/(RPM*KE0)
# Match the training operating point at duty=.25 using a constant friction torque.
TF=KE0/RA0*V0-(B+KE0**2/RA0)*W0
MAX_D=.65; ZETA=1.; WN=4.; LO=np.array([1e-5,5e-5]); HI=np.array([6e-5,3.4e-4]); BASE=np.array([3e-5,1.7e-4])

def model(ra,ke):
    den=ra*B+ke*ke # ideal Kt=Ke in SI
    return RPM*KV*ke/den,J*ra/den

def gains(ra,ke):
    k,tau=model(ra,ke)
    return np.array([(2*ZETA*WN*tau-1)/k,tau*WN**2/k])

def quant(x): return np.round(x*1e8)/1e8
NOM=quant(gains(RA0,KE0))

def limited(old,new):
    if not np.all(np.isfinite(new)) or np.any(new<LO) or np.any(new>HI): return None
    # Respect integer protocol representation and relative update bound.
    low=np.maximum(LO,np.ceil(old*.75*1e8-1e-8)/1e8)
    high=np.minimum(HI,np.floor(old*1.25*1e8+1e-8)/1e8)
    return np.clip(quant(new),low,high)

class Filter:
    def __init__(self, history_blocks=25):
        self.x=np.ones(2);self.p=np.diag([.30**2,.12**2]);self.block=[];self.hist=deque(maxlen=history_blocks)
        self.q=np.diag([.012**2,.003**2]);self.r=.025**2;self.last=None;self.count=0;self.ratio=0.;self.ready=False
    def ingest(self,t,v,i,w,valid):
        self.ready=False
        if not valid or not np.all(np.isfinite([v,i,w])):
            self.block.clear();self.hist.clear();self.ratio=0.;self.last=None;return False
        self.block.append([i*RA0,w*KE0,v])
        if len(self.block)<10:return False
        h0,h1,z=np.mean(self.block,axis=0);self.block.clear();h=np.array([h0,h1]);self.hist.append(h)
        if len(self.hist)<10:return False
        mat=np.array(self.hist);norms=np.linalg.norm(mat,axis=0)
        if np.any(norms<1e-10):return False
        s=np.linalg.svd(mat/norms,compute_uv=False);self.ratio=s[-1]/s[0]
        if self.ratio<.045:return False
        elapsed=.2 if self.last is None else min(t-self.last,5.)
        p=self.p+self.q*elapsed;k=p@h/(h@p@h+self.r);x=self.x+k*(z-h@self.x)
        a=np.eye(2)-np.outer(k,h);p=a@p@a.T+np.outer(k,k)*self.r
        if not np.all(np.isfinite(x)) or np.any(x<.5) or np.any(x>1.8):return False
        self.x=x;self.p=(p+p.T)/2;self.last=t;self.count+=1
        self.ready=bool(np.all(np.sqrt(np.diag(self.p))<np.array([.15,.035])))
        return True

