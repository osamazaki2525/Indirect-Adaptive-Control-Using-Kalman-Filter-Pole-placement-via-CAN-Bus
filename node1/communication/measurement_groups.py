"""Reconstruct complete, ordered four-frame measurement groups."""
from common.can_protocol import is_newer
MEASURE={0x180,0x181,0x182,0x184}

class Groups:
    def __init__(self): self.pending={}; self.last=None; self.complete=0; self.incomplete=0; self.gaps=0
    def add(self,i,d,now):
        for k,(t,g) in list(self.pending.items()):
            if now-t>.15: del self.pending[k]; self.incomplete+=1
        seq=d['sample_seq']
        if self.last is not None and not is_newer(seq,self.last): return None
        t,g=self.pending.setdefault(seq,(now,{})); g[i]=d
        if set(g)!=MEASURE: return None
        del self.pending[seq]
        if self.last is not None: self.gaps+=((seq-self.last)&65535)-1
        self.last=seq; self.complete+=1
        return g,now-t

