"""Bounded, receive-only estimator worker. No CAN sockets or actuator access."""
import csv
import threading
import time
from collections import deque
from node1.estimation.shadow import Shadow, FIELDS

MAX_AGE = .35

class EstimatorWorker:
    def __init__(self, path, capacity=32, clock=time.monotonic, optimized=False, design_profile='v18'):
        self.optimized=bool(optimized); self.design_profile=design_profile
        if capacity < 1: raise ValueError('capacity must be positive')
        self.path=path; self.capacity=capacity; self.clock=clock
        self.cv=threading.Condition(); self.queue=deque(); self.closed=False
        self.generation=0; self.epoch=None; self.last_rx=None; self.latest=None
        self.dropped=0; self.processed=0; self.error=''; self.thread=None
        self._shadow=Shadow('CAN_IN_PROCESS', optimized=self.optimized, design_profile=self.design_profile); self._generation=-1
    def offer(self,row,now,epoch):
        # Copy a complete receiver sample. Never wait for estimator computation or disk.
        with self.cv:
            if self.closed or self.error: return False
            if epoch!=self.epoch or (self.last_rx is not None and now-self.last_rx>MAX_AGE):
                self._reset_locked(); self.epoch=epoch
            if len(self.queue)>=self.capacity: self._reset_locked()
            self.last_rx=now
            self.queue.append((self.generation,now,dict(row))); self.cv.notify()
            return True
    def _reset_locked(self):
        self.dropped+=len(self.queue); self.queue.clear(); self.generation+=1; self.latest=None
    def invalidate(self):
        with self.cv:
            if self.epoch is not None or self.last_rx is not None: self._reset_locked()
            self.epoch=None; self.last_rx=None
    def snapshot(self):
        with self.cv:
            row=dict(self.latest[1]) if self.latest else {}
            if self.error: row=dict(status='ERROR',reason=self.error)
            elif self.last_rx is None: row=dict(status='WAITING',reason='No complete CAN samples')
            elif self.clock()-self.last_rx>MAX_AGE or (self.latest and self.clock()-self.latest[0]>MAX_AGE):
                row=dict(status='STALE',reason='No fresh processed measurement')
            elif not row: row=dict(status='COLLECTING',reason='Waiting for estimator worker')
            return dict(row,queue_drops=self.dropped,processed=self.processed,queue_depth=len(self.queue))
    def candidate(self,now):
        """Return only a current-generation, fresh estimate; controller rechecks sample identity."""
        with self.cv:
            if self.error or self.closed or self.epoch is None or self.latest is None: return None
            stamp,row=self.latest
            if not 0<=now-stamp<=.10 or row.get('status')!='EXP_CANDIDATE': return None
            return dict(row),self.epoch
    def start(self):
        self.thread=threading.Thread(target=self._run,name='shadow-estimator',daemon=True); self.thread.start()
    def _run(self):
        try:
            with self.path.open('x',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=FIELDS+['generation','queue_delay_ms','queue_drops']); writer.writeheader(); f.flush()
                last_flush=self.clock()
                while True:
                    with self.cv:
                        self.cv.wait_for(lambda:self.closed or self.queue,timeout=.2)
                        if self.closed: break
                        if not self.queue: continue
                        gen,stamp,sample=self.queue.popleft(); drops=self.dropped
                    if gen!=self._generation:
                        self._shadow=Shadow('CAN_IN_PROCESS', optimized=self.optimized, design_profile=self.design_profile); self._generation=gen
                    age=self.clock()-stamp
                    if age>MAX_AGE:
                        row=self._shadow.stale()
                    else: row=self._shadow.ingest(sample)
                    with self.cv:
                        if gen!=self.generation or self.closed: continue
                        self.processed+=1
                        self.latest=(stamp,row)
                    writer.writerow(dict(row,generation=gen,queue_delay_ms=age*1000,queue_drops=drops))
                    if self.clock()-last_flush>=.5: f.flush(); last_flush=self.clock()
        except Exception as exc:
            with self.cv:
                self.error=str(exc); self._reset_locked()
    def close(self):
        with self.cv:
            self.closed=True; self._reset_locked(); self.cv.notify_all()
        if self.thread: self.thread.join(timeout=2)
