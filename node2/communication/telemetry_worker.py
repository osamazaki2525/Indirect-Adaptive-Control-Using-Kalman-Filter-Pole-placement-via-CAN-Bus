"""One outstanding immutable transmit batch. No catch-up bursts or unbounded queue.
The control thread owns GPIO; this worker never writes motor outputs.
"""
import queue, threading, time
from node2.communication.cycle_pacing import CycleBudgetError, Pacer

# Only diagnostic health frames may be skipped. Version (0x203),
# state, acknowledgements, applied gains, and all sample frames are mandatory.
HEALTH_OPTIONAL = frozenset((0x200,0x201,0x202,0x204,0x205,0x206))

class TelemetryWorker:
    def __init__(self, emit, gap_ms):
        self.emit=emit; self.queue=queue.Queue(maxsize=1); self.cancel=threading.Event()
        self.done=threading.Event(); self.done.set(); self.error=None; self.last_batch_ms=0.; self.max_batch_ms=0.
        self.optional_skips=0; self.last_failure=None; self.current_batch=None
        self.pacer=Pacer(gap_ms,sleep=self.cancel.wait)
        self.thread=threading.Thread(target=self.run, name='CAN paced TX', daemon=True)
        self.thread.start()
    def check(self):
        if self.error is not None: raise CycleBudgetError('TX worker: '+str(self.error))
        if not self.thread.is_alive(): raise CycleBudgetError('TX worker stopped')
    def submit(self,batch,deadline):
        self.check()
        if not self.done.is_set():
            self.last_failure=dict(self.current_batch or {}, reason='Previous telemetry batch not finished', observed_monotonic=time.monotonic())
            raise CycleBudgetError('Previous telemetry batch not finished')
        self.done.clear()
        self.queue.put_nowait((tuple(batch),deadline))
    def run(self):
        try:
            while not self.cancel.is_set():
                try: batch,deadline=self.queue.get(timeout=.01)
                except queue.Empty: continue
                start=time.monotonic(); self.pacer.begin(deadline)
                self.current_batch={'deadline_monotonic':deadline,'worker_start_monotonic':start,'frame_ids':[hex(i) for i,_ in batch],'frames_sent':0,'skipped_health':0}
                for index,(i,vals) in enumerate(batch):
                    self.current_batch.update(frame_index=index,frame_id=hex(i),before_send_monotonic=time.monotonic())
                    if self.cancel.is_set(): return
                    def send(ident,*v):
                        if self.cancel.is_set(): return
                        self.emit(ident,*v)
                    if self.pacer.send(send,i,*vals,optional=i in HEALTH_OPTIONAL):
                        self.current_batch['frames_sent']+=1
                    else:
                        self.optional_skips+=1; self.current_batch['skipped_health']+=1
                self.last_batch_ms=(time.monotonic()-start)*1000
                self.max_batch_ms=max(self.max_batch_ms,self.last_batch_ms)
                self.done.set()
        except Exception as exc:
            self.last_failure=dict(self.current_batch or {}, reason=repr(exc), observed_monotonic=time.monotonic())
            self.error=exc
            self.done.set()
    def close(self):
        self.cancel.set(); self.thread.join(timeout=.2)
        return not self.thread.is_alive()
