"""Bounded user-space transmit pacing. Not a wire-time or hard real-time guarantee."""
import time

class CycleBudgetError(RuntimeError):
    pass

class Pacer:
    def __init__(self, gap_ms=1.5, clock=time.monotonic, sleep=time.sleep):
        if not 0 <= gap_ms <= 1.5:
            raise ValueError('Gap must be 0..1.5 ms')
        self.gap=gap_ms/1000; self.clock=clock; self.sleep=sleep
        self.last=None; self.limit=None
    def begin(self, deadline):
        self.limit=deadline-.001 # keep 1 ms provisional margin for logging
    def send(self, emit, *args, urgent=False, optional=False):
        if optional and urgent:
            raise ValueError("An urgent frame cannot be optional")
        # Reserve extra headroom for best-effort health frames only.
        # Mandatory frames retain the original absolute deadline.
        cutoff = self.limit - .003 if optional and self.limit is not None else self.limit
        if not urgent:
            if self.last is not None:
                wait=self.last+self.gap-self.clock()
                if wait>0:
                    if cutoff is not None and self.clock()+wait>=cutoff:
                        if optional: return False
                        raise CycleBudgetError('CAN pacing exceeds cycle budget')
                    self.sleep(wait)
            if cutoff is not None and self.clock()>=cutoff:
                if optional: return False
                raise CycleBudgetError('CAN pacing deadline exceeded')
        emit(*args)
        self.last=self.clock()
        if not urgent and self.limit is not None and self.last>=self.limit:
            raise CycleBudgetError('CAN enqueue exceeded cycle budget')
        return True


def trim_startup_integral(pi, ref, first_feedback, enabled):
    """Optional experimental cap at first valid feedback ONLY for 1000 RPM starts.
    No change before movement, no changes to KP/KI or ongoing PI integration.
    0.18 based on prior home log's 0.1702..0.1791 steady-state integral.
    Returns actual reduction in duty fraction (not a measured physical effect).
    """
    if enabled and first_feedback and ref==1000:
        before=pi.integral
        pi.integral=min(before,.18)
        return before-pi.integral
    return 0.
