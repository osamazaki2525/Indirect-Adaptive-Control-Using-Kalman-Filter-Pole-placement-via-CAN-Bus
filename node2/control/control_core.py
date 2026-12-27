from contextlib import closing
import math
import signal
import time
from collections import deque
from datetime import datetime
from threading import Lock

from config.home import (PPR, ENCODER, GPIOCHIP, ENA, IN1, IN2, PWM_HZ,
    TS, FC, INTERVALS, STOP_TIMEOUT, KP, KI, MAX_DUTY, STARTUP_TIMEOUT, MAX_SAMPLE_GAP)
class Encoder:
    def __init__(self):
        self.lock = Lock()
        self.count = 0
        self.last_tick = self.last_arrival = None
        self.intervals = deque(maxlen=INTERVALS)

    def edge(self, chip, gpio, level, tick):
        if level != 1:
            return
        with self.lock:
            if self.last_tick is not None:
                delta = (tick - self.last_tick) * 1e-9
                if 0 < delta <= STOP_TIMEOUT:
                    self.intervals.append(delta)
                else:
                    self.intervals.clear()
            self.last_tick = tick
            self.last_arrival = time.monotonic()
            self.count += 1

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            age = None if self.last_arrival is None else now - self.last_arrival
            n = len(self.intervals)
            valid = age is not None and age < STOP_TIMEOUT and n > 0
            period = sum(self.intervals) / n if valid else 0.0
            rpm = 60 / (PPR * period) if valid else 0.0
            return now, self.count, rpm, age, valid


def clamp(value, lo=0.0, hi=MAX_DUTY):
    return max(lo, min(hi, value))


class PI:
    def __init__(self, kp=KP, ki=KI):
        self.kp, self.ki = kp, ki
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def retune(self, kp, ki, error, previous_duty):
        """Preserve last applied output at this cycle; reject infeasible integral."""
        integral = previous_duty - kp * error
        if not all(math.isfinite(x) for x in (kp, ki, error, previous_duty, integral)):
            return False
        if not (kp > 0 and ki > 0 and 0 <= previous_duty <= MAX_DUTY and 0 <= integral <= MAX_DUTY):
            return False
        self.kp, self.ki, self.integral = kp, ki, integral
        return True

    def step(self, reference, rpm, dt):
        if reference <= 0:
            self.reset()
            return 0.0, 0.0, 0.0, False
        error = reference - rpm
        p = self.kp * error
        candidate = self.integral + self.ki * error * dt
        trial = p + candidate
        # Conditional integration: do not accumulate farther into saturation.
        if not ((trial > MAX_DUTY and error > 0) or (trial < 0 and error < 0)):
            self.integral = clamp(candidate)
        u = p + self.integral
        return clamp(u), error, p, (u >= MAX_DUTY or u <= 0)

