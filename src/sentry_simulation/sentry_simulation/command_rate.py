"""Monotonic command scheduling; callback readiness must not set the send rate."""

import math


class CommandRate:
    def __init__(self, hz):
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError('command frequency must be finite and positive')
        self.period = 1.0 / hz
        self.next_at = float('-inf')
        self.times = []

    def due(self, now):
        if now < self.next_at:
            return False
        # Schedule from actual transmission: never send catch-up bursts after stalls.
        self.next_at = now + self.period
        self.times.append(now)
        return True

    def describe(self):
        gaps = [b - a for a, b in zip(self.times, self.times[1:])]
        return dict(count=len(self.times), configured_hz=1.0 / self.period,
                    min_interval_s=min(gaps) if gaps else None,
                    observed_hz=(len(gaps) / (self.times[-1] - self.times[0])) if gaps else None)
