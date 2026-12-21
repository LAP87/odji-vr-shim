# SPDX-License-Identifier: MIT
"""Optional tick-based output pacing for the G2 GFLY stream.

The G2 helper polls the growing GFLY file and ADB/file flushes deliver samples
in bursts even though the device tick timestamps are clean 200 Hz.  This pacer
maps each sample's 3,840,000 Hz device tick to a host monotonic schedule with
an intentional jitter buffer, so output packets are spaced evenly when arrival
lateness stays within the buffer.
"""

from __future__ import annotations

import time

G2_TICK_RATE = 3_840_000.0


class G2TickPacer:
    """Schedule G2 samples on a monotonic timeline derived from device ticks."""

    def __init__(self, *, tick_rate: float = G2_TICK_RATE, jitter_s: float = 0.060) -> None:
        if tick_rate <= 0:
            raise ValueError("tick_rate must be positive")
        if jitter_s < 0:
            raise ValueError("jitter_s must be non-negative")
        self.tick_rate = float(tick_rate)
        self.jitter_s = float(jitter_s)
        self._prev_tick: int | None = None
        self._unwrapped_ticks = 0
        self._anchor: float | None = None

    def schedule(self, tick: int, now: float) -> float:
        """Update the timeline and return how long to wait before emitting.

        The first sample starts a timeline at ``now + jitter_s``.  Subsequent
        ticks are unwrapped across the 32-bit wrap and mapped linearly at
        ``tick_rate``.  A negative or very large gap (>0.5 s) resyncs the
        timeline to the current sample so reconnects or long pauses do not
        produce a huge catch-up burst.
        """
        tick = int(tick) & 0xFFFFFFFF
        if self._prev_tick is None or self._anchor is None:
            self._prev_tick = tick
            self._unwrapped_ticks = 0
            self._anchor = now + self.jitter_s
            return self.jitter_s
        delta = ((tick - self._prev_tick + 0x80000000) & 0xFFFFFFFF) - 0x80000000
        self._prev_tick = tick
        if delta < 0 or delta > self.tick_rate * 0.5:
            self._unwrapped_ticks = 0
            self._anchor = now + self.jitter_s
            return self.jitter_s
        self._unwrapped_ticks += delta
        due = self._anchor + self._unwrapped_ticks / self.tick_rate
        return max(0.0, due - now)

    def wait(self, tick: int, now: float | None = None) -> float:
        """Sleep until the sample's scheduled time and return the delay used."""
        current = time.monotonic() if now is None else now
        delay = self.schedule(tick, current)
        if delay > 0:
            time.sleep(delay)
        return delay
