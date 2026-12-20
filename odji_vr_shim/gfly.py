# SPDX-License-Identifier: MIT
"""Decoder for G2 (ZV900) ``/blackbox/gls_flyctrl/GFLY*.DAT`` records.

The file is a sequence of ``0x55`` DUML-framed records written by the stock
``dji_blackbox`` service while the G2 MCU (M7) is active.  Each record has a
6-byte header after the frame length/CRC8 and before the CRC16:

    u16 record_type (LE), u32 tick (LE, 3,840,000 ticks/s), payload

The payload bytes are XORed with ``tick & 0xff``.  Two record types carry
IMU data:

* ``0x4A4D`` (~200 Hz, 88-byte payload): 22 little-endian float32 fields.
  Offsets 0/4/8 are gyroscope (x, y, z), 12/16/20 accelerometer (x, y, z),
  36 temperature, 54/58/62/66 an orientation quaternion (w, x, y, z), and
  70/74/78 the corresponding yaw, pitch and roll in degrees. At rest the
  inverse quaternion maps world gravity (0, 0, -1) onto the accelerometer
  vector, consistent with a body-to-world quaternion.
* ``0x089C`` (~50 Hz, 36-byte payload): gyroscope and accelerometer floats
  at the same offsets plus a temperature field at offset 24.  Its first six
  floats match every fourth ``0x4A4D`` sample.

``0x8000`` records are text logs whose XOR-decoded payload is ASCII; other
record types are present at lower rates.  All parsing here is offline and
dependency-free (stdlib only).
"""

from __future__ import annotations

import argparse
import math
import struct
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

SYNC = 0x55
TICK_HZ = 3_840_000
TYPE_FAST_IMU = 0x4A4D
TYPE_SLOW_IMU = 0x089C
TYPE_TEXT = 0x8000

FAST_GYRO_OFF = 0
FAST_ACCEL_OFF = 12
FAST_TEMP_OFF = 36
FAST_QUAT_OFF = 54
FAST_EULER_OFF = 70
SLOW_TEMP_OFF = 24


class GflyError(ValueError):
    """Invalid GFLY framing or record payload."""


def _crc8_byte(c: int, b: int) -> int:
    c ^= b
    for _ in range(8):
        c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    return c & 0xFF


def _crc16_word(c: int, b: int) -> int:
    c ^= b
    for _ in range(8):
        c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c & 0xFFFF


def _build_tables():
    c8 = bytearray(256)
    c16 = [0] * 256
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
        c8[i] = c & 0xFF
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
        c16[i] = c & 0xFFFF
    return bytes(c8), tuple(c16)


_CRC8_TABLE, _CRC16_TABLE = _build_tables()


def crc8(data: bytes) -> int:
    c = 0x77
    for b in data:
        c = _CRC8_TABLE[c ^ b]
    return c


def crc16(data: bytes) -> int:
    c = 0x3692
    for b in data:
        c = (c >> 8) ^ _CRC16_TABLE[(c ^ b) & 0xFF]
    return c


@dataclass(frozen=True)
class GflyRecord:
    """One validated GFLY record; ``payload`` is XOR-decoded."""

    type: int
    tick: int
    payload: bytes
    raw_payload: bytes = b""

    @property
    def seconds(self) -> float:
        return self.tick / TICK_HZ


@dataclass(frozen=True)
class SlowImu:
    tick: int
    gyro: tuple[float, float, float]
    accel: tuple[float, float, float]
    temperature: float

    @classmethod
    def from_record(cls, record: GflyRecord) -> "SlowImu":
        if record.type != TYPE_SLOW_IMU or len(record.payload) < 28:
            raise GflyError("not a 0x089C IMU record")
        vals = struct.unpack_from("<7f", record.payload, 0)
        return cls(
            tick=record.tick,
            gyro=(vals[0], vals[1], vals[2]),
            accel=(vals[3], vals[4], vals[5]),
            temperature=vals[6],
        )


@dataclass(frozen=True)
class FastImu:
    tick: int
    gyro: tuple[float, float, float]
    accel: tuple[float, float, float]
    temperature: float
    quaternion: tuple[float, float, float, float]  # w, x, y, z
    yaw: float | None = None
    pitch: float | None = None
    roll: float | None = None

    @classmethod
    def from_record(cls, record: GflyRecord) -> "FastImu":
        if record.type != TYPE_FAST_IMU or len(record.payload) < 70:
            raise GflyError("not a 0x4A4D IMU record")
        p = record.payload
        g = struct.unpack_from("<3f", p, FAST_GYRO_OFF)
        a = struct.unpack_from("<3f", p, FAST_ACCEL_OFF)
        temp = struct.unpack_from("<f", p, FAST_TEMP_OFF)[0]
        q = struct.unpack_from("<4f", p, FAST_QUAT_OFF)
        yaw = pitch = roll = None
        if len(p) >= FAST_EULER_OFF + 12:
            ypr = struct.unpack_from("<3f", p, FAST_EULER_OFF)
            # Record layout is yaw, pitch, roll; roll/pitch/yaw are also
            # derivable from q via quaternion_to_euler().
            yaw, pitch, roll = ypr
        return cls(record.tick, tuple(g), tuple(a), temp, tuple(q), yaw, pitch, roll)

    def norm(self) -> float:
        return math.sqrt(sum(v * v for v in self.quaternion))


def quaternion_to_euler(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Return ``(roll, pitch, yaw)`` in degrees for a w,x,y,z quaternion."""
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    sinp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.degrees(math.asin(sinp))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def iter_records(data: bytes):
    """Yield validated :class:`GflyRecord` objects, skipping padding/garbage."""
    i = 0
    n = len(data)
    while i + 6 <= n:
        if data[i] != SYNC:
            i += 1
            continue
        total = data[i + 1] | ((data[i + 2] & 0x03) << 8)
        if total < 6 or i + total > n:
            i += 1
            continue
        frame = data[i : i + total]
        if crc8(frame[:3]) != frame[3] or crc16(frame[:-2]) != struct.unpack_from("<H", frame, total - 2)[0]:
            i += 1
            continue
        body = frame[4:-2]
        if len(body) >= 6:
            rtype, tick = struct.unpack_from("<HI", body, 0)
            raw = body[6:]
            key = tick & 0xFF
            payload = bytes(b ^ key for b in raw)
            yield GflyRecord(rtype, tick, payload, raw)
        i += total


def summarize(data: bytes) -> dict:
    counts: Counter[int] = Counter()
    ticks: list[int] = []
    first_tick = last_tick = None
    for rec in iter_records(data):
        counts[rec.type] += 1
        if first_tick is None or rec.tick < first_tick:
            first_tick = rec.tick
        if last_tick is None or rec.tick > last_tick:
            last_tick = rec.tick
    return {
        "records": sum(counts.values()),
        "types": dict(counts),
        "first_tick": first_tick,
        "last_tick": last_tick,
        "span_seconds": (last_tick - first_tick) / TICK_HZ if first_tick is not None else 0.0,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Decode G2 gls_flyctrl GFLY*.DAT logs")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p_sum = sub.add_parser("summary", help="record counts and duration")
    p_sum.add_argument("file")
    p_last = sub.add_parser("last", help="print last N fast IMU samples")
    p_last.add_argument("file")
    p_last.add_argument("-n", type=int, default=5)
    p_text = sub.add_parser("text", help="print XOR-decoded 0x8000 text logs")
    p_text.add_argument("file")
    p_text.add_argument("-n", type=int, default=20)
    args = ap.parse_args(argv)

    data = Path(args.file).read_bytes()
    if args.cmd == "summary":
        s = summarize(data)
        print(f"records={s['records']} span={s['span_seconds']:.3f}s first_tick={s['first_tick']} last_tick={s['last_tick']}")
        for t, c in sorted(s["types"].items(), key=lambda kv: (-kv[1], kv[0])):
            print(f"  {t:#06x} {c}")
        return 0
    if args.cmd == "last":
        fast = [FastImu.from_record(r) for r in iter_records(data) if r.type == TYPE_FAST_IMU]
        for s in fast[-args.n :]:
            e = quaternion_to_euler(*s.quaternion)
            print(f"tick={s.tick} t={s.tick / TICK_HZ:.3f}s q={s.quaternion} norm={s.norm():.6f} euler(roll,pitch,yaw)={e} temp={s.temperature:.2f}")
        return 0
    if args.cmd == "text":
        texts = [r for r in iter_records(data) if r.type == TYPE_TEXT]
        for r in texts[-args.n :]:
            print(f"{r.tick} {r.payload.rstrip(bytes([0]))!r}")
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
