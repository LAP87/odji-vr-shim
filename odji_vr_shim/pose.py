"""Pose math, G2 line parsing and OpenTrack UDP wire format.

The shim outputs the classic OpenTrack "UDP over network" packet: six
little-endian float64 values ``x, y, z, yaw, pitch, roll``.  Positions are
zero; angles are degrees with the eyepiece convention (positive yaw right,
positive pitch up, positive roll right ear down).

Goggles 2 orientation arrives from the GFLY 0x4A4D record as a Hamilton
quaternion ``(w, x, y, z)``.  Recentering defaults to the reference body-frame
delta ``q_rel = conjugate(q_ref) * q_current``, which keeps head-relative yaw,
pitch and roll independent of the reference yaw/tilt (verified physically on a
G2 at a ~70 deg reference yaw).  ``--recenter-frame world`` selects the
world-frame delta ``q_current * conjugate(q_ref)`` for gravity-aligned motion
analysis; with a non-zero reference yaw it mixes pitch/roll.  The ZYX Euler
extraction matches the formulas used by the G3 eyepiece bridge.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

OPENTRACK_PACKET = struct.Struct("<6d")
OPENTRACK_SIZE = OPENTRACK_PACKET.size  # 48 bytes


class PoseError(ValueError):
    """Malformed or invalid pose data."""


@dataclass(frozen=True)
class Pose:
    """Canonical head pose in degrees (yaw right, pitch up, roll right ear down)."""

    yaw: float
    pitch: float
    roll: float

    def packet(self) -> bytes:
        return OPENTRACK_PACKET.pack(0.0, 0.0, 0.0, self.yaw, self.pitch, self.roll)

    def scaled(self, yaw_sign: int = 1, pitch_sign: int = 1, roll_sign: int = 1) -> "Pose":
        return Pose(self.yaw * yaw_sign, self.pitch * pitch_sign, self.roll * roll_sign)


@dataclass(frozen=True)
class G2Sample:
    tick: int
    quaternion: tuple[float, float, float, float]
    gyro: tuple[float, float, float] | None = None
    accel: tuple[float, float, float] | None = None
    temperature: float | None = None


def wrap_deg(angle: float) -> float:
    """Wrap an angle to [-180, 180)."""
    return (angle + 180.0) % 360.0 - 180.0


def quat_norm(q: tuple[float, float, float, float]) -> float:
    return math.sqrt(sum(v * v for v in q))


def quat_normalize(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    n = quat_norm(q)
    if not math.isfinite(n) or n < 1e-6:
        raise PoseError("zero or non-finite quaternion")
    return tuple(v / n for v in q)  # type: ignore[return-value]


def quat_conj(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    w, x, y, z = q
    return (w, -x, -y, -z)


def quat_mul(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_to_ypr(q: tuple[float, float, float, float]) -> Pose:
    """Convert w,x,y,z to ZYX yaw/pitch/roll in degrees."""
    w, x, y, z = quat_normalize(q)
    yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.degrees(math.asin(sinp))
    roll = math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    return Pose(yaw=yaw, pitch=pitch, roll=roll)


def parse_g2_line(line: str) -> G2Sample:
    """Parse one ``Q`` line produced by device/g2/gfly_shim.c.

    Example::

        Q 4260000000 1109.375 g -0.003 -0.001 -0.005 a -0.541 0.147 -0.830
          q 0.783684 0.098404 -0.276054 0.547677 e -10.141 -32.715 72.879 t 30.29

    Only the tick and quaternion are required by the host bridge; optional
    gyro/accel/temperature fields are retained when present.
    """
    parts = line.strip().split()
    if len(parts) < 8 or parts[0] != "Q":
        raise PoseError("not a G2 Q line")
    try:
        tick = int(parts[1], 0)
        qi = parts.index("q")
        q = tuple(float(x) for x in parts[qi + 1 : qi + 5])
    except (ValueError, IndexError) as exc:
        raise PoseError("malformed G2 Q line") from exc
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise PoseError("invalid quaternion in G2 line")
    q_norm = quat_norm(q)
    if q_norm < 0.5 or q_norm > 1.5:
        raise PoseError("non-unit quaternion in G2 line")
    gyro = accel = None
    temp = None
    try:
        gi = parts.index("g")
        gyro = tuple(float(x) for x in parts[gi + 1 : gi + 4])
    except (ValueError, IndexError):
        pass
    try:
        ai = parts.index("a")
        accel = tuple(float(x) for x in parts[ai + 1 : ai + 4])
    except (ValueError, IndexError):
        pass
    try:
        ti = parts.index("t")
        temp = float(parts[ti + 1])
    except (ValueError, IndexError):
        pass
    return G2Sample(
        tick=tick,
        quaternion=quat_normalize(q),
        gyro=gyro,  # type: ignore[arg-type]
        accel=accel,  # type: ignore[arg-type]
        temperature=temp,
    )


def parse_opentrack_packet(data: bytes) -> Pose:
    """Decode six little-endian doubles (x, y, z, yaw, pitch, roll)."""
    if len(data) != OPENTRACK_SIZE:
        raise PoseError(f"expected {OPENTRACK_SIZE} UDP bytes, got {len(data)}")
    x, y, z, yaw, pitch, roll = OPENTRACK_PACKET.unpack(data)
    if not all(math.isfinite(v) for v in (x, y, z, yaw, pitch, roll)):
        raise PoseError("non-finite OpenTrack packet")
    return Pose(yaw=yaw, pitch=pitch, roll=roll)


class PoseProcessor:
    """Recenter and map pose from either GFLY quaternions or Euler input."""

    def __init__(
        self,
        *,
        recenter: bool = True,
        yaw_sign: int = 1,
        pitch_sign: int = 1,
        roll_sign: int = 1,
        recenter_frame: str = "body",
    ) -> None:
        if recenter_frame not in ("world", "body"):
            raise ValueError("recenter_frame must be 'world' or 'body'")
        self.recenter = recenter
        self.recenter_frame = recenter_frame
        self.signs = (yaw_sign, pitch_sign, roll_sign)
        self.q_ref: tuple[float, float, float, float] | None = None
        self.euler_ref: tuple[float, float, float] | None = None
        self.latest_q: tuple[float, float, float, float] | None = None
        self.latest_euler: tuple[float, float, float] | None = None
        self._recenter_pending = False

    def request_recenter(self) -> None:
        """Make the next sample or current pose the new zero reference."""
        self._recenter_pending = True

    def _finish(self, yaw: float, pitch: float, roll: float) -> Pose:
        y, p, r = self.signs
        return Pose(yaw=yaw * y, pitch=pitch * p, roll=roll * r)

    def process_g2(self, q: tuple[float, float, float, float]) -> Pose:
        q = quat_normalize(q)
        self.latest_q = q
        if self._recenter_pending:
            self.q_ref = q
            self._recenter_pending = False
            return self._finish(0.0, 0.0, 0.0)
        if self.recenter and self.q_ref is None:
            self.q_ref = q
            return self._finish(0.0, 0.0, 0.0)
        if self.recenter and self.q_ref is not None:
            if self.recenter_frame == "world":
                q = quat_mul(q, quat_conj(self.q_ref))
            else:
                q = quat_mul(quat_conj(self.q_ref), q)
        p = quat_to_ypr(q)
        return self._finish(p.yaw, p.pitch, p.roll)

    def process_euler(self, yaw: float, pitch: float, roll: float) -> Pose:
        self.latest_euler = (yaw, pitch, roll)
        if self._recenter_pending:
            self.euler_ref = (yaw, pitch, roll)
            self._recenter_pending = False
            return self._finish(0.0, 0.0, 0.0)
        if self.recenter and self.euler_ref is None:
            self.euler_ref = (yaw, pitch, roll)
            return self._finish(0.0, 0.0, 0.0)
        if self.recenter and self.euler_ref is not None:
            ry, rp, rr = self.euler_ref
            yaw = wrap_deg(yaw - ry)
            pitch = pitch - rp
            roll = roll - rr
        return self._finish(yaw, pitch, roll)
