# SPDX-License-Identifier: MIT
"""Guided physical axis/sign calibration for a live G2 GFLY Q-line stream.

A human must move the headset through the prompted rotations.  The script
connects to the device ``gfly_shim`` TCP forward (default 127.0.0.1:39531),
records raw ``Q`` lines with host timestamps, then reports gravity
consistency and the world/body-frame delta for each commanded physical move.
It never commands the headset.

Example (with the G2 helper and ``adb forward tcp:39531 tcp:39531`` running)::

    python3 -m odji_vr_shim.axis_calibrate --port 39531 --out /tmp/g2_calib.csv

Wear the goggles upright for meaningful yaw/pitch/roll signs.
"""

from __future__ import annotations

import argparse
import csv
import math
import socket
import sys
import time

from .pose import (
    G2Sample,
    PoseError,
    parse_g2_line,
    quat_conj,
    quat_mul,
    quat_normalize,
    quat_to_ypr,
    wrap_deg,
)


def mean_quat(samples: list[tuple[float, float, float, float]]) -> tuple[float, float, float, float]:
    """Average nearby unit quaternions after aligning their signs."""
    if not samples:
        raise ValueError("no quaternion samples")
    q0 = samples[0]
    acc = [0.0, 0.0, 0.0, 0.0]
    for q in samples:
        sign = 1.0 if sum(a * b for a, b in zip(q, q0)) >= 0.0 else -1.0
        for i in range(4):
            acc[i] += sign * q[i]
    return quat_normalize(tuple(acc))  # type: ignore[arg-type]


def gravity_error_deg(
    q: tuple[float, float, float, float],
    accel: tuple[float, float, float],
) -> float:
    """Angle between measured acceleration and world gravity in the body frame."""
    q = quat_normalize(q)
    q_inv = quat_conj(q)
    rotated = quat_mul(quat_mul(q_inv, (0.0, 0.0, 0.0, -1.0)), q)
    gb = rotated[1:4]
    an = math.sqrt(sum(v * v for v in accel))
    gn = math.sqrt(sum(v * v for v in gb))
    if an < 1e-6 or gn < 1e-6:
        return float("nan")
    cosine = sum(x * y for x, y in zip(gb, accel)) / (an * gn)
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def rotation_angle_deg(
    qa: tuple[float, float, float, float],
    qb: tuple[float, float, float, float],
) -> float:
    """Smallest rotation angle from *qa* to *qb* in degrees."""
    delta = quat_mul(quat_conj(quat_normalize(qa)), quat_normalize(qb))
    w = max(-1.0, min(1.0, abs(delta[0])))
    return math.degrees(2.0 * math.acos(w))


def _parse_line(raw: str) -> dict[str, object] | None:
    try:
        sample: G2Sample = parse_g2_line(raw)
    except PoseError:
        return None
    if sample.gyro is None or sample.accel is None:
        return None
    parts = raw.strip().split()
    try:
        dev_s = float(parts[2])
    except (IndexError, ValueError):
        dev_s = 0.0
    return {
        "tick": sample.tick,
        "dev_s": dev_s,
        "q": sample.quaternion,
        "g": sample.gyro,
        "a": sample.accel,
        "e": quat_to_ypr(sample.quaternion),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=39531)
    ap.add_argument("--out", default="/tmp/g2_axis_calib.csv")
    ap.add_argument("--hold", type=float, default=2.0, help="seconds per hold prompt")
    args = ap.parse_args(argv)

    steps = [
        ("still_0", "Hold the goggles still and upright", args.hold),
        ("yaw_right", "Turn your head to the RIGHT (yaw right ~30 deg), then hold", args.hold),
        ("center_1", "Return to center and hold", args.hold),
        ("pitch_up", "Pitch your head UP ~20 deg, then hold", args.hold),
        ("center_2", "Return to center and hold", args.hold),
        ("roll_right", "Tilt head RIGHT (right ear DOWN ~20 deg), then hold", args.hold),
        ("center_3", "Return to center and hold", args.hold),
        ("still_1", "Hold still", args.hold),
    ]

    try:
        sock = socket.create_connection((args.host, args.port), timeout=5.0)
    except OSError as exc:
        print(f"connect failed: {exc}", file=sys.stderr)
        return 1
    sock.settimeout(0.5)
    buf = b""
    rows: list[dict[str, object]] = []
    t0 = time.monotonic()
    try:
        with open(args.out, "w", newline="", encoding="ascii") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "host_s", "step", "tick", "dev_s",
                    "gx", "gy", "gz", "ax", "ay", "az",
                    "qw", "qx", "qy", "qz",
                    "roll_deg", "pitch_deg", "yaw_deg",
                ]
            )
            for name, prompt, duration in steps:
                print(f"[{name}] {prompt} — {duration:.1f}s", file=sys.stderr, flush=True)
                end = time.monotonic() + duration
                step_rows: list[dict[str, object]] = []
                while time.monotonic() < end:
                    try:
                        data = sock.recv(65536)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    now = time.monotonic() - t0
                    buf += data
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        rec = _parse_line(raw.decode("ascii", "replace"))
                        if rec is None:
                            continue
                        rec["host_s"] = now
                        rec["step"] = name
                        rows.append(rec)
                        step_rows.append(rec)
                        e = rec["e"]
                        writer.writerow(
                            [
                                f"{now:.6f}", name, rec["tick"], rec["dev_s"],
                                *rec["g"], *rec["a"], *rec["q"],  # type: ignore[arg-type]
                                e.roll, e.pitch, e.yaw,  # type: ignore[union-attr]
                            ]
                        )
                if not step_rows:
                    print("  (no samples received)", file=sys.stderr)
    finally:
        sock.close()

    print(f"\nrecorded {len(rows)} samples -> {args.out}")
    by_step: dict[str, list[dict[str, object]]] = {}
    for row in rows:
        by_step.setdefault(str(row["step"]), []).append(row)
    if not by_step.get("still_0"):
        print("missing still_0 segment", file=sys.stderr)
        return 2

    def q_list(step: str) -> list[tuple[float, float, float, float]]:
        return [row["q"] for row in by_step[step]]  # type: ignore[misc]

    def a_list(step: str) -> list[tuple[float, float, float]]:
        return [row["a"] for row in by_step[step]]  # type: ignore[misc]

    ref = mean_quat(q_list("still_0"))
    errors = [gravity_error_deg(q, a) for q, a in zip(q_list("still_0"), a_list("still_0"))]
    print(
        f"gravity consistency still_0: mean={sum(errors) / len(errors):.3f} deg "
        f"max={max(errors):.3f} deg (n={len(errors)})"
    )
    checks = {
        "yaw_right": ("yaw", 0, "yaw should be + for head RIGHT"),
        "pitch_up": ("pitch", 1, "pitch should be + for head UP"),
        "roll_right": ("roll", 2, "roll should be + for right ear DOWN"),
    }
    previous_ref = ref
    previous_name = "still_0"
    for step, _prompt, _duration in steps[1:]:
        step_rows = by_step.get(step)
        if not step_rows:
            continue
        qm = mean_quat(q_list(step))
        # World-frame delta q_cur * conj(q_ref) is gravity-aligned; the body
        # delta conj(q_ref) * q_cur is reported for comparison.
        dw = quat_to_ypr(quat_mul(qm, quat_conj(previous_ref)))
        db = quat_to_ypr(quat_mul(quat_conj(previous_ref), qm))
        angle = rotation_angle_deg(previous_ref, qm)
        print(
            f"{step:10s} vs {previous_name:9s}: angle={angle:5.2f} deg | "
            f"world-delta yaw={wrap_deg(dw.yaw):+6.2f} pitch={dw.pitch:+6.2f} roll={dw.roll:+6.2f} | "
            f"body-delta yaw={wrap_deg(db.yaw):+6.2f} pitch={db.pitch:+6.2f} roll={db.roll:+6.2f}"
        )
        if step in checks:
            label, index, expectation = checks[step]
            value = (dw.yaw, dw.pitch, dw.roll)[index]
            passed = value > 2.0
            print(
                f"  -> dominant commanded axis {label}: {value:+.2f} deg; expected sign +. "
                + ("PASS" if passed else f"FAIL: check sign/axis (use --invert-{label} if reversed)")
                + f" ({expectation})"
            )
        previous_ref = qm
        previous_name = step
    return 0


if __name__ == "__main__":
    sys.exit(main())
