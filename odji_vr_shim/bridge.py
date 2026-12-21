"""I/O loops for the G2 TCP stream and G3/OpenTrack UDP input."""

from __future__ import annotations

import errno
import socket
import sys
import threading
import time
from dataclasses import dataclass

from .pace import G2TickPacer
from .pose import (
    OPENTRACK_SIZE,
    Pose,
    PoseError,
    PoseProcessor,
    parse_g2_line,
    parse_opentrack_packet,
)


def resolve_udp(host: str, port: int) -> tuple[str, int]:
    infos = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)
    if not infos:
        raise OSError(f"cannot resolve {host}:{port}")
    return infos[0][4]  # type: ignore[return-value]


@dataclass
class BridgeStats:
    samples: int = 0
    sent: int = 0
    dropped: int = 0
    last_pose: Pose | None = None
    last_tick: int | None = None
    started: float = 0.0

    def rate(self, now: float | None = None) -> float:
        if not self.started:
            return 0.0
        now = time.monotonic() if now is None else now
        elapsed = max(now - self.started, 1e-9)
        return self.samples / elapsed


class Bridge:
    """Shared output stage used by all input adapters."""

    def __init__(
        self,
        output_addr: tuple[str, int],
        *,
        verbose: bool = False,
        stats_interval: float = 5.0,
        csv_path: str | None = None,
        print_rate: float = 0.0,
    ) -> None:
        self.output_addr = output_addr
        self.verbose = verbose
        self.stats_interval = stats_interval
        self.stats = BridgeStats(started=time.monotonic())
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._last_log = self.stats.started
        self._print_rate = print_rate if print_rate > 0 else 0.0
        self._next_print = 0.0
        self._csv = open(csv_path, "w", encoding="ascii", buffering=1) if csv_path else None
        if self._csv is not None:
            self._csv.write("host_s,yaw,pitch,roll\n")

    def emit(self, pose: Pose, tick: int | None = None) -> None:
        try:
            self._sock.sendto(pose.packet(), self.output_addr)
            self.stats.samples += 1
            self.stats.sent += 1
            self.stats.last_pose = pose
            if tick is not None:
                self.stats.last_tick = tick
        except OSError as exc:
            self.stats.dropped += 1
            if self.verbose:
                print(f"odji-vr-shim: output send failed: {exc}", file=sys.stderr)
        now = time.monotonic()
        elapsed = now - self.stats.started
        if self._csv is not None:
            self._csv.write(f"{elapsed:.4f},{pose.yaw:.4f},{pose.pitch:.4f},{pose.roll:.4f}\n")
        if self._print_rate and elapsed >= self._next_print:
            print(
                f"{elapsed:7.3f}s  yaw={pose.yaw:8.2f}  pitch={pose.pitch:8.2f}  roll={pose.roll:8.2f}",
                flush=True,
            )
            self._next_print = elapsed + 1.0 / self._print_rate
        self._maybe_log()

    def _maybe_log(self) -> None:
        if not self.verbose:
            return
        now = time.monotonic()
        if now - self._last_log < self.stats_interval:
            return
        self._last_log = now
        p = self.stats.last_pose
        pose_s = "none" if p is None else f"yaw={p.yaw:.2f} pitch={p.pitch:.2f} roll={p.roll:.2f}"
        print(
            f"odji-vr-shim: {self.stats.samples} samples ({self.stats.rate(now):.1f} Hz), {pose_s}",
            file=sys.stderr,
        )

    def close(self) -> None:
        self._sock.close()
        if self._csv is not None:
            self._csv.close()
            self._csv = None


def run_g2(
    bridge: Bridge,
    processor: PoseProcessor,
    stop: threading.Event,
    *,
    host: str = "127.0.0.1",
    port: int = 39531,
    duration: float | None = None,
    tick_paced: bool = False,
    jitter_ms: float = 60.0,
) -> BridgeStats:
    """Read line-oriented pose data from device/g2/gfly_shim over TCP."""
    deadline = None if duration is None else time.monotonic() + duration
    pacer = G2TickPacer(jitter_s=jitter_ms / 1000.0) if tick_paced else None
    while not stop.is_set():
        if deadline is not None and time.monotonic() >= deadline:
            break
        try:
            sock = socket.create_connection((host, port), timeout=1.0)
        except OSError as exc:
            if bridge.verbose:
                print(f"odji-vr-shim: waiting for G2 stream at {host}:{port}: {exc}", file=sys.stderr)
            stop.wait(0.5)
            continue
        try:
            sock.settimeout(0.25)
            buf = b""
            if bridge.verbose:
                print(f"odji-vr-shim: G2 stream connected at {host}:{port}", file=sys.stderr)
            while not stop.is_set():
                if deadline is not None and time.monotonic() >= deadline:
                    return bridge.stats
                try:
                    chunk = sock.recv(65536)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                buf += chunk
                if len(buf) > 1_000_000:
                    buf = b""
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", "replace").strip()
                    if not line.startswith("Q "):
                        continue
                    try:
                        sample = parse_g2_line(line)
                    except PoseError:
                        continue
                    pose = processor.process_g2(sample.quaternion)
                    if pacer is not None:
                        pacer.wait(sample.tick)
                    bridge.emit(pose, sample.tick)
        finally:
            try:
                sock.close()
            except OSError:
                pass
        if deadline is None or time.monotonic() < deadline:
            stop.wait(0.25)
    return bridge.stats


def run_udp(
    bridge: Bridge,
    processor: PoseProcessor,
    stop: threading.Event,
    *,
    listen_host: str = "127.0.0.1",
    listen_port: int = 4250,
    duration: float | None = None,
) -> BridgeStats:
    """Listen for OpenTrack UDP packets (e.g. from G3 eyepiece-pc)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((listen_host, listen_port))
    sock.settimeout(0.25)
    deadline = None if duration is None else time.monotonic() + duration
    if bridge.verbose:
        print(f"odji-vr-shim: listening for OpenTrack UDP on {listen_host}:{listen_port}", file=sys.stderr)
    try:
        while not stop.is_set():
            if deadline is not None and time.monotonic() >= deadline:
                break
            try:
                data, _addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError as exc:
                if exc.errno == errno.EINTR:
                    continue
                if bridge.verbose:
                    print(f"odji-vr-shim: UDP receive failed: {exc}", file=sys.stderr)
                break
            if len(data) != OPENTRACK_SIZE:
                bridge.stats.dropped += 1
                continue
            try:
                pose = parse_opentrack_packet(data)
            except PoseError:
                bridge.stats.dropped += 1
                continue
            out = processor.process_euler(pose.yaw, pose.pitch, pose.roll)
            bridge.emit(out)
    finally:
        sock.close()
    return bridge.stats
