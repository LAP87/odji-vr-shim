"""Command-line entry point for odji-vr-shim."""

from __future__ import annotations

import argparse
import signal
import sys
import threading
import time

from .bridge import Bridge, resolve_udp, run_g2, run_udp
from .pose import PoseProcessor


def _add_output_options(parser: argparse.ArgumentParser, *, recenter_default: bool) -> None:
    parser.add_argument("--output-host", default="127.0.0.1", help="OpenTrack UDP host (default: 127.0.0.1)")
    parser.add_argument(
        "--output-port",
        type=int,
        default=4242,
        help="OpenTrack UDP port; use 4243 when feeding eyepiece-xr/Monado (default: 4242)",
    )
    parser.add_argument(
        "--recenter",
        action=argparse.BooleanOptionalAction,
        default=recenter_default,
        help="recenter automatically on the first sample (default depends on input)",
    )
    parser.add_argument("--invert-yaw", action="store_true", help="negate output yaw")
    parser.add_argument("--invert-pitch", action="store_true", help="negate output pitch")
    parser.add_argument("--invert-roll", action="store_true", help="negate output roll")
    parser.add_argument("--duration", type=float, default=0.0, help="stop after N seconds (0 = run until interrupted)")
    parser.add_argument("--csv", metavar="PATH", help="record output pose (host_s,yaw,pitch,roll) to CSV")
    parser.add_argument("--print-rate", type=float, default=0.0, metavar="HZ", help="print pose lines to stdout at this rate")
    parser.add_argument("--verbose", action="store_true", help="log connection state and periodic stats")
    parser.add_argument("--stats-interval", type=float, default=5.0, help="verbose stats interval in seconds")


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="odji-vr-shim",
        description="Unified head-tracking pose bridge for DJI Goggles 2 (GFLY) and Goggles 3 (OpenTrack UDP).",
    )
    sub = ap.add_subparsers(dest="command", required=True)

    p_g2 = sub.add_parser("g2", help="read pose from G2 device/g2/gfly_shim over TCP")
    p_g2.add_argument("--g2-host", default="127.0.0.1", help="G2 TCP forward host (default: 127.0.0.1)")
    p_g2.add_argument("--g2-port", type=int, default=39531, help="G2 TCP forward port (default: 39531)")
    p_g2.add_argument(
        "--recenter-frame",
        choices=("world", "body"),
        default="world",
        help="quaternion recenter delta frame: world (q*conj(q_ref), default) or reference body (conj(q_ref)*q)",
    )
    p_g2.add_argument(
        "--tick-paced",
        action="store_true",
        help="pace output by 3.84 MHz device ticks to smooth host arrival bursts",
    )
    p_g2.add_argument(
        "--jitter-ms",
        type=float,
        default=60.0,
        metavar="MS",
        help="tick-pacing jitter buffer in milliseconds (default: 60; used with --tick-paced)",
    )
    _add_output_options(p_g2, recenter_default=True)

    for name in ("g3", "udp"):
        p_udp = sub.add_parser(name, help="read OpenTrack UDP packets (G3 eyepiece-pc or any OpenTrack source)")
        p_udp.add_argument("--listen-host", default="127.0.0.1", help="input UDP bind host (default: 127.0.0.1)")
        p_udp.add_argument("--listen-port", type=int, default=4250, help="input UDP bind port (default: 4250)")
        _add_output_options(p_udp, recenter_default=False)
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        output_addr = resolve_udp(args.output_host, args.output_port)
    except OSError as exc:
        print(f"odji-vr-shim: cannot resolve output {args.output_host}:{args.output_port}: {exc}", file=sys.stderr)
        return 2

    processor = PoseProcessor(
        recenter=bool(args.recenter),
        yaw_sign=-1 if args.invert_yaw else 1,
        pitch_sign=-1 if args.invert_pitch else 1,
        roll_sign=-1 if args.invert_roll else 1,
        recenter_frame=getattr(args, "recenter_frame", "world"),
    )
    stop = threading.Event()

    def _on_stop(signum, _frame):
        stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_stop)
    if hasattr(signal, "SIGUSR1"):
        def _on_recenter(_signum, _frame):
            processor.request_recenter()
        signal.signal(signal.SIGUSR1, _on_recenter)

    bridge = Bridge(
        output_addr,
        verbose=args.verbose,
        stats_interval=args.stats_interval,
        csv_path=args.csv,
        print_rate=args.print_rate,
    )
    duration = args.duration if args.duration and args.duration > 0 else None
    input_desc = (
        f"G2 TCP {args.g2_host}:{args.g2_port}"
        if args.command == "g2"
        else f"OpenTrack UDP {args.listen_host}:{args.listen_port}"
    )
    print(
        f"odji-vr-shim: {input_desc} -> OpenTrack UDP {args.output_host}:{args.output_port} "
        f"(recenter={'on' if args.recenter else 'off'})",
        file=sys.stderr,
    )
    if hasattr(signal, "SIGUSR1"):
        print("odji-vr-shim: send SIGUSR1 to recenter", file=sys.stderr)
    t0 = time.monotonic()
    try:
        if args.command == "g2":
            stats = run_g2(
                bridge,
                processor,
                stop,
                host=args.g2_host,
                port=args.g2_port,
                duration=duration,
                tick_paced=bool(getattr(args, "tick_paced", False)),
                jitter_ms=float(getattr(args, "jitter_ms", 60.0)),
            )
        else:
            stats = run_udp(
                bridge,
                processor,
                stop,
                listen_host=args.listen_host,
                listen_port=args.listen_port,
                duration=duration,
            )
    finally:
        bridge.close()
    elapsed = max(time.monotonic() - t0, 1e-9)
    p = stats.last_pose
    pose_s = "none" if p is None else f"yaw={p.yaw:.2f} pitch={p.pitch:.2f} roll={p.roll:.2f}"
    print(
        f"odji-vr-shim: stopped after {elapsed:.2f}s, {stats.samples} samples "
        f"({stats.samples / elapsed:.1f} Hz), last {pose_s}",
        file=sys.stderr,
    )
    return 0
