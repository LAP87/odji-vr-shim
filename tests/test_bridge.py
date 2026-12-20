import contextlib
import io
import math
import socket
import threading
import time
import unittest
from pathlib import Path
import tempfile

from odji_vr_shim.bridge import Bridge, run_g2, run_udp
from odji_vr_shim.pose import Pose, PoseProcessor, parse_opentrack_packet


def _free_tcp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _free_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class _Collector:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.packets = []

    def collect(self, target_count: int, timeout: float = 1.5) -> None:
        deadline = time.monotonic() + timeout
        while len(self.packets) < target_count and time.monotonic() < deadline:
            try:
                data, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            self.packets.append(parse_opentrack_packet(data))

    def close(self):
        self.sock.close()


class BridgeIntegrationTests(unittest.TestCase):
    def test_g2_tcp_to_opentrack_udp(self):
        port = _free_tcp_port()
        collector = _Collector()
        stop = threading.Event()
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", port))
        server.listen(1)
        server.settimeout(2.0)

        def serve():
            try:
                conn, _ = server.accept()
            except OSError:
                return
            with conn:
                # First valid sample becomes the reference (identity); second is +30 deg yaw.
                conn.sendall(
                    b"Q 1 0.0 g 0 0 0 a 0 0 1 q 1 0 0 0 e 0 0 0 t 25\n"
                )
                time.sleep(0.05)
                half = math.radians(30.0) / 2.0
                w, z = math.cos(half), math.sin(half)
                line = f"Q 2 0.005 g 0 0 0 a 0 0 1 q {w:.9f} 0 0 {z:.9f} e 0 0 30 t 25\n"
                for _ in range(5):
                    try:
                        conn.sendall(line.encode("ascii"))
                    except OSError:
                        break
                    time.sleep(0.02)

        thread = threading.Thread(target=serve, daemon=True)
        thread.start()
        bridge = Bridge(("127.0.0.1", collector.port))
        proc = PoseProcessor(recenter=True)
        runner = threading.Thread(
            target=run_g2,
            args=(bridge, proc, stop),
            kwargs={"host": "127.0.0.1", "port": port, "duration": 0.8},
            daemon=True,
        )
        runner.start()
        collector.collect(2, timeout=1.2)
        stop.set()
        runner.join(timeout=1.5)
        bridge.close()
        server.close()
        collector.close()
        self.assertGreaterEqual(len(collector.packets), 2)
        self.assertAlmostEqual(collector.packets[-1].yaw, 30.0, places=3)
        self.assertAlmostEqual(collector.packets[-1].pitch, 0.0, places=3)


    def test_bridge_csv_and_print_capture(self):
        collector = _Collector()
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = str(Path(tmp) / "pose.csv")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                bridge = Bridge(("127.0.0.1", collector.port), csv_path=csv_path, print_rate=10000.0)
                for i in range(3):
                    bridge.emit(Pose(1.0 * i, -0.5 * i, 0.25 * i))
                bridge.close()
            lines = Path(csv_path).read_text(encoding="ascii").splitlines()
            self.assertEqual(lines[0], "host_s,yaw,pitch,roll")
            self.assertEqual(len(lines), 4)
            self.assertIn("yaw=", out.getvalue())
            self.assertGreaterEqual(len(out.getvalue().splitlines()), 1)
        collector.close()

    def test_g3_udp_to_opentrack_udp(self):
        in_port = _free_udp_port()
        collector = _Collector()
        bridge = Bridge(("127.0.0.1", collector.port))
        proc = PoseProcessor(recenter=False)
        stop = threading.Event()
        runner = threading.Thread(
            target=run_udp,
            args=(bridge, proc, stop),
            kwargs={"listen_host": "127.0.0.1", "listen_port": in_port, "duration": 0.8},
            daemon=True,
        )
        runner.start()
        time.sleep(0.15)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender.sendto(Pose(11.5, -2.25, 3.5).packet(), ("127.0.0.1", in_port))
        sender.close()
        collector.collect(1, timeout=1.2)
        stop.set()
        runner.join(timeout=1.5)
        bridge.close()
        collector.close()
        self.assertEqual(len(collector.packets), 1)
        self.assertAlmostEqual(collector.packets[0].yaw, 11.5)
        self.assertAlmostEqual(collector.packets[0].pitch, -2.25)
        self.assertAlmostEqual(collector.packets[0].roll, 3.5)


if __name__ == "__main__":
    unittest.main()
