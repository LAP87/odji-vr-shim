import math
import struct
import unittest

from odji_vr_shim.pose import (
    OPENTRACK_SIZE,
    Pose,
    PoseError,
    PoseProcessor,
    parse_g2_line,
    parse_opentrack_packet,
    quat_conj,
    quat_mul,
    quat_to_ypr,
)


class QuaternionTests(unittest.TestCase):
    def test_identity(self):
        p = quat_to_ypr((1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(p.yaw, 0.0)
        self.assertAlmostEqual(p.pitch, 0.0)
        self.assertAlmostEqual(p.roll, 0.0)

    def test_yaw_pitch_roll(self):
        half = math.radians(90.0) / 2.0
        yaw90 = quat_to_ypr((math.cos(half), 0.0, 0.0, math.sin(half)))
        self.assertAlmostEqual(yaw90.yaw, 90.0, places=5)
        self.assertAlmostEqual(yaw90.pitch, 0.0, places=5)
        self.assertAlmostEqual(yaw90.roll, 0.0, places=5)
        roll90 = quat_to_ypr((math.cos(half), math.sin(half), 0.0, 0.0))
        self.assertAlmostEqual(roll90.roll, 90.0, places=5)
        pitch30_half = math.radians(30.0) / 2.0
        pitch30 = quat_to_ypr((math.cos(pitch30_half), 0.0, math.sin(pitch30_half), 0.0))
        self.assertAlmostEqual(pitch30.pitch, 30.0, places=5)

    def test_conjugate_multiplication_identity(self):
        q = (0.8, 0.1, -0.2, 0.3)
        n = math.sqrt(sum(v * v for v in q))
        q = tuple(v / n for v in q)
        r = quat_mul(quat_conj(q), q)
        self.assertAlmostEqual(r[0], 1.0, places=6)
        self.assertAlmostEqual(r[1], 0.0, places=6)
        self.assertAlmostEqual(r[2], 0.0, places=6)
        self.assertAlmostEqual(r[3], 0.0, places=6)


class WireFormatTests(unittest.TestCase):
    def test_opentrack_packet_roundtrip(self):
        pose = Pose(yaw=12.5, pitch=-3.25, roll=4.75)
        raw = pose.packet()
        self.assertEqual(len(raw), OPENTRACK_SIZE)
        self.assertEqual(OPENTRACK_SIZE, 48)
        values = struct.unpack("<6d", raw)
        self.assertEqual(values[:3], (0.0, 0.0, 0.0))
        parsed = parse_opentrack_packet(raw)
        self.assertAlmostEqual(parsed.yaw, 12.5)
        self.assertAlmostEqual(parsed.pitch, -3.25)
        self.assertAlmostEqual(parsed.roll, 4.75)

    def test_reject_bad_packets(self):
        with self.assertRaises(PoseError):
            parse_opentrack_packet(b"\x00" * 47)
        with self.assertRaises(PoseError):
            parse_opentrack_packet(struct.pack("<6d", 0, 0, 0, float("nan"), 0, 0))

    def test_parse_g2_line(self):
        line = (
            "Q 4260000000 1109.375 g -0.003 -0.001 -0.005 a -0.541 0.147 -0.830 "
            "q 0.783684 0.098404 -0.276054 0.547677 e -10.141 -32.715 72.879 t 30.29"
        )
        sample = parse_g2_line(line)
        self.assertEqual(sample.tick, 4260000000)
        self.assertAlmostEqual(sample.temperature or 0.0, 30.29)
        self.assertEqual(sample.gyro, (-0.003, -0.001, -0.005))
        self.assertEqual(sample.accel, (-0.541, 0.147, -0.830))
        with self.assertRaises(PoseError):
            parse_g2_line("Q 1 0.0 q 0 0 0 0")
        with self.assertRaises(PoseError):
            parse_g2_line("not a pose")


class ProcessorTests(unittest.TestCase):
    def test_g2_recenter_and_relative_rotation(self):
        proc = PoseProcessor(recenter=True)
        first = proc.process_g2((1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(first.yaw, 0.0, places=5)
        half = math.radians(30.0) / 2.0
        q30 = (math.cos(half), 0.0, 0.0, math.sin(half))
        out = proc.process_g2(q30)
        self.assertAlmostEqual(out.yaw, 30.0, places=4)
        self.assertAlmostEqual(out.pitch, 0.0, places=4)
        self.assertAlmostEqual(out.roll, 0.0, places=4)

    def test_recenter_signal_request(self):
        proc = PoseProcessor(recenter=True)
        proc.process_g2((1.0, 0.0, 0.0, 0.0))
        half = math.radians(45.0) / 2.0
        proc.process_g2((math.cos(half), 0.0, 0.0, math.sin(half)))
        proc.request_recenter()
        zero = proc.process_g2((math.cos(half), 0.0, 0.0, math.sin(half)))
        self.assertAlmostEqual(zero.yaw, 0.0, places=5)
        # A further 30 degrees beyond the new reference stays relative.
        h30 = math.radians(30.0) / 2.0
        q = quat_mul(
            (math.cos(half), 0.0, 0.0, math.sin(half)),
            (math.cos(h30), 0.0, 0.0, math.sin(h30)),
        )
        out = proc.process_g2(q)
        self.assertAlmostEqual(out.yaw, 30.0, places=4)

    def test_world_and_body_recenter_frames_on_tilted_reference(self):
        def from_ypr(yaw: float, pitch: float, roll: float):
            y, p, r = (math.radians(v) / 2.0 for v in (yaw, pitch, roll))
            cy, sy = math.cos(y), math.sin(y)
            cp, sp = math.cos(p), math.sin(p)
            cr, sr = math.cos(r), math.sin(r)
            return quat_mul(
                quat_mul((cy, 0.0, 0.0, sy), (cp, 0.0, sp, 0.0)),
                (cr, sr, 0.0, 0.0),
            )

        q_ref = from_ypr(174.8, -76.9, -88.7)
        q_cur = quat_mul(from_ypr(0.9, 0.0, 0.0), q_ref)

        world = PoseProcessor(recenter=True, recenter_frame="world")
        self.assertAlmostEqual(world.process_g2(q_ref).yaw, 0.0, places=5)
        out_world = world.process_g2(q_cur)
        self.assertAlmostEqual(out_world.yaw, 0.9, places=4)
        self.assertAlmostEqual(out_world.pitch, 0.0, places=4)
        self.assertAlmostEqual(out_world.roll, 0.0, places=4)

        body = PoseProcessor(recenter=True, recenter_frame="body")
        body.process_g2(q_ref)
        out_body = body.process_g2(q_cur)
        self.assertAlmostEqual(out_body.roll, 0.877, places=2)
        self.assertAlmostEqual(out_body.yaw, 0.0, places=1)
        default = PoseProcessor(recenter=True)
        self.assertEqual(default.recenter_frame, "body")
        default.process_g2(q_ref)
        out_default = default.process_g2(q_cur)
        self.assertAlmostEqual(out_default.roll, out_body.roll, places=5)
        with self.assertRaises(ValueError):
            PoseProcessor(recenter_frame="bogus")

    def test_euler_recenter_and_signs(self):
        proc = PoseProcessor(recenter=True, yaw_sign=-1, pitch_sign=1, roll_sign=1)
        start = proc.process_euler(100.0, 10.0, 5.0)
        self.assertAlmostEqual(start.yaw, 0.0)
        out = proc.process_euler(125.0, 12.0, 6.0)
        self.assertAlmostEqual(out.yaw, -25.0, places=5)
        self.assertAlmostEqual(out.pitch, 2.0, places=5)
        self.assertAlmostEqual(out.roll, 1.0, places=5)

    def test_euler_without_recenter(self):
        proc = PoseProcessor(recenter=False)
        out = proc.process_euler(10.0, 20.0, 30.0)
        self.assertEqual((out.yaw, out.pitch, out.roll), (10.0, 20.0, 30.0))


if __name__ == "__main__":
    unittest.main()
