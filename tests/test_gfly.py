import math
import struct
import unittest

from odji_vr_shim import gfly


def build_record(rtype: int, tick: int, payload: bytes) -> bytes:
    key = tick & 0xFF
    raw = bytes(b ^ key for b in payload)
    body = struct.pack("<HI", rtype, tick) + raw
    total = len(body) + 6
    hdr = bytes([0x55, total & 0xFF, ((total >> 8) & 0x03) | 0x04])
    hdr += bytes([gfly.crc8(hdr)])
    frame = hdr + body
    return frame + struct.pack("<H", gfly.crc16(frame))


class GflyTests(unittest.TestCase):
    def test_fast_and_slow_records(self):
        gyro = (0.1, -0.2, 0.3)
        accel = (0.0, 0.0, -1.0)
        fast_payload = struct.pack("<9f", *gyro, *accel, -0.08, -0.08, -0.08)
        fast_payload += struct.pack("<f", 24.5)
        fast_payload += struct.pack("<4H", 1, 2, 3, 4) + b"\x00" * 6
        # quaternion for 90 degrees about Z: (w,x,y,z)
        fast_payload += struct.pack("<4f", math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
        fast_payload += struct.pack("<4f", 90.0, 0.0, 0.0, 12.0)  # yaw,pitch,roll,extra
        fast_payload += b"\x00\x01"
        self.assertEqual(len(fast_payload), 88)
        slow_payload = struct.pack("<7f", *gyro, *accel, 24.25) + b"\x00" * 8
        self.assertEqual(len(slow_payload), 36)
        blob = b"\x00" * 16
        blob += build_record(gfly.TYPE_FAST_IMU, 3840000, fast_payload)
        blob += b"\x00" * 256  # flush padding
        blob += build_record(gfly.TYPE_SLOW_IMU, 3841920, slow_payload)
        blob += build_record(gfly.TYPE_TEXT, 3843840, b"{task_a}INFO:test\r\n\x00")
        recs = list(gfly.iter_records(blob))
        self.assertEqual([r.type for r in recs], [gfly.TYPE_FAST_IMU, gfly.TYPE_SLOW_IMU, gfly.TYPE_TEXT])
        fast = gfly.FastImu.from_record(recs[0])
        self.assertAlmostEqual(fast.temperature, 24.5)
        for got, want in zip(fast.quaternion, (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))):
            self.assertAlmostEqual(got, want, places=6)
        self.assertAlmostEqual(fast.norm(), 1.0, places=6)
        roll, pitch, yaw = gfly.quaternion_to_euler(*fast.quaternion)
        self.assertAlmostEqual(roll, 0.0, places=5)
        self.assertAlmostEqual(pitch, 0.0, places=5)
        self.assertAlmostEqual(yaw, 90.0, places=4)
        self.assertEqual((fast.yaw, fast.pitch, fast.roll), (90.0, 0.0, 0.0))
        slow = gfly.SlowImu.from_record(recs[1])
        for got, want in zip(slow.gyro, gyro):
            self.assertAlmostEqual(got, want, places=6)
        for got, want in zip(slow.accel, accel):
            self.assertAlmostEqual(got, want, places=6)
        self.assertAlmostEqual(slow.temperature, 24.25)
        self.assertEqual(recs[2].payload, b"{task_a}INFO:test\r\n\x00")
        s = gfly.summarize(blob)
        self.assertEqual(s["records"], 3)
        self.assertAlmostEqual(s["span_seconds"], 3840 / gfly.TICK_HZ, places=9)

    def test_bad_crc_skipped(self):
        payload = struct.pack("<9f", *([0.0] * 6), -0.08, -0.08, -0.08) + b"\x00" * 52
        good = build_record(gfly.TYPE_FAST_IMU, 3840000, payload)
        bad = bytearray(good)
        bad[-1] ^= 0xFF
        recs = list(gfly.iter_records(bytes(bad) + good))
        self.assertEqual(len(recs), 1)
        self.assertEqual(recs[0].type, gfly.TYPE_FAST_IMU)


if __name__ == "__main__":
    unittest.main()
