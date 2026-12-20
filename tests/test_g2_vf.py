import unittest

from odji_vr_shim import g2_vf


class G2VirtualFlightProtocolTests(unittest.TestCase):
    def test_self_test_vectors(self):
        g2_vf.self_test()

    def test_handshake_flow(self):
        hs = g2_vf.Handshake(0.0)
        out = hs.poll(0.0)
        self.assertEqual(len(out), 1)
        hb = g2_vf.parse_v1(out[0])
        self.assertIsNotNone(hb)
        assert hb is not None
        self.assertEqual(hb.cmd, g2_vf.HEARTBEAT)
        hs.on_frame(
            g2_vf.DumlFrame(hb.receiver, hb.sender, hb.seq, True, 0, hb.cmd_set, hb.cmd_id, b"\x00")
        )
        out = hs.poll(0.1)
        cmds = {g2_vf.parse_v1(p).cmd for p in out}  # type: ignore[union-attr]
        self.assertIn(g2_vf.IDENTITY, cmds)
        self.assertIn(g2_vf.SIM_MODE, cmds)

    def test_stream_resync_and_crc(self):
        frame = g2_vf.encode_v1(g2_vf.PC_ADDR, g2_vf.GOGGLES_CTRL, 7, g2_vf.SIM_MODE, g2_vf.SIM_MODE_PAYLOAD)
        corrupted = bytearray(frame)
        corrupted[-1] ^= 0xFF
        buf = bytearray(b"\x00noise" + frame + corrupted + frame)
        frames = list(g2_vf.iter_v1(buf))
        self.assertEqual([f.seq for f in frames], [7, 7])
        self.assertEqual(len(buf), 0)


if __name__ == "__main__":
    unittest.main()
