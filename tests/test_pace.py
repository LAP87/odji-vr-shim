import unittest

from odji_vr_shim.pace import G2TickPacer


class G2TickPacerTests(unittest.TestCase):
    def test_initial_and_regular_schedule(self):
        pacer = G2TickPacer(jitter_s=0.060)
        self.assertAlmostEqual(pacer.schedule(1000, 10.0), 0.060, places=6)
        # 19,200 ticks = 5 ms at 3.84 MHz. Arrived 1 ms after the first.
        self.assertAlmostEqual(pacer.schedule(20200, 10.001), 0.064, places=6)
        # Arrived early relative to the scheduled time -> still waits until due.
        self.assertAlmostEqual(pacer.schedule(39400, 10.050), 0.020, places=6)
        # A late sample is emitted immediately rather than sleeping negatively.
        self.assertAlmostEqual(pacer.schedule(58600, 10.200), 0.0, places=6)

    def test_32bit_tick_wrap_is_continuous(self):
        pacer = G2TickPacer(jitter_s=0.010)
        self.assertAlmostEqual(pacer.schedule(0xFFFFF000, 1.0), 0.010, places=6)
        # 0xFFFFF000 -> 0x00000100 is 0x1100 = 4352 ticks = 1.1333 ms.
        delay = pacer.schedule(0x00000100, 1.001)
        expected = 1.0 + 0.010 + (0x1100 / 3_840_000.0) - 1.001
        self.assertAlmostEqual(delay, expected, places=6)

    def test_large_or_backward_jump_resyncs(self):
        pacer = G2TickPacer(jitter_s=0.025)
        pacer.schedule(0, 0.0)
        self.assertAlmostEqual(pacer.schedule(19200, 0.001), 0.029, places=6)
        # >0.5 s forward jump resyncs to a fresh anchor.
        self.assertAlmostEqual(pacer.schedule(19200 + 3_840_000, 1.0), 0.025, places=6)
        # Backward tick also resyncs.
        self.assertAlmostEqual(pacer.schedule(19200, 1.1), 0.025, places=6)

    def test_validation(self):
        with self.assertRaises(ValueError):
            G2TickPacer(tick_rate=0)
        with self.assertRaises(ValueError):
            G2TickPacer(jitter_s=-0.001)

    def test_cli_options(self):
        from odji_vr_shim.cli import build_parser

        args = build_parser().parse_args(["g2", "--tick-paced", "--jitter-ms", "80"])
        self.assertTrue(args.tick_paced)
        self.assertEqual(args.jitter_ms, 80.0)
        self.assertFalse(build_parser().parse_args(["g2"]).tick_paced)


if __name__ == "__main__":
    unittest.main()
