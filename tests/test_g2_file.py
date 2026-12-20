import unittest

from odji_vr_shim import g2_file


class G2BlackboxFileTests(unittest.TestCase):
    def test_exact_send_request_examples(self):
        list_path = "/blackbox/info/list.json"
        self.assertEqual(
            g2_file.build_file_request(list_path, seq=0x274D).hex(),
            "552704150a5d4d2740002a08182f626c61636b626f782f696e666f2f6c6973742e6a736f6e6d34",
        )
        self.assertEqual(
            g2_file.build_file_request(list_path, flags=4, seq=0x274D).hex(),
            "552a049c0a5d4d2740002a08182f626c61636b626f782f696e666f2f6c6973742e6a736f6e090104da54",
        )
        gfly_path = "/blackbox/gls_flyctrl/GFLY089.DAT"
        self.assertEqual(
            g2_file.build_file_request(gfly_path, seq=0x274D).hex(),
            "553004970a5d4d2740002a08212f626c61636b626f782f676c735f666c796374726c2f47464c593038392e444154c287",
        )
        self.assertEqual(
            g2_file.build_file_request(gfly_path, flags=4, seq=0x274D).hex(),
            "553304c20a5d4d2740002a08212f626c61636b626f782f676c735f666c796374726c2f47464c593038392e4441540901043cb5",
        )

    def test_request_roundtrip_and_validation(self):
        raw = g2_file.build_file_request("/blackbox/info/list.json", flags=0, seq=9)
        frame = g2_file.parse_v1(raw)
        self.assertIsNotNone(frame)
        assert frame is not None
        req = g2_file.parse_file_request(frame)
        self.assertEqual(req.path, "/blackbox/info/list.json")
        self.assertEqual(req.flags, 0)
        with self.assertRaises(ValueError):
            g2_file.build_file_request("relative/path")
        with self.assertRaises(ValueError):
            g2_file.build_file_request("/x", flags=256)
        from odji_vr_shim.g2_vf import encode_v1

        bad = encode_v1(
            g2_file.PC_FILE_ADDR, g2_file.BLACKBOX_ADDR, 1, g2_file.FILE_TRANS,
            b"\x08\x02/x\x09\x02\x00",
        )
        bad_frame = g2_file.parse_v1(bad)
        assert bad_frame is not None
        with self.assertRaises(ValueError):
            g2_file.parse_file_request(bad_frame)

    def test_stock_path_filter_model(self):
        self.assertTrue(g2_file.path_allowed("/blackbox/info/list.json", encrypted_flag=False))
        self.assertTrue(g2_file.path_allowed("/blackbox/flyctrl/FLY001.DAT", encrypted_flag=False))
        self.assertFalse(g2_file.path_allowed("/blackbox/gls_flyctrl/GFLY089.DAT", encrypted_flag=False))
        self.assertTrue(g2_file.path_allowed("/blackbox/gls_flyctrl/GFLY089.DAT", encrypted_flag=True))
        self.assertFalse(g2_file.path_allowed("/blackbox/upgrade/foo", encrypted_flag=True))
        self.assertFalse(g2_file.path_allowed("/blackbox/gls_flyctrl/../info/list.json", encrypted_flag=True))
        self.assertFalse(g2_file.path_allowed("/data/public/device_config.json", encrypted_flag=True))

    def test_export_classification_and_ack(self):
        self.assertEqual(g2_file.classify_export(b"LOGH" + b"\x00" * 8), "logh_encrypted")
        self.assertEqual(g2_file.classify_export(b"\x00" * 8 + b"DJI_LOG_V3;"), "gfly_plaintext")
        self.assertEqual(g2_file.classify_export(b'{"files":[]}'), "json_plaintext")
        self.assertEqual(g2_file.classify_export(b"\x55\x00"), "unknown")
        ack = g2_file.pc_ack_frame(3, g2_file.progress_ack(0x1000))
        frame = g2_file.parse_v1(ack)
        self.assertIsNotNone(frame)
        assert frame is not None
        self.assertTrue(frame.response)
        self.assertEqual(frame.ack, 0)
        self.assertEqual(frame.sender, g2_file.PC_FILE_ADDR)
        self.assertEqual(frame.receiver, g2_file.BLACKBOX_ADDR)
        self.assertEqual(frame.payload, b"\x00\x00\x10\x00\x00")


if __name__ == "__main__":
    unittest.main()
