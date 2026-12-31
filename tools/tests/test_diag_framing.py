"""Unit tests for the GET_DIAG / DIAG_RSP helpers of tools/bc2adv.py (firmware 0.4.2, docs/protocol.md section 27).
The payload is the golden vector of test_encode_diag() in test/host/test_codec.c. No hardware needed."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bc2adv  # noqa: E402

# Same bytes as `expect` of test_encode_diag() in test/host/test_codec.c
GV_DIAG_PAYLOAD = bytes([
    5, 3, 0x03, 0x02,
    5, 0x03, 0x02, 0x2C, 0x01,
    7, 0x04, 0x00, 0x02, 0x00,
    0, 0, 0, 0, 0,
    5, 0, 6, 0, 17, 1, 0, 2, 9, 0,
    11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255,
    2, 1,
    3, 0x02, 0x01, 4, 0,
    7, 0, 0x01, 0x02, 0x02, 0x03, 0x04, 0x00])


class DiagTests(unittest.TestCase):
    def test_message_types(self):
        self.assertEqual((0x23, 0xA3), (bc2adv.MSG_GET_DIAG, bc2adv.MSG_DIAG_RSP))
        self.assertEqual(60, len(GV_DIAG_PAYLOAD))

    def test_parse_golden_vector(self):
        d = bc2adv.parse_diag(GV_DIAG_PAYLOAD)
        self.assertEqual(("start", 3, 0x0203), (d["last_op"], d["last_lane"], d["last_rc"]))
        self.assertEqual([("start", 0x0203, 300), ("remove", 4, 2)], d["top"])
        self.assertEqual((5, 6, 17, 1, 2, 9), (d["stale_events"], d["heals"], d["mbuf_free_min"],
                                               d["mbuf_alloc_fail"], d["connections"], d["lane_resets"]))
        self.assertEqual(16, len(d["lane_fail"]))
        self.assertEqual((11, 255), (d["lane_fail"][0], d["lane_fail"][15]))
        self.assertEqual((2, 1), (d["breaker_resets"], d["breaker_suspended"]))
        self.assertEqual((3, 258, 4, 7, 0x0201, 0x040302),
                         (d["reset_reason"], d["boot_count"], d["transient"], d["ctrl_resets"], d["heap_free_kb"], d["heap_min"]))

    def test_47_byte_payload_of_firmware_0_4_1_has_no_platform_part(self):
        d = bc2adv.parse_diag(GV_DIAG_PAYLOAD[:47])
        self.assertEqual((2, 1, 0, 0), (d["breaker_resets"], d["breaker_suspended"], d["boot_count"], d["heap_min"]))

    def test_45_byte_payload_of_an_older_build_is_accepted(self):
        d = bc2adv.parse_diag(GV_DIAG_PAYLOAD[:45])
        self.assertEqual((0, 0), (d["breaker_resets"], d["breaker_suspended"]))

    def test_too_short(self):
        with self.assertRaises(ValueError):
            bc2adv.parse_diag(GV_DIAG_PAYLOAD[:44])

    def test_format_mentions_the_failure(self):
        text = bc2adv.format_diag(bc2adv.parse_diag(GV_DIAG_PAYLOAD))
        self.assertIn("start rc=515 lane=3", text)
        self.assertIn("lane_resets", text)
        self.assertIn("reset_reason      3 (software)", text)


if __name__ == "__main__":
    unittest.main()
