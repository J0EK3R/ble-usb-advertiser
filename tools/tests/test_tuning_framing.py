"""Unit tests for the protocol 1.2 helpers of tools/bc2adv.py (statistics and tuning) against the golden
vectors of test/host/test_tuning.c and docs/protocol.md section 21. No hardware and no pyserial needed."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bc2adv  # noqa: E402


def H(text):
    """Hex string with optional spaces to bytes."""
    return bytes.fromhex(text.replace(" ", ""))


class TuningFramingTests(unittest.TestCase):
    def test_requests_match_golden_vectors(self):
        enc = bc2adv.encode
        F = bc2adv.Frame
        self.assertEqual(H("B2 03 20 17 00 3E 03"), enc(F(bc2adv.MSG_GET_STATS, 23, bc2adv.stats_payload())))
        self.assertEqual(H("B2 03 20 18 01 21 03"), enc(F(bc2adv.MSG_GET_STATS, 24, bc2adv.stats_payload(True))))
        self.assertEqual(H("B2 03 21 19 01 20 07"), enc(F(bc2adv.MSG_GET_TUNING, 25, bc2adv.tuning_payload("chan_map"))))
        self.assertEqual(H("B2 07 22 1A 01 06 00 00 00 7D E9"),
                         enc(F(bc2adv.MSG_SET_TUNING, 26, bc2adv.tuning_payload("chan_map", 6))))
        self.assertEqual(H("B2 07 22 1B 02 28 00 00 00 1B D7"),
                         enc(F(bc2adv.MSG_SET_TUNING, 27, bc2adv.tuning_payload("interval_spread", 40))))

    def test_stats_response_decodes(self):
        decoder = bc2adv.Decoder()
        frames = decoder.feed(H("B2 2A A2 17 C0 D4 01 00 88 13 00 00 02 00 00 00 03 00 00 00 C0 12 00 00 01 00 00 00 "
                                "62 02 00 00 BA 04 00 00 80 AD 2C 00 00 00 00 00 B8 25"))
        self.assertEqual(1, len(frames))
        stats = bc2adv.parse_stats(frames[0].payload)
        self.assertEqual(120000, stats["uptime_ms"])
        self.assertEqual(4800, stats["set_updates"])
        self.assertEqual(2928000, stats["update_us_total"])

    def test_tuning_ack_decodes(self):
        decoder = bc2adv.Decoder()
        frame = decoder.feed(H("B2 09 80 1A 22 00 01 06 00 00 00 90 54"))[0]
        self.assertEqual((1, 6), bc2adv.parse_tuning(frame.payload[2:]))

    def test_short_stats_are_rejected(self):
        with self.assertRaises(ValueError):
            bc2adv.parse_stats(b"\x00" * 10)


if __name__ == "__main__":
    unittest.main()
