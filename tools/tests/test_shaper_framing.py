"""Unit tests for the protocol 1.3 helpers of tools/bc2adv.py (virtual sets, shaper tuning keys, extended
HELLO_RSP / STATS_RSP) against the golden vectors of test/host/test_tuning.c and docs/protocol.md section 26.
No hardware and no pyserial needed."""
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bc2adv  # noqa: E402


def H(text):
    """Hex string with optional spaces to bytes."""
    return bytes.fromhex(text.replace(" ", ""))


GV_HELLO = H("B2 06 01 1C 01 03 E8 03 A6 1C")
GV_HELLO_RSP = H("B2 25 81 1C 42 43 32 41 44 56 00 01 03 00 04 02 05 18 1B 20 00 00 40 E8 03 24 0A BC 11 22 33 "
                 "07 04 38 1F 04 03 10 05 EE 44")
GV_STATS_RSP = H("B2 3E A2 22 C0 D4 01 00 88 13 00 00 02 00 00 00 03 00 00 00 C0 12 00 00 01 00 00 00 62 02 00 00 "
                 "BA 04 00 00 80 AD 2C 00 00 00 00 00 C0 12 00 00 B6 12 00 00 03 00 00 00 A0 00 00 00 00 00 00 00 "
                 "62 02")


class ShaperFramingTests(unittest.TestCase):
    def test_protocol_minor(self):
        self.assertEqual((1, 3), (bc2adv.PROTO_MAJOR, bc2adv.PROTO_MINOR))

    def test_requests_match_golden_vectors(self):
        enc = bc2adv.encode
        F = bc2adv.Frame
        self.assertEqual(GV_HELLO, enc(F(bc2adv.MSG_HELLO, 28, bc2adv.hello_payload(1000))))
        self.assertEqual(H("B2 07 22 1D 04 02 00 00 00 9A C8"),
                         enc(F(bc2adv.MSG_SET_TUNING, 29, bc2adv.tuning_payload("shaper_mode", 2))))
        self.assertEqual(H("B2 07 22 1E 06 05 00 00 00 D4 13"),
                         enc(F(bc2adv.MSG_SET_TUNING, 30, bc2adv.tuning_payload("min_sends", 5))))
        self.assertEqual(H("B2 03 21 1F 08 AF 3C"),
                         enc(F(bc2adv.MSG_GET_TUNING, 31, bc2adv.tuning_payload("shaper_state"))))
        self.assertEqual(H("B2 12 10 20 07 01 20 00 7F F0 FF 08 01 02 03 04 05 06 07 08 4E 2D"),
                         enc(F(bc2adv.MSG_SET_START, 32, bc2adv.set_start_payload(7, 0xFFF0, bytes(range(1, 9))))))
        self.assertEqual(H("B2 03 12 21 07 2F 77"), enc(F(bc2adv.MSG_SET_STOP, 33, bytes([7]))))

    def test_tuning_keys(self):
        self.assertEqual({"shaper_mode": 4, "slot_events": 5, "min_sends": 6, "max_age_ms": 7, "shaper_state": 8},
                         {k: v for k, v in bc2adv.TUNE_KEYS.items() if v >= 4})

    def test_hello_rsp_extended(self):
        caps = bc2adv.parse_hello_rsp(bc2adv.Decoder().feed(GV_HELLO_RSP, 0)[0].payload)
        self.assertEqual("1.3", caps["proto"])
        self.assertEqual("0.4.2", caps["fw"])
        self.assertEqual((5, 3, 16, 5), (caps["max_sets"], caps["shaper_flags"], caps["max_virtual_sets"],
                                         caps["physical_sets"]))

    def test_hello_rsp_of_old_firmware_has_no_shaper(self):
        payload = bc2adv.Decoder().feed(GV_HELLO_RSP, 0)[0].payload[:32]     # a 1.2 firmware sends 32 bytes
        caps = bc2adv.parse_hello_rsp(payload)
        self.assertEqual((0, 0, 0), (caps["shaper_flags"], caps["max_virtual_sets"], caps["physical_sets"]))

    def test_stats_extended(self):
        stats = bc2adv.parse_stats(bc2adv.Decoder().feed(GV_STATS_RSP, 0)[0].payload)
        self.assertEqual(4800, stats["set_updates"])
        self.assertEqual((4800, 4790, 3, 160, 0), tuple(stats[k] for k in bc2adv.SHAPER_STATS_FIELDS))

    def test_stats_of_old_firmware_have_no_shaper_counters(self):
        payload = bc2adv.Decoder().feed(GV_STATS_RSP, 0)[0].payload[:40]
        self.assertNotIn("shaper_slots", bc2adv.parse_stats(payload))

    def test_stats_frame_is_the_maximum_frame(self):
        self.assertEqual(66, len(GV_STATS_RSP))                   # SOF + LEN + 62 + CRC(2)
        payload = struct.pack("<15I", *range(15))
        self.assertEqual(60, len(payload))
        self.assertEqual(14, bc2adv.parse_stats(payload)["shaper_stop_late"])


if __name__ == "__main__":
    unittest.main()
