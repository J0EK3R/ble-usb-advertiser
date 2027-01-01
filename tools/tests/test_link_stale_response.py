"""Regression test: a late answer of a timed-out request must not be taken for the answer of a later
request that reuses the same 8 bit SEQ after the wrap-around (tools/bc2adv.py Link.request()).
Uses a fake serial port, so neither pyserial nor hardware is needed."""
import os
import sys
import threading
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bc2adv  # noqa: E402


class SilentSerial:
    """Fake serial port that accepts writes and never answers."""

    def write(self, data):
        return len(data)

    def flush(self):
        pass


def make_link():
    """Build a Link without opening a port (bypasses __init__, which needs pyserial)."""
    link = bc2adv.Link.__new__(bc2adv.Link)
    link.verbose = False
    link.responses = {}
    link.cond = threading.Condition()
    link.write_lock = threading.Lock()
    link.seq = 0
    link.ser = SilentSerial()
    return link


class StaleResponseTests(unittest.TestCase):
    def test_stale_answer_is_not_matched_after_seq_wrap(self):
        link = make_link()
        # Request 1 times out; its (late) answer is stored by the reader afterwards.
        with self.assertRaises(bc2adv.DeviceError):
            link.request(bc2adv.MSG_GET_DIAG, timeout=0.01)
        late = bc2adv.Frame(bc2adv.MSG_ACK, 1, bytes([0x20, 0x00, 0x11]))
        link.responses[1] = late
        # 254 more requests use SEQ 2..255, the next one wraps around to SEQ 1 again.
        link.seq = 255
        with self.assertRaises(bc2adv.DeviceError):
            link.request(bc2adv.MSG_GET_DIAG, timeout=0.01)
        self.assertNotIn(1, link.responses)


if __name__ == "__main__":
    unittest.main()
