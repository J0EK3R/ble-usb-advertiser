"""Tests for `bc2adv ctrl-reset`: the command must keep the session alive during the pauses between resets
(regression: on hardware the second reset failed with NO_SESSION). Uses a fake link, no hardware or pyserial."""
import argparse
import os
import queue
import sys
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bc2adv  # noqa: E402

NO_SESSION = 5  # any non-OK status, the fake only needs to raise


class FakeLink:
    """Fake stick: the session ends when no frame arrived for `keepalive` seconds (like the firmware keep-alive)."""

    def __init__(self, keepalive=0.1):
        self.keepalive = keepalive
        self.last = time.monotonic()
        self.events = queue.Queue()
        self.resets = 0
        self.stop_all = 0

    def _touch(self):
        """Raise NO_SESSION if the session timed out, else refresh it."""
        now = time.monotonic()
        if now - self.last > self.keepalive:
            raise bc2adv.DeviceError("NO_SESSION", NO_SESSION)
        self.last = now

    def request(self, type_, payload=b"", **kw):
        self._touch()
        return None, None

    def command(self, type_, payload=b"", **kw):
        self._touch()
        if type_ == bc2adv.MSG_SET_TUNING and payload[0] == bc2adv.BENCH_CTRL_RESET_KEY:
            self.resets += 1
            self.events.put(bc2adv.Frame(bc2adv.MSG_EVT_SET_STOPPED, 0, bytes([0, 7])))
        if type_ == bc2adv.MSG_STOP_ALL:
            self.stop_all += 1
        if type_ == bc2adv.MSG_GET_TUNING:
            return bytes([8]) + (2).to_bytes(4, "little", signed=True), None
        return b"", None

    def close(self):
        pass


class CtrlResetTests(unittest.TestCase):
    def run_cmd(self, link, count, interval, sets=0):
        """Run cmd_ctrl_reset against `link` with a short keep-alive (40 ms => PING every 10 ms)."""
        caps = {"keepalive_ms": 40}
        args = argparse.Namespace(count=count, interval=interval, sets=sets)
        with mock.patch.object(bc2adv, "open_link", return_value=(link, caps)), \
                mock.patch.object(bc2adv, "read_diag", side_effect=lambda l: (l._touch(), {"ctrl_resets": l.resets})[1]), \
                mock.patch.object(bc2adv, "shaper_counters", side_effect=lambda l: (l._touch(), {"ble_errors": 0})[1]):
            bc2adv.cmd_ctrl_reset(args)

    def test_session_survives_pause_between_resets(self):
        link = FakeLink(keepalive=0.1)
        self.run_cmd(link, count=3, interval=0.3)       # pause 3x the session timeout
        self.assertEqual(link.resets, 3)

    def test_without_keepalive_the_second_reset_fails(self):
        """Proves the fake is strict: with the keep-alive thread disabled the old behaviour fails."""
        link = FakeLink(keepalive=0.1)
        with mock.patch.object(bc2adv, "keepalive_loop", lambda *a: None):
            with self.assertRaises(bc2adv.DeviceError):
                self.run_cmd(link, count=3, interval=0.3)
        self.assertEqual(link.resets, 1)

    def test_sets_are_started_stopped_and_events_printed(self):
        link = FakeLink()
        with mock.patch("builtins.print") as out:
            self.run_cmd(link, count=2, interval=0.0, sets=3)
        self.assertEqual(link.stop_all, 1)
        text = "\n".join(str(c.args[0]) for c in out.call_args_list)
        self.assertIn("2 EVT_SET_STOPPED events", text)
        self.assertIn("ctrl_resets: 0 -> 2", text)


if __name__ == "__main__":
    unittest.main()
