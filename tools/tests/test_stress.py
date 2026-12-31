"""Unit tests for `bc2adv stress` (StressRunner): the logic runs against a fake device with a fake clock, so a
30 minute soak takes a fraction of a second and needs neither hardware nor pyserial."""
import csv
import io
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bc2adv  # noqa: E402


class FakeClock:
    """Monotonic clock that only moves when the runner sleeps."""

    def __init__(self):
        self.now = 1000.0

    def clock(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(seconds, 0.001)


class FakeDevice:
    """Answers the requests of the stress test; counts what it received. `fail_after` makes ble_errors rise."""

    def __init__(self, clock, fail_after=None, mbuf_min=24, lane_resets=0, reboot_at=None, ctrl_resets_per_min=0):
        self.clk = clock
        self.fail_after = fail_after
        self.mbuf_min = mbuf_min
        self.lane_resets = lane_resets
        self.reboot_at = reboot_at            # seconds after which the uptime counter starts again from 0
        self.ctrl_resets_per_min = ctrl_resets_per_min   # controller resets the fake adapter performs (DIAG_RSP ctrl_resets)
        self.running = set()
        self.sent = {}
        self.t_start = clock.now

    def command(self, type_, payload=b"", timeout=0.1, retries=2):
        self.sent[type_] = self.sent.get(type_, 0) + 1
        if type_ == bc2adv.MSG_SET_START:
            if payload[0] in self.running:
                raise bc2adv.DeviceError("ALREADY_RUNNING", status=6)
            self.running.add(payload[0])
        elif type_ == bc2adv.MSG_SET_STOP:
            if payload[0] not in self.running:
                raise bc2adv.DeviceError("SET_NOT_FOUND", status=7)
            self.running.discard(payload[0])
        elif type_ == bc2adv.MSG_STOP_ALL:
            self.running.clear()
        return b"", 0.0

    def request(self, type_, payload=b"", timeout=0.1, retries=0):
        self.sent[type_] = self.sent.get(type_, 0) + 1
        if type_ == bc2adv.MSG_GET_STATS:
            errors = 1 if self.fail_after is not None and self.clk.now - self.t_start >= self.fail_after else 0
            elapsed_ms = int((self.clk.now - self.t_start) * 1000)
            if self.reboot_at is not None and elapsed_ms >= self.reboot_at * 1000:
                elapsed_ms -= int(self.reboot_at * 1000)
            values = [elapsed_ms, 0, 0, 0, 0, errors, 0, 0, 0, 0, 10, 9, 0, 0, 0]
            return bc2adv.Frame(bc2adv.MSG_STATS_RSP, 1, struct.pack("<15I", *values)), 0.0
        if type_ == bc2adv.MSG_GET_DIAG:
            payload = bytearray(60)
            payload[0:4] = struct.pack("<BBH", 5 if self.fail_after is not None else 0, 2, 0x203)   # last failure
            payload[4:9] = struct.pack("<BHH", 5, 0x203, 3) if self.fail_after is not None else bytes(5)
            payload[23] = self.mbuf_min
            struct.pack_into("<H", payload, 27, self.lane_resets)
            minutes = (self.clk.now - self.t_start) / 60.0
            struct.pack_into("<H", payload, 50, int(minutes * self.ctrl_resets_per_min) * 4)   # transient
            struct.pack_into("<H", payload, 52, int(minutes * self.ctrl_resets_per_min))       # ctrl_resets
            return bc2adv.Frame(bc2adv.MSG_DIAG_RSP, 1, bytes(payload)), 0.0
        return bc2adv.Frame(bc2adv.MSG_PONG, 1, bytes(9)), 0.0


CAPS = {"max_sets": 5, "max_virtual_sets": 16, "shaper_flags": 3, "keepalive_ms": 1000}


def run(minutes, continue_on_error=False, max_ctrl_resets=None, **device_kwargs):
    clk = FakeClock()
    dev = FakeDevice(clk, **device_kwargs)
    out = io.StringIO()
    runner = bc2adv.StressRunner(dev, CAPS, seed=1, log=csv.writer(out), clock=clk.clock, sleep=clk.sleep,
                                 continue_on_error=continue_on_error, max_ctrl_resets=max_ctrl_resets)
    ok = runner.run(minutes * 60.0)
    return ok, runner, dev, out.getvalue()


class StressRunnerTests(unittest.TestCase):
    def test_thirty_minutes_pass_on_a_clean_device(self):
        ok, runner, dev, log = run(30)
        self.assertTrue(ok, runner.failure)
        self.assertIsNone(runner.failure)
        self.assertGreater(runner.cycles, 20)
        self.assertGreater(dev.sent[bc2adv.MSG_SET_UPDATE], 1000)
        self.assertGreater(dev.sent[bc2adv.MSG_STOP_ALL], 5)
        self.assertEqual(set(), dev.running)                      # everything stopped at the end
        rows = log.strip().splitlines()
        self.assertGreater(len(rows), 300)                         # a sample every 5 s
        self.assertIn("PASS", runner.summary())

    def test_set_counts_stay_in_range_and_cover_the_direct_border(self):
        clk = FakeClock()
        runner = bc2adv.StressRunner(FakeDevice(clk), CAPS, seed=7, clock=clk.clock, sleep=clk.sleep)
        counts = {runner.pick_count() for _ in range(500)}
        self.assertTrue(counts & {1, 2, 3, 4, 5})                  # forces direct <-> shaped switches
        self.assertTrue({6, 8, 12, 16} <= counts)
        self.assertLessEqual(max(counts), 16)

    def test_first_ble_error_fails_with_the_failing_call(self):
        ok, runner, dev, log = run(30, fail_after=120)
        self.assertFalse(ok)
        self.assertIn("ble_errors +1 (total 1)", runner.failure)
        self.assertIn("start rc=515 lane=2", runner.failure)
        self.assertLess(runner.clock() - runner.t0, 140)           # stopped at the first sample after the error
        self.assertIn("FAIL", runner.summary())

    def test_continue_mode_runs_to_the_end_and_reports_one_error_once(self):
        ok, runner, _, _ = run(5, continue_on_error=True, fail_after=60)
        self.assertFalse(ok)                                       # the verdict is still FAIL
        self.assertGreaterEqual(runner.clock() - runner.t0, 300)   # ... but the run was not cut short
        self.assertEqual(1, len([p for p in runner.problems if p.startswith("ble_errors")]))

    def test_command_error_in_continue_mode_is_collected(self):
        clk = FakeClock()
        dev = FakeDevice(clk)
        original = dev.command

        def failing(type_, payload=b"", timeout=0.1, retries=2):
            if type_ == bc2adv.MSG_SET_UPDATE and dev.sent.get(type_, 0) == 3:
                dev.sent[type_] += 1
                raise bc2adv.DeviceError("BLE_ERROR (0x11): 0702", status=9, extra=bytes([7, 2]))
            return original(type_, payload, timeout, retries)

        dev.command = failing
        runner = bc2adv.StressRunner(dev, CAPS, seed=1, clock=clk.clock, sleep=clk.sleep, continue_on_error=True)
        ok = runner.run(120)
        self.assertFalse(ok)
        self.assertTrue(any("BLE_ERROR rc=0x0207" in p for p in runner.problems), runner.problems)
        self.assertGreaterEqual(runner.clock() - runner.t0, 120)

    def test_dropped_set_is_collected_and_forgotten_in_continue_mode(self):
        clk = FakeClock()
        dev = FakeDevice(clk)
        original = dev.command
        state = {"hit": False}

        def dropping(type_, payload=b"", timeout=0.1, retries=2):
            if type_ == bc2adv.MSG_SET_UPDATE and not state["hit"] and dev.sent.get(type_, 0) >= 2:
                state["hit"] = True
                raise bc2adv.DeviceError("SET_NOT_FOUND (0x11): ", status=7)
            return original(type_, payload, timeout, retries)

        dev.command = dropping
        runner = bc2adv.StressRunner(dev, CAPS, seed=1, clock=clk.clock, sleep=clk.sleep, continue_on_error=True)
        self.assertFalse(runner.run(60))
        self.assertTrue(any("SET_NOT_FOUND" in p for p in runner.problems), runner.problems)

    def test_reboot_is_detected_by_the_uptime_dropping(self):
        ok, runner, _, _ = run(5, continue_on_error=True, reboot_at=100)
        self.assertFalse(ok)
        self.assertTrue(any("rebooted" in p for p in runner.problems), runner.problems)

    def test_low_mbuf_pool_fails(self):
        ok, runner, _, _ = run(5, mbuf_min=3)
        self.assertFalse(ok)
        self.assertIn("mbuf", runner.failure)

    def test_circuit_breaker_fires_fails(self):
        ok, runner, _, _ = run(5, lane_resets=1)
        self.assertFalse(ok)
        self.assertIn("circuit breaker", runner.failure)

    def test_summary_shows_controller_resets_and_transient_retries(self):
        ok, runner, _, _ = run(10, ctrl_resets_per_min=1)
        self.assertTrue(ok, runner.problems)                       # without a limit resets are only reported
        self.assertIn("ctrl_resets 10, transient 40", runner.summary())

    def test_controller_resets_above_the_limit_fail_the_run(self):
        ok, runner, _, _ = run(10, max_ctrl_resets=3, ctrl_resets_per_min=1)
        self.assertFalse(ok)
        self.assertIn("ctrl_resets 4 is above the limit 3", runner.failure)
        self.assertLess(runner.clock() - runner.t0, 280)           # stopped at the first sample over the limit

    def test_controller_resets_within_the_limit_pass(self):
        ok, runner, _, _ = run(10, max_ctrl_resets=10, ctrl_resets_per_min=1)
        self.assertTrue(ok, runner.problems)

    def test_limit_in_continue_mode_reports_each_further_growth_once(self):
        ok, runner, _, _ = run(10, continue_on_error=True, max_ctrl_resets=5, ctrl_resets_per_min=1)
        self.assertFalse(ok)
        self.assertEqual(5, len([p for p in runner.problems if p.startswith("ctrl_resets")]))   # 6, 7, 8, 9 and 10 (final sample)

    def test_csv_header_matches_the_row(self):
        _, _, _, log = run(1)
        first = next(csv.reader(io.StringIO(log)))
        self.assertEqual(len(bc2adv.STRESS_CSV_HEADER), len(first))
        self.assertIn("boot_count", bc2adv.STRESS_CSV_HEADER)

    def test_argument_parser(self):
        args = bc2adv.build_parser().parse_args(["stress", "--minutes", "2", "--seed", "5", "--min-sets", "8"])
        self.assertEqual((2.0, 5, 8, 16, None), (args.minutes, args.seed, args.min_sets, args.max_sets, args.log))
        self.assertIs(bc2adv.cmd_stress, args.func)
        self.assertIsNone(args.max_ctrl_resets)
        limited = bc2adv.build_parser().parse_args(["stress", "--max-ctrl-resets", "12"])
        self.assertEqual(12, limited.max_ctrl_resets)


if __name__ == "__main__":
    unittest.main()
