"""Push limit: the stepper MCU stops a home by itself when the data goes late.

Offline contracts only. The firmware side (trsync_set_timeout, the host C
helper that extends it) is replaced by recorders; what is checked here is
which commands the plugin sends, on which queue, with which clocks.
"""
import sys
import types
import unittest
from unittest import mock

from harness import CommandError, ConfigError, FakeEndstop, batch, counts, make_homing, plugin
from test_session import FakeRail, info, start_session
import test_fast_stop as fast
import accel_homing_stop as stop

HIT = plugin.mcu.MCU_trsync.REASON_ENDSTOP_HIT
TIMEOUT = plugin.mcu.MCU_trsync.REASON_COMMS_TIMEOUT
FREQ = 1000000.0        # fake stepper MCU clock: one tick per microsecond


class Mcu:
    """A stepper MCU that records every command with its queue."""
    OFFSETS = {"extra": 2.0}    # s between the clock of a second MCU and the first one

    def __init__(self, name="mcu"):
        self.name, self.offset, self.sent, self.queues = name, self.OFFSETS.get(name, 0.0), [], []

    def alloc_command_queue(self):
        self.queues.append(object())
        return self.queues[-1]

    def print_time_to_clock(self, print_time):
        return int(round((print_time + self.offset) * FREQ))

    def lookup_command(self, fmt, cq=None):
        def send(args, minclock=0, reqclock=0):
            self.sent.append({"cmd": fmt.split()[0], "queue": cq, "args": list(args),
                              "reqclock": reqclock})
        return types.SimpleNamespace(send=send)

    def of(self, command):
        return [m for m in self.sent if m["cmd"] == command]


class Trsync:
    def __init__(self, mcu, oid):
        self.mcu, self.oid = mcu, oid
        self.queue = mcu.alloc_command_queue()
        self._trdispatch_mcu = ("tdm", mcu.name, oid)
        self._trsync_set_timeout_cmd = mcu.lookup_command(stop.SET_TIMEOUT_CMD, cq=self.queue)

    def get_mcu(self):
        return self.mcu

    def get_oid(self):
        return self.oid


class Dispatch:
    """TriggerDispatch.start as Klipper does it: start command, then its own timeout."""
    STOCK_TIMEOUT = 0.250

    def __init__(self, trsyncs, old_klipper=False, timeouts=1):
        self._trsyncs = trsyncs
        self.old_klipper, self.timeouts = old_klipper, timeouts
        self.started, self.stopped = [], 0
        self.result = HIT

    def get_steppers(self):
        return []

    def start(self, print_time):
        self.started.append(print_time)
        for trsync in self._trsyncs:
            clock = trsync.mcu.print_time_to_clock(print_time)
            expire = clock + int(self.STOCK_TIMEOUT * FREQ)
            trsync.mcu.sent.append({"cmd": "trsync_start", "queue": trsync.queue,
                                    "args": [trsync.oid], "reqclock": clock})
            for _ in range(self.timeouts):
                # Klipper before 2025-12 asked for this at the expire clock.
                trsync._trsync_set_timeout_cmd.send(
                    [trsync.oid, expire], reqclock=expire if self.old_klipper else clock)
        return "completion"

    def wait_end(self, end_time):
        pass

    def stop(self):
        self.stopped += 1
        return self.result


class Helper:
    """chelper.get_ffi()[1]: records trdispatch_mcu_setup calls."""
    def __init__(self):
        self.setups = []

    def trdispatch_mcu_setup(self, tdm, last_status, expire_clock, expire_ticks, min_extend):
        self.setups.append((tdm, last_status, expire_clock, expire_ticks, min_extend))


def make(limit=1.5, mcus=("mcu",), options=None, **dispatch):
    """Beacon owner with max_push and one endstop whose dispatch exposes the firmware handles."""
    opts = {"max_push": limit} if limit is not None else {}
    opts.update(options or {})
    obj = make_homing(connect=False, options=opts)
    endstop = obj.setup_pin("endstop", {"pin": "x", "invert": False, "pullup": False})
    boards = [Mcu(name) for name in mcus]
    endstop._mcu = boards[0]
    endstop._dispatch = Dispatch([Trsync(board, 7 + n) for n, board in enumerate(boards)],
                                 **dispatch)
    helper = Helper()
    chelper = types.SimpleNamespace(get_ffi=lambda: (None, helper))
    with mock.patch.dict(sys.modules, {"chelper": chelper}):
        obj.fake_printer.send_event("klippy:connect")
    obj.session_scale = obj.scale
    obj.full_scale_g = obj._full_scale_g(obj.scale)
    obj._notice = mock.Mock()
    return obj, endstop, boards, helper


def attempt_for(obj, endstop, arm_time=10.0, speed=100.0):
    attempt = plugin.Attempt(endstop, 1, arm_time, 0, arm_time + 50.0, 0, 0, 1, 0, 1000.0, 0.001)
    attempt.effective_speed = speed
    return attempt


class ConfigTest(unittest.TestCase):
    def test_off_by_default_and_needs_nothing_from_the_firmware(self):
        obj = make_homing()
        self.assertEqual(obj.max_push, {"x": 0.0, "y": 0.0})
        self.assertFalse(obj.push_limit.enabled("x"))
        self.assertEqual(obj.get_status(0.0)["push_limit"],
                         {"max_push": {"x": 0.0, "y": 0.0}, "homes": {"bounded": 0, "lapsed": 0},
                          "last_delivery": None})
        self.assertEqual(obj.push_limit.describe("x"), "off")

    def test_shared_value_and_axis_overrides(self):
        obj, endstop, boards, helper = make(limit=1.5, options={"y_max_push": 0})
        self.assertEqual(obj.max_push, {"x": 1.5, "y": 0.0})
        self.assertTrue(obj.push_limit.enabled("x"))
        self.assertFalse(obj.push_limit.enabled("y"))
        self.assertEqual(obj.push_limit.describe("x"), "1.5 mm")

    def test_values_outside_the_accepted_range_fail_at_start(self):
        for options in ({"max_push": 0.1}, {"x_max_push": 25}, {"y_max_push": float("inf")},
                        {"max_push": -1}):
            with self.subTest(options=options), self.assertRaises(ConfigError):
                make_homing(options=options)

    def test_missing_firmware_interface_is_reported_at_connect_not_mid_home(self):
        def connect(chelper=None, strip=None):
            obj = make_homing(connect=False, options={"max_push": 1.5})
            endstop = obj.setup_pin("endstop", {"pin": "x", "invert": False, "pullup": False})
            board = Mcu()
            endstop._mcu, endstop._dispatch = board, Dispatch([Trsync(board, 7)])
            if strip is not None:
                delattr(endstop._dispatch._trsyncs[0], strip)
            modules = {} if chelper is None else {"chelper": chelper}
            with mock.patch.dict(sys.modules, modules):
                obj.fake_printer.send_event("klippy:connect")

        helper = types.SimpleNamespace(get_ffi=lambda: (None, Helper()))
        connect(chelper=helper)                              # everything there: no error
        with self.assertRaisesRegex(ConfigError, "max_push cannot be used here: this Klipper"
                                                 " version has no trdispatch_mcu_setup"):
            connect(chelper=types.SimpleNamespace(get_ffi=lambda: (None, object())))
        for name in ("_trdispatch_mcu", "_trsync_set_timeout_cmd"):
            with self.subTest(missing=name), self.assertRaisesRegex(
                    ConfigError, "the X trsync has no dispatch handle or timeout command"):
                connect(chelper=helper, strip=name)

    def test_an_axis_without_a_limit_needs_no_firmware_interface(self):
        # The harness dispatch has no dispatch handle and there is no chelper.
        obj = make_homing(options={"max_push": 0, "y_max_push": 0})
        self.assertEqual(obj.push_limit.commands, {})

    def test_renewals_use_the_dedicated_stop_queue(self):
        obj, endstop, boards, helper = make()
        board, trsync = boards[0], endstop._dispatch._trsyncs[0]
        attempt = attempt_for(obj, endstop)
        attempt.lease_duration = 0.015
        obj.push_limit.start(endstop, attempt, 10.0)
        first = board.of("trsync_set_timeout")
        self.assertEqual(len(first), 1)
        self.assertIs(first[0]["queue"], trsync.queue)
        obj.push_limit.renew(attempt, 10.030)
        renewal = board.of("trsync_set_timeout")[-1]
        self.assertIs(renewal["queue"], obj.trigger_queues[board])
        self.assertIsNot(renewal["queue"], trsync.queue)
        # The stop command itself goes out on that same queue.
        endstop.trigger(HIT)
        self.assertIs(board.of("trsync_trigger")[-1]["queue"], renewal["queue"])


class LeaseTest(unittest.TestCase):
    def start(self, mcus=("mcu",), duration=0.015, arm_time=10.0, **dispatch):
        obj, endstop, boards, helper = make(mcus=mcus, **dispatch)
        attempt = attempt_for(obj, endstop, arm_time)
        attempt.lease_duration = duration
        self.completion = obj.push_limit.start(endstop, attempt, arm_time)
        return obj, endstop, boards, helper, attempt

    def test_first_lease_replaces_klippers_own_timeout_with_the_lead_of_its_start(self):
        for old_klipper in (False, True):
            with self.subTest(old_klipper=old_klipper):
                obj, endstop, boards, helper, attempt = self.start(old_klipper=old_klipper)
                board, trsync = boards[0], endstop._dispatch._trsyncs[0]
                first_clock = int(round((10.0 + 0.015 + stop.FIRST_LEASE_GRACE) * FREQ))
                self.assertEqual(self.completion, "completion")
                self.assertEqual(endstop._dispatch.started, [10.0])
                # One timeout only, the lease, requested for the start of the move
                # whatever clock Klipper asked for; its 250 ms never reach the MCU.
                self.assertEqual([m["cmd"] for m in board.sent],
                                 ["trsync_start", "trsync_set_timeout"])
                self.assertEqual(board.of("trsync_set_timeout"),
                                 [{"cmd": "trsync_set_timeout", "queue": trsync.queue,
                                   "args": [7, first_clock], "reqclock": 10000000}])
                self.assertAlmostEqual(attempt.lease.expiry, 10.035)
                self.assertEqual(attempt.lease.limit_mm, 1.5)

    def test_klippers_c_helper_can_never_extend_the_timeout(self):
        obj, endstop, boards, helper, attempt = self.start()
        trsync = endstop._dispatch._trsyncs[0]
        self.assertEqual(helper.setups, [(trsync._trdispatch_mcu, 10000000, 0, 0, stop.NO_EXTENSION)])
        tdm, last_status, expire_clock, expire_ticks, min_extend = helper.setups[0]
        for status_clock in (10000001, 10035000, 2 ** 40, 2 ** 61):
            expire = status_clock + expire_ticks
            # Klipper since 2026-11.
            self.assertFalse(expire >= expire_clock + min_extend)
            # Before: the signed difference is compared as unsigned 64 bit.
            self.assertFalse(((expire - expire_clock) % 2 ** 64) >= min_extend)

    def test_klippers_own_command_is_back_after_the_start(self):
        obj, endstop, boards, helper = make()
        trsync = endstop._dispatch._trsyncs[0]
        own = trsync._trsync_set_timeout_cmd
        attempt = attempt_for(obj, endstop)
        attempt.lease_duration = 0.015
        obj.push_limit.start(endstop, attempt, 10.0)
        self.assertIs(trsync._trsync_set_timeout_cmd, own)
        endstop._dispatch.start = mock.Mock(side_effect=CommandError("serial lost"))
        with self.assertRaisesRegex(CommandError, "serial lost"):
            obj.push_limit.start(endstop, attempt_for(obj, endstop), 11.0)
        self.assertIs(trsync._trsync_set_timeout_cmd, own)

    def test_start_that_sets_the_timeout_another_way_stops_before_any_motion(self):
        for timeouts in (0, 2):
            with self.subTest(timeouts=timeouts):
                obj, endstop, boards, helper = make(timeouts=timeouts)
                obj.homing_active = True
                attempt = attempt_for(obj, endstop)
                attempt.lease_duration = 0.015
                with self.assertRaisesRegex(CommandError, "max_push cannot be used with this Klipper"
                                                          " version.*No motion requested"):
                    obj.push_limit.start(endstop, attempt, 10.0)
                self.assertEqual(endstop._dispatch.stopped, 1)
                self.assertIsNone(attempt.lease)
                self.assertEqual(helper.setups, [])
                self.assertFalse(obj.homing_active)
                obj.push_limit.renew(attempt, 10.5)
                self.assertEqual(len(boards[0].of("trsync_set_timeout")), timeouts)

    def test_trsync_without_its_timeout_command_fails_before_the_dispatch_starts(self):
        obj, endstop, boards, helper = make()
        endstop._dispatch._trsyncs[0]._trsync_set_timeout_cmd = None
        attempt = attempt_for(obj, endstop)
        attempt.lease_duration = 0.015
        with self.assertRaisesRegex(CommandError, "its trsync has no timeout command"):
            obj.push_limit.start(endstop, attempt, 10.0)
        self.assertEqual((endstop._dispatch.started, endstop._dispatch.stopped), ([], 0))

    def test_no_lease_without_a_checked_duration_starts_klippers_dispatch_unchanged(self):
        obj, endstop, boards, helper = make()
        attempt = attempt_for(obj, endstop)
        self.assertEqual(obj.push_limit.start(endstop, attempt, 10.0), "completion")
        self.assertIsNone(attempt.lease)
        self.assertEqual(helper.setups, [])
        self.assertEqual(boards[0].of("trsync_set_timeout")[0]["args"], [7, 10250000])
        obj.push_limit.renew(attempt, 10.5)
        self.assertEqual(len(boards[0].of("trsync_set_timeout")), 1)

    def test_renewals_only_ever_move_the_stop_time_later(self):
        obj, endstop, boards, helper, attempt = self.start()
        board = boards[0]
        obj.reactor.now = 10.010
        for sample_time in (9.990, 10.010, 10.020):      # still inside the first lease
            obj.push_limit.renew(attempt, sample_time)
        self.assertEqual(len(board.of("trsync_set_timeout")), 1)
        obj.reactor.now = 10.027
        obj.push_limit.renew(attempt, 10.024)
        obj.push_limit.renew(attempt, 10.024)            # the same batch again
        obj.push_limit.renew(attempt, 10.021)            # an older one
        obj.push_limit.renew(attempt, 10.0245)           # less than LEASE_STEP later
        clocks = [m["args"][1] for m in board.of("trsync_set_timeout")]
        self.assertEqual(clocks, [10035000, 10039000])
        obj.reactor.now = 10.030
        obj.push_limit.renew(attempt, 10.027)
        clocks = [m["args"][1] for m in board.of("trsync_set_timeout")]
        self.assertEqual(clocks, [10035000, 10039000, 10042000])
        self.assertEqual(attempt.lease.renewals, 2)
        # Headroom: what the lease had left when it was renewed, smallest seen.
        self.assertAlmostEqual(attempt.lease.headroom, 0.008)

    def test_renewal_for_a_lease_that_has_run_out_is_not_sent(self):
        # The stepper MCU has stopped the move and would ignore it. Sent a few
        # microseconds before that, a timeout already in the past shuts the MCU down.
        obj, endstop, boards, helper, attempt = self.start()
        obj.reactor.now = 10.036                          # first lease ended at 10.035
        obj.push_limit.renew(attempt, 10.034)
        self.assertEqual(len(boards[0].of("trsync_set_timeout")), 1)
        self.assertAlmostEqual(attempt.lease.headroom, -0.001)
        self.assertEqual(attempt.lease.renewals, 0)
        obj.reactor.now = 10.2
        obj.push_limit.renew(attempt, 10.199)             # and stays ended
        self.assertEqual(len(boards[0].of("trsync_set_timeout")), 1)
        self.assertAlmostEqual(attempt.lease.expiry, 10.035)
        # The record keeps how late the first missed renewal was.
        self.assertEqual(obj.push_limit.conclude(attempt)["min_headroom_ms"], -1.0)

    def test_no_renewal_after_the_move_is_done(self):
        obj, endstop, boards, helper, attempt = self.start()
        attempt.done = True
        obj.push_limit.renew(attempt, 10.5)
        self.assertEqual(len(boards[0].of("trsync_set_timeout")), 1)

    def test_every_stepper_mcu_gets_its_own_clock(self):
        obj, endstop, boards, helper, attempt = self.start(mcus=("mcu", "extra"))
        self.assertEqual([(s[0], s[1]) for s in helper.setups],
                         [(("tdm", "mcu", 7), 10000000), (("tdm", "extra", 8), 12000000)])
        self.assertEqual([m["args"] for b in boards for m in b.of("trsync_set_timeout")],
                         [[7, 10035000], [8, 12035000]])
        obj.reactor.now = 10.030
        obj.push_limit.renew(attempt, 10.100)
        self.assertEqual(boards[0].of("trsync_set_timeout")[-1]["args"], [7, 10115000])
        self.assertEqual(boards[1].of("trsync_set_timeout")[-1]["args"], [8, 12115000])

    def test_raw_blocks_may_run_ahead_of_the_validated_detector_by_the_stream_timeout_only(self):
        obj, endstop, boards, helper, attempt = self.start()
        board = boards[0]
        # Nothing validated yet: the reference point is the arm time.
        obj.push_limit.renew(attempt, 10.200, validated=False)
        self.assertEqual(board.of("trsync_set_timeout")[-1]["args"][1],
                         int(round((10.0 + obj.stream_timeout + 0.015) * FREQ)))
        obj.push_limit.renew(attempt, 10.100)             # the batch detector catches up
        obj.push_limit.renew(attempt, 10.400, validated=False)
        self.assertEqual(board.of("trsync_set_timeout")[-1]["args"][1],
                         int(round((10.100 + obj.stream_timeout + 0.015) * FREQ)))
        obj.push_limit.renew(attempt, 10.110, validated=False)   # behind: nothing to send
        self.assertEqual(attempt.lease.renewals, 3)

    def test_conclude_and_finished_report_the_move(self):
        obj, endstop, boards, helper, attempt = self.start()
        obj.reactor.now = 10.030
        obj.push_limit.renew(attempt, 10.028)
        record = obj.push_limit.conclude(attempt)
        self.assertEqual({k: record[k] for k in ("configured_mm", "limit_mm", "lease_ms", "renewals",
                                                  "lapsed", "min_headroom_ms")},
                         {"configured_mm": 1.5, "limit_mm": 1.5, "lease_ms": 15.0, "renewals": 1,
                          "lapsed": False, "min_headroom_ms": 5.0})
        attempt.record = {"result": "no_trigger", "push_limit": record}
        obj.push_limit.finished(attempt, True)
        self.assertEqual(attempt.record["result"], "push_limit")
        self.assertTrue(attempt.record["push_limit"]["lapsed"])
        self.assertEqual(obj.push_limit.homes, {"bounded": 0, "lapsed": 1})


class DeliveryCheckTest(unittest.TestCase):
    def probe(self, obj, path, period, lag, count=6, start=10.0):
        for number in range(count):
            sample = start + number * period
            obj.reactor.now = sample + lag
            obj.push_limit.note_delivery(path, sample)

    def test_need_is_the_time_since_the_previous_batch_when_this_one_arrives(self):
        obj, endstop, boards, helper = make()
        obj.push_limit.begin_reference("x")
        self.probe(obj, "batch", 0.005, 0.004)
        self.assertAlmostEqual(obj.push_limit.required("batch"),
                               0.009 * stop.LEASE_HEADROOM + stop.LEASE_TRANSIT)
        self.assertIsNone(obj.push_limit.required("raw"))

    def test_enough_room_gives_the_configured_lease(self):
        obj, endstop, boards, helper = make(limit=1.5)
        obj.push_limit.begin_reference("x")
        self.probe(obj, "batch", 0.0025, 0.003)
        self.assertEqual(obj.push_limit.check("x", 100.0, "batch"), (0.015, None, None))
        self.assertEqual(obj.push_limit.measured["path"], "batch")
        self.assertIsNone(obj.push_limit.probe)

    def test_too_little_room_refuses_with_the_numbers(self):
        obj, endstop, boards, helper = make(limit=1.0)
        obj.push_limit.begin_reference("x")
        self.probe(obj, "batch", 0.005, 0.0062)
        duration, problem, notice = obj.push_limit.check("x", 100.0, "batch")
        self.assertIsNone(duration)
        self.assertIsNone(notice)
        self.assertIn("X max_push 1 mm allows 10.0 ms without fresh data at 100 mm/s", problem)
        self.assertIn("needed 16.0 ms", problem)
        self.assertIn("Raise x_max_push to at least 1.61 mm", problem)

    def test_a_home_the_fast_stop_only_checks_gets_a_wider_announced_limit(self):
        obj, endstop, boards, helper = make(limit=1.0)
        obj.push_limit.begin_reference("x")
        self.probe(obj, "batch", 0.005, 0.0062)
        duration, problem, notice = obj.push_limit.check("x", 100.0, "batch", checking=True,
                                                         longest=0.05)
        self.assertIsNone(problem)
        self.assertAlmostEqual(duration, 0.0112 * stop.LEASE_HEADROOM + stop.LEASE_TRANSIT)
        self.assertIn("X push limit is 1.60 mm for this home instead of 1 mm", notice)
        self.assertIn("data needs 16.0 ms to arrive", notice)
        # Never beyond the plugin's own limit for silence.
        obj.push_limit.begin_reference("x")
        self.probe(obj, "batch", 0.020, 0.030)
        duration, problem, notice = obj.push_limit.check("x", 100.0, "batch", checking=True,
                                                         longest=0.05)
        self.assertIsNone(duration)
        self.assertIn("Raise x_max_push", problem)

    def test_unmeasured_delivery_refuses(self):
        obj, endstop, boards, helper = make()
        obj.push_limit.begin_reference("x")
        self.probe(obj, "batch", 0.005, 0.004, count=3)   # two intervals only
        duration, problem, notice = obj.push_limit.check("x", 100.0, "batch")
        self.assertIsNone(duration)
        self.assertIn("could not be measured", problem)

    def test_axis_without_a_limit_measures_and_checks_nothing(self):
        obj, endstop, boards, helper = make(limit=1.5, options={"y_max_push": 0})
        obj.push_limit.begin_reference("y")
        self.assertIsNone(obj.push_limit.probe)
        obj.push_limit.note_delivery("batch", 10.0)
        self.assertEqual(obj.push_limit.check("y", 100.0, "batch"), (None, None, None))


class RawPathTest(unittest.TestCase):
    """A batch accelerometer: raw blocks in the serial thread, batches on a timer."""

    def make(self, options=None):
        chelper = types.SimpleNamespace(get_ffi=lambda: (None, Helper()))
        with mock.patch.dict(sys.modules, {"chelper": chelper}):
            obj, sensor = fast.make({"max_push": 1.5, **(options or {})})
        return obj, sensor

    def armed(self, mode=None, options=None):
        obj, sensor = self.make(options)
        if mode is not None:
            obj.backend.raw_stop.mode["x"] = mode
        fast.settle(obj, sensor)
        attempt, log = fast.arm(obj, sensor)
        board = Mcu()
        command = board.lookup_command(stop.SET_TIMEOUT_CMD, cq="stop queue")
        attempt.lease = stop._Lease(1.5, 0.015, [(command, 7, board)], attempt.arm_time + 0.035)
        return obj, sensor, attempt, board

    def test_resting_blocks_measure_how_late_the_raw_path_is(self):
        obj, sensor = self.make({"y_max_push": 0})
        obj.push_limit.begin_reference("x")
        fast.settle(obj, sensor, blocks=6)
        # The first block has no driver clock yet. Each later one arrives 1 ms
        # after the last sample of the block before it.
        self.assertEqual(obj.push_limit.probe["raw"][2], 4)
        self.assertAlmostEqual(obj.push_limit.required("raw"),
                               0.001 * stop.LEASE_HEADROOM + stop.LEASE_TRANSIT)
        # Without a limit on this axis the blocks are not even decoded.
        obj.push_limit.begin_reference("y")
        with mock.patch.object(obj.backend.raw_stop.tap, "decode") as decode:
            sensor.block(fast.quiet())
        decode.assert_not_called()

    def test_a_live_fast_stop_renews_from_the_serial_thread(self):
        obj, sensor, attempt, board = self.armed(stop.LIVE)
        for _ in range(8):                         # 40 ms of quiet blocks, no batch yet
            sensor.block(fast.quiet())
        sent = board.of("trsync_set_timeout")
        self.assertGreaterEqual(len(sent), 3)
        self.assertEqual([m["queue"] for m in sent], ["stop queue"] * len(sent))
        last_sample = sensor.time_of(sensor.sequence * sensor.SAMPLES_PER_BLOCK - 1)
        self.assertEqual(sent[-1]["args"], [7, int(round((last_sample + 0.015) * FREQ))])
        self.assertIsNone(attempt.lease.validated)      # the batch detector has seen none of it
        self.assertIsNone(attempt.reason)

    def test_the_raw_path_cannot_keep_the_limit_alive_without_the_batch_detector(self):
        obj, sensor, attempt, board = self.armed(stop.LIVE)
        for _ in range(40):                        # 200 ms of blocks and never a batch
            sensor.block(fast.quiet())
        latest = attempt.arm_time + obj.stream_timeout + 0.015
        self.assertLessEqual(attempt.lease.expiry, latest)
        self.assertGreater(attempt.lease.expiry, latest - stop.LEASE_STEP)
        self.assertEqual(board.of("trsync_set_timeout")[-1]["args"][1],
                         int(round(attempt.lease.expiry * FREQ)))

    def test_a_fast_stop_that_is_only_checked_leaves_renewals_to_the_batch_path(self):
        obj, sensor, attempt, board = self.armed()
        raw = obj.backend.raw_stop
        self.assertTrue(raw.checking_for(attempt))
        self.assertFalse(raw.live_for(attempt))
        for _ in range(8):                         # a batch every 5 ms, as on the timer
            sensor.block(fast.quiet())
            before = len(board.sent)
            rows = sensor.batch(obj)
            if len(board.sent) > before:
                self.assertEqual(board.sent[-1]["args"],
                                 [7, int(round((rows[-1][0] + 0.015) * FREQ))])
        # Only batches whose time plus the lease is later than the first lease renew.
        self.assertEqual(attempt.lease.renewals, 4)
        self.assertEqual(len(board.of("trsync_set_timeout")), 4)
        self.assertAlmostEqual(attempt.lease.validated, rows[-1][0], places=5)

    def test_a_batch_that_arrives_after_the_lease_ran_out_renews_nothing(self):
        obj, sensor, attempt, board = self.armed()
        for _ in range(8):                         # 40 ms without a batch, lease 35 ms
            sensor.block(fast.quiet())
        sensor.batch(obj)
        self.assertEqual(board.sent, [])
        self.assertTrue(attempt.lease.ended)
        self.assertLess(attempt.lease.headroom, 0.0)

    def test_which_path_the_check_before_the_move_uses(self):
        obj, sensor, attempt, board = self.armed(stop.LIVE)
        raw = obj.backend.raw_stop
        self.assertTrue(raw.live_for(attempt))
        self.assertFalse(raw.checking_for(attempt))
        obj, sensor, attempt, board = self.armed(stop.LIVE, options={"fast_stop": False})
        raw = obj.backend.raw_stop
        self.assertFalse(raw.live_for(attempt))
        self.assertFalse(raw.checking_for(attempt))       # nothing to wait for: no wider limit


class LifecycleTest(unittest.TestCase):
    """The real prepare/arm/inspect path of a native Beacon home with max_push."""

    def home(self, limit=5.0):
        obj, endstop, boards, helper = make(limit=limit)
        rail = FakeRail(endstop, info(speed=100.0, retract=0.0, second=100.0))
        start_session(obj, rail)
        obj._handle_move_begin(types.SimpleNamespace(get_mcu_endstops=lambda: [endstop]))
        return obj, endstop, boards, helper

    def test_reference_measures_delivery_and_the_move_starts_with_a_lease(self):
        obj, endstop, boards, helper = self.home()
        self.assertGreaterEqual(obj.push_limit.probe["batch"][2], 3)
        arm_time = obj.reactor.now + 0.1
        completion = endstop.home_start(arm_time, 0, 0, 0)
        self.assertEqual(completion, "completion")
        attempt = obj.attempt
        self.assertAlmostEqual(attempt.lease.duration, 0.05)
        self.assertEqual([s[2:] for s in helper.setups], [(0, 0, stop.NO_EXTENSION)])
        first = boards[0].of("trsync_set_timeout")
        self.assertEqual(len(first), 1)
        self.assertEqual(first[0]["args"][1],
                         int(round((arm_time + 0.05 + stop.FIRST_LEASE_GRACE) * FREQ)))
        self.assertEqual(obj.push_limit.measured["path"], "batch")

    def test_quiet_batches_renew_and_an_impact_does_not(self):
        obj, endstop, boards, helper = self.home()
        arm_time = obj.reactor.now + 0.1
        endstop.home_start(arm_time, 0, 0, 0)
        attempt = obj.attempt
        board = boards[0]
        clock = obj.sensor_clock.print_time_to_clock(arm_time + 0.060)
        for number in range(4):
            obj.reactor.now = arm_time + 0.064 + number * 0.008
            obj._batch_hook(batch(clock + number * 8, [(0, 0, counts(1.0))] * 8,
                                  receive_time=obj.reactor.now))
        renewals = board.of("trsync_set_timeout")[1:]
        self.assertEqual(len(renewals), 4)
        clocks = [m["args"][1] for m in renewals]
        self.assertEqual(clocks, sorted(clocks))
        self.assertAlmostEqual(clocks[-1] / FREQ, arm_time + 0.060 + 0.031 + 0.05, places=3)
        # The impact batch stops the move; no lease is sent for it.
        obj.reactor.now = arm_time + 0.100
        obj._batch_hook(batch(clock + 32, [(counts(12.0), 0, counts(1.0))] * 8,
                              receive_time=obj.reactor.now))
        self.assertEqual(attempt.reason, "impact")
        self.assertEqual(len(board.of("trsync_set_timeout")), 5)
        self.assertEqual(len(board.of("trsync_trigger")), 1)

    def test_lapsed_lease_fails_the_home_with_its_own_message(self):
        obj, endstop, boards, helper = self.home()
        arm_time = obj.reactor.now + 0.1
        endstop.home_start(arm_time, 0, 0, 0)
        attempt = obj.attempt
        endstop._dispatch.result = TIMEOUT
        with self.assertRaisesRegex(CommandError, "stopped the move because no fresh accelerometer"
                                    " data reached it in time on X.*no renewal for 50.0 ms"
                                    r" \(push limit 5 mm at 100 mm/s\)"):
            endstop.home_wait(arm_time + 3.0)
        self.assertEqual(attempt.record["result"], "push_limit")
        self.assertTrue(attempt.record["push_limit"]["lapsed"])
        self.assertEqual(obj.push_limit.homes, {"bounded": 0, "lapsed": 1})

    def test_timeout_without_a_lease_keeps_klippers_message(self):
        obj = make_homing()
        endstop = FakeEndstop("x")
        attempt = types.SimpleNamespace(reason=None, pass_no=1, arm_time=1.0)
        with self.assertRaisesRegex(CommandError, "^Communication timeout during homing$"):
            obj.finish(endstop, attempt, TIMEOUT)

    def test_refused_limit_ends_the_session_before_any_dispatch(self):
        obj, endstop, boards, helper = self.home(limit=0.2)
        with self.assertRaisesRegex(CommandError, "X max_push 0.2 mm allows 2.0 ms"):
            endstop.home_start(obj.reactor.now + 0.1, 0, 0, 0)
        self.assertEqual(endstop._dispatch.started, [])
        self.assertFalse(obj.homing_active)
        self.assertEqual(boards[0].sent, [])

    def test_status_line_shows_the_headroom(self):
        line = plugin.describe({"axis": "x", "pass": 1, "result": "impact", "onset_g": 3.0,
                                "impact_peak_g": 9.0, "noise_pos_g": 0.1, "noise_neg_g": 0.1,
                                "push_limit": {"min_headroom_ms": 6.25}})
        self.assertIn("push limit headroom 6.2 ms", line)


if __name__ == "__main__":
    unittest.main()
