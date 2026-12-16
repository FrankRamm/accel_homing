"""MCU trigger: patched accelerometer firmware stops the homing move itself.

Offline contracts only. The firmware is a recorder here: what is checked is
which commands the host sends, the range it arms, and that the batch
detector stays the only judge of the home.
"""
import pathlib
import random
import sys
import types
import unittest
from unittest import mock

from harness import CommandError, ConfigError, FakeConfig, FakePrinter, FakeToolhead, make_beacon, plugin
import test_fast_stop as fast
import accel_homing_stop as stop

HIT = plugin.mcu.MCU_trsync.REASON_ENDSTOP_HIT
HOST = plugin.mcu.MCU_trsync.REASON_HOST_REQUEST
FREQ = 1000000.0            # fake MCU clock: one tick per microsecond
PATCH = pathlib.Path(__file__).resolve().parent.parent / "firmware" / "adxl345-accel-homing.patch"


class Board:
    """An MCU that records commands; `patched` firmware knows the home commands."""
    def __init__(self, name, serial=None, patched=True):
        self.name, self._serial, self.patched = name, serial, patched
        self.sent, self.queues, self.state = [], [], {"armed": 0, "fired": 0, "clock": 0, "value": 0}

    def alloc_command_queue(self):
        self.queues.append(object())
        return self.queues[-1]

    def _known(self, fmt):
        if fmt.startswith("adxl345_") and not self.patched:
            raise ConfigError("Unknown command: %s" % fmt.split()[0])

    def lookup_command(self, fmt, cq=None):
        self._known(fmt)
        return types.SimpleNamespace(send=lambda args, minclock=0, reqclock=0: self.sent.append(
            {"cmd": fmt.split()[0], "queue": cq, "args": list(args)}))

    def lookup_query_command(self, fmt, response, oid=None, cq=None):
        self._known(fmt)

        def send(args):
            self.sent.append({"cmd": fmt.split()[0], "queue": cq, "args": list(args)})
            return dict(self.state, oid=oid)
        return types.SimpleNamespace(send=send)

    def print_time_to_clock(self, print_time):
        return int(round(print_time * FREQ))

    def clock32_to_clock64(self, clock):
        return clock

    def clock_to_print_time(self, clock):
        return clock / FREQ

    def of(self, command):
        return [m for m in self.sent if m["cmd"] == command]


class Adxl(fast.FakeBulkSensor):
    """The bulk sensor fixture with the attributes of Klipper's ADXL345 driver."""
    def __init__(self, patched=True, axes_map=None):
        super().__init__()
        self.mcu = Board("toolhead", self.mcu._serial, patched)
        if axes_map is not None:
            self.axes_map = axes_map


def stepper(name, board):
    return types.SimpleNamespace(get_mcu=lambda: board, get_name=lambda: name,
                                 get_step_dist=lambda: 0.0125)


def make(options=None, sensor=None, name="adxl345 toolhead", connect=True, stepper_board=None):
    """Generic owner with mcu_trigger and an X endstop whose stepper is on another MCU."""
    sensor = sensor or Adxl()
    printer = FakePrinter(FakeToolhead(), make_beacon())
    printer.objects[name] = sensor
    config = FakeConfig(printer, {"accel_chip": name, "mcu_trigger": True, **(options or {})},
                        sections=(name,), name="accel_homing")
    obj = plugin.BeaconAccelHoming(config)
    obj.fake_printer = printer
    endstop = obj.setup_pin("endstop", {"pin": "x", "invert": False, "pullup": False})
    main = stepper_board or Board("mcu")
    endstop.add_stepper(stepper("stepper_x", main))
    if connect:
        printer.send_event("klippy:connect")
        obj.homing_active = True
        obj.threshold_g["x"] = 2.0
        obj._notice = mock.Mock()
        obj._start_stream()
    return obj, sensor, endstop, main


def armed(obj, sensor, endstop, **kwargs):
    """A settled stream and an armed X move on the real endstop."""
    fast.settle(obj, sensor)
    attempt, _log = fast.arm(obj, sensor, **kwargs)
    attempt.endstop = endstop
    obj.mcu_trigger.arm(endstop, attempt, HIT)
    return attempt


class SetupTest(unittest.TestCase):
    def test_off_by_default_and_then_nothing_changes(self):
        obj, sensor = fast.make()
        self.assertEqual(obj.mcu_trigger.get_status(),
                         {"enabled": False, "reason": "mcu_trigger is off",
                          "homes": {"mcu_first": 0, "host_first": 0, "host_only": 0, "disagreed": 0}})
        self.assertEqual(obj.mcu_trigger.describe(), "off")
        board = Board("mcu")
        self.assertIs(obj.mcu_trigger.dispatch_mcu(board), board)
        endstop = obj.setup_pin("endstop", {"pin": "x", "invert": False, "pullup": False})
        endstop.add_stepper(stepper("stepper_x", board))
        self.assertEqual([t.get_mcu() for t in endstop._dispatch._trsyncs], [board])

    def test_dispatch_lives_on_the_accelerometer_mcu(self):
        obj, sensor, endstop, main = make()
        trsyncs = endstop._dispatch._trsyncs
        self.assertEqual([t.get_mcu() for t in trsyncs], [sensor.mcu, main])
        self.assertIs(endstop.get_mcu(), main)          # what Klipper asks the endstop for
        # The host's own stop reaches both MCUs, each on its dedicated queue.
        endstop.trigger(HIT)
        for board in (sensor.mcu, main):
            sent = board.of("trsync_trigger")
            self.assertEqual(len(sent), 1)
            self.assertIs(sent[0]["queue"], obj.trigger_queues[board])

    def test_accelerometer_on_the_stepper_mcu_needs_one_trsync_only(self):
        sensor = Adxl()
        obj, sensor, endstop, main = make(sensor=sensor, stepper_board=sensor.mcu)
        self.assertEqual([t.get_mcu() for t in endstop._dispatch._trsyncs], [sensor.mcu])

    def test_only_for_a_driver_the_patch_exists_for(self):
        with self.assertRaisesRegex(ConfigError, "mcu_trigger supports adxl345 only, not lis2dw"):
            make(name="lis2dw toolhead", connect=False)
        bare = fast.FakeBulkSensor()
        del bare.oid
        with self.assertRaisesRegex(ConfigError, "driver has no mcu, oid and axes_map"):
            make(sensor=bare, connect=False)
        with self.assertRaisesRegex(ConfigError, "needs a configured accelerometer, not Beacon"):
            from harness import make_homing
            make_homing(options={"mcu_trigger": True})

    def test_firmware_without_the_patch_is_reported_at_connect(self):
        with self.assertRaisesRegex(ConfigError, "mcu_trigger needs accelerometer MCU firmware with"
                                    r" the accel_homing patch \(Unknown command: adxl345_home\)"):
            make(sensor=Adxl(patched=False))
        # Without the option the same firmware is fine.
        obj, sensor = fast.make(sensor=Adxl(patched=False))
        self.assertFalse(obj.mcu_trigger.get_status()["enabled"])

    def test_host_and_patch_speak_the_same_commands(self):
        text = PATCH.read_text()
        for message in (stop.MCU_HOME_CMD, stop.MCU_QUERY_CMD, stop.MCU_STATE_MSG):
            # The C source wraps the format strings; compare without the breaks.
            joined = "".join(part.strip('+ ,"\n') if '"' in part else "" for part in text.splitlines())
            self.assertIn(message.replace(" ", ""), joined.replace(" ", ""), message)


class ArmTest(unittest.TestCase):
    def test_arms_the_range_of_the_batch_detector_on_the_dispatch_trsync(self):
        obj, sensor, endstop, main = make()
        attempt = armed(obj, sensor, endstop)
        sent = sensor.mcu.of("adxl345_home")
        self.assertEqual(len(sent), 1)
        oid, trsync_oid, axis, low, high, reason, clock = sent[0]["args"]
        self.assertEqual((oid, trsync_oid, axis, reason), (sensor.oid, endstop._dispatch.get_oid(), 0, HIT))
        self.assertIs(sent[0]["queue"], obj.trigger_queues[sensor.mcu])
        # One count is 1 mg here; resting reading 0.5, threshold 2 g.
        self.assertEqual((low, high), (-2000, 2001))
        self.assertEqual(clock, int(round((attempt.arm_time + stop.MCU_ARM_DELAY) * FREQ)))
        self.assertEqual(attempt.mcu_trigger["axis"], 0)
        self.assertEqual(main.of("adxl345_home"), [])

    def test_range_follows_the_drivers_axis_and_sign(self):
        g = fast.SCALE
        sensor = Adxl(axes_map=[(1, -g), (0, g), (2, g)])       # the detector's X is the chip's -Y
        obj, sensor, endstop, main = make(sensor=sensor)
        attempt = armed(obj, sensor, endstop)
        oid, trsync_oid, axis, low, high, reason, clock = sensor.mcu.of("adxl345_home")[0]["args"]
        self.assertEqual((axis, low, high), (1, -2001, 2000))

    def test_every_sample_that_fires_is_over_the_batch_limit(self):
        rng = random.Random(7)
        obj, sensor, endstop, main = make()
        fast.settle(obj, sensor)
        for _ in range(300):
            # mm/s^2 per chip count, either sign: from 1 mg to the ADXL345's 3.8 mg.
            scale = rng.choice((-1, 1)) * rng.uniform(9.8, 37.5)
            sensor.axes_map = [(0, scale), (1, scale), (2, scale)]
            attempt, _log = fast.arm(obj, sensor)
            attempt.endstop = endstop
            attempt.baseline = rng.uniform(-300.0, 300.0)
            attempt.configured_limit_raw = attempt.limit_raw = rng.uniform(300.0, 9000.0)
            obj.mcu_trigger.arm(endstop, attempt, HIT)
            low, high = attempt.mcu_trigger["low"], attempt.mcu_trigger["high"]
            self.assertTrue(-32768 < low < high < 32767, (low, high))
            per_count = scale / stop.GRAVITY / obj.backend.count_g
            for value in (low - 1, high + 1):
                self.assertGreater(abs(value * per_count - attempt.baseline), attempt.limit_raw)
            # And it is not looser than one count either side.
            for value in (low + 1, high - 1):
                self.assertLess(abs(value * per_count - attempt.baseline), attempt.limit_raw)
            obj.disarm()

    def test_a_limit_beyond_the_chip_range_never_fires_on_that_side(self):
        obj, sensor, endstop, main = make()
        fast.settle(obj, sensor)
        scale = 0.04                                  # 4 ug per count: far outside 16 bits
        sensor.axes_map = [(0, scale), (1, scale), (2, scale)]
        attempt, _log = fast.arm(obj, sensor)
        attempt.endstop = endstop
        obj.mcu_trigger.arm(endstop, attempt, HIT)
        self.assertEqual((attempt.mcu_trigger["low"], attempt.mcu_trigger["high"]), (-32768, 32767))

    def test_a_cruise_threshold_does_not_lower_the_range(self):
        obj, sensor, endstop, main = make()
        fast.settle(obj, sensor)
        attempt, _log = fast.arm(obj, sensor)
        attempt.endstop = endstop
        attempt.limit_raw = 800.0                    # the batch detector has switched down
        obj.mcu_trigger.arm(endstop, attempt, HIT)
        self.assertEqual((attempt.mcu_trigger["low"], attempt.mcu_trigger["high"]), (-2000, 2001))

    def test_moves_only_the_batch_path_can_judge_are_not_armed(self):
        for label, change in (("notch", lambda o, a: setattr(a, "notch", mock.Mock(
                                  metadata=lambda: {"active": True}))),
                              ("gentle", lambda o, a: setattr(o.workflows, "gentle_homing", True)),
                              ("diagnostic", lambda o, a: setattr(o, "troubleshoot", object())),
                              ("experiment", lambda o, a: setattr(a, "experimental_observe", True))):
            with self.subTest(label):
                obj, sensor, endstop, main = make()
                fast.settle(obj, sensor)
                attempt, _log = fast.arm(obj, sensor)
                attempt.endstop = endstop
                change(obj, attempt)
                obj.mcu_trigger.arm(endstop, attempt, HIT)
                self.assertIsNone(attempt.mcu_trigger)
                self.assertIn("batch path", attempt.mcu_trigger_skipped)
                self.assertEqual(sensor.mcu.of("adxl345_home"), [])
                obj.troubleshoot = None
                obj.disarm()
                self.assertEqual(attempt.record["mcu_trigger"],
                                 {"armed": False, "reason": attempt.mcu_trigger_skipped})
                self.assertEqual(sensor.mcu.of("adxl345_home"), [])      # nothing to disarm

    def test_dispatch_elsewhere_is_not_armed(self):
        obj, sensor, endstop, main = make()
        attempt = armed(obj, sensor, endstop)
        other = plugin.BeaconAccelEndstop(obj, "y")
        other._dispatch = plugin.mcu.TriggerDispatch(main)
        obj.mcu_trigger.arm(other, attempt, HIT)
        self.assertEqual(attempt.mcu_trigger_skipped, "the homing dispatch is not on the accelerometer MCU")


class StopTest(unittest.TestCase):
    """The accelerometer MCU has stopped the move; the batch detector judges it."""

    def fired(self, sensor, when, value=2400):
        sensor.mcu.state.update(fired=1, clock=int(round(when * FREQ)), value=value)

    def impact(self, obj, sensor):
        """Deliver the contact to the batch detector; returns its onset sample time."""
        start = sensor.sequence * sensor.SAMPLES_PER_BLOCK
        rows = fast.quiet(3) + [(2400, 0, 1000)] + fast.quiet(4)
        sensor.block(rows)
        sensor.batch(obj)
        return sensor.time_of(start + 3)

    def test_confirmed_stop_is_an_ordinary_impact(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        onset = self.impact(obj, sensor)
        self.assertEqual(attempt.reason, "impact")
        self.fired(sensor, onset + 0.0011)
        obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        record = attempt.record
        self.assertEqual(record["result"], "impact")
        self.assertEqual(record["mcu_trigger"], {"armed": True, "fired": True, "value": 2400,
                                                 "after_onset_ms": 1.1, "first": "mcu", "agreed": True})
        self.assertAlmostEqual(record["onset_time_s"], onset)
        self.assertIn("MCU stop", plugin.describe(dict(record, travel_mm=30.0)))
        self.assertEqual(obj.mcu_trigger.homes["mcu_first"], 1)
        self.assertEqual(sensor.mcu.of("adxl345_home")[-1]["args"], [sensor.oid, 0, stop.MCU_DISARM, 0, 0, 0, 0])
        obj._notice.assert_not_called()

    def test_host_that_stopped_first_is_counted_as_such(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        onset = self.impact(obj, sensor)
        self.fired(sensor, attempt.request_time + 0.004)
        obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        self.assertEqual(attempt.record["mcu_trigger"]["first"], "host")
        self.assertNotIn("MCU stop", plugin.describe(dict(attempt.record, travel_mm=30.0)))
        self.assertEqual(obj.mcu_trigger.homes, {"mcu_first": 0, "host_first": 1, "host_only": 0,
                                                 "disagreed": 0})

    def test_move_ends_and_the_batch_detector_reaches_the_stop_a_little_later(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        start = sensor.sequence * sensor.SAMPLES_PER_BLOCK
        sensor.block(fast.quiet(3) + [(2400, 0, 1000)] + fast.quiet(4))    # queued, not yet decoded
        self.fired(sensor, sensor.time_of(start + 3) + 0.001)
        pauses = []

        def deliver():
            pauses.append(obj.reactor.now)
            if len(pauses) == 4:
                sensor.batch(obj)
        obj.reactor.on_pause = deliver
        endstop._dispatch = mock.Mock(_trsyncs=endstop._dispatch._trsyncs)
        endstop._dispatch.stop.return_value = HIT
        trigger_time = endstop.home_wait(0.0)
        self.assertEqual(len(pauses), 4)
        self.assertEqual(attempt.record["result"], "impact")
        self.assertAlmostEqual(trigger_time, obj.onset_time(attempt) - obj.onset_lead(attempt))

    def test_stop_the_batch_detector_never_confirms_fails_the_home(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        self.fired(sensor, attempt.arm_time + 0.05)
        started = obj.reactor.now
        endstop._dispatch = mock.Mock(_trsyncs=endstop._dispatch._trsyncs)
        endstop._dispatch.stop.return_value = HIT
        with self.assertRaisesRegex(CommandError, "the batch detector found no impact where the"
                                                  " accelerometer MCU stopped the move on X"):
            endstop.home_wait(0.0)
        self.assertAlmostEqual(obj.reactor.now - started, stop.CONFIRM_TIMEOUT, places=2)
        self.assertEqual(attempt.record["result"], "mcu_stop_unconfirmed")
        self.assertFalse(attempt.record["mcu_trigger"]["agreed"])
        self.assertIn("X MCU trigger switched off until Klipper restarts", obj._notice.call_args[0][0])
        self.assertEqual(obj.mcu_trigger.describe(),
                         "off until restart: the batch detector found no impact where it stopped the move")
        # The next move of this run is left to the host.
        obj.homing_active = True
        fast.settle(obj, sensor)
        later, _log = fast.arm(obj, sensor)
        later.endstop = endstop
        before = len(sensor.mcu.of("adxl345_home"))
        obj.mcu_trigger.arm(endstop, later, HIT)
        self.assertIsNone(later.mcu_trigger)
        self.assertEqual(len(sensor.mcu.of("adxl345_home")), before)

    def test_stop_before_the_batch_onset_sample_rejects_that_home(self):
        # The steppers had stopped before the sample the detector triggered on:
        # that sample is not the contact, so its position must not be used.
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        onset = self.impact(obj, sensor)
        self.fired(sensor, onset - 0.003)
        endstop._dispatch = mock.Mock(_trsyncs=endstop._dispatch._trsyncs)
        endstop._dispatch.stop.return_value = HIT
        with self.assertRaisesRegex(CommandError, "the accelerometer MCU stopped the move before the"
                                                  " sample the batch detector triggered on on X"):
            endstop.home_wait(0.0)
        self.assertEqual(attempt.record["result"], "mcu_stop_early")
        self.assertEqual(attempt.record["mcu_trigger"]["after_onset_ms"], -3.0)
        self.assertEqual(obj.mcu_trigger.homes["disagreed"], 1)
        self.assertIn("3.00 ms before the sample", obj._notice.call_args[0][0])

    def test_a_stop_within_the_clock_tolerance_of_the_onset_is_accepted(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        onset = self.impact(obj, sensor)
        self.fired(sensor, onset - 0.0004)
        obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        self.assertEqual(attempt.record["result"], "impact")
        self.assertTrue(attempt.record["mcu_trigger"]["agreed"])

    def test_mcu_that_did_not_fire_changes_nothing(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        self.impact(obj, sensor)
        started = obj.reactor.now
        obj.mcu_trigger.await_validation(attempt)
        self.assertEqual(obj.reactor.now, started)                 # no wait
        obj.disarm()
        self.assertEqual(attempt.record["result"], "impact")
        self.assertEqual(attempt.record["mcu_trigger"]["fired"], False)
        self.assertEqual(obj.mcu_trigger.homes["host_only"], 1)
        obj._notice.assert_not_called()
        # A move that ends without any trigger is not held back either.
        attempt = armed(obj, sensor, endstop)
        started = obj.reactor.now
        obj.mcu_trigger.await_validation(attempt)
        self.assertEqual(obj.reactor.now, started)
        obj.disarm()
        self.assertEqual(attempt.record["result"], "no_trigger")

    def test_unreadable_state_never_fails_a_home(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        self.impact(obj, sensor)
        obj.mcu_trigger.query_cmd = types.SimpleNamespace(send=mock.Mock(side_effect=CommandError("lost")))
        with self.assertLogs(level="ERROR"):
            obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        self.assertEqual(attempt.record["result"], "impact")
        self.assertIsNone(attempt.record["mcu_trigger"]["fired"])


if __name__ == "__main__":
    unittest.main()
