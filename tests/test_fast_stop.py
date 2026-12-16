"""Fast stop: the stop request of a batch-accelerometer home, sent from raw blocks.

Offline contracts only. A fake bulk driver delivers the same samples twice,
as Klipper does: first as raw blocks in the serial reader thread, later as a
decoded batch on a reactor timer.
"""
import struct
import threading
import types
import unittest
from unittest import mock

from harness import (CommandError, FakeConfig, FakeEndstop, FakePrinter, FakeToolhead,
                     make_beacon, plugin)
from test_backends import BatchHelper
import accel_homing_stop as stop

G = 9806.65
RATE = 1600.0
SCALE = G / 1000.0          # mm/s^2 per count: one count is 1 mg
HIT = plugin.mcu.MCU_trsync.REASON_ENDSTOP_HIT
HOST = plugin.mcu.MCU_trsync.REASON_HOST_REQUEST


class FakeSerial:
    """serialhdl contract: one handler per (name, oid), called under the lock."""
    def __init__(self):
        self.lock = threading.Lock()
        self.handlers = {}

    def register_response(self, callback, name, oid=None):
        with self.lock:
            if callback is None:
                del self.handlers[name, oid]
            else:
                self.handlers[name, oid] = callback

    def dispatch(self, params):
        with self.lock:
            self.handlers[params["#name"], params.get("oid")](params)


class FakeQueue:
    def __init__(self, serial, oid):
        self.raw_samples = []
        serial.register_response(self._handle_data, "sensor_bulk_data", oid)

    def _handle_data(self, params):
        self.raw_samples.append(params)

    def pull_queue(self):
        raw, self.raw_samples = self.raw_samples, []
        return raw


class FakeClock:
    def __init__(self):
        self.translation = None

    def get_time_translation(self):
        if self.translation is None:
            raise ZeroDivisionError("single clock point")
        return self.translation


class FakeBulkSensor:
    """The parts of a Klipper/Kalico bulk accelerometer the plugin uses."""
    SAMPLES_PER_BLOCK = 8

    def __init__(self, rate=RATE):
        self.data_rate = rate
        self.axes_map = [(0, SCALE), (1, SCALE), (2, SCALE)]
        self.oid = 5
        self.last_error_count = 0
        serial = FakeSerial()
        self.mcu = types.SimpleNamespace(_serial=serial)
        unpack = struct.Struct("<hhh")
        self.ffreader = types.SimpleNamespace(
            unpack_from=unpack.unpack_from, bytes_per_sample=unpack.size,
            samples_per_block=self.SAMPLES_PER_BLOCK, last_sequence=0,
            bulk_queue=FakeQueue(serial, self.oid), clock_sync=FakeClock())
        self.batch_bulk = BatchHelper()
        self.sequence = 0
        self.start_time = 10.0      # print time of sample 0

    def _convert_samples(self, samples):
        (x_pos, x_scale), (y_pos, y_scale), (z_pos, z_scale) = self.axes_map
        count = 0
        for ptime, rx, ry, rz in samples:
            if rz == -32768:            # this fake's error marker, like ADXL345's
                self.last_error_count += 1
                continue
            raw = (rx, ry, rz)
            samples[count] = (round(ptime, 6), round(raw[x_pos] * x_scale, 6),
                              round(raw[y_pos] * y_scale, 6), round(raw[z_pos] * z_scale, 6))
            count += 1
        del samples[count:]

    # What the MCU and the driver's reactor timer do
    def block(self, samples_mg):
        """Serial reader thread: one raw block of (x, y, z) in mg."""
        data = b"".join(struct.pack("<hhh", *sample) for sample in samples_mg)
        params = {"#name": "sensor_bulk_data", "oid": self.oid, "sequence": self.sequence & 0xffff,
                  "data": data, "#receive_time": 0.0}
        self.sequence += 1
        self.mcu._serial.dispatch(params)

    def batch(self, obj):
        """Reactor timer: decode the queued blocks as bulk_sensor.pull_samples does."""
        reader = self.ffreader
        time_base, chip_base, inv_freq = self.start_time, 0.0, 1.0 / self.data_rate
        reader.clock_sync.translation = (time_base, chip_base, inv_freq)
        rows = []
        for params in reader.bulk_queue.pull_queue():
            difference = (params["sequence"] - reader.last_sequence) & 0xffff
            difference -= (difference & 0x8000) << 1
            first = (reader.last_sequence + difference) * reader.samples_per_block - chip_base
            for number in range(len(params["data"]) // reader.bytes_per_sample):
                rows.append((time_base + (first + number) * inv_freq,)
                            + reader.unpack_from(params["data"], number * reader.bytes_per_sample))
        reader.last_sequence = self.sequence
        self._convert_samples(rows)
        if rows:
            obj.fake_printer.reactor.now = rows[-1][0] + 0.001
            self.batch_bulk.emit({"data": rows, "errors": self.last_error_count, "overflows": 0})
        return rows

    def time_of(self, index):
        return self.start_time + index / self.data_rate


def quiet(count=8, x=0, z=1000):
    return [(x + (number % 2), number % 3, z) for number in range(count)]


def make(options=None, sensor=None):
    sensor = sensor or FakeBulkSensor()
    name = "lis2dw toolhead"
    printer = FakePrinter(FakeToolhead(), make_beacon())
    printer.objects[name] = sensor
    config = FakeConfig(printer, {"accel_chip": name, **(options or {})}, sections=(name,),
                        name="accel_homing")
    obj = plugin.BeaconAccelHoming(config)
    obj.fake_printer = printer
    printer.send_event("klippy:connect")
    obj.homing_active = True
    obj.threshold_g["x"] = 2.0
    obj._notice = mock.Mock()
    obj._start_stream()
    return obj, sensor


def settle(obj, sensor, blocks=12):
    """Stationary stream: gives the driver clock and the resting reading."""
    for _ in range(blocks):
        sensor.block(quiet())
        sensor.batch(obj)


def arm(obj, sensor, mapped=False, axis="x"):
    endstop = FakeEndstop(axis)
    clock = obj.backend.print_time_to_clock
    when = sensor.time_of(sensor.sequence * sensor.SAMPLES_PER_BLOCK) - 0.0005
    attempt = plugin.Attempt(endstop, 1, when, clock(when) & 0xFFFFFFFF, when + 100.0,
                             clock(when + 100.0) & 0xFFFFFFFF, plugin.AXES[axis], 1,
                             obj.impact_sign[axis], obj.threshold_g[axis] / obj.backend.count_g,
                             obj.backend.count_g)
    attempt.bases = (0.5, 1.0, 1000.0)
    attempt.baseline = attempt.bases[attempt.index]
    if mapped:
        attempt.vector_mode = True
        attempt.axis_mapping = {"source_axis": plugin.AXES[axis], "sign": 1}
        attempt.driver_axes_map = obj.backend.axes_map_snapshot()
    obj.arm(attempt)
    return attempt, endstop.trigger_log


def impact(peak=4000):
    return quiet(3) + [(peak, 0, 1000)] + quiet(4)


def home(obj, sensor, mapped=False, blocks=3, peak=4000):
    """One armed move that ends in an impact; returns (attempt, log, stops before the batch)."""
    attempt, log = arm(obj, sensor, mapped)
    for _ in range(blocks):
        sensor.block(quiet())
        sensor.batch(obj)
    sensor.block(impact(peak))
    early = len(log.messages)
    sensor.batch(obj)
    obj.disarm()
    return attempt, log, early


class RawBlockTapTest(unittest.TestCase):
    def test_hook_sits_in_front_of_the_driver_and_every_block_still_reaches_it(self):
        obj, sensor = make()
        serial, queue = sensor.mcu._serial, sensor.ffreader.bulk_queue
        tap = obj.backend.raw_stop.tap
        self.assertTrue(tap.installed)
        self.assertEqual(serial.handlers["sensor_bulk_data", sensor.oid], tap._on_block)
        sensor.block(quiet())
        self.assertEqual(len(queue.raw_samples), 1)
        obj._stop_stream()
        self.assertFalse(tap.installed)
        self.assertEqual(serial.handlers["sensor_bulk_data", sensor.oid], queue._handle_data)
        sensor.block(quiet())
        self.assertEqual(len(queue.raw_samples), 2)

    def test_a_failing_hook_switches_itself_off_and_the_driver_keeps_its_block(self):
        obj, sensor = make()
        tap = obj.backend.raw_stop.tap
        tap.callback = mock.Mock(side_effect=RuntimeError("boom"))
        with self.assertLogs(level="ERROR"):
            sensor.block(quiet())
        self.assertIsNone(tap.callback)
        self.assertEqual(len(sensor.ffreader.bulk_queue.raw_samples), 1)
        sensor.block(quiet())
        self.assertEqual(len(sensor.ffreader.bulk_queue.raw_samples), 2)

    def test_foreign_handlers_are_neither_replaced_nor_removed(self):
        sensor = FakeBulkSensor()
        foreign = mock.Mock()
        sensor.mcu._serial.register_response(foreign, "sensor_bulk_data", sensor.oid)
        obj, sensor = make(sensor=sensor)
        self.assertIn("not the expected one", obj.backend.raw_stop.off)
        self.assertEqual(sensor.mcu._serial.handlers["sensor_bulk_data", sensor.oid], foreign)
        # A handler registered after ours stays when our stream stops.
        obj, sensor = make()
        later = mock.Mock()
        sensor.mcu._serial.register_response(later, "sensor_bulk_data", sensor.oid)
        obj._stop_stream()
        self.assertEqual(sensor.mcu._serial.handlers["sensor_bulk_data", sensor.oid], later)

    def test_decode_matches_the_driver_and_leaves_its_error_counter_alone(self):
        obj, sensor = make()
        settle(obj, sensor, 2)
        tap = obj.backend.raw_stop.tap
        seen = []
        tap.callback = lambda params: seen.append(tap.decode(params))
        samples = [(100, -200, 950), (0, 0, -32768), (-1234, 77, 1001)]
        sensor.block(samples)
        self.assertEqual(sensor.last_error_count, 0)
        rows = sensor.batch(obj)
        self.assertEqual(sensor.last_error_count, 1)
        self.assertEqual(seen[0], rows)
        self.assertEqual(len(rows), 2)

    def test_no_decode_before_the_driver_clock_has_two_points(self):
        obj, sensor = make()
        tap = obj.backend.raw_stop.tap
        self.assertIsNone(tap.decode({"sequence": 0, "data": b"\x00" * 6}))
        tap.snapshot_clock()
        self.assertIsNone(tap.clock)

    def test_drivers_without_raw_blocks_keep_the_batch_path(self):
        printer = FakePrinter(FakeToolhead(), make_beacon())
        sensor = types.SimpleNamespace(data_rate=3200, axes_map=[(0, 1), (1, 1), (2, 1)],
                                       batch_bulk=BatchHelper())
        printer.objects["adxl345"] = sensor
        obj = plugin.BeaconAccelHoming(FakeConfig(printer, {"accel_chip": "adxl345"},
                                                  sections=("adxl345",), name="accel_homing"))
        self.assertIn("no raw block interface", obj.backend.raw_stop.off)
        self.assertFalse(obj.backend.raw_stop.get_status()["available"])


class FastStopTest(unittest.TestCase):
    def test_first_impact_is_only_compared_then_later_homes_stop_early(self):
        for mapped in (False, True):
            with self.subTest(mapped=mapped):
                obj, sensor = make()
                settle(obj, sensor)
                attempt, log, early = home(obj, sensor, mapped)
                # Shadow: nothing was sent before the batch detector decided.
                self.assertEqual(early, 0)
                self.assertEqual(log.messages, [[HIT]])
                record = attempt.record["fast_stop"]
                self.assertEqual((record["mode"], record["decided"], record["requested"],
                                  record["agreed"]), ("shadow", True, False, True))
                self.assertEqual(record["after_onset_ms"], 0.0)
                self.assertEqual(obj.backend.raw_stop.mode, {"x": "live"})
                attempt, log, early = home(obj, sensor, mapped)
                # Live: the stop left with the raw block, the batch found the same onset.
                self.assertEqual(early, 1)
                self.assertEqual(log.messages, [[HIT]])
                self.assertEqual(attempt.reason, "impact")
                record = attempt.record["fast_stop"]
                self.assertEqual((record["mode"], record["requested"], record["agreed"]),
                                 ("live", True, True))
                self.assertEqual(attempt.record["result"], "impact")
                self.assertIn("fast stop", plugin.describe(dict(attempt.record, travel_mm=1.0)))
                obj._notice.assert_not_called()

    def test_the_batch_onset_stays_the_trigger_time(self):
        obj, sensor = make()
        settle(obj, sensor)
        home(obj, sensor)
        attempt, log = arm(obj, sensor)
        sensor.block(quiet())
        sensor.batch(obj)
        first = sensor.sequence * sensor.SAMPLES_PER_BLOCK
        sensor.block(impact())
        self.assertFalse(attempt.done)
        self.assertTrue(attempt.stop_sent)
        self.assertIsNone(attempt.onset_batch)
        sensor.batch(obj)
        self.assertTrue(attempt.done)
        self.assertAlmostEqual(obj.onset_time(attempt), sensor.time_of(first + 3), places=5)

    def test_samples_inside_the_arm_margin_never_request_a_stop(self):
        obj, sensor = make()
        settle(obj, sensor)
        home(obj, sensor)
        attempt, log = arm(obj, sensor)
        # The first sample after arm is 0.5 ms later: inside the 1 ms margin.
        sensor.block([(4000, 0, 1000)] + quiet(7))
        self.assertEqual(log.messages, [])
        self.assertFalse(attempt.raw_stop.decided)
        sensor.batch(obj)
        self.assertEqual(log.messages, [[HIT]])     # the batch detector still sees it
        obj.disarm()
        self.assertIsNone(attempt.record["fast_stop"]["agreed"])
        self.assertEqual(obj.backend.raw_stop.mode, {"x": "live"})

    def test_cruise_limit_is_read_live(self):
        obj, sensor = make()
        settle(obj, sensor)
        home(obj, sensor, mapped=True)
        attempt, log = arm(obj, sensor, mapped=True)
        sensor.block(quiet())
        sensor.batch(obj)
        sensor.block(quiet(3) + [(1500, 0, 1000)] + quiet(4))
        self.assertEqual(log.messages, [])           # 1.5 g is below the 2 g limit
        attempt.limit_raw = 1.2 / obj.backend.count_g
        sensor.block(quiet(3) + [(1500, 0, 1000)] + quiet(4))
        self.assertEqual(log.messages, [[HIT]])

    def test_live_stop_the_batch_detector_never_reaches_fails_the_home_and_switches_off(self):
        obj, sensor = make()
        settle(obj, sensor)
        home(obj, sensor)
        attempt, log = arm(obj, sensor)
        sensor.block(quiet())
        sensor.batch(obj)
        sensor.block(impact())
        self.assertEqual(log.messages, [[HIT]])
        # The batch path delivers nothing more: drop the queued block.
        sensor.ffreader.bulk_queue.pull_queue()
        endstop = plugin.BeaconAccelEndstop(obj, "x")
        endstop._dispatch = mock.Mock()
        endstop._dispatch.stop.return_value = HIT
        obj.attempt.endstop = FakeEndstop("x")
        with self.assertRaisesRegex(CommandError,
                                    "found no impact where the fast stop requested one"):
            endstop.home_wait(0.0)
        self.assertEqual(attempt.reason, "raw_stop_unconfirmed")
        self.assertEqual(attempt.record["fast_stop"]["agreed"], False)
        self.assertIn("off until restart", obj.backend.raw_stop.describe("x"))
        obj._notice.assert_called_once()
        self.assertIn("switched off until Klipper restarts", obj._notice.call_args[0][0])
        # Later homes are plain batch homes again. The real lifecycle starts a
        # new timestamp sequence before every move; the dropped block is behind it.
        obj.backend.prepare_reference()
        attempt, log, early = home(obj, sensor)
        self.assertEqual((early, log.messages), (0, [[HIT]]))
        self.assertEqual(attempt.record["fast_stop"]["mode"], "off")

    def test_home_wait_lets_the_batch_detector_reach_a_live_stop(self):
        obj, sensor = make()
        settle(obj, sensor)
        home(obj, sensor)
        attempt, log = arm(obj, sensor)
        sensor.block(quiet())
        sensor.batch(obj)
        sensor.block(impact())
        self.assertFalse(attempt.done)
        pauses = []

        def deliver():
            pauses.append(obj.reactor.now)
            if len(pauses) == 3:
                sensor.batch(obj)
        obj.reactor.on_pause = deliver
        endstop = plugin.BeaconAccelEndstop(obj, "x")
        endstop._dispatch = mock.Mock()
        endstop._dispatch.stop.return_value = HIT
        trigger_time = endstop.home_wait(0.0)
        self.assertEqual(len(pauses), 3)
        self.assertAlmostEqual(trigger_time, obj.onset_time(attempt) - obj.onset_lead(attempt))
        self.assertGreater(trigger_time, obj.onset_time(attempt) - 1.0 / RATE)
        self.assertEqual(log.messages, [[HIT]])

    def test_shadow_disagreements_switch_the_axis_off_without_failing_the_home(self):
        cases = {
            "early": ("would have stopped", lambda a: setattr(a.raw_stop, "sample_time",
                                                             a.raw_stop.sample_time - 0.002)),
            "late": ("lagged", lambda a: setattr(a.raw_stop, "sample_time",
                                                 a.raw_stop.sample_time + 0.050)),
            "missed": ("missed an impact", lambda a: setattr(a.raw_stop, "decided", False)),
        }
        for name, (text, tamper) in cases.items():
            with self.subTest(name=name):
                obj, sensor = make()
                settle(obj, sensor)
                attempt, log = arm(obj, sensor)
                for _ in range(3):
                    sensor.block(quiet())
                    sensor.batch(obj)
                sensor.block(impact())
                sensor.batch(obj)
                tamper(attempt)
                obj.disarm()
                self.assertEqual(attempt.reason, "impact")
                self.assertEqual(attempt.record["fast_stop"]["agreed"], False)
                self.assertIn(text, obj.backend.raw_stop.stopped["x"])
                self.assertNotIn("x", obj.backend.raw_stop.mode)
                self.assertEqual(obj.backend.raw_stop.homes["disagreed"], 1)
                obj._notice.assert_called_once()
                # The other axis keeps its own state.
                self.assertNotIn("y", obj.backend.raw_stop.stopped)

    def test_raw_decision_without_any_batch_impact_is_a_disagreement(self):
        obj, sensor = make()
        settle(obj, sensor)
        attempt, log = arm(obj, sensor)
        sensor.block(quiet())
        sensor.batch(obj)
        sensor.block(impact())
        sensor.ffreader.bulk_queue.pull_queue()       # the batch path never shows it
        obj.disarm()
        self.assertIsNone(attempt.reason)
        self.assertEqual(log.messages, [])
        self.assertIn("found no impact", obj.backend.raw_stop.stopped["x"])

    def test_a_data_fault_after_a_live_stop_fails_the_home_with_that_fault(self):
        obj, sensor = make()
        settle(obj, sensor)
        home(obj, sensor)
        attempt, log = arm(obj, sensor)
        sensor.block(quiet())
        sensor.batch(obj)
        sensor.block(impact())
        self.assertEqual(log.messages, [[HIT]])
        obj._sensor_fault("sample_gap")
        self.assertEqual((attempt.done, attempt.reason), (True, "sample_gap"))
        self.assertEqual(log.messages, [[HIT]])       # one stop command per move
        obj.disarm()
        self.assertIsNone(attempt.record["fast_stop"]["agreed"])
        self.assertEqual(obj.backend.raw_stop.mode, {"x": "live"})

    def test_modes_the_raw_path_cannot_reproduce_stay_on_the_batch_path(self):
        cases = {
            "notch": lambda obj, a: setattr(a, "notch", object()),
            "experiment": lambda obj, a: setattr(a, "experimental_observe", True),
            "compare": lambda obj, a: setattr(a, "mapped_compare_max_age_s", 0.04),
            "troubleshoot": lambda obj, a: setattr(obj, "troubleshoot", mock.Mock()),
            "beta": lambda obj, a: setattr(obj, "beta_capture", {"quality": {"fault": None}}),
            "gentle": lambda obj, a: setattr(obj.workflows, "gentle_homing", True),
            "magnitude": lambda obj, a: setattr(a, "vector_mode", True),
        }
        for name, change in cases.items():
            with self.subTest(name=name):
                obj, sensor = make()
                settle(obj, sensor)
                obj.backend.raw_stop.mode["x"] = "live"
                endstop = FakeEndstop("x")
                clock = obj.backend.print_time_to_clock
                attempt = plugin.Attempt(endstop, 1, 10.5, clock(10.5), 99.0, clock(99.0), 0, 1, 0,
                                         2000.0, obj.backend.count_g)
                attempt.bases, attempt.baseline = (0.0, 0.0, 1000.0), 0.0
                change(obj, attempt)
                obj.backend.raw_stop.prepare(attempt)
                self.assertIsNone(attempt.raw_stop)
                self.assertIn("batch path", attempt.raw_stop_skipped)

    def test_option_switches_the_path_off_and_reports_it(self):
        obj, sensor = make({"fast_stop": False})
        self.assertFalse(obj.backend.raw_stop.get_status()["available"])
        self.assertEqual(obj.backend.raw_stop.describe("x"), "off (fast_stop is off)")
        self.assertEqual(sensor.mcu._serial.handlers["sensor_bulk_data", sensor.oid],
                         sensor.ffreader.bulk_queue._handle_data)
        settle(obj, sensor)
        attempt, log, early = home(obj, sensor)
        self.assertEqual((early, log.messages), (0, [[HIT]]))
        self.assertEqual(attempt.record["fast_stop"], {"mode": "off", "reason": "fast_stop is off"})

    def test_status_reports_modes_and_counts(self):
        obj, sensor = make()
        status = obj.get_status(0.0)["fast_stop"]
        self.assertEqual(status["mode"], {"x": "shadow", "y": "shadow"})
        settle(obj, sensor)
        home(obj, sensor)
        home(obj, sensor)
        status = obj.get_status(0.0)["fast_stop"]
        self.assertEqual(status["mode"], {"x": "live", "y": "shadow"})
        self.assertEqual(status["homes"], {"shadow": 1, "live": 1, "disagreed": 0})
        self.assertEqual(obj.backend.raw_stop.describe("x"), "on")
        self.assertIn("checking", obj.backend.raw_stop.describe("y"))

    def test_beacon_has_no_fast_stop_state(self):
        from harness import make_homing
        obj = make_homing()
        self.assertIsNone(obj.get_status(0.0)["fast_stop"])


class ConvertViewTest(unittest.TestCase):
    def test_view_reads_through_and_keeps_writes_to_itself(self):
        sensor = FakeBulkSensor()
        view = stop._ConvertView(sensor)
        self.assertIs(view.axes_map, sensor.axes_map)
        view.last_error_count += 3
        self.assertEqual((view.last_error_count, sensor.last_error_count), (3, 0))


if __name__ == "__main__":
    unittest.main()
