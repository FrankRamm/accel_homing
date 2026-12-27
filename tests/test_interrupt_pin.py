"""Interrupt pin: the ADXL345's own interrupt output stops the homing move.

Offline contracts only. The chip and the MCU are recorders here: what is
checked is which registers and commands the host writes, the threshold it
arms, and that the batch detector stays the only judge of the home.
"""
import random
import types
import unittest
from unittest import mock

from harness import CommandError, ConfigError, FakeConfig, FakePrinter, FakeToolhead, make_beacon, plugin
import test_fast_stop as fast
import test_mcu_trigger as patched
import accel_homing_stop as stop

HIT, FREQ = patched.HIT, patched.FREQ
PIN = "toolhead:gpio21"
THRESH_ACT, ACT_CTL = stop.REG_THRESH_ACT, stop.REG_ACT_INACT_CTL
ENABLE, MAP, SOURCE = stop.REG_INT_ENABLE, stop.REG_INT_MAP, stop.REG_INT_SOURCE
POWER = stop.REG_POWER_CTL
REST_TICKS = int(round(stop.PIN_REST_TIME * FREQ))
NO_HOMES = {"mcu_first": 0, "host_first": 0, "host_only": 0, "disagreed": 0}


class Board(patched.Board):
    """A stock MCU: no adxl345_home, but oids, config commands and endstops."""
    def __init__(self, name, serial=None, endstops=True):
        super().__init__(name, serial, patched=False)
        self.endstops = endstops
        self.state = {"homing": 0, "next_clock": 0, "pin_value": 0}
        self.oids, self.callbacks, self.config = 20, [], []
        self.level = lambda: 0          # what the pin reads when no test has set it

    def lookup_query_command(self, fmt, response, oid=None, cq=None):
        self._known(fmt)

        def send(args):
            self.sent.append({"cmd": fmt.split()[0], "queue": cq, "args": list(args)})
            return dict(self.state, oid=oid, pin_value=self.state["pin_value"] or self.level())
        return types.SimpleNamespace(send=send)

    def _known(self, fmt):
        super()._known(fmt)
        if fmt.startswith("endstop_") and not self.endstops:
            raise ConfigError("Unknown command: %s" % fmt.split()[0])

    def create_oid(self):
        self.oids += 1
        return self.oids

    def register_config_callback(self, callback):
        self.callbacks.append(callback)

    def add_config_cmd(self, command, is_init=False, on_restart=False):
        self.config.append((command, on_restart))

    def seconds_to_clock(self, seconds):
        return int(round(seconds * FREQ))


class Chip(fast.FakeBulkSensor):
    """The bulk sensor fixture with the registers of Klipper's ADXL345 driver."""
    def __init__(self, rate=3200.0, axes_map=None, endstops=True):
        super().__init__(rate)
        self.mcu = Board("toolhead", self.mcu._serial, endstops)
        if axes_map is not None:
            self.axes_map = axes_map
        self.registers, self.log = {POWER: 0x08}, []
        self.source = None              # what INT_SOURCE answers, when a test fixes it
        self.failing = None             # register whose write fails
        self.slow = None                # (reactor, seconds each register access takes)
        self.wire = "int1"              # the chip output the board connects to the pin
        self.stuck = None               # a pin level that ignores the chip
        self.sticky = False             # a pin that stays high once it was raised
        self.rest = (0.5, 1.0, 1000.0)  # resting chip counts; one count is 1 mg here
        self.mcu.level = self.pin_level

    def active(self):
        """The chip's activity interrupt, as its datasheet describes it."""
        enabled = self.registers.get(ENABLE, 0) & 0x10
        axes = self.registers.get(ACT_CTL, 0)
        limit = self.registers.get(THRESH_ACT, 0) * stop.ACT_COUNTS
        return bool(enabled and any(axes & (0x40 >> axis) and abs(self.rest[axis]) > limit
                                    for axis in range(3)))

    def pin_level(self):
        if self.stuck is not None:
            return self.stuck
        output = "int2" if self.registers.get(MAP, 0) & 0x10 else "int1"
        high = self.active() and output == self.wire
        if high and self.sticky:
            self.stuck = 1
        return int(high)

    def _wait(self):
        if self.slow is not None:
            self.slow[0].now += self.slow[1]

    def set_reg(self, reg, val, minclock=0):
        self._wait()
        if reg == self.failing:
            raise CommandError("Failed to set ADXL345 register [0x%x]" % reg)
        self.log.append(("set", reg, val))
        self.registers[reg] = val

    def read_reg(self, reg):
        self._wait()
        self.log.append(("read", reg))
        if reg == SOURCE:
            return (0x82 | (0x10 if self.active() else 0)) if self.source is None else self.source
        return self.registers.get(reg, 0)


def make(options=None, sensor=None, name="adxl345 toolhead", connect=True, pin=PIN, check=True):
    """Generic owner with interrupt_pin and an X endstop whose stepper is on another MCU.

    With `check` the pin has been checked against the chip, as the first
    homing reference after a start does, and that traffic is forgotten.
    """
    sensor = sensor or Chip()
    printer = FakePrinter(FakeToolhead(), make_beacon())
    printer.objects[name] = sensor
    main = patched.Board("mcu")
    boards = {"mcu": main, "toolhead": getattr(sensor, "mcu", None)}

    def lookup_pin(description, can_invert=False, can_pullup=False, share_type=None):
        chip, _, pin_name = description.rpartition(":")
        if boards.get(chip or "mcu") is None:
            raise ConfigError("Unknown pin chip name '%s'" % chip)
        return {"chip": boards[chip or "mcu"], "chip_name": chip or "mcu", "pin": pin_name,
                "invert": 0, "pullup": 0}
    printer.objects["pins"].lookup_pin = lookup_pin
    chosen = {} if pin is None else {"interrupt_pin": pin}
    config = FakeConfig(printer, {"accel_chip": name, **chosen, **(options or {})},
                        sections=(name,), name="accel_homing")
    obj = plugin.BeaconAccelHoming(config)
    obj.fake_printer = printer
    endstop = obj.setup_pin("endstop", {"pin": "x", "invert": False, "pullup": False})
    endstop.add_stepper(patched.stepper("stepper_x", main))
    if connect:
        for callback in sensor.mcu.callbacks:   # Klipper builds the MCU config before connect
            callback()
        printer.send_event("klippy:connect")
        obj.homing_active = True
        obj.threshold_g["x"] = 2.0
        obj._notice = mock.Mock()
        obj._start_stream()
        if check:
            obj.mcu_trigger.check_wiring()
            del sensor.log[:]
            sensor.mcu.sent[:] = [m for m in sensor.mcu.sent if m["cmd"] != "endstop_query_state"]
    return obj, sensor, endstop, main


def armed(obj, sensor, endstop, lead=0.2, settle=True):
    """A settled stream and an armed X move that starts `lead` seconds from now."""
    if settle:
        fast.settle(obj, sensor)
    attempt, _log = fast.arm(obj, sensor)
    attempt.endstop = endstop
    obj.reactor.now = attempt.arm_time - lead
    obj.mcu_trigger.arm(endstop, attempt, HIT)
    return attempt


def writes(sensor):
    return [entry for entry in sensor.log if entry[0] == "set"]


class SetupTest(unittest.TestCase):
    def test_off_by_default(self):
        obj, sensor = fast.make()
        self.assertIsNone(obj.interrupt_pin)
        self.assertNotIsInstance(obj.mcu_trigger, stop.InterruptTrigger)
        self.assertEqual(obj.mcu_trigger.describe(), "off")

    def test_the_pin_becomes_an_endstop_of_the_accelerometer_mcu_on_stock_firmware(self):
        obj, sensor, endstop, main = make()
        trigger = obj.mcu_trigger
        self.assertIsInstance(trigger, stop.InterruptTrigger)
        self.assertEqual(sensor.mcu.config, [
            ("config_endstop oid=21 pin=gpio21 pull_up=0", False),
            ("endstop_home oid=21 clock=0 sample_ticks=0 sample_count=0 rest_ticks=0"
             " pin_value=0 trsync_oid=0 trigger_reason=0", True)])
        self.assertEqual(main.sent, [])
        self.assertEqual(sensor.mcu.of("adxl345_home"), [])     # the patch is not involved
        # The dispatch lives where the pin is, as with the firmware patch.
        self.assertEqual([t.get_mcu() for t in endstop._dispatch._trsyncs], [sensor.mcu, main])
        self.assertEqual(trigger.describe(), "on")
        self.assertEqual(obj.get_status(0.0)["mcu_trigger"],
                         {"enabled": True, "reason": None, "homes": NO_HOMES, "source": "interrupt_pin",
                          "pin": PIN, "output": "int1", "wired": True})
        # Until the first home the chip is left alone and nothing is armed.
        obj, sensor, endstop, main = make(check=False)
        self.assertEqual(sensor.log, [])
        self.assertEqual(obj.mcu_trigger.describe(),
                         "on (the pin is checked against the chip at the next home)")
        self.assertIsNone(obj.get_status(0.0)["mcu_trigger"]["wired"])

    def test_status_command_names_the_option(self):
        obj, sensor, endstop, main = make()
        self.assertIn("interrupt_pin", obj.mcu_trigger.HOW)
        plain, _sensor = fast.make()
        self.assertIn("mcu_trigger", plain.mcu_trigger.HOW)

    def test_one_way_to_stop_from_the_mcu_at_a_time(self):
        with self.assertRaisesRegex(ConfigError, "set mcu_trigger or interrupt_pin, not both"):
            make({"mcu_trigger": True}, connect=False)

    def test_output_is_int1_or_int2(self):
        obj, sensor, endstop, main = make({"interrupt_output": " INT2 "})
        self.assertEqual(obj.mcu_trigger.output, "int2")
        with self.assertRaisesRegex(ConfigError, "interrupt_output must be int1 or int2, not int3"):
            make({"interrupt_output": "int3"}, connect=False)
        with self.assertRaisesRegex(ConfigError, "interrupt_output needs interrupt_pin"):
            make({"interrupt_output": "int2"}, connect=False, pin=None)

    def test_only_an_adxl345_at_3200_hz_whose_mcu_has_the_pin(self):
        with self.assertRaisesRegex(ConfigError, "interrupt_pin supports adxl345 only, not lis2dw"
                                                 " toolhead. Remove interrupt_pin"):
            make(name="lis2dw toolhead", connect=False)
        with self.assertRaisesRegex(ConfigError, r"interrupt_pin needs rate: 3200 in \[adxl345 toolhead\]"):
            make(sensor=Chip(rate=1600.0), connect=False)
        with self.assertRaisesRegex(ConfigError, "interrupt_pin gpio21 is not on the MCU that reads"):
            make(pin="gpio21", connect=False)                   # the mainboard's pin
        with self.assertRaisesRegex(ConfigError, r"interrupt_pin other:gpio21 cannot be used \(Unknown"):
            make(pin="other:gpio21", connect=False)
        bare = fast.FakeBulkSensor(3200.0)                      # a driver without register access
        with self.assertRaisesRegex(ConfigError, "driver has no mcu, axes_map, set_reg and read_reg"):
            make(sensor=bare, connect=False)
        with self.assertRaisesRegex(ConfigError, "interrupt_pin needs a configured accelerometer, not"
                                                 " Beacon. Remove interrupt_pin"):
            from harness import make_homing
            make_homing(options={"interrupt_pin": "beacon:PA1"})

    def test_firmware_without_endstop_commands_is_reported_at_connect(self):
        with self.assertRaisesRegex(ConfigError, "interrupt_pin cannot be used with the firmware of the"
                                    r" accelerometer's MCU \(Unknown command: endstop_home\)"):
            make(sensor=Chip(endstops=False))


class WiringTest(unittest.TestCase):
    """Before anything is armed, the pin must be seen to follow the chip."""

    def unchecked(self, output="int1", **chip):
        sensor = Chip()
        for name, value in chip.items():
            setattr(sensor, name, value)
        return make({"interrupt_output": output}, sensor=sensor, check=False)

    def looks(self, sensor):
        return len(sensor.mcu.of("endstop_query_state"))

    def assert_off(self, obj, sensor, endstop, problem):
        self.assertIs(obj.mcu_trigger.wired, False)
        self.assertEqual(obj.mcu_trigger.stopped, "off until restart: " + problem)
        notice = obj._notice.call_args[0][0]
        self.assertIn("MCU trigger switched off until Klipper restarts: " + problem, notice)
        self.assertIn("Homing continues through the host", notice)
        self.assertEqual(sensor.registers[ENABLE], 0x00)        # the chip's interrupt is off again
        # Homes go on through the host; the chip and the pin are left alone.
        before, sent = list(sensor.log), len(sensor.mcu.sent)
        attempt = armed(obj, sensor, endstop)
        self.assertIsNone(attempt.mcu_trigger)
        self.assertEqual(attempt.mcu_trigger_skipped, obj.mcu_trigger.stopped)
        obj.mcu_trigger.check_wiring()
        self.assertEqual((sensor.log, len(sensor.mcu.sent)), (before, sent))

    def test_gravity_raises_the_chips_output_and_the_pin_follows(self):
        for output in ("int1", "int2"):
            with self.subTest(output):
                obj, sensor, endstop, main = self.unchecked(output, wire=output)
                obj.mcu_trigger.check_wiring()
                routed = 0x10 if output == "int2" else 0x00
                self.assertEqual(sensor.log, [
                    ("read", POWER),
                    ("set", ENABLE, 0x00), ("read", SOURCE),                    # off: the pin is low
                    ("set", THRESH_ACT, 1), ("set", ACT_CTL, 0x70),             # gravity is over 62.5 mg
                    ("set", ENABLE, 0x00), ("read", SOURCE), ("set", MAP, routed),
                    ("set", ENABLE, 0x10),                                      # raised: the pin is high
                    ("set", ENABLE, 0x00), ("read", SOURCE)])                   # off: the pin is low again
                self.assertEqual(self.looks(sensor), 3)
                self.assertIs(obj.mcu_trigger.wired, True)
                self.assertEqual(obj.mcu_trigger.describe(), "on")
                obj._notice.assert_not_called()
                self.assertEqual(sensor.mcu.of("endstop_home"), [])             # nothing was armed for it
                # It is done once per start.
                before = list(sensor.log)
                obj.mcu_trigger.check_wiring()
                self.assertEqual(sensor.log, before)
                self.assertIsNotNone(armed(obj, sensor, endstop).mcu_trigger)

    def test_pin_on_the_chips_other_output_names_the_setting(self):
        obj, sensor, endstop, main = self.unchecked("int1", wire="int2")
        obj.mcu_trigger.check_wiring()
        self.assert_off(obj, sensor, endstop, "toolhead:gpio21 follows the chip's int2 output, not int1;"
                                              " set interrupt_output: int2")
        obj, sensor, endstop, main = self.unchecked("int2", wire="int1")
        obj.mcu_trigger.check_wiring()
        self.assertIn("set interrupt_output: int1", obj.mcu_trigger.stopped)

    def test_pin_that_is_not_the_chips_output(self):
        obj, sensor, endstop, main = self.unchecked(wire=None)
        obj.mcu_trigger.check_wiring()
        self.assertEqual(self.looks(sensor), 1 + 2 * stop.WIRING_LOOKS)
        self.assert_off(obj, sensor, endstop, "toolhead:gpio21 does not follow the chip's interrupt output")

    def test_pin_that_is_high_by_itself(self):
        obj, sensor, endstop, main = self.unchecked(stuck=1)
        obj.mcu_trigger.check_wiring()
        self.assertNotIn(("set", THRESH_ACT, 1), sensor.log)        # the chip's output was never raised
        self.assert_off(obj, sensor, endstop, "toolhead:gpio21 reads high while the chip's interrupt is off")

    def test_pin_that_does_not_come_down_again(self):
        obj, sensor, endstop, main = self.unchecked(sticky=True)
        obj.mcu_trigger.check_wiring()
        self.assert_off(obj, sensor, endstop,
                        "toolhead:gpio21 stays high after the chip's interrupt was cleared")

    def test_a_chip_that_is_not_measuring_yet_is_checked_at_the_next_move(self):
        obj, sensor, endstop, main = self.unchecked()
        sensor.registers[POWER] = 0x00
        obj.mcu_trigger.check_wiring()
        self.assertEqual(sensor.log, [("read", POWER)])
        self.assertIsNone(obj.mcu_trigger.wired)
        obj._notice.assert_not_called()
        attempt = armed(obj, sensor, endstop)
        self.assertIsNone(attempt.mcu_trigger)
        self.assertEqual(attempt.mcu_trigger_skipped, "the pin has not been checked against the chip yet")
        self.assertEqual(sensor.log, [("read", POWER)])
        obj.disarm()
        sensor.registers[POWER] = 0x08
        obj.mcu_trigger.check_wiring()
        self.assertIs(obj.mcu_trigger.wired, True)

    def test_a_check_that_cannot_run_never_fails_a_home(self):
        obj, sensor, endstop, main = self.unchecked()
        sensor.failing = THRESH_ACT
        obj.mcu_trigger.check_wiring()                              # does not raise
        self.assert_off(obj, sensor, endstop, "the wiring check could not run (Failed to set ADXL345"
                                              " register [0x24])")
        obj, sensor, endstop, main = self.unchecked()
        obj.mcu_trigger.query_cmd = types.SimpleNamespace(send=mock.Mock(side_effect=CommandError("lost")))
        obj.mcu_trigger.check_wiring()
        self.assertIn("the wiring check could not run (lost)", obj.mcu_trigger.stopped)

    def test_every_homing_reference_asks_for_it_before_anything_else(self):
        obj, sensor, endstop, main = self.unchecked()
        order = []
        obj.mcu_trigger.check_wiring = lambda: order.append("wiring")
        obj.stall_guard.enter = mock.Mock(side_effect=lambda: order.append("reference") or 1 / 0)
        obj.session_axes = {"x": object()}
        with self.assertRaises(ZeroDivisionError):
            obj._prepare_reference()
        self.assertEqual(order, ["wiring", "reference"])
        # Without the option there is nothing to check.
        plain, _sensor = fast.make()
        self.assertIsNone(plain.mcu_trigger.check_wiring())


class ArmTest(unittest.TestCase):
    def test_programs_the_chip_at_rest_then_watches_the_pin(self):
        obj, sensor, endstop, main = make()
        attempt = armed(obj, sensor, endstop)
        # One count is 1 mg here; resting reading 0.5, threshold 2 g: 126 steps of 16 counts.
        self.assertEqual(sensor.log, [("set", ENABLE, 0x00), ("set", THRESH_ACT, 126),
                                      ("set", ACT_CTL, 0x40), ("set", MAP, 0x00), ("read", SOURCE),
                                      ("set", ENABLE, 0x10), ("read", SOURCE)])
        sent = sensor.mcu.of("endstop_home")
        self.assertEqual(len(sent), 1)
        clock = int(round((attempt.arm_time + stop.MCU_ARM_DELAY) * FREQ))
        self.assertEqual(sent[0]["args"], [21, clock, 15, 4, REST_TICKS, 1,
                                           endstop._dispatch.get_oid(), HIT])
        self.assertIs(sent[0]["queue"], obj.trigger_queues[sensor.mcu])
        self.assertEqual(main.of("endstop_home"), [])
        self.assertEqual(attempt.mcu_trigger["steps"], 126)
        obj._notice.assert_not_called()

    def test_a_move_that_starts_too_soon_is_left_to_the_host(self):
        obj, sensor, endstop, main = make()
        attempt = armed(obj, sensor, endstop, lead=0.060)
        self.assertIsNone(attempt.mcu_trigger)
        self.assertEqual(attempt.mcu_trigger_skipped,
                         "the move starts in 60 ms, too soon to set the chip up")
        self.assertEqual(sensor.log, [])
        self.assertEqual(sensor.mcu.of("endstop_home"), [])
        self.assertIsNone(obj.mcu_trigger.stopped)

    def test_a_chip_that_answers_slowly_gets_the_pin_check_in_the_future(self):
        obj, sensor, endstop, main = make()
        sensor.slow = (obj.reactor, 0.040)                      # seven accesses: 280 ms
        attempt = armed(obj, sensor, endstop)
        late = attempt.arm_time - 0.2 + 7 * 0.040               # the move has already started
        clock = sensor.mcu.of("endstop_home")[0]["args"][1]
        self.assertEqual(clock, int(round((late + stop.PIN_LEAD) * FREQ)))

    def test_follows_the_drivers_axis_and_the_boards_output(self):
        g = fast.SCALE
        sensor = Chip(axes_map=[(1, -g), (0, g), (2, g)])       # the detector's X is the chip's -Y
        sensor.wire = "int2"
        obj, sensor, endstop, main = make({"interrupt_output": "int2"}, sensor=sensor)
        armed(obj, sensor, endstop)
        self.assertEqual(writes(sensor), [("set", ENABLE, 0x00), ("set", THRESH_ACT, 126),
                                          ("set", ACT_CTL, 0x20), ("set", MAP, 0x10),
                                          ("set", ENABLE, 0x10)])
        sensor = Chip(axes_map=[(2, g), (0, g), (1, g)])
        obj, sensor, endstop, main = make(sensor=sensor)
        armed(obj, sensor, endstop)
        self.assertIn(("set", ACT_CTL, 0x10), sensor.log)

    def test_every_reading_the_chip_fires_on_is_over_the_batch_limit(self):
        rng = random.Random(11)
        obj, sensor, endstop, main = make()
        fast.settle(obj, sensor)
        seen = {"armed": 0, "beyond": 0}
        for _ in range(400):
            # mm/s^2 per chip count, either sign: from 1 mg to the ADXL345's 3.8 mg.
            scale = rng.choice((-1, 1)) * rng.uniform(9.8, 37.5)
            sensor.axes_map = [(0, scale), (1, scale), (2, scale)]
            attempt, _log = fast.arm(obj, sensor)
            attempt.endstop = endstop
            attempt.baseline = rng.uniform(-300.0, 300.0)
            attempt.configured_limit_raw = attempt.limit_raw = rng.uniform(300.0, 9000.0)
            obj.reactor.now = attempt.arm_time - 0.2
            obj.mcu_trigger.arm(endstop, attempt, HIT)
            per_count = scale / stop.GRAVITY / obj.backend.count_g
            if attempt.mcu_trigger is None:
                seen["beyond"] += 1
                self.assertIn("no usable threshold", attempt.mcu_trigger_skipped)
                self.assertGreater(attempt.limit_raw + abs(attempt.baseline),
                                   255 * stop.ACT_COUNTS * abs(per_count))
            else:
                seen["armed"] += 1
                steps = attempt.mcu_trigger["steps"]
                self.assertTrue(1 <= steps <= 255, steps)
                counts = steps * stop.ACT_COUNTS
                for value in (counts, -counts, counts + 40, -counts - 40):
                    self.assertGreater(abs(value * per_count - attempt.baseline), attempt.limit_raw)
                # And it is not looser than one step: a step lower could fire below the limit.
                lower = (steps - 1) * stop.ACT_COUNTS
                self.assertLessEqual(min(abs(sign * lower * per_count - attempt.baseline)
                                         for sign in (1, -1)), attempt.limit_raw)
            obj.disarm()
        self.assertGreater(min(seen.values()), 20, seen)

    def test_a_limit_beyond_the_chips_threshold_is_left_to_the_host(self):
        obj, sensor, endstop, main = make()
        fast.settle(obj, sensor)
        attempt, _log = fast.arm(obj, sensor)
        attempt.endstop = endstop
        attempt.configured_limit_raw = attempt.limit_raw = 4100.0       # 4.1 g at 1 mg per count
        obj.mcu_trigger.arm(endstop, attempt, HIT)
        self.assertIsNone(attempt.mcu_trigger)
        self.assertEqual(attempt.mcu_trigger_skipped,
                         "no usable threshold for this move (it needs step 257 of the chip's 255)")
        self.assertEqual(sensor.log, [])
        self.assertEqual(sensor.mcu.of("endstop_home"), [])
        self.assertIsNone(obj.mcu_trigger.stopped)              # the next move may fit again
        obj.disarm()
        self.assertEqual(attempt.record["mcu_trigger"], {
            "armed": False, "reason": attempt.mcu_trigger_skipped, "source": "interrupt_pin"})

    def test_a_cruise_threshold_does_not_lower_the_chips_threshold(self):
        obj, sensor, endstop, main = make()
        fast.settle(obj, sensor)
        attempt, _log = fast.arm(obj, sensor)
        attempt.endstop = endstop
        attempt.limit_raw = 800.0                    # the batch detector has switched down
        obj.reactor.now = attempt.arm_time - 0.2
        obj.mcu_trigger.arm(endstop, attempt, HIT)
        self.assertIn(("set", THRESH_ACT, 126), sensor.log)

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
                obj.troubleshoot = None
                obj.disarm()
                self.assertEqual(sensor.log, [])                 # the chip was never touched
                self.assertEqual(sensor.mcu.of("endstop_home"), [])

    def test_a_chip_over_the_threshold_at_rest_is_left_to_the_host_until_restart(self):
        obj, sensor, endstop, main = make()
        sensor.source = 0x92                         # activity, with data-ready and watermark
        attempt = armed(obj, sensor, endstop)
        self.assertIsNone(attempt.mcu_trigger)
        self.assertEqual(obj.mcu_trigger.stopped, "off until restart: the chip reported a reading over"
                                                  " the threshold with the toolhead at rest")
        self.assertEqual(writes(sensor)[-1], ("set", ENABLE, 0x00))
        self.assertEqual([m["args"] for m in sensor.mcu.of("endstop_home")], [[21, 0, 0, 0, 0, 0, 0, 0]])
        self.assertIn("X MCU trigger switched off until Klipper restarts", obj._notice.call_args[0][0])
        self.assertIn("Homing continues through the host", obj._notice.call_args[0][0])
        obj.disarm()
        self.assertEqual(attempt.record["mcu_trigger"]["reason"], obj.mcu_trigger.stopped)
        # Data-ready and watermark alone are not an event of the interrupt.
        obj, sensor, endstop, main = make()
        sensor.source = 0x82
        self.assertIsNotNone(armed(obj, sensor, endstop).mcu_trigger)

    def test_a_register_that_does_not_take_never_fails_the_home(self):
        obj, sensor, endstop, main = make()
        sensor.failing = THRESH_ACT
        attempt = armed(obj, sensor, endstop)
        self.assertIsNone(attempt.mcu_trigger)
        self.assertIn("the chip's interrupt could not be set up (Failed to set ADXL345 register [0x24])",
                      obj.mcu_trigger.stopped)
        self.assertEqual(writes(sensor), [("set", ENABLE, 0x00), ("set", ENABLE, 0x00)])
        # The next move of this run does not try again.
        obj.disarm()
        before = list(sensor.log)
        later = armed(obj, sensor, endstop, settle=False)
        self.assertIsNone(later.mcu_trigger)
        self.assertEqual(sensor.log, before)

    def test_dispatch_elsewhere_is_not_armed(self):
        obj, sensor, endstop, main = make()
        attempt = armed(obj, sensor, endstop)
        other = plugin.BeaconAccelEndstop(obj, "y")
        other._dispatch = plugin.mcu.TriggerDispatch(main)
        obj.mcu_trigger.arm(other, attempt, HIT)
        self.assertEqual(attempt.mcu_trigger_skipped, "the homing dispatch is not on the accelerometer MCU")


class StopTest(unittest.TestCase):
    """The pin has stopped the move; the batch detector judges it."""

    def fired(self, sensor, when):
        sensor.mcu.state.update(pin_value=1, next_clock=int(round(when * FREQ)) + REST_TICKS)

    def impact(self, obj, sensor):
        """Travel, then the contact, to the batch detector; returns its onset sample time."""
        for _ in range(2):
            sensor.block(fast.quiet())
            sensor.batch(obj)
        start = sensor.sequence * sensor.SAMPLES_PER_BLOCK
        sensor.block(fast.quiet(3) + [(2400, 0, 1000)] + fast.quiet(4))
        sensor.batch(obj)
        return sensor.time_of(start + 3)

    def test_confirmed_stop_is_an_ordinary_impact(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        onset = self.impact(obj, sensor)
        self.assertEqual(attempt.reason, "impact")
        self.fired(sensor, onset + 0.0005)
        obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        record = attempt.record
        self.assertEqual(record["result"], "impact")
        # The MCU clock of this fixture ticks in microseconds; a sample period is 312.5.
        self.assertAlmostEqual(record["mcu_trigger"].pop("after_onset_ms"), 0.5, delta=0.002)
        self.assertEqual(record["mcu_trigger"], {
            "armed": True, "fired": True, "value": None, "first": "mcu",
            "agreed": True, "source": "interrupt_pin", "threshold_steps": 126})
        self.assertAlmostEqual(record["onset_time_s"], onset, places=5)
        self.assertIn("MCU stop", plugin.describe(dict(record, travel_mm=30.0)))
        self.assertEqual(obj.mcu_trigger.homes["mcu_first"], 1)
        # Afterwards the pin is no longer watched and the interrupt is off it.
        self.assertEqual(sensor.mcu.of("endstop_home")[-1]["args"], [21, 0, 0, 0, 0, 0, 0, 0])
        self.assertEqual(sensor.log[-1], ("set", ENABLE, 0x00))
        obj._notice.assert_not_called()

    def test_host_that_stopped_first_is_counted_as_such(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        self.impact(obj, sensor)
        self.fired(sensor, attempt.request_time + 0.004)
        obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        self.assertEqual(attempt.record["mcu_trigger"]["first"], "host")
        self.assertNotIn("MCU stop", plugin.describe(dict(attempt.record, travel_mm=30.0)))
        self.assertEqual(obj.mcu_trigger.homes, dict(NO_HOMES, host_first=1))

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
        # The next move of this run is left to the host, and the chip is not armed again.
        obj.homing_active = True
        before = list(sensor.log)
        later = armed(obj, sensor, endstop)
        self.assertIsNone(later.mcu_trigger)
        self.assertEqual(sensor.log, before)

    def test_stop_before_the_batch_onset_sample_rejects_that_home(self):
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
        self.assertAlmostEqual(attempt.record["mcu_trigger"]["after_onset_ms"], -3.0, delta=0.002)
        self.assertEqual(obj.mcu_trigger.homes["disagreed"], 1)

    def test_pin_that_stayed_low_changes_nothing(self):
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

    def test_a_note_of_an_earlier_home_is_not_taken_for_this_one(self):
        # The pin is set, but the MCU's note of when it first saw that is older
        # than this move: it has not stopped it.
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        self.impact(obj, sensor)
        self.fired(sensor, attempt.arm_time - 4.0)
        obj.mcu_trigger.await_validation(attempt)
        obj.disarm()
        self.assertEqual(attempt.record["result"], "impact")
        self.assertEqual(attempt.record["mcu_trigger"]["fired"], False)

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

    def test_a_chip_that_cannot_be_switched_off_afterwards_never_fails_a_home(self):
        obj, sensor, endstop, main = make({"fast_stop": False})
        attempt = armed(obj, sensor, endstop)
        self.impact(obj, sensor)
        sensor.failing = ENABLE
        with self.assertLogs(level="ERROR"):
            obj.disarm()
        self.assertEqual(attempt.record["result"], "impact")


if __name__ == "__main__":
    unittest.main()
