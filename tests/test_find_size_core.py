"""ACCEL_HOMING_FIND_SIZE against the real endstop module, offline.

The plugin's own session, resting reading, arming, detector and move-end
bookkeeping run unchanged. The native homing move, MCU motion, sensor data
and toolhead are stubs: one axis between two fixed stops, an impact sample at
each contact. This does not validate real impacts, timing or printer motion.
"""
import collections
import types
import unittest
from unittest import mock

from harness import CommandError, FakeToolhead, batch, counts, make_homing, stationary_stream
from test_workflows import GCmd
import accel_homing_workflows as workflows_module

STEP = 0.0125
Info = collections.namedtuple("Info", "speed position_endstop retract_speed retract_dist "
                                      "positive_dir second_homing_speed")


class Stepper:
    def __init__(self, name, board):
        self.name, self.board, self.mcu_position = name, board, 0

    def get_name(self):
        return self.name

    def get_mcu(self):
        return self.board

    def is_active_axis(self, axis):
        return self.name == "stepper_" + axis

    def get_step_dist(self):
        return STEP

    def get_mcu_position(self):
        return self.mcu_position


class Board:
    def alloc_command_queue(self):
        return object()

    def lookup_command(self, fmt, cq=None):
        return types.SimpleNamespace(send=lambda args: None)


class Kin:
    def __init__(self):
        board = Board()
        self.limits = [(1.0, -1.0), (1.0, -1.0), (0.0, 300.0)]
        self.steppers = [Stepper("stepper_" + axis, board) for axis in "xyz"]
        self.dual_carriage_axis, self.rails = None, []

    def get_steppers(self):
        return self.steppers

    def calc_position(self, moved):
        return [moved["stepper_" + axis] for axis in "xyz"]

    def get_status(self, eventtime):
        return {"homed_axes": "".join(axis for axis, limits in zip("xyz", self.limits)
                                      if limits[0] <= limits[1])}


class Toolhead(FakeToolhead):
    def __init__(self, accel, kin):
        super().__init__(accel, kin)
        self.position, self.world = [150.0, 100.0, 20.0, 0.0], None

    def get_position(self):
        return list(self.position)

    def set_position(self, position, homing_axes=""):
        self.position = list(position)

    def check_busy(self, eventtime):
        return 0.0, 10.0, True

    def get_status(self, eventtime):
        return self.kin.get_status(eventtime)

    def manual_move(self, coord, speed):
        super().manual_move(coord, speed)
        for index, value in enumerate(coord):
            if value is None:
                continue
            low, high = self.kin.limits[index]
            if not low <= value <= high:
                raise CommandError("Move out of range")
            stepper = self.kin.steppers[index]
            stepper.mcu_position += round((value - self.position[index]) / STEP)
            self.world.commanded["xyz"[index]] += value - self.position[index]
            self.position[index] = value


class Rail:
    def __init__(self, endstop, name, bounds):
        self.endstop, self.name, self.bounds = endstop, name, bounds
        self.info = Info(100.0, bounds[0], 100.0, 0.0, False, 100.0)

    def get_endstops(self):
        return [(self.endstop, self.name)]

    def get_homing_info(self):
        return self.info

    def get_range(self):
        return self.bounds

    def get_name(self):
        return self.name


class Line:
    def __init__(self):
        self.enabled, self.enable = True, object()

    def is_motor_enabled(self):
        return self.enabled

    def motor_enable(self, print_time):
        self.enabled = True

    def motor_disable(self, print_time):
        self.enabled = False


class Homing:
    def __init__(self, printer):
        self.printer = printer

    def set_axes(self, axes):
        self.axes = list(axes)


class HomingMove:
    """Klipper's event and endstop sequence around a simulated move."""
    world = None

    def __init__(self, printer, endstops, toolhead=None):
        self.printer, self.endstops = printer, endstops
        self.toolhead = printer.lookup_object("toolhead")
        self.stepper_positions = []

    def get_mcu_endstops(self):
        return [endstop for endstop, _name in self.endstops]

    def homing_move(self, movepos, speed, probe_pos=False):
        world, core = self.world, self.world.core
        self.printer.send_event("homing:homing_move_begin", self)
        start = self.toolhead.get_position()
        index = next(i for i in range(2) if movepos[i] != start[i])
        axis, distance = "xy"[index], abs(movepos[index] - start[index])
        direction = 1 if movepos[index] > start[index] else -1
        low, high = self.toolhead.kin.limits[index]
        if not low <= movepos[index] <= high:
            raise CommandError("Move out of range")
        endstop, name = self.endstops[0]
        steppers = endstop.get_steppers()
        print_time = self.toolhead.get_last_move_time() + 0.010
        endstop.home_start(print_time, 0, 0, 0)
        core.attempt.motion_seen = world.motion_seen
        low, high = world.stops[axis]
        free = high - world.commanded[axis] if direction > 0 else world.commanded[axis] - low
        world.searches.append((axis, direction, distance, round(free, 6), core.threshold_g[axis],
                               core.attempt.cruise_limit_raw))
        hit = free <= distance and not world.silent
        core.reactor.now = print_time + min(free, distance) / speed
        if hit:
            impact = [0, 0, counts(1.0)]
            impact[index] = counts(-12.0 * direction)
            core._inspect(batch(round(core.reactor.now * 1000.0),
                                [tuple(impact)] + [(0, 0, counts(1.0))] * 7,
                                receive_time=core.reactor.now))
        trigger_time = endstop.home_wait(core.reactor.now + 0.2)
        trigger = free if hit else distance
        halt = trigger + (world.push if hit else 0.0)
        for stepper in steppers:
            begin = stepper.mcu_position
            stepper.mcu_position += round(direction * halt / STEP)
            self.stepper_positions.append(types.SimpleNamespace(
                stepper=stepper, stepper_name=stepper.get_name(), start_pos=begin,
                trig_pos=begin + round(direction * trigger / STEP), halt_pos=stepper.mcu_position))
        world.commanded[axis] += direction * halt
        start[index] += direction * halt
        self.toolhead.set_position(start)
        error = None if trigger_time > 0.0 else "No trigger on %s after full movement" % name
        try:
            self.printer.send_event("homing:homing_move_end", self)
        except CommandError as exc:
            error = error or str(exc)
        if error is not None:
            raise CommandError(error)
        return start


def native_g28(self, gcmd):
    raise AssertionError("find size must not run G28")


class World:
    def __init__(self):
        kin = Kin()
        core = make_homing(kin=kin, connect=False, toolhead_cls=Toolhead)
        self.core, printer = core, core.fake_printer
        printer.objects["toolhead"].world = self
        core.workflows.kinematics_name = "cartesian"
        self.output = []
        gcode = printer.objects["gcode"]
        gcode.respond_info = self.output.append
        gcode.create_gcode_command = lambda command, commandline, params: GCmd(command, commandline, **params)
        printer.lookup_objects = lambda module=None: list(printer.objects.items())
        printer.objects["homing"] = types.SimpleNamespace(printer=printer)
        self.lines = {stepper.name: Line() for stepper in kin.steppers}
        printer.objects["stepper_enable"] = types.SimpleNamespace(lookup_enable=self.lines.__getitem__)
        self.rails = {}
        for stepper, axis, length in zip(kin.steppers, "xy", (300.0, 200.0)):
            endstop = core.setup_pin("endstop", {"pin": axis, "invert": False, "pullup": False})
            endstop.add_stepper(stepper)
            self.rails[axis] = Rail(endstop, "stepper_" + axis, (0.0, length))
            kin.rails.append(self.rails[axis])
        printer.send_event("klippy:connect")
        core.homing_active = False
        self.stops = {"x": (0.0, 299.4), "y": (0.0, 199.2)}
        self.commanded = {"x": 151.0, "y": 100.0, "z": 20.0}
        self.push, self.motion_seen, self.silent, self.searches = 0.25, True, False, []
        HomingMove.world = self
        stationary_stream(core)
        core.reactor.now = 10.0

    def find(self, **params):
        with mock.patch.object(workflows_module, "_PRINTER_G28", native_g28):
            self.core.fake_printer.commands["ACCEL_HOMING_FIND_SIZE"](GCmd(CENTERED=1, **params))
        return self.core.workflows.last_result

    def assert_idle(self, test, motors):
        core = self.core
        test.assertIsNone(core.workflows.session)
        test.assertFalse(core.homing_active)
        test.assertIsNone(core.attempt)
        test.assertIs(core.rails_by_axis["x"], self.rails["x"])
        test.assertEqual(core.toolhead.kin.limits, [(1.0, -1.0), (1.0, -1.0), (0.0, 300.0)])
        test.assertEqual(core.toolhead.accel, 20000.0)
        test.assertEqual(core.back_off_dist, {"x": 5.0, "y": 5.0})
        test.assertEqual({name: line.enabled for name, line in self.lines.items()},
                         {"stepper_x": motors, "stepper_y": motors, "stepper_z": True})


class FindSizeCoreTests(unittest.TestCase):
    def test_real_session_accepts_searches_in_both_directions(self):
        world = World()
        result = world.find(AXIS="X")
        self.assertEqual(result["result"], "complete")
        # (axis, direction, search limit, free travel, threshold, cruise limit)
        self.assertEqual(world.searches, [
            ("x", -1, 200.0, 151.0, 8.0, None), ("x", 1, 320.0, 294.65, 8.0, None),
            ("x", -1, 320.0, 294.65, 8.0, None), ("x", 1, 320.0, 294.65, 8.0, None),
            ("x", -1, 320.0, 294.65, 8.0, None)])
        self.assertAlmostEqual(result["size_mm"], 299.4, places=6)
        self.assertAlmostEqual(result["spread_mm"], 0.0, places=6)
        self.assertEqual(result["proposed"]["position_max"], 299.4)
        self.assertAlmostEqual(world.commanded["x"], 149.7, places=6)
        record = world.core.last["x"]
        self.assertEqual((record["pass"], record["result"], record["impact_metric"]),
                         (1, "impact", "selected_axis"))
        world.assert_idle(self, motors=True)
        self.assertEqual(world.core.fake_printer.objects["configfile"].saved, {})

    def test_y_axis_and_sample_count(self):
        world = World()
        result = world.find(AXIS="Y", SAMPLES=3)
        self.assertEqual([search[:2] for search in world.searches],
                         [("y", -1), ("y", 1), ("y", -1), ("y", 1)])
        self.assertAlmostEqual(result["size_mm"], 199.2, places=6)
        self.assertAlmostEqual(world.commanded["y"], 99.6, places=6)
        self.assertEqual(world.commanded["x"], 151.0)
        world.assert_idle(self, motors=True)

    def test_selected_axis_impact_without_motion_proof_is_rejected(self):
        world = World()
        world.motion_seen = False
        with self.assertRaisesRegex(CommandError, "no new valid impact"):
            world.find(AXIS="X")
        self.assertEqual(len(world.searches), 1)
        world.assert_idle(self, motors=False)

    def test_missed_far_stop_ends_with_motors_released(self):
        world = World()
        world.stops["x"] = (0.0, 340.0)
        with self.assertRaisesRegex(CommandError, "No trigger"):
            world.find(AXIS="X")
        self.assertEqual(len(world.searches), 2)
        self.assertIn("accel_homing: X search moved its full 320.0 mm without a detected impact",
                      "\n".join(world.output))
        self.assertEqual(world.core.workflows.last_result["result"], "aborted")
        world.assert_idle(self, motors=False)

    def test_configured_cruise_threshold_is_not_armed(self):
        world = World()
        world.core.cruise_threshold_set, world.core.cruise_threshold_g = {"x"}, {"x": 2.0, "y": 0.0}
        self.assertEqual(world.core.workflows.cruise_threshold("x"), 2.0)
        world.find(AXIS="X", SAMPLES=2)
        self.assertEqual({search[5] for search in world.searches}, {None})


if __name__ == "__main__":
    unittest.main()
