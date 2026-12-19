"""Offline ACCEL_HOMING_FIND_SIZE tests. No printer or host services used.

The native move is synthetic: one axis with two fixed stops in a physical
frame, a trigger a little after each contact and a commanded push after it.
It checks the workflow's accounting and state boundaries, not real impacts.
"""
import collections
import contextlib
import json
import types
import unittest
from unittest import mock

from harness import CommandError
from test_workflows import BACK_OFF, GCmd, Rail, Rig, workflow_module
import accel_homing_find_size as find_size

POLICY = "absolute_after_reference_subtraction_v1"


class NativeHoming:
    """Only what the workflow needs from the native homing state."""
    def __init__(self, printer):
        self.rig, self.toolhead = printer, printer.toolhead

    def set_axes(self, axes):
        self.axes = list(axes)

    def _set_homing_accel(self, accel, pre_homing):
        self.rig.rail_accel_calls.append((accel, pre_homing))
        # Kalico resets to the configured default, not to the live limit.
        self.rig.toolhead.accel = accel if pre_homing else 50000.0

    def _set_homing_current(self, axes, pre_homing):
        for axis in axes:
            self.toolhead.get_active_rails_for_axis(axis)
        self.rig.current_calls.append((list(axes), pre_homing))


class NativeMove:
    """Klipper's constructor: the toolhead is optional."""
    def __init__(self, printer, endstops, toolhead=None):
        self.rig, self.endstops = printer, endstops
        self.stepper_positions = []

    def homing_move(self, target, speed, probe_pos=False):
        rig, owner, session = self.rig, self.rig.owner, self.rig.workflow.session
        axis = session["axis"]
        index = "xy".index(axis)
        direction = 1 if target[index] > 0 else -1
        rig.searches.append({
            "phase": session["phase"], "direction": direction, "distance": abs(target[index]),
            "speed": speed, "probe_pos": probe_pos, "accel": rig.toolhead.accel,
            "back_off": dict(owner.back_off_dist), "threshold": owner.threshold_g[axis],
            "cruise": rig.workflow.cruise_threshold(axis),
            "rail": owner.rails_by_axis[axis], "limits": rig.toolhead.kin.limits[index],
            "start": rig.toolhead.position[index], "others": rig.toolhead.position[2:],
            "in_home": (rig.workflow.in_home, rig.workflow.home_axis)})
        if rig.on_search:
            rig.on_search(len(rig.searches))
        item = rig.search_results.popleft() if rig.search_results else {}
        low, high = rig.stops[axis]
        free = high - rig.commanded[axis] if direction > 0 else rig.commanded[axis] - low
        distance = item.get("distance", free + rig.trigger_delay_mm)
        if distance > abs(target[index]):
            raise CommandError("No trigger on %s after full movement" % axis)
        trigger = direction * distance
        halt = trigger + direction * item.get("push", rig.push_mm)
        for stepper in rig.toolhead.kin.get_steppers():
            if not stepper.is_active_axis(axis):
                continue
            factor = -1 if axis == "y" and stepper.name == "stepper_y" else 1
            start = stepper.mcu_position
            stepper.mcu_position += round(halt * factor / stepper.get_step_dist())
            self.stepper_positions.append(types.SimpleNamespace(
                stepper=stepper, stepper_name=stepper.name, start_pos=start,
                trig_pos=start + round(trigger * factor / stepper.get_step_dist()),
                halt_pos=stepper.mcu_position))
        if item.get("drop_stepper"):
            self.stepper_positions.pop()
        # Steps the motor loses against the stop shift the commanded frame.
        rig.commanded[axis] += halt - direction * item.get("lost", 0.0)
        owner.last[axis] = {"axis": axis, "pass": 1, "result": item.get("result", "impact"),
                            "impact_metric": item.get("metric", rig.metric), "polarity_policy": POLICY,
                            "motion_seen": item.get("motion_seen", True),
                            "trigger_travel_mm_signed": trigger, "halt_travel_mm_signed": halt,
                            "onset_g": 8.0, "impact_peak_g": 9.0}
        rig.toolhead.position[index] += halt
        return list(rig.toolhead.position)


class KalicoHoming(NativeHoming):
    def __init__(self, printer, gcmd):
        super().__init__(printer)
        printer.native_commands.append(gcmd.get_commandline())


class KalicoMove(NativeMove):
    """Kalico's constructor: toolhead and G28 command are required."""
    def __init__(self, printer, endstops, toolhead, gcmd):
        super().__init__(printer, endstops)
        if toolhead is not printer.toolhead:
            raise AssertionError("native move needs the printer's toolhead")
        printer.native_commands.append(gcmd.get_commandline())


class FindSizeRig(Rig):
    def __init__(self, options=None, positive=False, low=0.0, stops=(0.0, 299.4), centre=151.0):
        super().__init__(options)
        self.stops = {"x": stops, "y": (0.0, 199.2)}
        self.commanded = {"x": centre, "y": 100.0}
        self.trigger_delay_mm, self.push_mm, self.metric = 0.05, 0.25, "selected_axis"
        self.search_results = collections.deque()
        self.searches, self.rail_accel_calls, self.current_calls = [], [], []
        self.native_commands = []
        self.on_search = None
        self.owner._uses_vector_detector = lambda axis: False
        self.owner._handle_rails_begin = self.rails_begin
        self.owner._end_session = self.end_search
        self.set_rail("x", positive=positive, low=low)
        self.set_rail("y", span=200.0)
        self.physical_moves = []
        manual_move = self.toolhead.manual_move

        def move(coords, speed):
            before = list(self.toolhead.position)
            manual_move(coords, speed)
            for index, axis in enumerate("xy"):
                self.commanded[axis] += self.toolhead.position[index] - before[index]
            self.physical_moves.append({"limits": list(self.toolhead.kin.limits[:2]), "speed": speed,
                                        "delta": self.toolhead.position[0] - before[0]})
        self.toolhead.manual_move = move

    def set_rail(self, axis, positive=False, low=0.0, span=300.0, endstop=None):
        rail = Rail(positive=positive, bounds=(low, low + span), endstop=endstop)
        rail.info.second_homing_speed, rail.info.accel = rail.info.speed, None
        steppers = [s for s in self.toolhead.kin.get_steppers() if s.is_active_axis(axis)]
        endstop_object = types.SimpleNamespace(get_steppers=lambda: steppers)
        self.owner.endstops[axis] = endstop_object
        rail.get_endstops = lambda: [(endstop_object, "accelerometer_" + axis)]
        self.owner.rails_by_axis[axis] = rail
        return rail

    def rails_begin(self, state, rails):
        axis = self.workflow.session["axis"]
        self.workflow.check_home_axes({axis: rails[0]})
        self.owner._end_session()
        self.owner.rails_by_axis[axis] = rails[0]
        self.owner.homing_active = True
        self.owner._limit_accel()

    def end_search(self):
        self.end_session()
        self.owner._restore_accel()

    @contextlib.contextmanager
    def native(self, current=False, kalico=False):
        names = ({"Homing": KalicoHoming, "HomingMove": KalicoMove} if kalico
                 else {"Homing": NativeHoming, "HomingMove": NativeMove})
        with contextlib.ExitStack() as stack:
            if current:
                stack.enter_context(mock.patch.object(
                    self.toolhead, "get_active_rails_for_axis", lambda axis: {"x": 1, "y": 2}[axis],
                    create=True))
            else:
                names["Homing"] = type("Homing", (names["Homing"],), {"_set_homing_current": None})
            stack.enter_context(mock.patch.dict(workflow_module._PRINTER_G28.__globals__, names))
            yield

    def find(self, axis="X", centered=1, current=False, kalico=False, **params):
        if centered is not None:
            params["CENTERED"] = centered
        with self.native(current=current, kalico=kalico):
            self.workflow.gcode.ready_gcode_handlers["ACCEL_HOMING_FIND_SIZE"](GCmd(AXIS=axis, **params))
        return self.workflow.last_result

    def text(self):
        return "\n".join(self.output)


class FindSizeTests(unittest.TestCase):
    def assert_released(self, rig, reason):
        result = rig.workflow.last_result
        self.assertEqual((result["result"], result["mode"]), ("aborted", "find_size"))
        self.assertRegex(result["reason"], reason)
        self.assertIsNone(rig.workflow.session)
        self.assertEqual(sorted(rig.disabled), ["stepper_x", "stepper_y"])
        self.assertEqual(rig.toolhead.kin.get_status(0)["homed_axes"], "z")
        self.assertEqual(rig.owner.back_off_dist, BACK_OFF)
        self.assertEqual(rig.owner.threshold_g, {"x": 8.0, "y": 9.0})
        self.assertEqual((rig.workflow.in_home, rig.workflow.home_axis), (False, None))

    def test_travels_between_both_stops_and_reports_the_trigger_distance(self):
        rig = FindSizeRig()
        rail, z = rig.owner.rails_by_axis["x"], rig.toolhead.position[2:]
        result = rig.find()
        # Homing direction first, then one search per traverse, alternating.
        self.assertEqual([s["direction"] for s in rig.searches], [-1, 1, -1, 1, -1])
        self.assertEqual([s["phase"] for s in rig.searches],
                         ["first_contact"] + ["traverse_%d" % n for n in range(1, 5)])
        # First search: centre travel 150 + 20 % + margin. Traverses: length + margin.
        self.assertEqual([s["distance"] for s in rig.searches], [200.0, 320.0, 320.0, 320.0, 320.0])
        for search in rig.searches:
            self.assertEqual((search["speed"], search["probe_pos"], search["start"]), (100.0, True, 0.0))
            self.assertEqual(search["limits"], (min(0.0, search["direction"] * search["distance"]),
                                                max(0.0, search["direction"] * search["distance"])))
            self.assertFalse(any(search["back_off"].values()))
            self.assertEqual((search["threshold"], search["cruise"]), (8.0, 0.0))
            self.assertIsNot(search["rail"], rail)
            self.assertEqual(search["in_home"], (True, "x"))
            self.assertEqual(search["others"], z)
        # Stops 299.4 mm apart, each trigger 0.05 mm after contact.
        self.assertEqual(result["result"], "complete")
        for traverse in result["traverses"]:
            self.assertAlmostEqual(traverse["span_mm"], 299.5)
        self.assertAlmostEqual(result["size_mm"], 299.5)
        self.assertAlmostEqual(result["spread_mm"], 0.0)
        self.assertAlmostEqual(result["max_post_trigger_mm"], 0.25)
        self.assertEqual(result["proposed"], {"position_endstop": 0.0, "position_max": 299.5,
                                              "anchor": "position_endstop"})
        self.assertFalse(result["physical_position_verified"] or result["save_config"])
        # Five unarmed 5 mm releases, each away from the stop just touched, then the middle.
        deltas = [move["delta"] for move in rig.physical_moves]
        for delta, expected in zip(deltas, [5.0, -5.0, 5.0, -5.0]):
            self.assertAlmostEqual(delta, expected)
        self.assertEqual(len(deltas), 5)
        self.assertTrue(all(move["speed"] == 50.0 for move in rig.physical_moves))
        self.assertAlmostEqual(rig.commanded["x"], 299.4 / 2.0)
        # Nothing saved, the axis stays unhomed with its motors on, settings restored.
        self.assertEqual(rig.configfile.saved, {})
        self.assertEqual(rig.toolhead.kin.get_status(0)["homed_axes"], "z")
        self.assertEqual(rig.toolhead.kin.limits[0], (1.0, -1.0))
        self.assertEqual(rig.disabled, [])
        self.assertIs(rig.owner.rails_by_axis["x"], rail)
        self.assertEqual(rig.owner.back_off_dist, BACK_OFF)
        self.assertEqual(rig.toolhead.position[1:], [100.0] + z)
        self.assertEqual(rig.toolhead.accel, 50000.0)
        self.assertIsNone(rig.workflow.session)
        self.assertIn("Suggested [stepper_x] position_max: 299.50 (configured 300), with "
                      "position_endstop kept at 0", rig.text())
        self.assertIn("Nothing was saved", rig.text())
        self.assertNotIn("ACCEL_HOMING_CALIBRATE", rig.text())

    def test_positive_homing_keeps_position_min_and_suggests_endstop_and_maximum(self):
        rig = FindSizeRig(positive=True, low=-3.0)
        result = rig.find(SAMPLES=3)
        self.assertEqual([s["direction"] for s in rig.searches], [1, -1, 1, -1])
        self.assertEqual(result["proposed"], {"position_endstop": 296.5, "position_max": 296.5,
                                              "anchor": "position_min"})
        self.assertEqual(result["configured"], {"position_min": -3.0, "position_max": 297.0,
                                                "position_endstop": 297.0, "homing_positive_dir": True})
        self.assertIn("Suggested [stepper_x] position_endstop: 296.50 and position_max: 296.50 "
                      "(configured 297 and 297), with position_min kept at -3", rig.text())
        self.assertIn("moves every X coordinate by -0.50 mm", rig.text())
        # Three traverses end at the far stop; the return still reaches the middle.
        self.assertAlmostEqual(rig.commanded["x"], 299.4 / 2.0)

    def test_y_axis_moves_only_y(self):
        rig = FindSizeRig()
        result = rig.find("y", SAMPLES=2)
        self.assertAlmostEqual(result["size_mm"], 199.3)
        self.assertEqual(result["proposed"]["position_max"], 199.3)
        self.assertEqual(rig.toolhead.position[0], 150.0)
        self.assertAlmostEqual(rig.commanded["y"], 199.2 / 2.0)
        self.assertEqual(rig.commanded["x"], 151.0)

    def test_refuses_before_motion_without_confirmation_or_valid_parameters(self):
        for params, message in ((dict(centered=None), "CENTERED=1"), (dict(axis="Z"), "AXIS must be X or Y"),
                                (dict(axis=""), "AXIS must be X or Y"), (dict(SAMPLES=1), "SAMPLES"),
                                (dict(SAMPLES=21), "SAMPLES"), (dict(SEARCH_MARGIN=101), "SEARCH_MARGIN"),
                                (dict(SEARCH_MARGIN="nan"), "SEARCH_MARGIN")):
            rig = FindSizeRig()
            with self.assertRaisesRegex(CommandError, message):
                rig.find(**params)
            self.assertEqual((rig.searches, rig.physical_moves, rig.disabled), ([], [], []))
            self.assertIsNone(rig.workflow.session)

    def test_refuses_gentle_homing_a_homed_axis_and_an_oversized_search(self):
        rig = FindSizeRig({"gentle_homing": "True"})
        with self.assertRaisesRegex(CommandError, "does not support gentle_homing"):
            rig.find()
        rig = FindSizeRig()
        rig.toolhead.kin.limits[1] = (0.0, 200.0)
        with self.assertRaisesRegex(CommandError, "both X and Y unhomed"):
            rig.find()
        rig = FindSizeRig()
        rig.set_rail("x", span=950.0)
        with self.assertRaisesRegex(CommandError, "exceeds the 1000 mm search bound"):
            rig.find(SEARCH_MARGIN=60)
        self.assertEqual(rig.searches, [])
        self.assert_released(rig, "1000 mm search bound")

    def test_early_first_impact_aborts_and_releases_xy(self):
        rig = FindSizeRig()
        rig.search_results.append({"distance": 12.0})
        with self.assertRaisesRegex(CommandError, "first impact after 12.00 mm"):
            rig.find()
        self.assertEqual(len(rig.searches), 1)
        self.assertEqual(rig.physical_moves, [])
        self.assert_released(rig, "first impact")

    def test_short_traverse_aborts_before_another_move(self):
        rig = FindSizeRig()
        rig.search_results.extend([{}, {}, {"distance": 120.0}])
        with self.assertRaisesRegex(CommandError, "traverse 2 triggered 124.75 mm from the previous stop"):
            rig.find()
        self.assertEqual(len(rig.searches), 3)
        self.assert_released(rig, "plausible minimum 240.00 mm")
        self.assertEqual(len(rig.workflow.last_result["traverses"]), 2)

    def test_lost_steps_between_traverses_give_no_suggestion(self):
        rig = FindSizeRig()
        rig.search_results.extend([{}, {"lost": 2.0}])
        with self.assertRaisesRegex(CommandError, "traverses differ by 2.000 mm"):
            rig.find()
        self.assert_released(rig, "no suggestion")
        self.assertNotIn("Suggested", rig.text())
        self.assertNotIn("proposed", rig.workflow.last_result)

    def test_missed_stop_reports_the_full_search_and_releases_xy(self):
        rig = FindSizeRig(stops=(0.0, 340.0))
        with self.assertRaisesRegex(CommandError, "No trigger"):
            rig.find()
        self.assertEqual(len(rig.searches), 2)
        self.assertIn("X search moved its full 320.0 mm without a detected impact", rig.text())
        self.assert_released(rig, "No trigger")

    def test_rejects_results_that_cannot_locate_a_stop(self):
        for item, message in (({"result": "pressed"}, "no new valid impact \\(pressed\\)"),
                              ({"motion_seen": False}, "no new valid impact"),
                              ({"metric": "mapped_axis"}, "no new valid impact"),
                              ({"drop_stepper": True}, "incomplete trigger/halt stepper positions"),
                              ({"push": -0.5}, "wrong sign")):
            rig = FindSizeRig()
            rig.search_results.append(item)
            with self.assertRaisesRegex(CommandError, message):
                rig.find()
            self.assert_released(rig, message)

    def test_motor_off_during_the_run_aborts(self):
        rig = FindSizeRig()

        def switch_off(count):
            if count == 2:
                rig.owner.operation_generation += 1
        rig.on_search = switch_off
        with self.assertRaisesRegex(CommandError, "motors were switched off"):
            rig.find()
        self.assertEqual(len(rig.searches), 2)
        self.assert_released(rig, "motors were switched off")

    def test_shutdown_during_a_search_ends_without_a_second_finish(self):
        rig = FindSizeRig()

        def shutdown(count):
            if count == 3:
                rig.shutdown = True
                for handler in rig.handlers["klippy:shutdown"]:
                    handler()
        rig.on_search = shutdown
        with self.assertRaisesRegex(CommandError, "cancelled or interrupted"):
            rig.find()
        self.assertEqual(rig.workflow.last_result, {"result": "aborted", "reason": "printer shutdown"})
        self.assertEqual(rig.toolhead.kin.limits[0], (1.0, -1.0))
        self.assertIsNone(rig.workflow.session)

    def test_another_workflow_cannot_start_and_ordinary_homing_is_refused_meanwhile(self):
        rig = FindSizeRig()
        errors, states = [], []

        def interfere(count):
            # Moonraker polls the status while the command runs.
            states.append(json.loads(json.dumps(rig.workflow.get_status(0)))["active"])
            if count == 1:
                for call in (lambda: rig.workflow.cmd_TEST(GCmd(CENTERED=1)),
                             lambda: rig.workflow.check_home_axes({"y": rig.owner.rails_by_axis["y"]})):
                    with self.assertRaises(CommandError) as caught:
                        call()
                    errors.append(str(caught.exception))
        rig.on_search = interfere
        self.assertEqual(rig.find(SAMPLES=2)["result"], "complete")
        self.assertEqual([(state["mode"], state["state"], state["axis"], state["attempts"])
                          for state in states],
                         [("find_size", "running", "x", number) for number in (1, 2, 3)])
        self.assertIsNone(rig.workflow.get_status(0)["active"])
        json.dumps(rig.workflow.get_status(0)["last_result"], allow_nan=False)
        self.assertRegex(errors[0], "already active")
        self.assertRegex(errors[1], "supervised workflow is active")

    def test_cruise_threshold_is_only_off_during_the_run(self):
        rig = FindSizeRig()
        rig.owner.cruise_threshold_set, rig.owner.cruise_threshold_g = {"x"}, {"x": 3.0}
        self.assertEqual(rig.workflow.cruise_threshold("x"), 3.0)
        rig.find(SAMPLES=2)
        self.assertEqual({search["cruise"] for search in rig.searches}, {0.0})
        self.assertEqual(rig.workflow.cruise_threshold("x"), 3.0)

    def test_native_homing_current_and_rail_acceleration_wrap_every_search(self):
        rig = FindSizeRig()
        rig.owner.rails_by_axis["x"].info.accel = 1200.0
        rig.toolhead.accel = 9000.0
        rig.find(SAMPLES=2, current=True)
        # Axis letters, as the native helper expects; on before and off after each search.
        self.assertEqual(rig.current_calls, [(["x"], True), (["x"], False)] * 3)
        self.assertEqual(rig.rail_accel_calls, [(1200.0, True), (1200.0, False)] * 3)
        self.assertEqual({search["accel"] for search in rig.searches}, {1200.0})
        self.assertEqual(rig.toolhead.accel, 9000.0)

    def test_kalico_constructors_get_the_toolhead_and_an_axis_command(self):
        rig = FindSizeRig()
        rig.owner.rails_by_axis["x"].info.accel = 1200.0
        self.assertEqual(rig.find(SAMPLES=2, current=True, kalico=True)["result"], "complete")
        self.assertEqual(set(rig.native_commands), {"G28 X"})
        self.assertEqual(rig.current_calls, [(["x"], True), (["x"], False)] * 3)
        # Only created, never dispatched: no G28 ran.
        self.assertEqual(rig.home_calls, [])

    def test_unknown_native_constructor_is_refused_before_motion(self):
        rig = FindSizeRig()

        class OtherMove(NativeMove):
            def __init__(self, printer, endstops, toolhead, context, extra):
                super().__init__(printer, endstops)
        with rig.native(), mock.patch.dict(workflow_module._PRINTER_G28.__globals__,
                                           {"HomingMove": OtherMove}):
            with self.assertRaisesRegex(CommandError, "cannot initialize a native homing move before motion"):
                rig.workflow.cmd_FIND_SIZE(GCmd(AXIS="X", CENTERED=1))
        self.assertEqual(rig.searches, [])
        self.assert_released(rig, "before motion")

    def test_changed_homing_current_without_a_native_helper_is_refused_by_name(self):
        rig = FindSizeRig()
        rig.configfile.get_status = lambda eventtime: {"settings": {
            "tmc2209 stepper_x": {"run_current": 1.0, "homing_current": 0.6}}}
        with self.assertRaisesRegex(CommandError, "Find size found changed homing_current"):
            rig.find()
        self.assertEqual(rig.searches, [])
        self.assert_released(rig, "homing_current")

    def test_mapped_axis_model_needs_no_motion_proof(self):
        rig = FindSizeRig()
        rig.metric = "mapped_axis"
        rig.workflow.detection_axis_mapping = lambda axis: {"stub": True}
        rig.workflow.model = types.SimpleNamespace(
            thresholds={"x": 8.0}, metadata={"x": {"impact_metric": "mapped_axis"}})
        rig.search_results.extend([{"motion_seen": False}] * 3)
        self.assertEqual(rig.find(SAMPLES=2)["result"], "complete")
        # Changed limits make the saved calibration stale.
        self.assertIn("run ACCEL_HOMING_CALIBRATE AXIS=X CENTERED=1 again", rig.text())

    def test_suggestion_never_exceeds_the_measurement(self):
        self.assertEqual(find_size.suggest(0.0, 0.0, False, 299.999),
                         {"position_endstop": 0.0, "position_max": 299.99, "anchor": "position_endstop"})
        self.assertEqual(find_size.suggest(-2.0, 0.0, False, 250.126)["position_max"], 250.12)
        self.assertEqual(find_size.suggest(0.0, 300.0, True, 300.0),
                         {"position_endstop": 300.0, "position_max": 300.0, "anchor": "position_min"})
        self.assertEqual(find_size.suggest(-10.0, 300.0, True, 305.555)["position_endstop"], 295.55)

    def test_module_loads_with_the_command_and_a_missing_one_requests_no_motion(self):
        rig = FindSizeRig()
        self.assertIsNone(rig.workflow.find_size)
        with mock.patch.object(workflow_module, "_ah_compat_sibling_module",
                               side_effect=FileNotFoundError("accel_homing_find_size.py")):
            with self.assertRaisesRegex(CommandError, "could not load: accel_homing_find_size.py.*no motion"):
                rig.workflow.cmd_FIND_SIZE(GCmd(AXIS="X", CENTERED=1))
        self.assertEqual((rig.searches, rig.workflow.session, rig.workflow.find_size), ([], None, None))
        rig.find(SAMPLES=2)
        loaded = rig.workflow.find_size
        self.assertEqual(type(loaded).__name__, "FindSize")
        rig.idle_state = "Ready"
        rig.find(SAMPLES=2)
        self.assertIs(rig.workflow.find_size, loaded)

    def test_module_is_installed_with_the_plugin(self):
        import bootstrap
        import installer
        self.assertIn("accel_homing_find_size.py", installer.MODULES)
        self.assertIn("accel_homing_find_size.py", bootstrap.FILES)


if __name__ == "__main__":
    unittest.main()
