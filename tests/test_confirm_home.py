"""confirm_dist: every ordinary home is confirmed by a second touch."""
import types
import unittest

from harness import CommandError, make_homing, plugin
from test_retract_noise import PositionedToolhead
from test_session import FakeRail, info, start_session, with_endstops
from test_workflows import Kin

TOLERANCE = plugin.SECOND_TOUCH_TOLERANCE
# 6 Dec log: the 3.25 g cruise threshold stopped X mid-travel on a 3.36 g reading.
CRUISE = {"cruise_threshold_active": True, "cruise_threshold_g": 3.25,
          "onset_g": 3.36, "threshold_g": 4.75}


class ConfirmHomeTests(unittest.TestCase):
    def machine(self, axes="x", travels=None, extras=None, options=None, bounds=(0.0, 300.0),
                positive=False, speed=100.0, retract=0.0, through_home_rails=False,
                reasons=None, homing_info=None):
        """travels: {axis: [first home, re-home 1, ...]}, the travel of each home in turn.

        extras: {axis: [record fields of each home]}. With through_home_rails the
        first homes go through homing.home_rails, as stock kinematics do.
        """
        travels = {a: list((travels or {}).get(a, [150.0, 10.0])) for a in axes}
        kin = Kin()
        state = types.SimpleNamespace(calls=[], order=[], homes={a: 0 for a in axes},
                                      on_rehome=None, on_first=None, notices=[], budgets=[])
        objects = {}

        def run_home(homing, axis):
            obj = objects["owner"]
            rail = obj.rails_by_axis[axis]
            index = "xy".index(axis)
            number = state.homes[axis]
            script = travels[axis]
            if number >= len(script):
                raise AssertionError("unexpected home %d of %s" % (number + 1, axis))
            reason = (reasons or {}).get(axis, ["impact"] * len(script))[number]
            state.homes[axis] += 1
            state.order.append((axis, number))
            obj.homing_active = True
            obj.session_axes = {axis: rail}
            obj.homed_before = None
            obj.first_pass = None
            record = {"axis": axis, "result": reason, "moving": True, "motion_seen": True,
                      "travel_mm_exact": script[number]}
            record.update(((extras or {}).get(axis) or [{}] * len(script))[number])
            obj.last[axis] = record
            obj.last_pass = types.SimpleNamespace(axis=axis, reason=reason, record=record)
            kin.limits[index] = bounds
            obj.toolhead.position[index] = rail.get_homing_info().position_endstop
            obj._handle_rails_end(homing, [rail])

        class Homing:
            def home_rails(self_, rails, forcepos, homepos):
                owner = objects["owner"]
                axis = next(a for a in axes if owner.rails_by_axis[a] is rails[0])
                state.calls.append((axis, None if forcepos is None else list(forcepos),
                                    None if homepos is None else list(homepos)))
                if forcepos is not None:
                    state.budgets.append(owner.ordinary_home.get("travel_budget", {}).get(axis))
                elif state.on_first:
                    state.on_first(axis)
                run_home(self_, axis)
                if state.on_rehome and forcepos is not None:
                    state.on_rehome()

        def home(homing):
            for axis in axes:
                if through_home_rails:
                    homing.home_rails([objects["owner"].rails_by_axis[axis]], None, None)
                else:
                    run_home(homing, axis)
            return "stock result"

        kin.home = home
        obj = make_homing(kin=kin, toolhead_cls=PositionedToolhead, options=options or {})
        obj.fake_printer.objects["gcode"].respond_info = state.notices.append
        objects["owner"] = obj
        endstops = with_endstops(obj, tuple(axes))
        for axis in axes:
            rail_info = homing_info or info(speed=speed, retract=retract)._replace(
                positive_dir=positive, position_endstop=bounds[1] if positive else bounds[0])
            obj.rails_by_axis[axis] = FakeRail(endstops[axis], rail_info, rng=bounds)
        state.homing = Homing()
        return obj, kin, state

    def rehomes(self, state):
        return [call for call in state.calls if call[1] is not None]

    def targets(self, obj):
        return [move[0] for move in obj.toolhead.moves]

    def test_options_default_on_with_axis_overrides(self):
        self.assertEqual(make_homing().confirm_dist, {"x": 10.0, "y": 10.0})
        obj = make_homing(options={"confirm_dist": "0", "y_confirm_dist": "15"})
        self.assertEqual(obj.confirm_dist, {"x": 0.0, "y": 15.0})
        self.assertEqual(obj.get_status(0.0)["confirm_dist"], obj.confirm_dist)
        self.assertEqual(obj.get_status(0.0)["cruise_suspended"], [])
        for options in ({"x_confirm_dist": "-1"}, {"confirm_dist": "inf"}, {"y_confirm_dist": "nan"}):
            with self.subTest(options=options):
                with self.assertRaises(Exception) as ctx:
                    make_homing(options=options)
                self.assertEqual(type(ctx.exception).__name__, "ConfigError")

    def test_real_stop_is_confirmed_by_one_more_touch(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 10.04]})
        with self.assertLogs(level="INFO") as logs:
            self.assertEqual(kin.home(state.homing), "stock result")
        self.assertEqual(len(self.rehomes(state)), 1)
        axis, forcepos, homepos = self.rehomes(state)[0]
        # The re-home may travel the whole rail: the first trigger is not trusted.
        self.assertEqual((forcepos[0], homepos), (450.0, [0.0, None, None, None]))
        # Back off the confirmation distance, then the final back-off.
        self.assertEqual(obj.toolhead.moves, [([10.0, None, None], 100.0), ([5.0, None, None], 100.0)])
        self.assertIn(obj.baseline_time, obj.toolhead.dwells)
        record = obj.last["x"]
        self.assertIs(record["stop_confirmed"], True)
        self.assertEqual(record["confirm_dist_mm"], 10.0)
        self.assertEqual(record["confirm_travels_mm"], (150.0, 10.04))
        self.assertEqual(state.notices, [])
        self.assertIn("accel_homing: X stop confirmed by a second touch (travels 150.00/10.04 mm)",
                      [r.getMessage() for r in logs.records])
        self.assertIn("stop confirmed by a second touch",
                      plugin.describe(dict(record, **{"pass": 1, "onset_g": 9.0, "impact_peak_g": 12.0,
                                                      "noise_pos_g": 1.0, "noise_neg_g": 1.0})))

    def test_mid_travel_false_trigger_runs_on_to_the_stop_and_is_recovered(self):
        obj, kin, state = self.machine("x", {"x": [130.35, 54.65, 10.0]}, extras={"x": [CRUISE, {}, {}]})
        kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), 2)
        self.assertEqual(self.targets(obj), [[10.0, None, None], [10.0, None, None], [5.0, None, None]])
        self.assertIs(obj.last["x"]["stop_confirmed"], True)
        self.assertEqual(obj.last["x"]["confirm_travels_mm"], (130.35, 54.65, 10.0))
        self.assertEqual(len(state.notices), 2)
        self.assertIn("X cruise threshold 3.25 g fired mid-travel on a 3.36 g reading that the 4.75 g "
                      "threshold would have ignored. Ordinary homes of X run without a cruise "
                      "threshold until Klipper restarts", state.notices[0])
        self.assertIn("X triggered away from the stop and was re-homed. Touches travelled "
                      "130.35/54.65/10.00 mm; the last one repeated an earlier trigger from a known "
                      "distance", state.notices[1])
        self.assertEqual(obj.cruise_suspended, {"x"})
        self.assertEqual(obj.get_status(0.0)["cruise_suspended"], ["x"])

    def test_cruise_trigger_is_blamed_even_when_a_short_touch_comes_in_between(self):
        # The touch after the cruise trigger stops short, so the candidate stays the
        # cruise trigger; the one after that runs past it and proves it false.
        obj, kin, state = self.machine("x", {"x": [130.0, 1.5, 55.0, 10.0]},
                                       extras={"x": [CRUISE, {}, {}, {}]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj),
                         [[10.0, None, None], [1.5, None, None], [10.0, None, None], [5.0, None, None]])
        self.assertEqual(obj.cruise_suspended, {"x"})

    def test_suspended_cruise_threshold_is_reported_once(self):
        obj, kin, state = self.machine("x", {"x": [130.0, 55.0, 10.0]}, extras={"x": [CRUISE, {}, {}]})
        obj.cruise_suspended.add("x")
        kin.home(state.homing)
        self.assertEqual(len(state.notices), 1)
        self.assertIn("triggered away from the stop", state.notices[0])

    def test_cruise_threshold_is_blamed_only_on_evidence(self):
        cases = (
            # The normal threshold would have fired on that reading too.
            ([130.0, 55.0, 10.0], dict(CRUISE, onset_g=5.2)),
            # The cruise threshold was not in force yet.
            ([130.0, 55.0, 10.0], dict(CRUISE, cruise_threshold_active=False)),
            ([130.0, 55.0, 10.0], dict(CRUISE, onset_g=None)),
            # Unknown travel shows nothing about the candidate.
            ([150.0, None, 10.0], CRUISE),
            # A real stop whose confirmation reads a little long (lost steps, late detection).
            ([179.79, 12.0, 10.0], dict(CRUISE, onset_g=4.62)),
            ([179.79, 13.0, 10.0], dict(CRUISE, onset_g=4.62)),
        )
        for script, extra in cases:
            with self.subTest(script=script, extra=extra):
                obj, kin, state = self.machine("x", {"x": script}, extras={"x": [extra, {}, {}]})
                kin.home(state.homing)
                self.assertEqual(obj.cruise_suspended, set())
                self.assertEqual(len(state.notices), 1)
        obj, kin, state = self.machine("x", {"x": [179.79, 13.01, 10.0]},
                                       extras={"x": [dict(CRUISE, onset_g=4.62), {}, {}]})
        kin.home(state.homing)
        self.assertEqual(obj.cruise_suspended, {"x"})

    def test_start_of_move_false_trigger_is_recovered(self):
        # 4 and 5 Dec logs: X and Y "homed" 1.1 to 1.65 mm into the move.
        obj, kin, state = self.machine("xy", {"x": [1.65, 158.35, 10.0], "y": [1.0, 189.0, 9.9]})
        kin.home(state.homing)
        self.assertEqual([call[0] for call in self.rehomes(state)], ["x", "x", "y", "y"])
        self.assertIs(obj.last["x"]["stop_confirmed"], True)
        self.assertIs(obj.last["y"]["stop_confirmed"], True)
        self.assertEqual(obj.toolhead.moves[-1][0], [5.0, 5.0, None])

    def test_false_trigger_on_the_confirmation_touch_repeats_it_from_the_same_place(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 1.2, 10.0]})
        kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), 2)
        # 10 mm back from the stop, then only the 1.2 mm that touch travelled.
        self.assertEqual(self.targets(obj), [[10.0, None, None], [1.2, None, None], [5.0, None, None]])
        self.assertEqual(obj.last["x"]["confirm_travels_mm"], (150.0, 1.2, 10.0))
        self.assertEqual(obj.cruise_suspended, set())
        self.assertIn("Touches travelled 150.00/1.20/10.00 mm", state.notices[0])

    def test_two_false_triggers_in_one_home_are_recovered(self):
        obj, kin, state = self.machine("x", {"x": [90.0, 2.0, 70.0, 3.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj),
                         [[10.0, None, None], [2.0, None, None], [10.0, None, None],
                          [3.0, None, None], [5.0, None, None]])
        self.assertIn("Touches travelled 90.00/2.00/70.00/3.00/10.00 mm", state.notices[0])

    def test_first_touch_near_its_start_backs_off_behind_that_start(self):
        # A first touch after 5 mm (a G28 from the 5 mm final back-off) could be a
        # home that began on the stop and triggered 5 mm late. Backing off 15 mm
        # puts the next touch past the start of its move either way.
        obj, kin, state = self.machine("x", {"x": [5.0, 15.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[15.0, None, None], [5.0, None, None]])
        self.assertEqual(obj.last["x"]["confirm_dist_mm"], 10.0)
        self.assertEqual(state.notices, [])
        self.assertEqual(state.budgets, [330.0 - 5.0 + 15.0])
        # From the confirmation distance on, the plain back-off.
        obj, kin, state = self.machine("x", {"x": [10.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[0], [10.0, None, None])
        # After a false first trigger the further back-off ends where it did
        # before: the confirmation distance behind where the home began.
        obj, kin, state = self.machine("x", {"x": [1.1, 160.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[11.1, None, None], [10.0, None, None], [5.0, None, None]])
        # A later candidate gets the plain distance, whatever it travelled.
        obj, kin, state = self.machine("x", {"x": [150.0, 30.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:2], [[10.0, None, None], [10.0, None, None]])

    def test_home_that_started_on_the_stop_is_confirmed_by_a_repeated_short_touch(self):
        # Resting on the stop the first trigger comes 2 mm late, with the belts
        # wound up. The back-off of 12 mm leaves the carriage 10 mm from the
        # stop, and every touch from there stops after 10 mm.
        obj, kin, state = self.machine("x", {"x": [2.0, 10.0, 10.1]})
        with self.assertLogs(level="INFO") as logs:
            kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[12.0, None, None], [10.0, None, None], [5.0, None, None]])
        self.assertIs(obj.last["x"]["stop_confirmed"], True)
        self.assertEqual(obj.last["x"]["confirm_travels_mm"], (2.0, 10.0, 10.1))
        # Every touch was on the stop: nothing to tell the user to fix.
        self.assertEqual(state.notices, [])
        self.assertIn("accel_homing: X began on its stop: the first trigger came late, and two touches "
                      "from one start then stopped at the same place (travels 2.00/10.00/10.10 mm). "
                      "Stop confirmed", [r.getMessage() for r in logs.records])
        # Wound up further, the same.
        obj, kin, state = self.machine("x", {"x": [6.0, 10.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[16.0, None, None], [10.0, None, None], [5.0, None, None]])
        self.assertEqual(state.notices, [])
        # Just over the window short, then a little further once the push of that
        # touch is lost: the last touch repeats both. All three were on the stop.
        obj, kin, state = self.machine("x", {"x": [1.65, 10.0, 10.25]})
        with self.assertLogs(level="INFO") as logs:
            kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[11.65, None, None], [10.0, None, None], [5.0, None, None]])
        self.assertEqual(state.notices, [])
        self.assertIn("accel_homing: X stop confirmed by a second touch (travels 1.65/10.00/10.25 mm)",
                      [r.getMessage() for r in logs.records])
        # A short touch the last one does not repeat was a false trigger.
        for script in ([1.65, 7.0, 10.25], [1.65, 7.0, 10.0, 10.25]):
            with self.subTest(script=script):
                obj, kin, state = self.machine("x", {"x": script})
                kin.home(state.homing)
                self.assertEqual(len(state.notices), 1)
        # So was one short of a candidate that is not the first touch.
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        obj, kin, state = self.machine("x", {"x": [5.0, 15.0, 11.4, 11.6]},
                                       extras={"x": [{}, accelerating, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:3], [[15.0, None, None], [13.0, None, None], [11.4, None, None]])
        self.assertEqual(len(state.notices), 1)
        # After a long first approach no short touch was at the stop.
        obj, kin, state = self.machine("x", {"x": [150.0, 8.4, 8.6]})
        kin.home(state.homing)
        self.assertEqual(len(state.notices), 1)

    def test_began_on_its_stop_is_said_only_when_the_first_trigger_can_explain_it(self):
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}

        def run(script, extras=None):
            obj, kin, state = self.machine("x", {"x": script}, extras={"x": extras} if extras else None)
            with self.assertLogs(level="INFO") as logs:
                kin.home(state.homing)
            self.assertIs(obj.last["x"]["stop_confirmed"], True)
            began = any("began on its stop" in r.getMessage() for r in logs.records)
            return began, len(state.notices)

        # A trigger 3 mm late puts the stop at most 3 mm closer, within the window.
        self.assertEqual(run([3.0, 8.5, 8.5]), (True, 0))
        self.assertEqual(run([3.0, 8.4, 8.4]), (False, 1))
        # The stop is where the last touch found it, not the touch it repeats.
        self.assertEqual(run([3.0, 8.4, 8.6]), (True, 0))
        self.assertEqual(run([3.0, 8.6, 8.4]), (False, 1))
        # Steps lost by the first touch lengthen the next approach; they bring no stop closer.
        self.assertEqual(run([3.0, 8.4, 8.4], [{"post_trigger_mm": 1.0}, {}, {}]), (False, 1))
        # From the confirmation distance on, the plain back-off: nothing came late.
        self.assertEqual(run([10.0, 7.0, 7.0]), (False, 1))
        # A candidate that is not the first touch was approached from a known
        # distance: the first trigger explains nothing about it.
        self.assertEqual(run([5.0, 15.0, 9.0, 9.0], [{}, accelerating, steady, steady]), (False, 1))
        # Neither does a first travel that is unknown.
        self.assertEqual(run([None, 7.0, 7.0]), (False, 1))
        obj, kin, state = self.machine("x", {"x": [None, 7.0, 7.0]})
        kin.home(state.homing)
        self.assertIn("Touches travelled ?/7.00/7.00 mm", state.notices[0])
        # 1.2 mm late cannot put it 3 mm closer: one of the triggers was false.
        self.assertEqual(run([1.2, 8.0, 8.2]), (False, 1))
        # A third place in between was a false trigger whatever the first one was.
        self.assertEqual(run([3.0, 6.0, 10.0, 10.1]), (False, 1))
        # After a long first approach nothing came late.
        self.assertEqual(run([150.0, 7.0, 7.1]), (False, 1))
        obj, kin, state = self.machine("x", {"x": [150.0, 7.0, 7.1]})
        kin.home(state.homing)
        self.assertIn("Touches travelled 150.00/7.00/7.10 mm", state.notices[0])

    def test_longer_first_back_off_stays_on_the_rail(self):
        # confirm_dist over half the rail: 70 mm + the 60 mm travelled does not
        # fit on 120 mm. The back-off takes the room there is.
        for positive, target in ((False, 120.0), (True, 0.0)):
            with self.subTest(positive=positive):
                obj, kin, state = self.machine("x", {"x": [60.0, 120.0]}, bounds=(0.0, 120.0),
                                               positive=positive, options={"confirm_dist": "70"})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj)[0], [target, None, None])
                self.assertEqual(len(self.rehomes(state)), 1)
                self.assertEqual(state.notices, [])
        # The room is what lies behind the stop, also with the stop inside the
        # range: at 10 on 0..130 there are 120 mm, at 120 on 10..130 there are 110.
        for positive, stop, bounds, travel, target in ((False, 10.0, (0.0, 130.0), 120.0, 130.0),
                                                       (True, 120.0, (10.0, 130.0), 110.0, 10.0)):
            with self.subTest(positive=positive, stop=stop):
                rail_info = info(speed=100.0, retract=0.0)._replace(positive_dir=positive,
                                                                    position_endstop=stop)
                obj, kin, state = self.machine("x", {"x": [60.0, travel]}, bounds=bounds,
                                               homing_info=rail_info, options={"confirm_dist": "70"})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj)[0], [target, None, None])
                self.assertEqual(len(self.rehomes(state)), 1)
                self.assertEqual(state.notices, [])
        # With room for it, the whole sum.
        obj, kin, state = self.machine("x", {"x": [45.0, 115.0]}, bounds=(0.0, 120.0),
                                       options={"confirm_dist": "70"})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[0], [115.0, None, None])
        # Never less than the confirmation distance: that one must fit.
        obj, kin, state = self.machine("x", {"x": [60.0]}, bounds=(0.0, 65.0),
                                       options={"confirm_dist": "70"})
        with self.assertRaisesRegex(CommandError, r"X back-off target 70\.000 outside"):
            kin.home(state.homing)

    def test_start_of_move_triggers_in_a_row_are_repeated_from_the_same_start(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 1.2, 1.3, 10.0]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[10.0, None, None], [1.2, None, None], [1.3, None, None],
                                             [5.0, None, None]])
        self.assertIs(obj.last["x"]["stop_confirmed"], True)
        self.assertEqual(len(state.notices), 1)
        # A stray short touch that was not repeated is a false trigger and is reported.
        obj, kin, state = self.machine("x", {"x": [150.0, 7.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(len(state.notices), 1)
        obj, kin, state = self.machine("x", {"x": [150.0, 6.0, 8.0, 8.1]})
        kin.home(state.homing)
        self.assertEqual(len(state.notices), 1)

    def test_short_touch_rules_one_by_one(self):
        # Start of the move ends at 5 mm here (1 mm of ramp + 40 ms at 100 mm/s).
        def run(script, extras=None):
            obj, kin, state = self.machine("x", {"x": script}, extras={"x": extras} if extras else None)
            try:
                kin.home(state.homing)
            except CommandError as exc:
                return str(exc), self.targets(obj)
            return len(self.rehomes(state)), self.targets(obj)[:-1]

        # A repeat counts only when the repeating touch itself is past the start.
        self.assertIn("stop not confirmed", run([150.0, 5.1, 4.0, 4.0, 4.0, 4.0])[0])
        # A touch past the start is not confirmed by one inside it.
        self.assertEqual(run([150.0, 4.0, 5.2, 5.3]),
                         (3, [[10.0, None, None], [4.0, None, None], [5.2, None, None]]))
        # Any earlier touch from the same start counts, not only the last one.
        self.assertEqual(run([150.0, 7.0, 1.2, 7.3])[0], 3)
        # A new candidate forgets the short touches of the old start.
        self.assertEqual(run([150.0, 7.0, 60.0, 7.5, 7.5]),
                         (4, [[10.0, None, None], [7.0, None, None], [10.0, None, None], [7.5, None, None]]))
        # The window around a short touch has both sides.
        self.assertEqual(run([150.0, 8.0, 5.5, 5.5])[0], 3)
        self.assertEqual(run([150.0, 6.0, 8.4, 8.4])[0], 3)
        # Steps lost by the short touch itself lengthen its repeat, not those of the candidate.
        push = {"post_trigger_mm": 1.9}
        self.assertEqual(run([150.0, 6.0, 7.6], [{}, push, {}])[0], 2)
        self.assertEqual(run([150.0, 6.0, 7.6, 7.6], [push, {}, {}, {}])[0], 3)
        # A touch that ran past becomes the candidate: its own push counts from then on.
        self.assertEqual(run([130.0, 55.0, 12.0, 10.0], [{"post_trigger_mm": 1.4}, {}, {}, {}])[0], 3)
        self.assertEqual(run([130.0, 55.0, 12.0], [{}, {"post_trigger_mm": 1.4}, {}])[0], 2)

    def test_repeat_at_the_start_of_the_move_confirms_nothing(self):
        # Start-of-move false triggers repeat at the same travel (5 Dec: 1.1 and 1.0 mm).
        self.assertEqual(make_homing().homing_accel, 5000.0)    # 1 mm of ramp + 40 ms = 5 mm
        obj, kin, state = self.machine("x", {"x": [150.0, 3.0, 3.0, 3.0, 3.0, 3.0]})
        with self.assertRaisesRegex(CommandError, "X stop not confirmed: 6 touches"):
            kin.home(state.homing)
        obj, kin, state = self.machine("x", {"x": [150.0, 5.0, 5.0, 5.0, 5.0, 5.0]})
        with self.assertRaisesRegex(CommandError, "X stop not confirmed"):
            kin.home(state.homing)
        obj, kin, state = self.machine("x", {"x": [150.0, 5.1, 5.1]})
        kin.home(state.homing)
        self.assertIs(obj.last["x"]["stop_confirmed"], True)

    def test_step_history_decides_what_is_the_start_of_the_move(self):
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        # Steady steps before a short touch count, wherever the estimate puts the ramp.
        obj, kin, state = self.machine("x", {"x": [150.0, 4.0, 4.0]}, extras={"x": [{}, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[10.0, None, None], [4.0, None, None], [5.0, None, None]])
        # A short touch while the move accelerated is the start of the move: it
        # never confirms and is never confirmed.
        obj, kin, state = self.machine("x", {"x": [150.0, 8.0, 8.0, 8.0, 8.0, 8.0]},
                                       extras={"x": [{}] + [accelerating] * 5})
        with self.assertRaisesRegex(CommandError, "X stop not confirmed"):
            kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {})

    def test_touch_at_the_stop_that_still_accelerated_lengthens_the_back_off(self):
        # Input shaping, or a planner limit the plugin cannot see, stretches the
        # ramp: the touch finds the stop again but proves nothing. The axis then
        # comes from 30 ms of travel further back, and keeps doing so.
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0, 13.0]},
                                       extras={"x": [{}, accelerating, steady]})
        with self.assertLogs(level="INFO") as logs:
            kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[10.0, None, None], [13.0, None, None], [5.0, None, None]])
        self.assertEqual(obj.confirm_extra, {"x": 3.0})
        self.assertEqual(obj.last["x"]["confirm_dist_mm"], 13.0)
        self.assertEqual(state.notices, [])    # no trigger was away from the stop
        self.assertIn("accel_homing: X confirmation touch was still accelerating at the stop; its "
                      "back-off is 13.00 mm until restart (was 10.00 mm)",
                      [r.getMessage() for r in logs.records])
        self.assertEqual(obj._confirm_distance("x", obj.rails_by_axis["x"]), 13.0)
        self.assertEqual([round(b, 3) for b in state.budgets], [190.0, 193.0])
        # The next G28 of that axis starts with the longer back-off.
        later, later_kin, later_state = self.machine("x", {"x": [150.0, 13.0]})
        later.confirm_extra["x"] = 3.0
        later_kin.home(later_state.homing)
        self.assertEqual(self.targets(later)[0], [13.0, None, None])
        self.assertEqual(len(self.rehomes(later_state)), 1)
        # Twice too short: it grows twice. A slow axis grows by 2 mm at least.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0, 13.0, 16.0]},
                                       extras={"x": [{}, accelerating, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {"x": 6.0})
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0, 12.0]}, speed=40.0,
                                       extras={"x": [{}, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {"x": 2.0})
        # It never ends: the error names the cause.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0, 13.0, 16.0, 19.0, 22.0]},
                                       extras={"x": [{}] + [accelerating] * 5})
        with self.assertRaisesRegex(CommandError, r"from the 25\.0 mm confirmation distance within "
                                                  r"1\.5 mm at steady speed\..*or the touches still "
                                                  r"accelerated at the stop \(raise confirm_dist\)"):
            kin.home(state.homing)
        # It grows five times at most until restart: more room would not help.
        self.assertEqual(obj.confirm_extra, {"x": 15.0})
        rail = obj.rails_by_axis["x"]
        self.assertEqual(obj._lengthen_confirmation("x", rail, 25.0), 25.0)
        self.assertEqual(obj.confirm_extra, {"x": 15.0})
        # A short touch repeated while the move accelerated proves nothing and
        # lengthens nothing; the next steady one at that place confirms.
        obj, kin, state = self.machine("x", {"x": [150.0, 8.0, 8.0, 8.0]},
                                       extras={"x": [{}, steady, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:3], [[10.0, None, None], [8.0, None, None], [8.0, None, None]])
        self.assertEqual(obj.confirm_extra, {})

    def test_lengthening_starts_over_from_the_touch_that_caused_it(self):
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}

        def run(script, extras, **kwargs):
            obj, kin, state = self.machine("x", {"x": script}, extras={"x": extras}, **kwargs)
            kin.home(state.homing)
            return obj, state

        # A touch inside the window but short of the back-off lengthens too.
        obj, state = run([150.0, 9.9, 13.0], [{}, accelerating, steady])
        self.assertEqual(self.targets(obj)[:2], [[10.0, None, None], [13.0, None, None]])
        self.assertEqual(obj.confirm_extra, {"x": 3.0})
        # The short touches of the old start are forgotten: 7.2 mm does not
        # repeat the 7.0 mm of an approach that started 3 mm nearer.
        obj, state = run([150.0, 7.0, 10.0, 7.2, 13.0], [{}, steady, accelerating, steady, steady])
        self.assertEqual(len(self.rehomes(state)), 4)
        self.assertEqual(self.targets(obj), [[10.0, None, None], [7.0, None, None], [13.0, None, None],
                                             [7.2, None, None], [5.0, None, None]])
        # The lengthening touch is the candidate: its own push counts from then on.
        obj, state = run([150.0, 10.0, 15.8],
                         [{}, {"steady_before_trigger": False, "post_trigger_mm": 1.4}, steady])
        self.assertEqual(len(self.rehomes(state)), 2)
        # A false trigger before it is still reported, and does not stop the lengthening.
        obj, state = run([150.0, 3.0, 10.0, 13.0], [{}, {}, accelerating, steady])
        self.assertEqual(self.targets(obj)[:3], [[10.0, None, None], [3.0, None, None], [13.0, None, None]])
        self.assertEqual(len(state.notices), 1)
        self.assertIn("Touches travelled 150.00/3.00/10.00/13.00 mm", state.notices[0])
        self.assertEqual(obj.confirm_extra, {"x": 3.0})
        # After the longer first back-off it grows from the plain distance.
        obj, state = run([5.0, 15.0, 13.0], [{}, accelerating, steady])
        self.assertEqual(self.targets(obj), [[15.0, None, None], [13.0, None, None], [5.0, None, None]])
        self.assertEqual(obj.last["x"]["confirm_dist_mm"], 13.0)
        self.assertEqual(obj.confirm_extra, {"x": 3.0})

    def test_home_on_the_stop_with_a_long_ramp_lengthens_the_back_off(self):
        # Resting on the stop the first trigger comes late with the belts wound
        # up, and the longer back-off leaves the carriage only the confirmation
        # distance away. On a machine that ramps longer than estimated the touch
        # from there still accelerates: outside the window of the candidate, so
        # only perhaps the stop. It lengthens the back-off, but the first touch
        # stays the candidate: the next approach starts 3 mm further back, and
        # two steady touches from there agree.
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        for first in (1.6, 3.0, 6.0, 9.9):
            with self.subTest(first=first):
                obj, kin, state = self.machine("x", {"x": [first, 10.0, 13.0, 13.0]},
                                               extras={"x": [{}, accelerating, steady, steady]})
                with self.assertLogs(level="INFO") as logs:
                    kin.home(state.homing)
                self.assertEqual(self.targets(obj), [[10.0 + first, None, None], [13.0, None, None],
                                                     [13.0, None, None], [5.0, None, None]])
                self.assertEqual(obj.confirm_extra, {"x": 3.0})
                self.assertEqual(obj.last["x"]["confirm_dist_mm"], 13.0)
                self.assertEqual(state.notices, [])
                self.assertTrue(any("X began on its stop" in r.getMessage() for r in logs.records))
        # Still accelerating from there: it grows again, from that start.
        obj, kin, state = self.machine("x", {"x": [3.0, 10.0, 13.0, 16.0, 16.0]},
                                       extras={"x": [{}, accelerating, accelerating, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:4], [[13.0, None, None], [13.0, None, None],
                                                 [16.0, None, None], [16.0, None, None]])
        self.assertEqual(obj.confirm_extra, {"x": 6.0})
        self.assertEqual(state.notices, [])
        # A touch in the window of both was the stop again: one touch is enough.
        obj, kin, state = self.machine("x", {"x": [1.6, 10.0, 13.2]}, extras={"x": [
            {}, dict(accelerating, post_trigger_mm=0.2), steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[11.6, None, None], [13.0, None, None], [5.0, None, None]])
        self.assertEqual(state.notices, [])
        # That touch may as well be a false trigger while the move started. It
        # is never the candidate: one steady trigger near it confirms nothing,
        # and the stop is confirmed where the first touch found it.
        obj, kin, state = self.machine("x", {"x": [3.0, 9.0, 13.0, 16.0]},
                                       extras={"x": [{}, accelerating, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[13.0, None, None], [12.0, None, None],
                                             [13.0, None, None], [5.0, None, None]])
        self.assertEqual(len(state.notices), 1)
        self.assertIn("Touches travelled 3.00/9.00/13.00/16.00 mm", state.notices[0])
        # The short touches of the old start are forgotten when the start moves:
        # 11.2 mm from the new one is not where 11.0 mm from the old one was.
        obj, kin, state = self.machine("x", {"x": [3.0, 11.0, 10.0, 11.2, 16.0]},
                                       extras={"x": [{}, steady, accelerating, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[13.0, None, None], [11.0, None, None], [13.0, None, None],
                                             [11.2, None, None], [5.0, None, None]])
        self.assertEqual(len(state.notices), 1)
        # From the usual rest 5 mm from the stop: a false trigger 9 mm into the
        # approach and one stray near it are not a stop. The touch is repeated
        # and runs on to where the first one found it.
        obj, kin, state = self.machine("x", {"x": [5.0, 9.0, 12.2, 18.0]},
                                       extras={"x": [{}, accelerating, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[15.0, None, None], [12.0, None, None],
                                             [12.2, None, None], [5.0, None, None]])
        self.assertEqual(len(state.notices), 1)
        # The candidate itself still takes one touch, as before any lengthening
        # (the stated limit): were the first touch a trigger while its move
        # started, one trigger at steady speed in its window confirms it, here
        # from the start that was moved back. The notice is printed.
        obj, kin, state = self.machine("x", {"x": [3.73, 9.02, 15.43]},
                                       extras={"x": [accelerating, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[10.0 + 3.73, None, None], [9.02 + 3.0, None, None],
                                             [5.0, None, None]])
        self.assertEqual(len(state.notices), 1)
        # Only from the confirmation distance on, less the window: a shorter
        # touch that accelerates is the start of the move.
        obj, kin, state = self.machine("x", {"x": [3.0, 8.5, 16.0]},
                                       extras={"x": [{}, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[13.0, None, None], [11.5, None, None], [5.0, None, None]])
        self.assertEqual(obj.confirm_extra, {"x": 3.0})
        self.assertEqual(len(state.notices), 1)    # 8.5 mm was short of the confirmed stop
        obj, kin, state = self.machine("x", {"x": [3.0] + [8.4] * 5},
                                       extras={"x": [{}] + [accelerating] * 5})
        with self.assertRaisesRegex(CommandError, "X stop not confirmed"):
            kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {})
        # A steady touch there needs no more room: confirmed by its repeat.
        obj, kin, state = self.machine("x", {"x": [3.0, 10.0, 10.0]},
                                       extras={"x": [{}, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {})
        self.assertEqual(state.notices, [])
        # Only up to the back-off: a touch that ran past its candidate while it
        # still accelerated is the new candidate, not the stop again. Nothing
        # lengthens and the false trigger is reported.
        for script, first_target in (([150.0, 13.1, 10.0], 10.0), ([3.0, 16.2, 10.0], 13.0)):
            with self.subTest(script=script):
                obj, kin, state = self.machine("x", {"x": script}, extras={"x": [{}, accelerating, {}]})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj), [[first_target, None, None], [10.0, None, None],
                                                     [5.0, None, None]])
                self.assertEqual(obj.confirm_extra, {})
                self.assertEqual(len(state.notices), 1)
        obj, kin, state = self.machine("x", {"x": [150.0, 13.1, 10.0]},
                                       extras={"x": [CRUISE, accelerating, {}]})
        kin.home(state.homing)
        self.assertEqual((obj.cruise_suspended, obj.confirm_extra), ({"x"}, {}))
        # At the five-step limit nothing grows and the start stays: the error
        # names the distance in use.
        obj, kin, state = self.machine("x", {"x": [3.0] + [25.0] * 5},
                                       extras={"x": [{}] + [accelerating] * 5})
        obj.confirm_extra["x"] = 15.0
        with self.assertRaisesRegex(CommandError, r"from the 25\.0 mm confirmation distance"):
            kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[28.0, None, None]] + [[25.0, None, None]] * 4)
        self.assertEqual(obj.confirm_extra, {"x": 15.0})
        # With the start where it was, the short touches from it still count:
        # the touch after the one that could not lengthen repeats the one before.
        obj, kin, state = self.machine("x", {"x": [3.0, 26.0, 24.0, 26.0]},
                                       extras={"x": [{}, steady, accelerating, steady]})
        obj.confirm_extra["x"] = 15.0
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[28.0, None, None], [26.0, None, None],
                                             [24.0, None, None], [5.0, None, None]])
        self.assertEqual(len(state.notices), 1)    # 24 mm was short of the confirmed stop
        obj, kin, state = self.machine("x", {"x": [3.0, 1.2, 3.0, 26.0, 24.0, 26.0]},
                                       extras={"x": [{}, steady, steady, steady, accelerating, steady]})
        obj.confirm_extra["x"] = 15.0
        kin.home(state.homing)
        self.assertIs(obj.last["x"]["stop_confirmed"], True)
        self.assertEqual(len(self.rehomes(state)), 5)
        # Remembered, they are judged again like any short touch. Each push
        # loses 1.6 mm here: the touch that confirms is 3.2 mm past the short
        # touch, which is reported although the touch between them repeated it.
        obj, kin, state = self.machine("x", {"x": [3.0, 24.6, 26.2, 27.8]}, extras={"x": [
            {}, dict(steady, post_trigger_mm=1.6), dict(accelerating, post_trigger_mm=1.6),
            dict(steady, post_trigger_mm=1.6)]})
        obj.confirm_extra["x"] = 15.0
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[28.0, None, None], [24.6, None, None],
                                             [26.2, None, None], [5.0, None, None]])
        self.assertEqual(len(state.notices), 1)
        # So is one that the touch which could not lengthen did not repeat,
        # even when the touch that confirms does.
        obj, kin, state = self.machine("x", {"x": [8.0, 28.6, 26.07, 27.57]}, extras={"x": [
            accelerating, {}, dict(accelerating, post_trigger_mm=0.8), dict(steady, post_trigger_mm=0.8)]})
        obj.confirm_extra["x"] = 15.0
        kin.home(state.homing)
        self.assertEqual(state.homes["x"], 4)
        self.assertEqual(len(state.notices), 1)
        # The touch that could not lengthen is placed by a later touch from its
        # start, not by an earlier one like it: 28.1 and 28.3 mm agree, 3 mm and
        # more from the two that confirm.
        obj, kin, state = self.machine("x", {"x": [8.0, 28.1, 28.3, 25.2, 23.8]}, extras={"x": [
            {}, dict(accelerating, post_trigger_mm=1.6), accelerating,
            dict(steady, post_trigger_mm=0.8), {"post_trigger_mm": 1.6}]})
        obj.confirm_extra["x"] = 15.0
        kin.home(state.homing)
        self.assertEqual(state.homes["x"], 5)
        self.assertEqual(len(state.notices), 1)

    def test_lengthened_back_off_stays_on_the_rail(self):
        # 12 mm of rail behind the stop: 10 + 3 mm does not fit. Nothing grows,
        # nothing is kept for the next G28, and the home goes on from 10 mm.
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        obj, kin, state = self.machine("x", {"x": [0.3, 8.5, 10.3]}, bounds=(0.0, 12.0),
                                       extras={"x": [{}, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:2], [[10.3, None, None], [8.5, None, None]])
        self.assertIs(obj.last["x"]["stop_confirmed"], True)
        self.assertEqual(obj.confirm_extra, {})
        obj, kin, state = self.machine("x", {"x": [11.0, 10.0, 10.0]}, bounds=(0.0, 12.0), positive=True,
                                       extras={"x": [{}, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[2.0, None, None], [2.0, None, None], [7.0, None, None]])
        self.assertEqual(obj.confirm_extra, {})
        # Never a way to pass: touches that all accelerate still end in the error.
        obj, kin, state = self.machine("x", {"x": [11.0] + [10.0] * 5}, bounds=(0.0, 12.0),
                                       extras={"x": [{}] + [accelerating] * 5})
        with self.assertRaisesRegex(CommandError, r"X stop not confirmed.*from the 10\.0 mm"):
            kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {})
        # Exactly the room there is still grows; one step more does not.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0, 13.0, 13.0]}, bounds=(0.0, 13.0),
                                       extras={"x": [{}, accelerating, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:3], [[10.0, None, None], [13.0, None, None], [13.0, None, None]])
        self.assertEqual(obj.confirm_extra, {"x": 3.0})
        # The room is what lies behind the stop, with the stop inside the range.
        for positive, stop, bounds, target in ((False, 10.0, (0.0, 25.0), 23.0), (True, 20.0, (5.0, 30.0), 7.0)):
            with self.subTest(positive=positive):
                rail_info = info(speed=100.0, retract=0.0)._replace(positive_dir=positive,
                                                                    position_endstop=stop)
                obj, kin, state = self.machine("x", {"x": [150.0, 10.0, 13.0, 13.0]}, bounds=bounds,
                                               homing_info=rail_info,
                                               extras={"x": [{}, accelerating, accelerating, steady]})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj)[1:3], [[target, None, None], [target, None, None]])
                self.assertEqual(obj.confirm_extra, {"x": 3.0})
        # The start that moves back behind a touch short of the candidate is
        # held too: it is never further behind the candidate than the rail is
        # long. On 15 mm it stays where the first back-off put it; on 17 mm it
        # moves 1 mm of the 3 mm.
        for high, back_off, travel in ((15.0, 15.0, 13.0), (17.0, 16.0, 14.0)):
            with self.subTest(high=high):
                obj, kin, state = self.machine("x", {"x": [6.0, 13.0, travel, travel]}, bounds=(0.0, high),
                                               extras={"x": [{}, accelerating, steady, steady]})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj), [[back_off, None, None], [travel, None, None],
                                                     [travel, None, None], [5.0, None, None]])
                self.assertEqual(obj.confirm_extra, {"x": 3.0})
                self.assertEqual(state.notices, [])
        # A start that could not move keeps its short touches: on 12 mm nothing
        # grows, on 13 mm the distance does while the start is at the rail end.
        # The three touches from that start agree. On 12 mm they put the stop
        # 2.3 mm nearer than a first trigger that travelled 0.3 mm, which is
        # reported; on 13 mm 4 mm nearer than one that travelled 5 mm: it came late.
        for high, first, back_off, short, extra, notices in ((12.0, 0.3, 10.3, 8.0, {}, 1),
                                                             (13.0, 5.0, 13.0, 9.0, {"x": 3.0}, 0)):
            with self.subTest(high=high):
                obj, kin, state = self.machine("x", {"x": [first, short, 8.6, short]}, bounds=(0.0, high),
                                               extras={"x": [{}, steady, accelerating, steady]})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj), [[back_off, None, None], [short, None, None],
                                                     [8.6, None, None], [5.0, None, None]])
                self.assertEqual(obj.confirm_extra, extra)
                self.assertEqual(len(state.notices), notices)
        # The touch that could not move the start is still judged by the touches
        # after it, as on a rail with room: a steady touch from before it does
        # not place it. 8.5 mm stopped 3 mm short of the stop that 11.5 mm
        # confirms, at the candidate or as the repeat of the 10 mm touch.
        for last, notices in ((11.5, 1), (11.4, 1), (10.0, 0)):
            with self.subTest(last=last):
                obj, kin, state = self.machine("x", {"x": [5.0, 10.0, 8.5, last]}, bounds=(0.0, 13.0),
                                               extras={"x": [{}, steady, accelerating, steady]})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj), [[13.0, None, None], [10.0, None, None],
                                                     [8.5, None, None], [5.0, None, None]])
                self.assertEqual(len(state.notices), notices)
        # A short touch kept that way is still compared with the touch that
        # confirms: 9.0 mm was repeated by the touch that could not move the
        # start, but the candidate 3.9 mm on is the stop. And an earlier touch
        # that lengthened from the same start places nothing: 8.6 and 8.7 mm
        # agree, 3.3 mm short of the stop.
        for high, script, verdicts, back_offs in (
                (13.0, [5.0, 9.0, 8.6, 12.9], [steady, accelerating, steady], [13.0, 9.0, 8.6, 5.0]),
                (12.0, [2.0, 8.6, 8.7, 12.0], [accelerating, accelerating, steady], [12.0, 8.6, 8.7, 5.0])):
            with self.subTest(script=script):
                obj, kin, state = self.machine("x", {"x": script}, bounds=(0.0, high),
                                               extras={"x": [{}] + verdicts})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj), [[back_off, None, None] for back_off in back_offs])
                self.assertEqual(len(state.notices), 1)
        # A start that moved part of the step is a new start as well. On 16 mm
        # it moves 1 mm of the 3 mm: 12 mm from there is not where 12 mm from
        # the old start was, so that place takes two touches from the new one.
        obj, kin, state = self.machine("x", {"x": [5.0, 12.0, 11.6, 12.0, 12.0]}, bounds=(0.0, 16.0),
                                       extras={"x": [{}, steady, accelerating, steady, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj), [[15.0, None, None], [12.0, None, None], [12.6, None, None],
                                             [12.0, None, None], [5.0, None, None]])
        self.assertEqual(state.notices, [])
        # A later touch in the window of the candidate takes over as on any rail.
        obj, kin, state = self.machine("x", {"x": [6.0, 12.0, 14.6, 13.0]}, bounds=(0.0, 15.0),
                                       extras={"x": [{}, accelerating, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(self.targets(obj)[:3], [[15.0, None, None], [12.0, None, None], [13.0, None, None]])
        self.assertIs(obj.last["x"]["stop_confirmed"], True)

    def test_candidate_that_crept_closer_through_lengthening_touches_is_reported(self):
        # Each touch may stop 1.5 mm short of its back-off. Touches that
        # lengthen the back-off become the candidate, so those windows add up:
        # a stop found more than 1.5 mm nearer than the first trigger is said.
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}

        def run(script, extras):
            obj, kin, state = self.machine("x", {"x": script}, extras={"x": extras})
            kin.home(state.homing)
            self.assertIs(obj.last["x"]["stop_confirmed"], True)
            return len(state.notices)

        self.assertEqual(run([150.0, 10.0, 13.0], [{}, accelerating, steady]), 0)
        self.assertEqual(run([150.0, 9.9, 11.6], [{}, accelerating, steady]), 0)     # 0.1 + 1.4 mm
        self.assertEqual(run([150.0, 9.0, 12.0], [{}, accelerating, steady]), 1)     # 1.0 + 1.0 mm
        self.assertEqual(run([150.0, 8.5, 11.5], [{}, accelerating, steady]), 1)
        self.assertEqual(run([150.0, 8.5, 11.5, 14.5, 17.5, 20.5], [{}] + [accelerating] * 4 + [steady]), 1)
        # A touch that ran long (lost steps) takes nothing off the next one.
        self.assertEqual(run([150.0, 11.0, 11.6], [{}, accelerating, steady]), 0)    # -1.0 + 1.4 mm
        # After a short first touch the first travel is allowed on top.
        self.assertEqual(run([5.0, 15.0, 11.5], [{}, accelerating, steady]), 0)
        self.assertEqual(run([2.0, 10.5, 11.5], [{}, accelerating, steady]), 0)      # 1.5 + 1.5 <= 3.5
        self.assertEqual(run([1.0, 9.5, 11.5], [{}, accelerating, steady]), 1)       # 1.5 + 1.5 > 2.5
        obj, kin, state = self.machine("x", {"x": [150.0, 8.5, 11.5]},
                                       extras={"x": [{}, accelerating, steady]})
        kin.home(state.homing)
        self.assertIn("Touches travelled 150.00/8.50/11.50 mm", state.notices[0])

    def test_touch_that_lengthened_short_of_the_candidate_is_judged_by_the_touches_after_it(self):
        # The touch that lengthens the back-off short of the candidate is at
        # the stop when a later touch from its start stopped where it did. On a
        # home whose touches are all on the stop nothing is reported.
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}

        def run(script, verdicts, post=0.3):
            # post: the push of every touch, or one push per touch.
            pushes = post if isinstance(post, list) else [post] * len(script)
            obj, kin, state = self.machine("x", {"x": script}, extras={"x": [
                dict(verdict, post_trigger_mm=push) for verdict, push in zip(verdicts, pushes)]})
            with self.assertLogs(level="INFO") as logs:
                kin.home(state.homing)
            self.assertIs(obj.last["x"]["stop_confirmed"], True)
            self.assertEqual(state.homes["x"], len(script))
            return (len(state.notices), any("X began on its stop" in r.getMessage() for r in logs.records),
                    [round(target[0], 6) for target in self.targets(obj)])

        # Each push loses 1.6 mm: the confirming touch is 3.2 mm past the touch
        # that lengthened, but the short touch between them is 1.6 mm from each.
        self.assertEqual(run([4.0, 10.8, 15.4, 17.0], [accelerating, accelerating, steady, steady], post=1.6),
                         (0, False, [14.0, 13.8, 15.4, 5.0]))
        # The same when two short touches confirm.
        self.assertEqual(run([6.0, 10.5, 15.1, 16.7], [accelerating, accelerating, steady, steady], post=1.6),
                         (0, True, [16.0, 13.5, 15.1, 5.0]))
        # No later touch stopped where it did: it was not at the stop.
        self.assertEqual(run([4.0, 9.0, 15.4, 17.0], [accelerating, accelerating, steady, steady], post=1.6)[0], 1)
        self.assertEqual(run([6.21, 10.05, 16.78, 16.84], [accelerating, accelerating, steady, steady])[:2],
                         (1, False))
        # Nor when a second touch lengthens short of the candidate somewhere else.
        self.assertEqual(run([5.01, 9.21, 16.48, 20.89], [accelerating, accelerating, accelerating, steady])[0], 1)
        self.assertEqual(run([3.0, 10.0, 13.0, 16.0, 16.0], [accelerating] * 3 + [steady] * 2)[:2], (0, True))
        # It is judged once the home is confirmed, not at a short touch before that.
        self.assertEqual(run([3.0, 11.2, 12.6, 14.7], [accelerating, accelerating, steady, steady], post=1.5)[0], 0)
        # A touch just past where the steps turn steady, then the same place
        # just before it: the second lengthens the back-off, and the first was
        # where it is.
        self.assertEqual(run([5.83, 11.6, 14.75, 14.62, 17.6, 17.6],
                             [accelerating, accelerating, steady, accelerating, steady, steady]),
                         (0, True, [15.83, 14.6, 14.75, 17.62, 17.6, 5.0]))
        # A remembered short touch somewhere else is still reported.
        self.assertEqual(run([5.83, 11.6, 12.5, 14.62, 17.6, 17.6],
                             [accelerating, accelerating, steady, accelerating, steady, steady])[0], 1)
        # So is one that still accelerated: that was the start of its move.
        self.assertEqual(run([3.0, 8.0, 9.5, 15.0], [accelerating] * 3 + [steady], post=1.6)[0], 1)
        # And so is any short touch when the lengthening touch is at the candidate.
        self.assertEqual(run([5.0, 13.4, 14.0, 13.0], [accelerating, steady, accelerating, steady])[0], 1)
        # The window is that of the touch that lengthened: the steps its own
        # push lost, not those of the first touch.
        self.assertEqual(run([4.0, 10.8, 16.0], [accelerating, accelerating, steady], post=[0.0, 1.6, 0.3])[:2],
                         (0, False))
        # The lengthening touch repeats a short touch as any touch does: it may
        # travel further by the window and the steps the push of that short
        # touch lost. 2.15 mm further after a 1.6 mm push is the same place.
        self.assertEqual(run([5.83, 11.6, 14.75, 16.9, 19.9, 19.9],
                             [accelerating, accelerating, steady, accelerating, steady, steady], post=1.6),
                         (0, True, [15.83, 14.6, 14.75, 19.9, 19.9, 5.0]))
        # It is not judged at a touch that repeats a short touch while its move
        # still accelerates: that confirms nothing, and the touch that does is
        # in its window.
        self.assertEqual(run([1.0, 8.6, 10.0, 10.0, 12.9],
                             [accelerating, accelerating, steady, accelerating, steady], post=1.6)[:2], (0, False))
        # Any later touch from its start places it, also one that still accelerated.
        self.assertEqual(run([1.0, 8.6, 11.0, 13.5], [accelerating] * 3 + [steady], post=[0.3, 0.0, 1.6, 0.3])[:2],
                         (0, False))
        # The limit of comparing touch by touch: each comparison has its own
        # window, so triggers that step up to the stop within the window each
        # time count as one place. Here the touch that lengthened is 3.5 mm
        # short of the confirmed stop. Without the touch between it is reported.
        self.assertEqual(run([4.0, 10.7, 15.45, 17.2], [accelerating, accelerating, steady, steady])[0], 0)
        self.assertEqual(run([4.0, 10.7, 17.2], [accelerating, accelerating, steady])[0], 1)

    def test_lengthening_short_of_the_candidate_rule_by_rule(self):
        # One script for each part of the rules around a touch that lengthens
        # the back-off short of the candidate.
        fast, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        fast_push, steady_push = dict(fast, post_trigger_mm=1.6), dict(steady, post_trigger_mm=1.6)

        def run(script, verdicts, extra=0.0, bounds=(0.0, 300.0)):
            obj, kin, state = self.machine("x", {"x": script}, bounds=bounds, extras={"x": [{}] + verdicts})
            if extra:
                obj.confirm_extra["x"] = extra
            with self.assertLogs(level="INFO") as logs:
                kin.home(state.homing)
            self.assertIs(obj.last["x"]["stop_confirmed"], True)
            self.assertEqual(state.homes["x"], len(script))    # confirmed by the last touch, not before
            return (len(state.notices), any("X began on its stop" in r.getMessage() for r in logs.records),
                    [round(target[0], 6) for target in self.targets(obj)])

        # The start moves by part of a step (18 mm of rail: 2 of 3 mm): the
        # short touch of the old start is forgotten all the same. 9 mm from the
        # new start is another place, and takes two touches.
        self.assertEqual(run([6.0, 9.0, 8.6, 9.0, 9.0], [steady, fast, steady, steady], bounds=(0.0, 18.0)),
                         (1, False, [16.0, 9.0, 10.6, 9.0, 5.0]))
        # With the start where it was every short touch from it still counts,
        # not only the last one.
        self.assertEqual(run([3.0, 26.0, 22.0, 24.0, 26.0], [steady, steady, fast, steady], extra=15.0),
                         (1, False, [28.0, 26.0, 22.0, 24.0, 5.0]))
        # And the touch that could not move the start is still judged by the
        # touches after it.
        self.assertEqual(run([3.0, 24.0, 28.0], [fast, steady], extra=15.0), (1, False, [28.0, 24.0, 5.0]))
        # A touch of unknown travel while that touch waits to be judged.
        self.assertEqual(run([3.0, 10.0, None, 13.0], [fast, {}, steady]), (1, False, [13.0, 13.0, 13.0, 5.0]))
        # A touch at the candidate that still accelerates judges it as well.
        self.assertEqual(run([3.0, 10.0, 16.0, 16.0], [fast, fast, steady]), (1, False, [13.0, 13.0, 16.0, 5.0]))
        # A lengthening does not forget a false trigger found before it.
        self.assertEqual(run([150.0, 20.0, 10.0, 13.0], [steady, fast, steady])[0], 1)
        # Every remembered short touch has to be repeated by the lengthening
        # touch, the first and the last.
        self.assertEqual(run([5.0, 9.0, 11.0, 9.2, 12.2, 12.2], [steady, steady, fast, steady, steady])[:2],
                         (1, False))
        self.assertEqual(run([5.0, 11.0, 9.0, 9.2, 12.2, 12.2], [steady, steady, fast, steady, steady])[:2],
                         (1, False))
        # It repeats a short touch within the push of that touch.
        self.assertEqual(run([5.0, 11.0, 13.0, 17.0], [steady_push, fast, steady]),
                         (0, False, [15.0, 11.0, 16.0, 5.0]))
        # Any later touch from its start places the touch that lengthened: one
        # that still accelerated, the first or the last of the remembered ones.
        self.assertEqual(run([5.0, 8.6, 8.0, 10.8], [fast, fast_push, steady], bounds=(0.0, 12.0))[0], 0)
        self.assertEqual(run([5.0, 8.6, 10.2, 8.6, 10.8], [fast, steady, steady_push, steady],
                             bounds=(0.0, 12.0))[0], 0)
        self.assertEqual(run([5.0, 8.6, 8.0, 10.2, 10.8], [fast, fast_push, steady, steady],
                             bounds=(0.0, 12.0))[0], 0)
        # It is not judged at a repeat that is not past the start of its move.
        self.assertEqual(run([5.0, 9.5, 7.6, 7.7, 10.5], [fast, steady_push, fast_push, steady],
                             bounds=(0.0, 12.0))[0], 0)

    def test_learned_extra_is_per_axis_and_lasts_until_restart(self):
        accelerating, steady = {"steady_before_trigger": False}, {"steady_before_trigger": True}
        obj, kin, state = self.machine("xy", {"x": [150.0, 10.0, 13.0], "y": [150.0, 10.0]},
                                       extras={"x": [{}, accelerating, steady]})
        kin.home(state.homing)
        self.assertEqual(obj.confirm_extra, {"x": 3.0})
        self.assertEqual(obj._confirm_distance("y", obj.rails_by_axis["y"]), 10.0)
        self.assertIn([None, 10.0, None], self.targets(obj))
        # Motors off (M84, a failed G28) is not a restart.
        obj._cancel_pending_operations()
        self.assertEqual(obj.confirm_extra, {"x": 3.0})

    def test_cruise_blame_counts_from_the_longer_first_back_off(self):
        # confirm_dist 50: the cruise threshold fires 30 mm into the first
        # approach. The axis backs off 80 mm; 82 mm is no clear run-on.
        for travel, suspended in ((82.0, set()), (83.01, {"x"})):
            with self.subTest(travel=travel):
                obj, kin, state = self.machine("x", {"x": [30.0, travel, 50.0]},
                                               extras={"x": [CRUISE, {}, {}]},
                                               options={"confirm_dist": "50"})
                kin.home(state.homing)
                self.assertEqual(self.targets(obj)[:2], [[80.0, None, None], [50.0, None, None]])
                self.assertEqual(obj.cruise_suspended, suspended)

    def test_agreement_window_is_the_second_touch_tolerance(self):
        for travel, confirmed in ((10.0 - TOLERANCE, True), (10.0 + TOLERANCE, True),
                                  (10.0 - TOLERANCE - 0.01, False), (10.0 + TOLERANCE + 0.01, False)):
            with self.subTest(travel=travel):
                obj, kin, state = self.machine("x", {"x": [150.0, travel, 10.0]})
                kin.home(state.homing)
                self.assertEqual(len(self.rehomes(state)), 1 if confirmed else 2)

    def test_steps_lost_against_the_stop_lengthen_the_window_by_that_push(self):
        # 1.9 mm commanded into the stop after contact, 1.6 mm of it lost: the
        # next approach is that much longer. Not more than the tolerance again.
        for push, travel, confirmed in ((1.9, 11.6, True), (1.9, 13.0, True), (1.9, 13.01, False),
                                        (0.3, 11.79, True), (0.3, 11.81, False), (None, 11.6, False),
                                        (-1.0, 11.6, False), (float("nan"), 11.6, False)):
            with self.subTest(push=push, travel=travel):
                obj, kin, state = self.machine("x", {"x": [175.0, travel, 10.0]},
                                               extras={"x": [{"post_trigger_mm": push}, {}, {}]})
                kin.home(state.homing)
                self.assertEqual(len(self.rehomes(state)), 1 if confirmed else 2)
        # The margin before a cruise threshold is blamed grows by the same push.
        obj, kin, state = self.machine("x", {"x": [179.79, 14.4, 10.0]}, extras={"x": [
            dict(CRUISE, onset_g=4.62, post_trigger_mm=1.4), {}, {}]})
        kin.home(state.homing)
        self.assertEqual(obj.cruise_suspended, set())
        obj, kin, state = self.machine("x", {"x": [179.79, 14.41, 10.0]}, extras={"x": [
            dict(CRUISE, onset_g=4.62, post_trigger_mm=1.4), {}, {}]})
        kin.home(state.homing)
        self.assertEqual(obj.cruise_suspended, {"x"})

    def test_missing_travel_is_never_a_confirmation(self):
        obj, kin, state = self.machine("x", {"x": [150.0, None, 10.0]})
        kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), 2)
        self.assertEqual(self.targets(obj)[:2], [[10.0, None, None], [10.0, None, None]])
        self.assertEqual(obj.last["x"]["confirm_travels_mm"], (150.0, None, 10.0))

    def test_never_agreeing_touches_stop_homing_without_a_final_back_off(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 40.0, 41.0, 42.0, 43.0, 44.0, 10.0]})
        with self.assertRaisesRegex(
                CommandError, r"X stop not confirmed: 6 touches travelled "
                              r"150\.00/40\.00/41\.00/42\.00/43\.00/44\.00 mm and none repeated an "
                              r"earlier trigger from the 10\.0 mm confirmation distance within 1\.5 mm "
                              r"at steady speed\. Either the trigger keeps firing away from the stop "
                              r".* or steps are lost against the stop \(lower homing_speed\), or the "
                              r"touches still accelerated at the stop \(raise confirm_dist\)"):
            kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), plugin.MAX_CONFIRM_REHOMES)
        self.assertNotIn([5.0, None, None], self.targets(obj))
        self.assertIsNone(obj.ordinary_home)
        self.assertNotIn("stop_confirmed", obj.last["x"])

    def test_confirmation_touch_is_not_given_a_whole_rail_to_miss_the_stop(self):
        # 300 mm rail, travel_margin 1.1: 330 mm for the first touch. A touch
        # that follows has what the earlier ones left, plus its own back-off.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(state.budgets, [330.0 - 150.0 + 10.0])
        self.assertEqual(obj.last["x"]["confirm_travels_mm"], (150.0, 10.0))
        obj, kin, state = self.machine("x", {"x": [130.35, 54.65, 10.0]})
        kin.home(state.homing)
        self.assertEqual([round(b, 3) for b in state.budgets], [209.65, 165.0])
        # A short touch returns to its start: the same room again.
        obj, kin, state = self.machine("x", {"x": [150.0, 1.2, 10.0]})
        kin.home(state.homing)
        self.assertEqual([round(b, 3) for b in state.budgets], [190.0, 190.0])
        # Never less than a second touch gets: twice the distance and 3 mm.
        obj, kin, state = self.machine("x", {"x": [325.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(state.budgets, [23.0])
        # An unknown travel gives the whole rail back.
        obj, kin, state = self.machine("x", {"x": [None, 150.0, 10.0]})
        kin.home(state.homing)
        self.assertEqual(state.budgets, [None, None])
        # Each axis has its own, and none is left for the next axis or G28.
        obj, kin, state = self.machine("xy", {"x": [150.0, 10.0], "y": [100.0, 10.0]},
                                       through_home_rails=True)
        seen = []
        state.on_first = lambda axis: seen.append(dict(obj.ordinary_home.get("travel_budget", {})))
        kin.home(state.homing)
        self.assertEqual(state.budgets, [190.0, 240.0])
        self.assertEqual(seen, [{}, {}])

    def test_positive_direction_backs_off_toward_lower_values(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]}, positive=True)
        kin.home(state.homing)
        self.assertEqual(self.rehomes(state)[0][1][0], 300.0 - 1.5 * 300.0)
        self.assertEqual(self.targets(obj), [[290.0, None, None], [295.0, None, None]])

    def test_zero_disables_and_keeps_a_single_touch(self):
        obj, kin, state = self.machine("x", {"x": [1.0]}, options={"confirm_dist": "0"})
        kin.home(state.homing)
        self.assertEqual(self.rehomes(state), [])
        self.assertEqual(obj.toolhead.moves, [([5.0, None, None], 100.0)])
        self.assertNotIn("stop_confirmed", obj.last["x"])

    def test_axis_override_confirms_only_that_axis(self):
        obj, kin, state = self.machine("xy", {"x": [150.0], "y": [150.0, 10.0]},
                                       options={"x_confirm_dist": "0"})
        kin.home(state.homing)
        self.assertEqual([call[0] for call in self.rehomes(state)], ["y"])

    def test_klipper_second_touch_that_ran_already_confirms(self):
        obj, kin, state = self.machine("x", {"x": [150.0]}, retract=5.0, extras={"x": [{"pass": 2}]})
        kin.home(state.homing)
        self.assertEqual(self.rehomes(state), [])

    def test_second_pass_without_a_retract_is_still_confirmed(self):
        # A Kalico rail min_home_dist re-home has two passes but checks only a minimum.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]}, extras={"x": [{"pass": 2}, {}]})
        kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), 1)

    def test_rail_with_klipper_second_touch_keeps_min_home_dist(self):
        obj, kin, state = self.machine("x", {"x": [3.0, 150.0]}, retract=5.0,
                                       options={"min_home_dist": "10"},
                                       extras={"x": [{"pass": 2}, {"pass": 2}]})
        kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), 1)
        self.assertNotIn("stop_confirmed", obj.last["x"])
        # The min_home_dist re-home gets no settle dwell and no seek budget.
        self.assertNotIn(obj.baseline_time, obj.toolhead.dwells)
        self.assertEqual(state.budgets, [None])

    def test_retract_without_a_second_touch_is_confirmed(self):
        # Kalico with use_sensorless_homing only retracts; the home had one pass.
        for extra in ({}, {"pass": 1}, {"pass": None}):
            with self.subTest(extra=extra):
                obj, kin, state = self.machine("x", {"x": [150.0, 10.0]}, retract=5.0,
                                               extras={"x": [extra, {}]})
                kin.home(state.homing)
                self.assertEqual(len(self.rehomes(state)), 1)
                self.assertIs(obj.last["x"]["stop_confirmed"], True)

    def test_distance_covers_the_ramp_min_home_dist_and_kalico_rail_settings(self):
        obj, _kin, _state = self.machine("x")
        rail = obj.rails_by_axis["x"]
        self.assertEqual(obj._start_of_move("x", rail), 1.0 + 4.0)
        self.assertEqual(obj._confirm_distance("x", rail), 10.0)
        # 150 mm/s at 1000 mm/s^2: 11.25 mm of ramp, 40 ms after it in which a
        # trigger may be the start, the 10 ms the speed is read over, and 2 mm.
        obj.homing_accel = 1000.0
        rail.info = rail.info._replace(speed=150.0)
        self.assertAlmostEqual(obj._start_of_move("x", rail), 11.25 + 6.0)
        self.assertAlmostEqual(obj._confirm_distance("x", rail), 11.25 + 6.0 + 1.5 + 2.0)
        # What an earlier home added for this axis comes on top of that too.
        obj.confirm_extra["x"] = 4.5
        self.assertAlmostEqual(obj._confirm_distance("x", rail), 20.75 + 4.5)
        del obj.confirm_extra["x"]
        # No cap: the live toolhead acceleration decides.
        obj.homing_accel = 0.0
        obj.toolhead.accel = 500.0
        self.assertAlmostEqual(obj._confirm_distance("x", rail), 22.5 + 6.0 + 1.5 + 2.0)
        # The speed never exceeds max_velocity (500 mm/s in the harness).
        rail.info = rail.info._replace(speed=900.0)
        self.assertAlmostEqual(obj._confirm_distance("x", rail), 250.0 + 20.0 + 5.0 + 2.0)
        rail.info = rail.info._replace(speed=100.0)
        obj.homing_accel, obj.toolhead.accel = 5000.0, 20000.0
        obj.min_home_dist["x"] = 25.0
        self.assertEqual(obj._confirm_distance("x", rail), 25.0)
        obj.confirm_extra["x"] = 3.0
        self.assertEqual(obj._confirm_distance("x", rail), 28.0)
        del obj.confirm_extra["x"]
        obj.min_home_dist["x"] = 0.0
        obj.confirm_dist["x"] = 30.0
        self.assertEqual(obj._confirm_distance("x", rail), 30.0)
        # What an earlier home added for this axis comes on top.
        obj.confirm_extra["x"] = 3.0
        self.assertEqual(obj._confirm_distance("x", rail), 33.0)
        obj.confirm_dist["x"] = 0.0
        self.assertEqual(obj._confirm_distance("x", rail), 0.0)

    def test_kalico_rail_acceleration_and_min_home_dist_lengthen_the_approach(self):
        # Kalico replaces the acceleration limit with the rail's own, lower or higher.
        kalico = types.SimpleNamespace(accel=400.0, **info(speed=100.0, retract=0.0)._asdict())
        obj, _kin, _state = self.machine("x", homing_info=kalico)
        rail = obj.rails_by_axis["x"]
        self.assertEqual(obj._homing_ramp("x", rail), (100.0, 400.0))
        self.assertAlmostEqual(obj._confirm_distance("x", rail), 12.5 + 4.0 + 1.0 + 2.0)
        kalico.accel = 9000.0
        self.assertEqual(obj._homing_ramp("x", rail), (100.0, 9000.0))
        for odd in (None, 0.0, -1.0, float("nan"), "fast"):
            kalico.accel = odd
            self.assertEqual(obj._homing_ramp("x", rail), (100.0, 5000.0))
        # A rail min_home_dist would re-home a shorter approach itself.
        kalico.min_home_dist = 20.0
        self.assertAlmostEqual(obj._confirm_distance("x", rail), 20.0 + TOLERANCE)

    def test_kalico_limited_kinematics_cap_the_axis_acceleration(self):
        obj, kin, _state = self.machine("xy")
        x_rail, y_rail = obj.rails_by_axis["x"], obj.rails_by_axis["y"]
        self.assertEqual(obj._homing_ramp("y", y_rail), (100.0, 5000.0))
        # limited_corexy: max_x_accel / max_y_accel, the lower of it and the live limit.
        kin.max_x_accel, kin.max_y_accel, kin.scale_per_axis = 20000.0, 600.0, False
        self.assertEqual(obj._homing_ramp("x", x_rail), (100.0, 5000.0))
        self.assertEqual(obj._homing_ramp("y", y_rail), (100.0, 600.0))
        self.assertAlmostEqual(obj._confirm_distance("y", y_rail), 100.0 * 100.0 / 1200.0 + 4.0 + 1.0 + 2.0)
        # scale_xy_accel: scaled with the live limit; never more than either kinematics applies.
        kin.scale_per_axis = True
        self.assertAlmostEqual(obj._homing_ramp("y", y_rail)[1], 5000.0 * 600.0 / (20000.0 ** 2 + 600.0 ** 2) ** 0.5)
        # limited_cartesian: max_accels and max_velocities per axis.
        del kin.max_x_accel, kin.max_y_accel
        kin.max_accels, kin.max_velocities, kin.scale_per_axis = [9000.0, 1200.0, 100.0], [300.0, 60.0, 20.0], False
        self.assertEqual(obj._homing_ramp("x", x_rail), (100.0, 5000.0))
        self.assertEqual(obj._homing_ramp("y", y_rail), (60.0, 1200.0))
        # Anything else there is ignored.
        for odd in ([None, 600.0], ["fast", 1.0], [0.0, -1.0], [float("nan"), 1.0], None, 7):
            kin.max_accels = odd
            self.assertEqual(obj._homing_ramp("y", y_rail)[1], 5000.0)

    def test_status_shows_the_distance_each_axis_really_backs_off(self):
        def status(obj):
            lines = []
            obj.cmd_STATUS(types.SimpleNamespace(respond_info=lines.append))
            return [line for line in lines if "confirmation touch" in line]

        tail = (" (a home counts once a touch from this far away stops at the same place again,"
                " within 1.5 mm; 0 disables)")
        obj, _kin, _state = self.machine("xy", options={"y_confirm_dist": "0"})
        self.assertEqual(status(obj), ["accel_homing: confirmation touch X 10 mm, Y off" + tail])
        obj, _kin, _state = self.machine("xy", speed=150.0, options={"homing_accel": "1000"})
        self.assertEqual(status(obj), ["accel_homing: confirmation touch X 20.75 mm, Y 20.75 mm" + tail])
        obj, _kin, _state = self.machine("x", retract=5.0)
        self.assertEqual(status(obj), ["accel_homing: confirmation touch X 10 mm unless Klipper's own "
                                       "second touch ran (homing_retract_dist), Y 10 mm" + tail])
        # Before the rails are known, the configured value.
        self.assertEqual(status(make_homing()), ["accel_homing: confirmation touch X 10 mm, Y 10 mm" + tail])

    def test_min_home_dist_lengthens_the_confirmation_back_off(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 25.0]}, options={"min_home_dist": "25"})
        kin.home(state.homing)
        self.assertEqual(obj.toolhead.moves[0][0], [25.0, None, None])
        self.assertEqual(obj.last["x"]["confirm_dist_mm"], 25.0)

    def test_back_off_outside_the_rail_raises_before_any_move(self):
        obj, kin, state = self.machine("x", {"x": [3.0]}, bounds=(0.0, 8.0))
        with self.assertRaisesRegex(CommandError, "out of range"):
            kin.home(state.homing)
        self.assertEqual(obj.toolhead.moves, [])
        self.assertEqual(self.rehomes(state), [])

    def test_workflow_session_is_never_confirmed(self):
        for name, value in (("session", object()), ("in_home", True)):
            with self.subTest(suppressed_by=name):
                obj, kin, state = self.machine("x", {"x": [3.0]})
                setattr(obj.workflows, name, value)
                kin.home(state.homing)
                self.assertEqual(self.rehomes(state), [])
        obj, kin, state = self.machine("x", {"x": [3.0]})
        obj.noise_session = object()
        kin.home(state.homing)
        self.assertEqual(self.rehomes(state), [])

    def test_confirmation_back_off_is_capped_waited_for_and_stops_on_cancel(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]})
        kin.home(state.homing)
        # Back-off and final release each run under the homing acceleration cap.
        self.assertEqual(obj.toolhead.accel_log, [5000.0, 20000.0, 5000.0, 20000.0])
        self.assertEqual(len(obj.toolhead.waits), 2)
        # Motors switched off while the cap is being set: nothing moves.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]})
        capped = obj.toolhead.set_max_velocities

        def cancel_while_capping(velocity, accel, scv, mcr):
            capped(velocity, accel, scv, mcr)
            if accel == 5000.0:
                obj._cancel_pending_operations()

        obj.toolhead.set_max_velocities = cancel_while_capping
        with self.assertRaisesRegex(CommandError, "re-home was interrupted"):
            kin.home(state.homing)
        self.assertEqual(obj.toolhead.moves, [])
        self.assertEqual(obj.toolhead.accel, 20000.0)
        # Cancelled during the back-off move: the axis is not homed again.
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]})
        move = obj.toolhead.manual_move

        def cancel_while_moving(coord, speed):
            move(coord, speed)
            obj._cancel_pending_operations()

        obj.toolhead.manual_move = cancel_while_moving
        with self.assertRaisesRegex(CommandError, "re-home was interrupted"):
            kin.home(state.homing)
        self.assertEqual(self.rehomes(state), [])

    def test_console_failure_does_not_fail_the_home(self):
        obj, kin, state = self.machine("x", {"x": [130.0, 55.0, 10.0]})

        def broken(message):
            raise RuntimeError("console gone")

        obj.fake_printer.objects["gcode"].respond_info = broken
        with self.assertLogs(level="ERROR"):
            kin.home(state.homing)
        self.assertIs(obj.last["x"]["stop_confirmed"], True)

    def test_notice_names_a_heading_of_the_troubleshooting_guide(self):
        import os
        import re
        guide = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "docs", "guide", "troubleshooting.md")
        with open(guide, encoding="utf-8") as handle:
            lines = handle.read().splitlines()
        obj, kin, state = self.machine("x", {"x": [130.0, 55.0, 10.0]})
        kin.home(state.homing)
        lost = self.replay([150.0, 12.0, 12.0, 11.6], [0.35] * 4)[1]
        for notice, expected in ((state.notices[0], "A home triggers before the stop"),
                                 (lost[0], "Steps lost before the trigger")):
            heading = re.search(r"[Ss]ee '([^']+)'", notice).group(1)
            self.assertEqual(heading, expected)
            self.assertIn("### " + heading, lines)

    def replay(self, travels, pushes, speed=50.0, steady=None, period=0.4):
        """Homes of a CoreXY X (4 full steps of a motor: period, in mm) at homing_accel 1000.

        Each touch goes through the real lost-step check, with the back-off it
        started from and the push of the touch before it. Returns (error, notices
        of the confirmation, touches, plugin object).
        """
        steady = steady or [True] * len(travels)
        extras = [{"post_trigger_mm": push, "steady_before_trigger": flag}
                  for push, flag in zip(pushes, steady)]
        obj, kin, state = self.machine("x", {"x": travels}, extras={"x": extras}, speed=speed,
                                       positive=True, options={"homing_accel": "1000"})
        obj._lost_step_shifts = lambda axis: [period, period]
        rails_end, before = obj._handle_rails_end, []

        def handle_rails_end(homing, rails):
            record = obj.last["x"]
            if before:
                record["believed_distance_to_stop_mm"] = 300.0 - obj.toolhead.moves[-1][0][0]
                obj.start_previous_push = before[-1]["post_trigger_mm"]
                record["lost_steps"] = obj._lost_step_check(
                    types.SimpleNamespace(axis="x", pass_no=1, effective_speed=speed), record, record["travel_mm_exact"])
            before.append(record)
            rails_end(homing, rails)

        obj._handle_rails_end = handle_rails_end
        error = None
        try:
            kin.home(state.homing)
        except CommandError as exc:
            error = str(exc)
        return (error, [n for n in state.notices if "than its position said" not in n],
                state.homes["x"], obj)

    LOST = (" mm further than its back-off, more than the push after a trigger can explain: steps were "
            "probably lost while the motors pushed into the stop before the trigger. The threshold may "
            "be above the first contact: calibrate the axis again, do not raise the threshold by hand. "
            "See 'Steps lost before the trigger' in the troubleshooting guide")
    FALSE_TRIGGER = ("accel_homing: X triggered away from the stop and was re-homed. Touches travelled %s "
                     "mm; the last one repeated an earlier trigger from a known distance, so the stop is "
                     "confirmed there. A trigger away from the stop means the threshold is too close to "
                     "the vibration before contact: see 'A home triggers before the stop' in the "
                     "troubleshooting guide")
    NOT_CONFIRMED = ("accel_homing: X stop not confirmed: 6 touches travelled %s mm and none repeated an "
                     "earlier trigger from the 10.0 mm confirmation distance within 1.5 mm at steady "
                     "speed. ")
    CAUSES = ("Either the trigger keeps firing away from the stop (threshold too close to the vibration "
              "before contact), or steps are lost against the stop (lower homing_speed), or the touches "
              "still accelerated at the stop (raise confirm_dist). Homing stopped")

    def test_steps_lost_before_the_trigger_on_every_touch_are_named(self):
        # Three G28 of one report at 50 mm/s: X lost 1.6 to 2.0 mm on every touch with
        # 0.2 to 0.4 mm pushed after the trigger. Its log has the pushes of the third.
        for travels, low, high in (([7.0, 19.0, 12.0, 12.0, 11.6], "1.60", "2.00"),
                                   ([6.6, 18.6, 12.0, 11.6], "1.60", "2.00")):
            with self.subTest(travels=travels):
                error, notices, touches, obj = self.replay(travels, [0.35] * len(travels))
                self.assertIsNone(error)
                self.assertEqual(touches, len(travels))
                self.assertIs(obj.last["x"]["stop_confirmed"], True)
                self.assertEqual(notices, [
                    "accel_homing: X needed %d touches to confirm the stop. Touches travelled %s mm; the "
                    "last one repeated an earlier trigger from a known distance, so the stop is confirmed "
                    "there. Each touch after the first ran %s to %s%s"
                    % (touches, "/".join("%.2f" % t for t in travels), low, high, self.LOST)])
        error, notices, touches, obj = self.replay([6.594, 18.6, 12.0, 12.0, 12.0, 12.0],
                                                   [0.294, 0.356, 0.363, 0.375, 0.344, 0.294])
        self.assertEqual((notices, touches), ([], 6))
        self.assertEqual(error, self.NOT_CONFIRMED % "6.59/18.60/12.00/12.00/12.00/12.00"
                         + "Each touch after the first ran 2.00 to 2.01" + self.LOST + ". Homing stopped")
        self.assertNotIn("stop_confirmed", obj.last["x"])

    def test_agreeing_touches_need_no_step_grid(self):
        # A 0.9 degree motor (0.2 mm period, under the limit of the grid check), and
        # losses between two multiples of 0.4 mm. Up to 0.5 mm apart they agree.
        for travels, period, low, high in (([6.6, 18.6, 12.0, 11.6], 0.2, "1.60", "2.00"),
                                           ([150.0, 12.2, 11.7], 0.4, "1.70", "2.20")):
            with self.subTest(travels=travels):
                error, notices, touches, _obj = self.replay(travels, [0.35] * len(travels),
                                                            period=period)
                self.assertEqual((error, touches, len(notices)), (None, len(travels), 1))
                self.assertTrue(notices[0].endswith("Each touch after the first ran %s to %s%s"
                                                    % (low, high, self.LOST)), notices[0])
        travels = [150.0, 12.21, 11.7]
        _error, notices, _touches, _obj = self.replay(travels, [0.35] * 3)
        self.assertEqual(notices, [self.FALSE_TRIGGER % "150.00/12.21/11.70"])

    def test_one_confirmation_touch_beyond_the_push_changes_nothing(self):
        # The same axis at 30 mm/s and once at 50 mm/s: confirmed by the second touch.
        for travels, pushes, speed in (([5.8, 16.6], [0.137, 0.113], 30.0),
                                       ([151.825, 12.0], [0.631, 0.394], 50.0)):
            with self.subTest(travels=travels):
                error, notices, touches, obj = self.replay(travels, pushes, speed)
                self.assertEqual((error, notices, touches), (None, [], 2))
                self.assertIs(obj.last["x"]["stop_confirmed"], True)
                self.assertIs(obj.last["x"]["lost_steps"]["beyond_push"], True)

    def test_other_touches_keep_the_general_messages(self):
        push = [0.35] * 6
        for travels, steady in (
                ([149.9, 1.71, 1.72, 1.73, 1.73, 1.72], [True] + [False] * 5),   # start of the move
                ([150.0, 40.0, 41.0, 42.0, 43.0, 44.0], None),                   # random places
                ([150.0, 12.0, 12.0, 12.0, 12.0, 12.0], [True] + [False] * 5),   # still accelerating
                ([150.0, 12.0, 12.0, 12.0, 12.0, 12.0], [True] * 5 + [None]),    # no step history
                ([150.0, 12.0, 12.8, 12.0, 12.8, 12.0], None)):                  # they disagree
            with self.subTest(travels=travels, steady=steady):
                error, notices, touches, _obj = self.replay(travels, push, steady=steady)
                self.assertEqual((notices, touches), ([], 6))
                self.assertEqual(error, self.NOT_CONFIRMED % "/".join("%.2f" % t for t in travels)
                                 + self.CAUSES)
        for travels, pushes in (([150.0, 12.0, 10.0], push),            # only one ran long
                                ([150.0, 12.8, 11.6], push),            # they disagree
                                ([150.0, 12.0, 12.0], [0.35, 1.7, 0.35]),   # the push explains one
                                ([150.0, 12.0, 11.6], [None, 0.35, 0.35]),  # unknown push
                                ([130.0, 55.0, 10.0], push)):           # a real false trigger
            with self.subTest(travels=travels, pushes=pushes):
                error, notices, touches, _obj = self.replay(travels, pushes)
                self.assertEqual((error, touches), (None, 3))
                self.assertEqual(notices, [self.FALSE_TRIGGER % "/".join("%.2f" % t for t in travels)])

    def test_cancel_or_shutdown_during_the_confirmation_is_reported(self):
        for cancel in ("motor_off", "shutdown"):
            with self.subTest(cancel=cancel):
                obj, kin, state = self.machine("x", {"x": [150.0, 10.0]})
                state.on_rehome = (obj._cancel_pending_operations if cancel == "motor_off" else
                                   lambda: setattr(obj.printer, "is_shutdown", lambda: True))
                with self.assertRaisesRegex(CommandError, "re-home was interrupted"):
                    kin.home(state.homing)
                self.assertEqual(len(obj.toolhead.moves), 1)
                self.assertNotIn("stop_confirmed", obj.last["x"])

    def test_unaccepted_confirmation_touch_raises(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]}, reasons={"x": ["impact", "pressed"]})
        with self.assertRaisesRegex(CommandError, "X re-home was not accepted"):
            kin.home(state.homing)

    def test_unaccepted_first_home_is_still_confirmed(self):
        obj, kin, state = self.machine("x", {"x": [0.3, 10.0]}, reasons={"x": ["pressed", "impact"]})
        kin.home(state.homing)
        self.assertEqual(len(self.rehomes(state)), 1)
        self.assertIs(obj.last["x"]["stop_confirmed"], True)

    def test_each_axis_is_confirmed_before_the_next_one_homes(self):
        obj, kin, state = self.machine("xy", {"x": [130.0, 55.0, 10.0], "y": [150.0, 10.0]},
                                       through_home_rails=True)
        kin.home(state.homing)
        # Y, and any Z homed by the same call, never starts from an unconfirmed X.
        self.assertEqual(state.order, [("x", 0), ("x", 1), ("x", 2), ("y", 0), ("y", 1)])
        self.assertEqual(obj.toolhead.moves[-1][0], [5.0, 5.0, None])
        # The hook is gone, nothing is confirmed twice and no budget is left behind.
        self.assertNotIn("home_rails", vars(state.homing))
        self.assertEqual(len(state.calls), 5)

    def test_cancellation_between_two_axes_stops_the_verification(self):
        obj, kin, state = self.machine("xy", {"x": [150.0, 10.0], "y": [150.0]},
                                       through_home_rails=True)
        inner = obj.kinematics_home

        def home(homing):
            homing.home_rails([obj.rails_by_axis["x"]], None, None)
            obj._cancel_pending_operations()    # motors switched off between X and Y
            homing.home_rails([obj.rails_by_axis["y"]], None, None)
            return inner

        obj.kinematics_home = home
        kin.home(state.homing)
        self.assertEqual(state.order, [("x", 0), ("x", 1), ("y", 0)])
        self.assertEqual(len(obj.toolhead.moves), 1)    # the X back-off; nothing after the cancel

    def test_min_home_dist_alone_is_also_judged_before_the_next_axis(self):
        obj, kin, state = self.machine("xy", {"x": [3.0, 150.0], "y": [150.0]}, through_home_rails=True,
                                       options={"confirm_dist": "0", "min_home_dist": "10"})
        kin.home(state.homing)
        self.assertEqual(state.order, [("x", 0), ("x", 1), ("y", 0)])
        self.assertEqual(state.budgets, [None])
        self.assertNotIn("stop_confirmed", obj.last["x"])

    def test_hook_is_removed_after_an_error_and_restores_an_own_attribute(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 40.0, 41.0, 42.0, 43.0, 44.0]},
                                       through_home_rails=True)
        with self.assertRaises(CommandError):
            kin.home(state.homing)
        self.assertNotIn("home_rails", vars(state.homing))
        self.assertIsNone(obj.ordinary_home)
        obj, kin, state = self.machine("x", {"x": [150.0, 10.0]}, through_home_rails=True)
        own = state.homing.home_rails
        state.homing.home_rails = own
        kin.home(state.homing)
        self.assertIs(vars(state.homing)["home_rails"], own)

    def test_homing_object_that_refuses_the_hook_is_confirmed_after_all_axes(self):
        obj, kin, state = self.machine("xy", {"x": [150.0, 10.0], "y": [150.0, 10.0]},
                                       through_home_rails=True)
        plain = type(state.homing)

        class Slotted(plain):
            __slots__ = ()

            def __setattr__(self, name, value):
                raise RuntimeError("no attributes here")

        homing = Slotted()
        self.assertEqual(kin.home(homing), "stock result")
        self.assertEqual(state.order, [("x", 0), ("y", 0), ("x", 1), ("y", 1)])
        self.assertIsNone(obj.ordinary_home)
        self.assertIs(obj.last["x"]["stop_confirmed"], True)

    def test_homing_object_without_home_rails_fails_before_any_move(self):
        obj, kin, state = self.machine("x", {"x": [150.0]})
        with self.assertRaisesRegex(CommandError, "X cannot be confirmed: this homing code offers "
                                                  "no home_rails"):
            kin.home(object())
        self.assertEqual(obj.toolhead.moves, [])
        self.assertIsNone(obj.ordinary_home)
        # With nothing to verify such an object homes as before.
        obj, kin, state = self.machine("x", {"x": [150.0]}, options={"confirm_dist": "0"})
        self.assertEqual(kin.home(object()), "stock result")
        self.assertEqual(self.targets(obj), [[5.0, None, None]])

    def test_nested_kinematics_home_invalidates_the_outer_confirmation(self):
        obj, kin, state = self.machine("x", {"x": [150.0, 150.0]})
        inner, nested = obj.kinematics_home, []

        def home(homing):
            result = inner(homing)
            if not nested:
                nested.append(True)
                kin.home(homing)   # for example a homing override that homes again
            return result

        obj.kinematics_home = home
        kin.home(state.homing)
        # As for the final back-off: a home inside a home is left to its owner.
        self.assertEqual(state.homes["x"], 2)
        self.assertEqual(self.rehomes(state), [])
        self.assertEqual(obj.toolhead.moves, [])


class SteadyBeforeTriggerTests(unittest.TestCase):
    """Whether a trigger came after the acceleration ramp, from the step history."""

    STEP = 0.0125

    def attempt(self, speed=100.0, accel=2000.0, start=10.0, steppers=1):
        ramp = speed / accel

        def position(when):
            t = max(when - start, 0.0)
            travelled = 0.5 * accel * t * t if t < ramp else 0.5 * accel * ramp * ramp + speed * (t - ramp)
            return int(travelled / self.STEP)

        stepper = types.SimpleNamespace(get_past_mcu_position=position, get_step_dist=lambda: self.STEP)
        return types.SimpleNamespace(steppers=[stepper] * steppers)

    def steady(self, onset, attempt=None, result="impact"):
        obj = make_homing()
        return obj._steady_before_trigger(attempt or self.attempt(),
                                          {"result": result, "onset_time_s": onset})

    def test_trigger_during_and_right_after_the_ramp_is_not_steady(self):
        # 100 mm/s at 2000 mm/s^2: the ramp ends 50 ms after the start at 10.0 s.
        for after_start in (0.020, 0.0465, 0.0532, 0.072, 0.085):
            with self.subTest(after_start=after_start):
                self.assertIs(self.steady(10.0 + after_start), False)

    def test_trigger_in_steady_travel_is_steady(self):
        # 40 ms plus the 10 ms window after the ramp reached 95 % of the speed.
        for after_start in (0.105, 0.125, 1.5):
            with self.subTest(after_start=after_start):
                self.assertIs(self.steady(10.0 + after_start), True)

    def test_steady_means_95_percent_of_the_speed_40_ms_before(self):
        # 41 ms after the ramp the window 40 ms earlier still held about 92 %
        # of the speed; 44 ms after it, about 97 %.
        self.assertIs(self.steady(10.0 + 0.091), False)
        self.assertIs(self.steady(10.0 + 0.094), True)

    def test_slow_coarse_steps_are_not_mistaken_for_a_ramp(self):
        # 21 mm/s with 0.0125 mm steps: 16 or 17 steps in a window, and 16/17 is under 95 %.
        attempt = self.attempt(speed=21.0, accel=1000.0)
        verdicts = {self.steady(12.0 + phase * 0.000037, attempt) for phase in range(400)}
        self.assertEqual(verdicts, {True})

    def test_unknown_when_the_history_cannot_say(self):
        self.assertIsNone(self.steady(None))
        self.assertIsNone(self.steady(10.2, result="pressed"))
        self.assertIsNone(self.steady(10.2, types.SimpleNamespace(steppers=[])))
        self.assertIsNone(self.steady(10.2, types.SimpleNamespace()))
        # No steps around the trigger: nothing to compare.
        self.assertIsNone(self.steady(9.0))
        broken = types.SimpleNamespace(steppers=[types.SimpleNamespace(
            get_past_mcu_position=lambda when: 1 / 0, get_step_dist=lambda: self.STEP)])
        self.assertIsNone(self.steady(10.2, broken))

    def test_record_of_every_homing_move_has_the_verdict(self):
        obj = make_homing(kin=Kin())
        endstop = with_endstops(obj)["x"]
        record = {"axis": "x", "pass": 1, "result": "impact", "onset_time_s": 10.2, "onset_g": 9.0,
                  "impact_peak_g": 12.0, "noise_pos_g": 1.0, "noise_neg_g": 1.0,
                  "trigger_after_arm_s": 0.2}
        attempt = self.attempt()
        attempt.__dict__.update(endstop=endstop, axis="x", pass_no=1, reason="impact", record=record,
                                effective_speed=100.0)
        obj.pending_move = attempt
        obj._handle_move_end(types.SimpleNamespace(get_mcu_endstops=lambda: [endstop],
                                                   stepper_positions=[]))
        self.assertIs(record["steady_before_trigger"], True)


class ConfirmPassThresholdTests(unittest.TestCase):
    def prepared(self, options, context=None, suspended=(), session=None):
        obj = make_homing(accel=20000.0, options=dict({"homing_accel": 1000}, **options))
        endstop = with_endstops(obj)["x"]
        start_session(obj, FakeRail(endstop))
        if session is not None:
            obj.workflows.session = session
            obj._detection_mapping = lambda axis: None
        move = types.SimpleNamespace(get_mcu_endstops=lambda: [endstop])
        obj._handle_move_begin(move)
        obj.ordinary_home = context
        obj.cruise_suspended.update(suspended)
        return obj, obj.prepare(endstop, 100.0)

    def test_first_touch_keeps_the_cruise_threshold(self):
        for context in (None, {"valid": True}, {"valid": True, "verifying": False}):
            with self.subTest(context=context):
                _obj, attempt = self.prepared({"x_cruise_threshold": 3.0}, context)
                self.assertAlmostEqual(attempt.cruise_limit_raw * attempt.count_g, 3.0)

    def test_re_home_and_suspended_axis_use_the_normal_threshold_only(self):
        for context, suspended in (({"valid": True, "verifying": True}, ()), (None, ("x",))):
            with self.subTest(context=context, suspended=suspended):
                obj, attempt = self.prepared({"x_cruise_threshold": 3.0}, context, suspended)
                self.assertIsNone(attempt.cruise_limit_raw)
                # Steady travel is still measured for the record.
                self.assertEqual(attempt.cruise_clock,
                                 obj.sensor_clock.print_time_to_clock(100.0 + 0.15 + 0.25) & 0xFFFFFFFF)

    def test_suspension_is_per_axis(self):
        _obj, attempt = self.prepared({"x_cruise_threshold": 3.0}, None, ("y",))
        self.assertAlmostEqual(attempt.cruise_limit_raw * attempt.count_g, 3.0)

    def test_calibration_tests_its_own_candidate_on_a_suspended_axis(self):
        # The notice of a suspension says "calibrate X again": that must work
        # without a restart. Any other session follows the suspension.
        candidate = mock_cruise = 2.5
        for mode, expected in (("calibration", candidate), ("test", None)):
            with self.subTest(mode=mode):
                obj = make_homing(accel=20000.0, options={"homing_accel": 1000})
                endstop = with_endstops(obj)["x"]
                start_session(obj, FakeRail(endstop))
                obj.workflows.session = {"mode": mode, "state": "running"}
                obj.workflows.cruise_threshold = lambda axis: mock_cruise
                obj._detection_mapping = lambda axis: None
                obj._handle_move_begin(types.SimpleNamespace(get_mcu_endstops=lambda: [endstop]))
                obj.cruise_suspended.add("x")
                attempt = obj.prepare(endstop, 100.0)
                if expected is None:
                    self.assertIsNone(attempt.cruise_limit_raw)
                else:
                    self.assertAlmostEqual(attempt.cruise_limit_raw * attempt.count_g, expected)

    def test_confirmation_touch_seeks_no_further_than_its_budget(self):
        # 150 mm/s at 1000 mm/s^2 on the 300 mm rail of the harness.
        full = 100.0 + 330.0 / 150.0 + 0.15 + 0.15
        for context, deadline in ((None, full), ({"valid": True, "verifying": True}, full),
                                  ({"valid": True, "verifying": True, "travel_budget": {"x": None}}, full),
                                  ({"valid": True, "verifying": True, "travel_budget": {"y": 23.0}}, full),
                                  ({"valid": True, "verifying": False, "travel_budget": {"x": 23.0}}, full),
                                  ({"valid": True, "verifying": True, "travel_budget": {"x": 500.0}}, full),
                                  ({"valid": True, "verifying": True, "travel_budget": {"x": 23.0}},
                                   100.0 + 23.0 / 150.0 + 0.15 + 0.15)):
            with self.subTest(context=context):
                _obj, attempt = self.prepared({}, context)
                self.assertAlmostEqual(attempt.deadline, deadline)


if __name__ == "__main__":
    unittest.main()
