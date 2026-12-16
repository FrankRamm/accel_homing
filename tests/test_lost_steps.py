"""Lost-step check: a home that began at a known position against the motors' step grid.

A motor that loses steps ends up whole electrical cycles away, 4 full steps
each. The check only reports; it never changes or fails a home.
"""
import types
import unittest
from unittest import mock

from harness import make_homing, plugin, stationary_stream
from test_post_contact import STEP, positions
from test_retract_noise import PositionedToolhead
from test_session import FakeRail, info, start_session, with_endstops


class Motor:
    def __init__(self, name, step_dist=STEP):
        self.name, self.step_dist = name, step_dist

    def get_name(self):
        return self.name

    def get_step_dist(self):
        return self.step_dist

    def is_active_axis(self, axis):
        return True


class Cartesian:
    def __init__(self, step_dist=STEP):
        self.limits = [(1.0, -1.0), (1.0, -1.0), (0.0, 500.0)]
        self.steppers = [Motor("stepper_x", step_dist), Motor("stepper_y", step_dist),
                         Motor("stepper_z", 0.0025)]

    def get_steppers(self):
        return self.steppers

    def calc_position(self, moved):
        return [moved["stepper_x"], moved["stepper_y"], moved["stepper_z"]]

    def get_status(self, stamp):
        return {"homed_axes": "".join(axis for axis, limits in zip("xyz", self.limits)
                                      if limits[0] <= limits[1])}


class CoreXY(Cartesian):
    def calc_position(self, moved):
        a, b = moved["stepper_x"], moved["stepper_y"]
        return [0.5 * (a + b), 0.5 * (a - b), moved["stepper_z"]]


def settings(microsteps=16):
    return {"settings": {name: {"microsteps": microsteps, "rotation_distance": 40.0}
                         for name in ("stepper_x", "stepper_y", "stepper_z")}}


class GridTest(unittest.TestCase):
    def test_one_to_three_periods_within_a_fifth_of_one(self):
        for difference, period, expected in (
                (0.81, 0.8, 1), (0.66, 0.8, 1), (0.95, 0.8, 1), (1.55, 0.8, 2), (2.4, 0.8, 3),
                (-0.8, 0.8, 1), (0.41, 0.4, 1), (0.33, 0.4, 1), (1.2, 0.4, 3)):
            with self.subTest(difference=difference, period=period):
                self.assertEqual(plugin.lost_step_periods(difference, period), expected)

    def test_everything_else_is_no_match(self):
        for difference, period in (
                (0.0, 0.8), (0.19, 0.8),          # within the scatter of a normal touch
                (0.5, 0.8), (1.2, 0.8),           # between two multiples
                (3.2, 0.8), (8.0, 0.8),           # more periods than a match can tell apart
                (0.2, 0.2), (0.4, 0.25),          # a grid too fine to tell from chance
                (0.8, None), (None, 0.8), (float("nan"), 0.8), (float("inf"), 0.8), ("0.8", 0.8)):
            with self.subTest(difference=difference, period=period):
                self.assertIsNone(plugin.lost_step_periods(difference, period))


class PeriodTest(unittest.TestCase):
    def period(self, kin, config=None, axis="x"):
        obj = make_homing(kin=kin)
        if config is not None:
            obj.fake_printer.objects["configfile"].get_status = lambda eventtime: config
        return obj._lost_step_period(axis)

    def test_cartesian_axis_moves_by_the_motors_own_four_full_steps(self):
        # 80 steps/mm at 16 microsteps: a full step is 0.2 mm.
        self.assertAlmostEqual(self.period(Cartesian(), settings()), 0.8)
        self.assertAlmostEqual(self.period(Cartesian(), settings(), "y"), 0.8)
        # A 0.9 degree motor, or a geared one: the step distance already has it.
        self.assertAlmostEqual(self.period(Cartesian(STEP / 2), settings()), 0.4)
        self.assertAlmostEqual(self.period(Cartesian(0.003125), settings(64)), 0.8)

    def test_corexy_axis_moves_half_as_far_when_one_motor_slips(self):
        self.assertAlmostEqual(self.period(CoreXY(), settings()), 0.4)
        self.assertAlmostEqual(self.period(CoreXY(), settings(), "y"), 0.4)

    def test_unknown_geometry_gives_no_period(self):
        self.assertIsNone(self.period(Cartesian()))                        # no settings to read
        self.assertIsNone(self.period(Cartesian(), {"settings": {}}))
        broken = Cartesian()
        broken.calc_position = mock.Mock(side_effect=ValueError("tower math"))
        self.assertIsNone(self.period(broken, settings()))
        self.assertIsNone(self.period(None, settings()))


class HomeTest(unittest.TestCase):
    """An axis that Klipper believes 150 mm from its stop when the home starts."""

    def home(self, travel, kin=None, homed=True, config=True, verifying=False, result="impact"):
        kin = kin or Cartesian()
        obj = make_homing(kin=kin, toolhead_cls=PositionedToolhead)
        if config:
            obj.fake_printer.objects["configfile"].get_status = lambda eventtime: settings()
        endstop = with_endstops(obj)["x"]
        rail = FakeRail(endstop, info(speed=100.0, retract=0.0))
        if homed:
            kin.limits[0] = (0.0, 300.0)
        obj.toolhead.position[0] = 150.0
        start_session(obj, rail)
        obj.toolhead.position[0] = 450.0       # stock homing forces the start position afterwards
        stationary_stream(obj)
        obj._prepare_reference()
        attempt = obj.prepare(endstop, obj.preparation.last + .001)
        attempt.reason = result
        obj._record(attempt)
        if verifying:
            obj.ordinary_home = {"verifying": True, "valid": True}
        obj._notice = mock.Mock()
        obj.pending_move = attempt
        obj._handle_move_end(types.SimpleNamespace(
            get_mcu_endstops=lambda: [endstop],
            stepper_positions=positions(travel, 0.1, ("stepper_x", "stepper_y"))))
        return obj, attempt.record

    def test_travel_one_period_further_than_believed_is_reported(self):
        obj, record = self.home(150.8125)
        self.assertEqual(record["lost_steps"], {"difference_mm": 0.812, "period_mm": 0.8, "periods": 1})
        message = obj._notice.call_args[0][0]
        self.assertIn("X travelled 0.81 mm further to the stop than its position said"
                      " (150.81 mm instead of 150.00 mm)", message)
        self.assertIn("1 x 4 full steps of a motor is 0.80 mm on this axis", message)
        self.assertIn("most likely while the home before pushed into the stop", message)
        self.assertIn("1 x 4 full steps off its start position", plugin.describe(record))
        # The home itself is untouched.
        self.assertEqual(record["result"], "impact")
        self.assertAlmostEqual(record["travel_mm"], 150.812)
        self.assertAlmostEqual(record["believed_minus_trigger_travel_mm"], -0.812)

    def test_corexy_reports_the_half_period_of_one_motor(self):
        obj, record = self.home(150.4, kin=CoreXY())
        self.assertEqual(record["lost_steps"], {"difference_mm": 0.4, "period_mm": 0.4, "periods": 1})
        self.assertIn("1 x 4 full steps of a motor is 0.40 mm", obj._notice.call_args[0][0])

    def test_a_home_where_it_was_expected_stays_quiet(self):
        for travel in (150.0, 150.05, 149.9, 150.5, 151.2, 153.2):
            with self.subTest(travel=travel):
                obj, record = self.home(travel)
                self.assertIsNone(record["lost_steps"]["periods"])
                self.assertAlmostEqual(record["lost_steps"]["difference_mm"], travel - 150.0)
                obj._notice.assert_not_called()
                self.assertNotIn("full steps", plugin.describe(record))

    def test_shorter_travel_counts_for_an_ordinary_home_only(self):
        obj, record = self.home(149.2)
        self.assertEqual(record["lost_steps"]["periods"], 1)
        message = obj._notice.call_args[0][0]
        self.assertIn("X travelled 0.80 mm less to the stop than its position said", message)
        self.assertNotIn("pushed into the stop", message)
        # A confirmation touch that stops short is a late or early trigger.
        obj, record = self.home(149.2, verifying=True)
        self.assertIsNone(record["lost_steps"]["periods"])
        obj._notice.assert_not_called()
        obj, record = self.home(150.8, verifying=True)
        self.assertEqual(record["lost_steps"]["periods"], 1)

    def test_no_claim_without_a_known_start_or_geometry(self):
        obj, record = self.home(150.8, homed=False)
        self.assertIsNone(record["lost_steps"])
        obj, record = self.home(150.8, config=False)
        self.assertEqual(record["lost_steps"], {"difference_mm": 0.8, "period_mm": None, "periods": None})
        obj._notice.assert_not_called()
        obj, record = self.home(150.8, result="travel")
        self.assertIsNone(record["lost_steps"])


if __name__ == "__main__":
    unittest.main()
