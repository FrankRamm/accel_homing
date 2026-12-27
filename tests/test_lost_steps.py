"""Lost-step check: a home that began at a known position against the motors' step grid.

A motor that loses steps ends up whole electrical cycles away, 4 full steps
each. The check only reports; it never changes or fails a home.
"""
import logging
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


class BeyondPushTest(unittest.TestCase):
    def test_a_loss_is_held_against_the_push_two_full_steps_and_the_trigger_delay(self):
        half = 0.4      # mm, 2 full steps of the axis: cartesian and CoreXY alike
        for push, difference, speed, expected in (
                # X of the report: (push of the touch before, extra travel).
                (0.631, 2.0, 50.0, True), (0.294, 2.006, 50.0, True), (0.375, 2.0, 50.0, True),
                (0.137, 0.8, 30.0, True), (0.219, 0.813, 30.0, True), (0.256, 0.806, 30.0, True),
                (0.269, 0.812, 30.0, True),
                # Y of the same printer.
                (0.388, 0.006, 50.0, False), (0.269, 0.007, 50.0, False),
                # One lost cycle: a trigger 4 ms after contact explains more at a higher speed.
                (0.1, 0.8, 50.0, True), (0.25, 0.8, 50.0, False),
                (0.05, 0.8, 100.0, False), (0.25, 0.8, 100.0, False), (0.25, 1.6, 100.0, True),
                # Never less than 0.1 mm of scatter.
                (0.25, 0.8, 10.0, True), (0.31, 0.8, 10.0, False),
                # A push that explains the loss, and a touch that is short.
                (0.5, 0.8, 50.0, False), (1.2, 1.6, 50.0, False), (0.1, -0.8, 50.0, False),
                # Any distance counts, not only multiples of 4 full steps.
                (0.1, 1.0, 50.0, True), (0.1, 1.4, 50.0, True),
                # The touch before was elsewhere: 3 mm and its push, counted up to 1.5 mm.
                (0.3, 3.2, 50.0, True), (0.1, 3.2, 50.0, False), (2.0, 4.4, 50.0, True),
                (2.0, 4.8, 50.0, False), (0.3, 30.0, 50.0, False)):
            with self.subTest(push=push, difference=difference, speed=speed):
                self.assertIs(plugin.lost_beyond_push(difference, half, push, speed), expected)

    def test_no_claim_without_the_push_the_speed_or_the_geometry(self):
        nan = float("nan")
        for difference, half, push, speed in (
                (0.8, 0.4, None, 50.0), (0.8, 0.4, nan, 50.0), (0.8, 0.4, -0.1, 50.0),
                (0.8, 0.4, "0.1", 50.0), (0.8, None, 0.1, 50.0), (0.8, 0.0, 0.1, 50.0),
                (0.8, 0.4, 0.1, None), (0.8, 0.4, 0.1, nan), (0.8, 0.4, 0.1, 0.0),
                (float("inf"), 0.4, 0.1, 50.0)):
            with self.subTest(difference=difference, half=half, push=push, speed=speed):
                self.assertIsNone(plugin.lost_beyond_push(difference, half, push, speed))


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

    def test_two_full_steps_of_the_axis_are_the_same_on_both_kinematics(self):
        for kin, count in ((Cartesian(), 1), (CoreXY(), 2)):
            obj = make_homing(kin=kin)
            obj.fake_printer.objects["configfile"].get_status = lambda eventtime: settings()
            shifts = obj._lost_step_shifts("x")
            self.assertEqual(len(shifts), count)
            self.assertAlmostEqual(0.5 * sum(shifts), 0.4)

    def test_unknown_geometry_gives_no_period(self):
        self.assertIsNone(self.period(Cartesian()))                        # no settings to read
        self.assertIsNone(self.period(Cartesian(), {"settings": {}}))
        broken = Cartesian()
        broken.calc_position = mock.Mock(side_effect=ValueError("tower math"))
        self.assertIsNone(self.period(broken, settings()))
        self.assertIsNone(self.period(None, settings()))


class HomeTest(unittest.TestCase):
    """An axis that Klipper believes 150 mm from its stop when the home starts."""

    def home(self, travel, kin=None, homed=True, config=True, verifying=False, result="impact",
             before=None, speed=100.0):
        """before: the record of the touch of this axis that ended before this home."""
        kin = kin or Cartesian()
        obj = make_homing(kin=kin, toolhead_cls=PositionedToolhead)
        if config:
            obj.fake_printer.objects["configfile"].get_status = lambda eventtime: settings()
        endstop = with_endstops(obj)["x"]
        rail = FakeRail(endstop, info(speed=speed, retract=0.0))
        if homed:
            kin.limits[0] = (0.0, 300.0)
        obj.toolhead.position[0] = 150.0
        if before is not None:
            obj.last["x"] = before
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

    def test_confirmation_touch_beyond_the_push_names_both_causes_and_no_threshold(self):
        obj, record = self.home(150.8, kin=CoreXY(), verifying=True, speed=30.0,
                                before={"result": "impact", "post_trigger_mm": 0.137})
        self.assertEqual(record["lost_steps"], {
            "difference_mm": 0.8, "period_mm": 0.4, "periods": 2,
            "previous_push_mm": 0.137, "beyond_push": True})
        self.assertEqual([call[0][0] for call in obj._notice.call_args_list], [
            "accel_homing: X travelled 0.80 mm further to the stop than its position said (150.80 mm"
            " instead of 150.00 mm). 2 x 4 full steps of a motor is 0.80 mm on this axis: more than"
            " the 0.14 mm push after the trigger of the touch before explains. Either the motors"
            " pushed into the stop, and lost steps, before one of these two touches triggered, or one"
            " of them triggered away from the stop. This home is taken from its own trigger. If it"
            " repeats on every home, see 'Steps lost before the trigger' in the troubleshooting guide"])
        self.assertIn(", 2 x 4 full steps off its start position, 0.80 mm further than its start"
                      " position said, more than the push before explains", plugin.describe(record))
        self.assertIs(obj.get_status(0.0)["last"]["x"]["lost_steps"]["beyond_push"], True)

    def test_same_loss_at_a_higher_speed_can_be_the_trigger_delay(self):
        obj, record = self.home(150.8, kin=CoreXY(), verifying=True, speed=100.0,
                                before={"result": "impact", "post_trigger_mm": 0.25})
        self.assertIs(record["lost_steps"]["beyond_push"], False)
        self.assertIn("most likely while the home before pushed into the stop",
                      obj._notice.call_args[0][0])

    def test_touch_beyond_the_push_without_a_match_is_only_logged(self):
        # More than three periods, and between two multiples.
        for travel, text in ((152.0, "2.00"), (151.0, "1.00")):
            with self.subTest(travel=travel):
                obj, record = self.home(travel, kin=CoreXY(), verifying=True, speed=50.0,
                                        before={"result": "impact", "post_trigger_mm": 0.375})
                self.assertEqual(record["lost_steps"], {
                    "difference_mm": travel - 150.0, "period_mm": 0.4, "periods": None,
                    "previous_push_mm": 0.375, "beyond_push": True})
                obj._notice.assert_not_called()
                line = plugin.describe(record)
                self.assertIn(", %s mm further than its start position said, more than the push"
                              " before explains" % text, line)
                self.assertNotIn("full steps", line)

    def test_loss_the_push_explains_keeps_the_notice(self):
        obj, record = self.home(150.8, verifying=True,
                                before={"result": "impact", "post_trigger_mm": 0.5})
        self.assertIs(record["lost_steps"]["beyond_push"], False)
        self.assertIn("most likely while the home before pushed into the stop",
                      obj._notice.call_args[0][0])
        self.assertNotIn("explains", plugin.describe(record))

    def test_no_claim_when_the_touch_before_does_not_give_its_push(self):
        push = {"result": "impact", "post_trigger_mm": 0.1}
        for verifying, before in ((False, push),      # steps may have been lost while printing
                                  (True, None), (True, {"result": "impact"}),
                                  (True, dict(push, post_trigger_mm=None)),
                                  (True, dict(push, result="pressed"))):
            with self.subTest(verifying=verifying, before=before):
                obj, record = self.home(150.8, verifying=verifying, before=before)
                self.assertEqual(record["lost_steps"],
                                 {"difference_mm": 0.8, "period_mm": 0.8, "periods": 1})
                self.assertIn("most likely while the home before pushed into the stop",
                              obj._notice.call_args[0][0])
        obj, record = self.home(150.8, config=False, verifying=True, before=push)
        self.assertIsNone(record["lost_steps"]["beyond_push"])
        obj._notice.assert_not_called()


class NoticeTest(unittest.TestCase):
    def test_a_notice_is_logged_once(self):
        # Klipper's and Kalico's respond_info write the message to the log themselves.
        obj, console = make_homing(), []

        def respond_info(msg, log=True):
            if log:
                logging.info(msg)
            console.append(msg)

        obj.fake_printer.objects["gcode"].respond_info = respond_info
        with self.assertLogs(level="INFO") as logs:
            obj._notice("accel_homing: 100% literal")
        self.assertEqual([r.getMessage() for r in logs.records], ["accel_homing: 100% literal"])
        self.assertEqual(console, ["accel_homing: 100% literal"])

    def test_a_console_failure_keeps_the_message_in_the_log(self):
        obj = make_homing()
        obj.fake_printer.objects["gcode"].respond_info = mock.Mock(side_effect=RuntimeError("gone"))
        with self.assertLogs(level="ERROR") as logs:
            obj._notice("accel_homing: 100% literal")
        self.assertEqual([r.getMessage() for r in logs.records],
                         ["accel_homing: could not report a homing notice: accel_homing: 100% literal"])


if __name__ == "__main__":
    unittest.main()
