"""Calibration keeps the saved threshold clear of pre-contact readings; synthetic workflows only."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from harness import CommandError
import test_auto_notch_workflow as auto_tests
from test_calibration_config import NativeShape
from test_cruise_calibration import CHECK, MODEL, SECTION, metadata
from test_gentle_auto_workflow import GentleAutoRig
from test_workflows import Rig, Stepper


def margin_rig(noise, cruise, checks=0, impact=10.0, base=1.0):
    """Discovery and ten checks; the fourth home gets the largest readings before contact.

    At the 7.5 g of these tests, 10 g impacts cap the saved threshold at the usual 8 g.
    """
    rig = Rig()
    homes = [dict(MODEL, noise_g=base, cruise_peak_g=base, impact_peak_g=impact) for _ in range(11)]
    homes[3].update(noise_g=noise, cruise_peak_g=cruise)
    # Cruise check homes are not part of the margin, even with a large reading.
    rig.home_results.extend(homes + [dict(CHECK, noise_g=15.0) for _ in range(checks)])
    rig.owner.cruise_threshold_set, rig.owner.cruise_threshold_g = set(), {"x": 0.0, "y": 0.0}
    return rig


# X of a bug report, tested at 1.75 g: the ten checks, five weak contacts and five saturated readings.
REPORT = (16.015, 16.015, 1.967, 16.015, 1.973, 1.787, 1.985, 16.015, 1.999, 16.015)
REPORT_NOISE = (1.65, 1.71, 1.72, 1.65, 1.61, 1.69, 1.63, 1.58, 1.73, 1.59, 1.73)
REPORT_CRUISE = (1.31, 1.71, 1.63, 1.30, 1.61, 1.32, 1.34, 1.30, 1.35, 1.29, 1.59)


def report_rig(peaks, discovery=16.015, noise=REPORT_NOISE, cruise=REPORT_CRUISE):
    """That calibration with these peaks; only the travel limits of the checks are from the report."""
    rig = Rig()
    travels = (150.0, 150.713, 151.0, 149.981, 151.6, 151.281, 150.3, 150.5, 151.2, 150.4, 151.5)
    rig.home_results.extend(dict(noise_g=n, cruise_peak_g=c, impact_peak_g=p, travel_mm=t, travel_mm_exact=t)
                            for n, c, p, t in zip(noise, cruise, (discovery,) + tuple(peaks), travels))
    rig.owner.homing_accel = 1000.0
    rig.owner.rails_by_axis["x"].info.speed = 50.0
    rig.owner.cruise_threshold_set, rig.owner.cruise_threshold_g = set(), {"x": 0.0, "y": 0.0}
    return rig


def warnings(rig):
    return [line for line in rig.output if "calibration margin warning" in line]


def raises(rig):
    return [line for line in rig.output if "before contact, so the saved threshold is" in line]


# Why a warned threshold stayed where it is: the last sentence of the warning.
WEAK_IMPACTS = ("The threshold could not be raised to %s g, 1.5 x the largest reading: the impacts are too weak "
                "relative to this vibration, and the weakest one (%s g) limits the saved threshold to %s g")
SENSOR_RANGE = ("The threshold could not be raised to %s g, 1.5 x the largest reading: the sensor-range ceiling "
                "limits the saved threshold to %s g")
NO_IMPACT_PEAK = ("The threshold was not raised to %s g, 1.5 x the largest reading: an impact peak was not "
                  "measured on every home, so nothing shows that a higher threshold is still reached")


class PreContactMarginTests(unittest.TestCase):
    def calibrate(self, rig, start=7.5, saved=8.0):
        rig.calibrate(save=0, START_THRESHOLD=start)
        self.assertEqual(rig.workflow.last_result["result"], "calibrated")
        self.assertEqual(float(rig.configfile.saved[(SECTION, "x_threshold")]), saved)
        self.assertEqual(rig.workflow.last_result["saved_threshold_g"], saved)
        self.assertEqual(rig.workflow.last_result["tested_threshold_g"], start)
        return metadata(rig)["pre_contact_margin"]

    def test_start_up_jolt_near_the_threshold_warns_with_the_homing_accel_remedy(self):
        rig = margin_rig(6.8, 2.0, checks=5)
        margin = self.calibrate(rig)
        self.assertEqual(warnings(rig), [
            "accel_homing: X calibration margin warning: before contact the discovery and validation homes "
            "read up to 6.8 g over the whole move (steady travel: 2 g), 85% of the 8 g threshold being saved "
            "(warning from 80%). The start-up jolt is the larger one, so ordinary homes can trigger early as the move starts; "
            "lower homing_accel (now 5000 mm/s^2) and calibrate again. " + WEAK_IMPACTS % ("10.2", "10", "8")])
        self.assertEqual(raises(rig), [])
        self.assertEqual(margin["noise_g"], [1.0, 1.0, 1.0, 6.8] + [1.0] * 7)
        self.assertEqual(margin["cruise_peak_g"], [1.0, 1.0, 1.0, 2.0] + [1.0] * 7)
        self.assertEqual((margin["worst_noise_g"], margin["worst_cruise_peak_g"], margin["worst_g"],
                          margin["larger"], margin["threshold_g"], margin["warning_fraction"], margin["warning"]),
                         (6.8, 2.0, 6.8, "start_up", 8.0, 0.8, True))
        self.assertAlmostEqual(margin["threshold_fraction"], 0.85)
        self.assertEqual((margin["margin_factor"], margin["wanted_threshold_g"], margin["threshold_ceiling_g"],
                          margin["threshold_bound"]), (1.5, 10.2, 8.0, "weakest_impact"))
        self.assertEqual(margin, json.loads(json.dumps(rig.workflow.last_result["pre_contact_margin"])))
        for report in (rig.workflow.last_result, metadata(rig)):
            self.assertEqual((report["threshold_margin_g"], report["threshold_margin_reduced"],
                              report["threshold_margin_raised"], report["pre_contact_margin_factor"],
                              report["pre_contact_worst_g"]), (0.5, False, False, 1.5, 6.8))
        # The cruise threshold is still verified and saved.
        self.assertEqual(metadata(rig)["cruise_threshold_g"], 3.0)

    def test_steady_travel_tone_warns_with_the_speed_notch_remedy_and_full_step_frequency(self):
        rig = margin_rig(7.0, 7.0)
        rig.owner.rails_by_axis["x"].get_steppers = lambda: [Stepper("stepper_x", "xy"),
                                                             Stepper("stepper_x1", "xy")]
        rig.configfile.get_status = lambda eventtime: {"settings": {
            "stepper_x": {"rotation_distance": 40.0, "full_steps_per_rotation": 200},
            "stepper_x1": {"rotation_distance": 40.0}}}
        margin = self.calibrate(rig)
        self.assertEqual(warnings(rig), [
            "accel_homing: X calibration margin warning: before contact the discovery and validation homes "
            "read up to 7 g over the whole move (steady travel: 7 g), 88% of the 8 g threshold being saved "
            "(warning from 80%). The steady-travel vibration is the larger one, so ordinary homes can trigger early "
            "mid-travel; try a different homing_speed or the notch filter; at 100 mm/s the motor full-step "
            "frequency, the usual tone, is 500 Hz. Calibrate again after the change. "
            + WEAK_IMPACTS % ("10.5", "10", "8")])
        self.assertEqual((margin["larger"], margin["homing_speed_mm_s"], margin["full_step_hz"]),
                         ("steady_travel", 100.0, [500.0]))

    def test_full_step_frequency_comes_from_each_rail_stepper(self):
        rig = Rig()
        rig.owner.rails_by_axis["y"].get_steppers = lambda: [Stepper("stepper_y", "xy"),
                                                             Stepper("stepper_y1", "xy"),
                                                             Stepper("stepper_y2", "xy")]
        rig.configfile.get_status = lambda eventtime: {"settings": {
            "stepper_y": {"rotation_distance": 40.0, "full_steps_per_rotation": 200},
            "stepper_y1": {"rotation_distance": 32.0, "full_steps_per_rotation": 400},
            "stepper_y2": {"rotation_distance": "40"}}}
        self.assertEqual(rig.workflow._full_step_hz("y", 70.0), [350.0, 875.0])
        del rig.configfile.get_status
        self.assertEqual(rig.workflow._full_step_hz("y", 70.0), [])
        self.assertEqual(rig.workflow._full_step_hz("x", 70.0), [])

    def test_unknown_frequency_and_unmeasured_steady_travel_give_both_remedies(self):
        rig = margin_rig(7.0, None)
        for home in list(rig.home_results):
            home["cruise_peak_g"] = None
        margin = self.calibrate(rig)
        self.assertEqual(warnings(rig), [
            "accel_homing: X calibration margin warning: before contact the discovery and validation homes "
            "read up to 7 g over the whole move (steady travel: not measured), 88% of the 8 g threshold being "
            "saved (warning from 80%). Steady travel was not measured, so the larger source is unknown. For a "
            "start-up jolt, lower homing_accel (now 5000 mm/s^2); for steady-travel vibration, try a different "
            "homing_speed or the notch filter; at 100 mm/s the motor full-step frequency, the usual tone, is "
            "homing_speed / rotation_distance * full_steps_per_rotation. " + WEAK_IMPACTS % ("10.5", "10", "8")])
        self.assertEqual((margin["larger"], margin["full_step_hz"], margin["cruise_peak_g"]), (None, [], [None] * 11))

    def test_warning_starts_at_80_percent_of_the_saved_threshold(self):
        for noise, warned in ((6.39, False), (6.4, True)):
            with self.subTest(noise=noise):
                rig = margin_rig(noise, 5.0)
                margin = self.calibrate(rig)
                self.assertEqual(margin["warning"], warned)
                self.assertEqual(len(warnings(rig)), int(warned))

    def test_missing_readings_save_empty_evidence_without_a_warning(self):
        rig = Rig()
        rig.calibrate(save=0, START_THRESHOLD=7.5)
        margin = metadata(rig)["pre_contact_margin"]
        self.assertEqual((margin["noise_g"], margin["worst_g"], margin["larger"], margin["threshold_fraction"],
                          margin["warning"]), ([None] * 11, None, None, None, False))
        self.assertEqual((margin["wanted_threshold_g"], metadata(rig)["pre_contact_worst_g"],
                          metadata(rig)["threshold_margin_raised"]), (None, None, False))
        self.assertEqual(warnings(rig) + raises(rig), [])


class PreContactRaiseTests(unittest.TestCase):
    """With impacts strong enough, the saved threshold is 1.5 x the largest reading before contact."""
    calibrate = PreContactMarginTests.calibrate

    def assert_margin(self, rig, margin, reduced, raised, worst):
        for report in (rig.workflow.last_result, metadata(rig)):
            self.assertAlmostEqual(report["threshold_margin_g"], margin, places=12)
            self.assertEqual((report["threshold_margin_reduced"], report["threshold_margin_raised"],
                              report["pre_contact_margin_factor"], report["pre_contact_worst_g"]),
                             (reduced, raised, 1.5, worst))
            self.assertEqual(report["saved_threshold_g"] - report["tested_threshold_g"] > 0,
                             not report["saved_threshold_tested"])
        self.assertEqual(metadata(rig)["impact_threshold_fraction"], 0.8)

    def test_x_of_the_printer_this_rule_comes_from(self):
        # Tested 4.25 g, 3.94 g before contact (2.7 g of it in steady travel), weakest impact 16.02 g:
        # the earlier rule saved 4.75 g and warned at 83%.
        rig = margin_rig(3.94, 2.7, impact=18.0, base=2.0)
        rig.home_results[7]["impact_peak_g"] = 16.02
        margin = self.calibrate(rig, start=4.25, saved=5.91)
        self.assert_margin(rig, 1.66, False, True, 3.94)
        self.assertEqual(metadata(rig)["weakest_impact_peak_g"], 16.02)
        self.assertEqual((margin["threshold_g"], margin["warning"], margin["wanted_threshold_g"],
                          margin["threshold_ceiling_g"], margin["threshold_bound"]),
                         (5.91, False, 5.91, 12.8, "sensor_range"))
        self.assertAlmostEqual(margin["threshold_fraction"], 2.0 / 3.0)
        self.assertEqual(warnings(rig), [])
        self.assertEqual(raises(rig), [
            "accel_homing: X read up to 3.94 g before contact, so the saved threshold is 5.91 g, 1.5 x that "
            "reading, instead of the tested 4.25 g + 0.5 g; the sensor range allows up to 12.8 g"])
        self.assertTrue(any("tested at 4.25 g" in line and "staging 5.91 g (tested threshold + 1.66 g). The saved "
                            "threshold was not tested by those homes." in line for line in rig.output))
        self.assertEqual([call["threshold"] for call in rig.home_calls], [4.25] * 11)
        # 2.7 g of steady travel needs 4.05 g, 4.25 g on the grid: below 75% of 5.91 g, but the check
        # homes run at the tested 4.25 g and could not use it.
        evidence = metadata(rig)["cruise_threshold_calibration"]
        self.assertEqual((evidence["candidate_g"], evidence["threshold_g"], evidence["result"], evidence["reason"]),
                         (4.25, 5.91, "not_offered", "candidate not below the tested threshold"))
        self.assertNotIn("cruise_threshold_g", metadata(rig))
        self.assertIn("accel_homing: X cruise threshold not offered: steady travel peaked at 2.7 g, so the "
                      "candidate 4.25 g is not below the tested 4.25 g threshold and the check homes could not "
                      "use it; no cruise threshold is saved", rig.output)
        self.assertIn("x", rig.toolhead.kin.get_status(0)["homed_axes"])

    def test_y_of_that_printer_stays_at_the_weakest_impact_cap(self):
        # Tested 2.5 g, 2.43 g before contact, weakest impact 3.39 g: 0.8 x 3.39 g as before.
        rig = margin_rig(2.43, 1.0, checks=5, impact=3.39)
        margin = self.calibrate(rig, start=2.5, saved=2.712)
        self.assert_margin(rig, 0.212, True, False, 2.43)
        self.assertEqual((margin["wanted_threshold_g"], margin["threshold_ceiling_g"], margin["threshold_bound"]),
                         (3.645, 2.712, "weakest_impact"))
        self.assertEqual(warnings(rig), [
            "accel_homing: X calibration margin warning: before contact the discovery and validation homes "
            "read up to 2.43 g over the whole move (steady travel: 1 g), 90% of the 2.712 g threshold being "
            "saved (warning from 80%). The start-up jolt is the larger one, so ordinary homes can trigger early as "
            "the move starts; lower homing_accel (now 5000 mm/s^2) and calibrate again. "
            + WEAK_IMPACTS % ("3.645", "3.39", "2.712")])
        self.assertEqual(raises(rig), [])
        self.assertTrue(any("weakest qualifying impact peaked at 3.39 g; the 0.5 g margin was reduced to 0.212 g"
                            in line for line in rig.output))

    def test_quiet_axis_keeps_the_usual_margin(self):
        rig = margin_rig(0.6, None, base=0.2)
        margin = self.calibrate(rig, start=1.25, saved=1.75)
        self.assert_margin(rig, 0.5, False, False, 0.6)
        self.assertEqual((margin["wanted_threshold_g"], margin["warning"]), (0.9, False))
        self.assertEqual(warnings(rig) + raises(rig), [])

    def test_unknown_weakest_impact_is_not_raised(self):
        # Nothing proves a higher value is still reached, so the reading only warns.
        rig = margin_rig(3.94, 2.7, impact=18.0, base=2.0)
        # A calibration home without an impact peak aborts on its capture, so the case is forced here.
        with mock.patch.object(rig.workflow, "_weakest_impact_peak", return_value=None):
            margin = self.calibrate(rig, start=4.25, saved=4.75)
        self.assert_margin(rig, 0.5, False, False, 3.94)
        self.assertIsNone(metadata(rig)["weakest_impact_peak_g"])
        self.assertEqual((margin["wanted_threshold_g"], margin["threshold_ceiling_g"], margin["threshold_bound"]),
                         (5.91, None, "impact_unknown"))
        self.assertEqual(len(warnings(rig)), 1)
        self.assertIn("83% of the 4.75 g threshold being saved", warnings(rig)[0])
        self.assertTrue(warnings(rig)[0].endswith("calibrate again. " + NO_IMPACT_PEAK % "5.91"))
        self.assertEqual(raises(rig), [])

    def test_raise_stops_at_the_weakest_impact_cap(self):
        rig = margin_rig(3.94, 2.7, impact=6.5, base=2.0)
        margin = self.calibrate(rig, start=4.25, saved=5.2)
        self.assert_margin(rig, 0.95, False, True, 3.94)
        self.assertEqual((margin["wanted_threshold_g"], margin["threshold_ceiling_g"], margin["threshold_bound"],
                          margin["warning"]), (5.91, 5.2, "weakest_impact", False))
        self.assertEqual(warnings(rig), [])
        self.assertEqual(raises(rig), [
            "accel_homing: X read up to 3.94 g before contact, so the saved threshold is 5.2 g instead of the "
            "tested 4.25 g + 0.5 g; 1.5 x that reading is 5.91 g, but the weakest impact (6.5 g) allows only "
            "up to 5.2 g"])

    def test_raise_stops_at_the_sensor_range_ceiling_instead_of_aborting(self):
        # 16 g range: 12.8 g ceiling. 1.5 x 10.5 g and 80% of the 17 g impacts are both above it.
        rig = margin_rig(10.5, 5.0, checks=5, impact=17.0)
        margin = self.calibrate(rig, start=11.0, saved=12.8)
        self.assert_margin(rig, 1.8, False, True, 10.5)
        self.assertEqual((margin["wanted_threshold_g"], margin["threshold_ceiling_g"], margin["threshold_bound"]),
                         (15.75, 12.8, "sensor_range"))
        self.assertEqual(len(warnings(rig)), 1)
        self.assertIn("82% of the 12.8 g threshold being saved", warnings(rig)[0])
        self.assertTrue(warnings(rig)[0].endswith("calibrate again. " + SENSOR_RANGE % ("15.75", "12.8")))
        self.assertEqual(raises(rig), [
            "accel_homing: X read up to 10.5 g before contact, so the saved threshold is 12.8 g instead of the "
            "tested 11 g + 0.5 g; 1.5 x that reading is 15.75 g, but the sensor range allows only up to 12.8 g"])

    def test_usual_margin_above_the_sensor_range_ceiling_still_aborts(self):
        # 12.5 g + 0.5 g never fitted the 12.8 g ceiling; the raise does not turn that into a save.
        rig = margin_rig(9.0, 5.0, impact=17.0)
        with self.assertRaisesRegex(CommandError, "saved calibration threshold.*headroom"):
            rig.calibrate(save=0, START_THRESHOLD=12.5)
        self.assertEqual(rig.configfile.saved, {})

    def test_cruise_candidate_is_judged_against_the_raised_threshold(self):
        # 3.9 g of steady travel needs 6 g on the grid: not below 75% of the usual 8 g, below 75% of 10.2 g.
        rig = margin_rig(6.8, 3.9, checks=5, impact=20.0)
        self.calibrate(rig, saved=10.2)
        self.assertEqual(len(rig.home_calls), 16)
        evidence = metadata(rig)["cruise_threshold_calibration"]
        self.assertEqual((evidence["candidate_g"], evidence["threshold_g"], evidence["result"]),
                         (6.0, 10.2, "verified"))
        self.assertEqual(metadata(rig)["cruise_threshold_g"], 6.0)

    def test_saved_threshold_rule_on_its_own(self):
        workflow = Rig().workflow
        saved = workflow._calibration_saved_threshold
        for tested, weakest, worst, expected in ((4.25, 16.02, 3.94, 5.91), (2.5, 3.39, 2.43, 2.712),
                                                 (1.25, 10.0, 0.6, 1.75), (4.25, None, 3.94, 4.75),
                                                 (4.25, 6.5, 3.94, 5.2), (11.0, 17.0, 10.5, 12.8),
                                                 (1.0, 1.1, 0.9, 1.0), (4.25, 16.02, None, 4.75)):
            with self.subTest(tested=tested, weakest=weakest, worst=worst):
                self.assertEqual(saved(tested, weakest, worst), expected)
        # Never below the tested threshold or the value without the readings; never above the ceiling.
        for tested in (0.5, 1.0, 2.5, 4.25, 7.5, 12.0):
            for weakest in (None, 0.4, tested, 1.3 * tested, 3.0 * tested, 40.0):
                usual = saved(tested, weakest)
                for worst in (None, 0.0, 0.2, 0.9 * tested, tested, 30.0):
                    with self.subTest(tested=tested, weakest=weakest, worst=worst):
                        value = saved(tested, weakest, worst)
                        self.assertGreaterEqual(value, max(tested, usual))
                        self.assertLessEqual(value, 12.8)
                        if weakest is None or worst is None:
                            self.assertEqual(value, usual)
                        else:
                            self.assertLessEqual(value, max(usual, 1.5 * worst + 1e-9))
                            self.assertLessEqual(value, max(tested, 0.8 * weakest))
        # The value without the raise must fit the 12.8 g ceiling: the tested value + 0.5 g after the
        # weakest-impact cap, not before it. In all four cases the tested value + 0.5 g is above 12.8 g.
        for weakest, worst in ((17.0, 9.0), (None, 9.0)):
            with self.subTest(weakest=weakest), self.assertRaisesRegex(CommandError, "headroom"):
                saved(12.5, weakest, worst)
        self.assertEqual(saved(12.5, 16.0, 9.0), 12.8)
        self.assertEqual(saved(12.4, 15.9, 3.0), 0.8 * 15.9)
        # A sensor without a known range has no ceiling of its own.
        workflow.owner.full_scale_g = None
        self.assertEqual(saved(11.0, 17.0, 10.5), 0.8 * 17.0)


class ImpactGroupTests(unittest.TestCase):
    """The margin warning says when the checks split into weak contacts and much stronger readings."""
    GROUPS = (". Within 1.62 mm of travel, 5 of the ten checks peaked at 1.999 g or less and 5 at 16.015 g or more. "
              "The weak ones are most likely contacts with the stop, not false triggers, and the strong ones can be "
              "the motor slipping after such a contact went unnoticed. Do not raise x_threshold by hand: the motor "
              "would push on after a weak contact and lose steps before the stronger reading triggers")

    def warning(self, rig, start=1.75):
        rig.calibrate(save=0, START_THRESHOLD=start)
        self.assertEqual(rig.workflow.last_result["result"], "calibrated")
        self.assertEqual(len(warnings(rig)), 1)
        return warnings(rig)[0]

    BOTH = ("99% of the 1.75 g threshold being saved (warning from 80%). The start-up jolt is the larger one, but "
            "both readings are that high, so ordinary homes can trigger early as the move starts or mid-travel. "
            "For the start-up jolt, lower homing_accel (now 1000 mm/s^2); for the steady-travel vibration, try a "
            "different homing_speed or the notch filter; at 50 mm/s the motor full-step frequency, the usual tone, "
            "is homing_speed / rotation_distance * full_steps_per_rotation. Calibrate again after the change. The "
            "threshold could not be raised")
    START_UP = ("The start-up jolt is the larger one, so ordinary homes can trigger early as the move starts; "
                "lower homing_accel (now 1000 mm/s^2) and calibrate again. The threshold could not be raised")

    def test_both_remedies_when_the_smaller_steady_reading_alone_would_warn_too(self):
        # 80% of the 1.75 g threshold is 1.4 g; the start-up reading is 1.73 g each time.
        for cruise, expected, other in ((1.71, self.BOTH, self.START_UP), (1.41, self.BOTH, self.START_UP),
                                        (1.39, self.START_UP, self.BOTH)):
            with self.subTest(cruise=cruise):
                text = self.warning(report_rig(REPORT, cruise=(1.0,) * 10 + (cruise,)))
                self.assertIn(expected, text)
                self.assertNotIn(other, text)

    def test_travel_notice_is_left_out_only_next_to_the_group_text(self):
        # Both calibrations travel about 0.9 mm too far, which on its own gives the lower homing_speed advice.
        for peaks, named in ((REPORT, True), ([1.8] * 10, False)):
            with self.subTest(named=named):
                rig = report_rig(peaks)
                self.assertEqual("of the ten checks peaked" in self.warning(rig), named)
                notices = [line for line in rig.output if "a lower homing_speed reduces it" in line]
                self.assertEqual(len(notices), 0 if named else 1)
                saved = metadata(rig)
                self.assertGreater(saved["median_travel_excess_mm"], 0.5)
                self.assertEqual(rig.workflow.last_result["travel_excess_mm"]["median_mm"],
                                 saved["median_travel_excess_mm"])

    def test_travel_notice_stays_when_the_groups_come_without_a_margin_warning(self):
        rig = report_rig(REPORT, noise=(1.0,) * 11, cruise=(0.5,) * 11)
        rig.calibrate(save=0, START_THRESHOLD=1.75)
        self.assertEqual(warnings(rig), [])
        self.assertEqual(len([line for line in rig.output if "a lower homing_speed reduces it" in line]), 1)

    def test_the_two_groups_of_the_report_are_named(self):
        rig = report_rig(REPORT)
        self.assertTrue(self.warning(rig).endswith(WEAK_IMPACTS % ("2.595", "1.787", "1.75") + self.GROUPS))
        self.assertEqual(metadata(rig)["saved_threshold_g"], 1.75)

    def test_no_sentence_without_two_clear_groups(self):
        weak, strong = 1.8, 16.0
        for name, peaks in {"one weak group": [weak] * 9 + [2.0], "one strong check": [weak] * 9 + [strong],
                            "one weak check": [weak] + [strong] * 9,
                            "a check between the groups": [weak] * 5 + [strong] * 4 + [5.0]}.items():
            with self.subTest(name):
                self.assertTrue(self.warning(report_rig(peaks)).endswith(WEAK_IMPACTS % ("2.595", "1.8", "1.75")))

    def test_the_discovery_home_does_not_count_as_a_check(self):
        rig = report_rig([1.8] + [16.0] * 9, discovery=1.8)
        self.assertTrue(self.warning(rig).endswith(WEAK_IMPACTS % ("2.595", "1.8", "1.75")))

    def test_group_limits_are_twice_and_four_times_the_weakest_impact(self):
        for weak, strong, named in ((3.6, 7.2, True), (3.61, 7.2, False), (3.6, 7.19, False)):
            with self.subTest(weak=weak, strong=strong):
                rig = report_rig([1.8, weak] + [strong] * 8)
                self.assertEqual("of the ten checks peaked" in self.warning(rig), named)

    def test_no_sentence_when_the_sensor_range_is_the_limit(self):
        rig = report_rig([17.0] * 5 + [80.0] * 5, discovery=17.0, noise=(10.5,) * 11, cruise=(5.0,) * 11)
        self.assertTrue(self.warning(rig, start=11.0).endswith(SENSOR_RANGE % ("15.75", "12.8")))
        self.assertEqual(metadata(rig)["pre_contact_margin"]["threshold_bound"], "sensor_range")

    def test_the_sentence_changes_nothing_that_is_saved(self):
        def saved(rig):
            values = dict(rig.configfile.saved)
            model = metadata(rig)
            run_id = model["run_id"]
            del values[(SECTION, "x_metadata")], model["created_utc"]
            return values, json.loads(json.dumps(model).replace(run_id, "run"))

        named, plain = report_rig(REPORT), report_rig(REPORT)
        self.assertIn("of the ten checks peaked", self.warning(named))
        with mock.patch.object(plain.workflow, "_impact_groups_text", return_value=""):
            self.assertNotIn("of the ten checks peaked", self.warning(plain))
        self.assertEqual(saved(named), saved(plain))
        # The rule sees only the weakest impact: without the strong group it saves the same threshold.
        single = report_rig([min(peak, 2.0) for peak in REPORT])
        self.warning(single)
        self.assertEqual(saved(single)[0], saved(named)[0])


class ExactCalibrationsTests(unittest.TestCase):
    def test_gentle_and_auto_notch_still_save_exactly_the_tested_threshold(self):
        def refuse(*args, **kwargs):
            raise AssertionError("the ordinary saved-threshold rule must not run")

        # Readings that would raise the threshold of an ordinary calibration.
        measured = {"noise_g": 0.45, "cruise_peak_g": 0.4, "impact_peak_g": 20.0}
        with tempfile.TemporaryDirectory() as directory:
            rig = auto_tests.AutoRig(directory)
            rig.home_results.extend([dict(measured) for _ in range(30)])
            with mock.patch.object(rig.workflow, "_calibration_threshold_plan", side_effect=refuse), \
                    mock.patch.object(rig.workflow, "_pre_contact_readings", side_effect=refuse), rig.helpers():
                rig.command(START_THRESHOLD=.5, STEP=.1)
            result = rig.workflow.last_result
            self.assertEqual(result["result"], "auto_notch_proposed")
            proposed = json.loads(Path(result["artifacts"]["report"]).read_text())["proposed_model"]
            self.assertEqual(proposed["saved_threshold_g"], proposed["tested_threshold_g"])
            self.assertEqual((proposed["threshold_margin_g"], proposed["saved_threshold_tested"]), (0.0, True))
            self.assertFalse({"threshold_margin_raised", "pre_contact_margin", "pre_contact_worst_g"} & set(proposed))
        with tempfile.TemporaryDirectory() as directory:
            rig = GentleAutoRig(directory)
            config = auto_tests.AutoNotchWorkflowTests().native_config(rig, Path(directory), NativeShape)
            rig.home_results.extend([dict(measured, noise_g=2.0) for _ in range(30)])
            with mock.patch.object(rig.workflow, "_calibration_threshold_plan", side_effect=refuse), \
                    mock.patch.object(rig.workflow, "_pre_contact_readings", side_effect=refuse), rig.helpers():
                rig.command(axis="X", bare=True, SAVE_CONFIG=0, START_THRESHOLD=2.25)
            self.assertEqual([call["threshold"] for call in rig.home_calls], [2.25] * 11)
            saved = config.autosave.fileconfig
            self.assertEqual(saved.getfloat("accel_homing_model default", "x_threshold"), 2.25)
            model = json.loads(saved.get("accel_homing_model default", "x_metadata"))
            self.assertEqual((model["tested_threshold_g"], model["saved_threshold_g"], model["threshold_margin_g"],
                              model["saved_threshold_tested"]), (2.25, 2.25, 0.0, True))
            self.assertFalse({"threshold_margin_raised", "pre_contact_margin", "pre_contact_worst_g"} & set(model))


if __name__ == "__main__":
    unittest.main()
