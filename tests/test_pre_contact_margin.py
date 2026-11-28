"""Calibration reports pre-contact readings close to the saved threshold; synthetic workflows only."""
import json
import unittest

from test_cruise_calibration import CHECK, MODEL, SECTION, metadata
from test_workflows import Rig, Stepper


def margin_rig(noise, cruise, checks=0):
    """Discovery and ten checks at 7.5 g save 8 g; the first home gets the largest readings."""
    rig = Rig()
    homes = [dict(MODEL, noise_g=1.0, cruise_peak_g=1.0) for _ in range(11)]
    homes[3].update(noise_g=noise, cruise_peak_g=cruise)
    # Cruise check homes are not part of the margin, even with a large reading.
    rig.home_results.extend(homes + [dict(CHECK, noise_g=15.0) for _ in range(checks)])
    rig.owner.cruise_threshold_set, rig.owner.cruise_threshold_g = set(), {"x": 0.0, "y": 0.0}
    return rig


def warnings(rig):
    return [line for line in rig.output if "calibration margin warning" in line]


class PreContactMarginTests(unittest.TestCase):
    def calibrate(self, rig):
        rig.calibrate(save=0, START_THRESHOLD=7.5)
        self.assertEqual(rig.workflow.last_result["result"], "calibrated")
        self.assertEqual(float(rig.configfile.saved[(SECTION, "x_threshold")]), 8.0)
        self.assertEqual(rig.workflow.last_result["saved_threshold_g"], 8.0)
        return metadata(rig)["pre_contact_margin"]

    def test_start_up_jolt_near_the_threshold_warns_with_the_homing_accel_remedy(self):
        rig = margin_rig(6.8, 2.0, checks=5)
        margin = self.calibrate(rig)
        self.assertEqual(warnings(rig), [
            "accel_homing: X calibration margin warning: before contact the discovery and validation homes "
            "read up to 6.8 g over the whole move (steady travel: 2 g), 85% of the 8 g threshold being saved "
            "(warning from 80%). The start-up jolt is the larger one, so ordinary homes can trigger early as the move starts; "
            "lower homing_accel (now 5000 mm/s^2) and calibrate again. The threshold is saved unchanged"])
        self.assertEqual(margin["noise_g"], [1.0, 1.0, 1.0, 6.8] + [1.0] * 7)
        self.assertEqual(margin["cruise_peak_g"], [1.0, 1.0, 1.0, 2.0] + [1.0] * 7)
        self.assertEqual((margin["worst_noise_g"], margin["worst_cruise_peak_g"], margin["worst_g"],
                          margin["larger"], margin["threshold_g"], margin["warning_fraction"], margin["warning"]),
                         (6.8, 2.0, 6.8, "start_up", 8.0, 0.8, True))
        self.assertAlmostEqual(margin["threshold_fraction"], 0.85)
        self.assertEqual(margin, json.loads(json.dumps(rig.workflow.last_result["pre_contact_margin"])))
        # The cruise threshold is still verified and saved.
        self.assertEqual(metadata(rig)["cruise_threshold_g"], 2.5)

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
            "frequency, the usual tone, is 500 Hz. Calibrate again after the change. The threshold is saved "
            "unchanged"])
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
            "homing_speed / rotation_distance * full_steps_per_rotation. The threshold is saved unchanged"])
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
        self.assertEqual(warnings(rig), [])


if __name__ == "__main__":
    unittest.main()
