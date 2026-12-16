"""Calibration finds, checks and saves a cruise threshold; synthetic workflows only."""
import json
from pathlib import Path
import tempfile
import types
import unittest
from unittest import mock

from harness import CommandError, ConfigError, make_homing
from test_accuracy_recovery import RecoveryRig
import test_auto_notch_workflow as auto_tests
from test_beta_calibration import BetaRig
from test_calibration_config import NativeShape
from test_cruise_threshold import CruisePlanTests
from test_gentle_auto_workflow import GentleAutoRig
from test_workflows import AccelHomingModel, Config, GCmd, Rig, workflow_module

SECTION = "accel_homing_model default"
MODEL = {"cruise_peak_g": 2.0, "impact_peak_g": 20.0}
CHECK = {"cruise_peak_g": 1.0, "impact_peak_g": 20.0, "cruise_threshold_active": True}


def cruise_rig(*checks, start=7.5, **options):
    """Discovery and ten checks at START_THRESHOLD 7.5 g save 8 g; the rest are cruise checks."""
    rig = Rig(options)
    rig.home_results.extend([dict(MODEL) for _ in range(11)] + [dict(CHECK, **item) for item in checks])
    rig.owner.cruise_threshold_set, rig.owner.cruise_threshold_g = set(), {"x": 0.0, "y": 0.0}
    rig.seen = []
    rig.on_home = lambda axis: rig.seen.append(rig.workflow.cruise_threshold(axis))
    rig.start = start
    return rig


def metadata(rig, axis="x"):
    return json.loads(rig.configfile.saved[(SECTION, axis + "_metadata")])


def reload(rig, **options):
    saved = {option: value for (section, option), value in rig.configfile.saved.items() if section == SECTION}
    loaded = Rig(dict(options), sections={"printer": {"kinematics": "corexy"}, SECTION: saved})
    loaded.owner.cruise_threshold_set = {axis for axis in "xy" if "cruise_threshold" in options
                                         or axis + "_cruise_threshold" in options}
    loaded.owner.cruise_threshold_g = {axis: options.get(axis + "_cruise_threshold",
                                                         options.get("cruise_threshold", 0.0)) for axis in "xy"}
    loaded.workflow._validate_model_connection()
    return loaded


class CruiseCalibrationTests(unittest.TestCase):
    def calibrate(self, rig, save=0):
        with mock.patch.object(rig.owner, "release_workflow_home",
                               wraps=rig.owner.release_workflow_home) as release:
            rig.calibrate(save=save, START_THRESHOLD=rig.start)
        return release

    def test_five_passing_checks_save_the_candidate_and_release_from_the_last_one(self):
        rig = cruise_rig({}, {}, {}, {}, {})
        release = self.calibrate(rig)
        self.assertEqual([call["threshold"] for call in rig.home_calls], [7.5] * 16)
        # Grid 7.5 - n * 0.25 down to the first value >= max(1.5 * 2.0, 2.0 + 0.1).
        self.assertEqual(rig.seen, [0.0] * 11 + [3.0] * 5)
        result, saved = rig.workflow.last_result, metadata(rig)
        self.assertEqual(result["result"], "calibrated")
        self.assertEqual(result["saved_threshold_g"], 8.0)
        self.assertEqual(result["cruise_threshold_g"], 3.0)
        self.assertEqual(saved["cruise_threshold_g"], 3.0)
        evidence = saved["cruise_threshold_calibration"]
        self.assertEqual(evidence, dict(result["cruise_threshold_calibration"]))
        self.assertEqual((evidence["result"], evidence["worst_cruise_peak_g"], evidence["candidate_g"]),
                         ("verified", 2.0, 3.0))
        self.assertEqual((evidence["margin_factor"], evidence["margin_g"], evidence["max_threshold_fraction"]),
                         (1.5, 0.1, 0.75))
        self.assertEqual(evidence["verification_cruise_peak_g"], [1.0] * 5)
        self.assertEqual((evidence["verification_homes"], evidence["min_commanded_travel_mm"],
                          evidence["max_commanded_travel_mm"]), (5, 150.0, 150.0))
        self.assertEqual(len(saved["onset_g"]), 10)
        self.assertEqual(release.call_count, 1)
        self.assertIs(release.call_args[0][1], rig.owner.last["x"])
        self.assertIn("x", rig.toolhead.kin.get_status(0)["homed_axes"])
        self.assertTrue(any("cruise check 5/5 at 3 g: passed" in line for line in rig.output))
        self.assertTrue(any("cruise threshold 3 g passed 5 homes" in line for line in rig.output))
        self.assertEqual(rig.owner.threshold_g, {"x": 8.0, "y": 9.0})

    def test_saved_value_is_used_by_later_ordinary_homes_and_explicit_config_overrides_it(self):
        rig = cruise_rig({}, {}, {}, {}, {})
        self.calibrate(rig)
        loaded = reload(rig)
        self.assertEqual(loaded.workflow.stale_model_axes, {})
        self.assertEqual(loaded.workflow.ordinary_cruise_threshold("x"), (3.0, "model"))
        self.assertEqual(loaded.workflow.cruise_threshold("x"), 3.0)
        self.assertEqual(loaded.workflow.ordinary_cruise_threshold("y"), (0.0, None))
        for options, expected in (({"x_cruise_threshold": 0.0}, (0.0, "config")),
                                  ({"cruise_threshold": 3.5}, (3.5, "config")),
                                  ({"cruise_threshold": 3.5, "x_cruise_threshold": 0.0}, (0.0, "config"))):
            with self.subTest(options=options):
                self.assertEqual(reload(rig, **options).workflow.ordinary_cruise_threshold("x"), expected)
        # A manual or temporary threshold, or a stale model, never uses the saved cruise value.
        manual = reload(rig, x_threshold=6.0)
        manual.owner.threshold_g["x"] = 6.0
        self.assertEqual(manual.workflow.ordinary_cruise_threshold("x"), (0.0, None))
        loaded.owner.threshold_g["x"] = 8.0
        loaded.workflow.note_manual_threshold("x", 8.0)
        self.assertEqual(loaded.workflow.ordinary_cruise_threshold("x"), (0.0, None))
        stale = reload(rig)
        stale.workflow.stale_model_axes["x"] = {"key": "sensor", "saved": "a", "current": "b"}
        self.assertEqual(stale.workflow.ordinary_cruise_threshold("x"), (0.0, None))

    def test_ordinary_home_arms_the_model_value_and_calibration_ignores_it(self):
        plan = CruisePlanTests()
        model = types.SimpleNamespace(thresholds={"x": 8.0}, metadata={"x": {
            "cruise_threshold_g": 2.5, "cruise_threshold_calibration": {"worst_cruise_peak_g": 1.5},
            "polarity_policy": "absolute_after_reference_subtraction_v1"}})
        for options, session, expected in (({}, None, 2.5), ({"x_cruise_threshold": 0.0}, None, None),
                                           ({"x_cruise_threshold": 3.0}, None, 3.0),
                                           ({}, {"mode": "calibration", "state": "running"}, None)):
            with self.subTest(options=options, session=session):
                original = make_homing

                def with_model(*args, **kwargs):
                    obj = original(*args, **kwargs)
                    obj.workflows.model, obj.workflows.manual_axes = model, set()
                    return obj

                with mock.patch("test_cruise_threshold.make_homing", with_model):
                    attempt = plan.prepared(options, session)[3]
                value = None if attempt.cruise_limit_raw is None else attempt.cruise_limit_raw * attempt.count_g
                self.assertEqual(None if value is None else round(value, 9), expected)

    def test_status_shows_the_active_cruise_threshold_and_its_source(self):
        obj = make_homing(options={"x_cruise_threshold": 0.0})
        obj.workflows.model = types.SimpleNamespace(thresholds={"y": 8.0}, metadata={"y": {
            "cruise_threshold_g": 2.5, "cruise_threshold_calibration": {"worst_cruise_peak_g": 1.5}}})
        obj.workflows.manual_axes = {"x"}
        lines = []
        obj.cmd_STATUS(types.SimpleNamespace(respond_info=lines.append))
        self.assertIn("accel_homing: cruise threshold X off (config), Y 2.5 g (model)", lines)
        # describe_cruise_threshold() gives the same text for each axis of that line.
        describe = obj.workflows.describe_cruise_threshold
        self.assertEqual((describe("x"), describe("y")), ("off (config)", "2.5 g (model)"))
        obj.cruise_threshold_set = set()
        lines = []
        obj.cmd_STATUS(types.SimpleNamespace(respond_info=lines.append))
        self.assertIn("accel_homing: cruise threshold X off, Y 2.5 g (model)", lines)
        self.assertEqual((describe("x"), describe("y")), ("off", "2.5 g (model)"))
        # A value that fired mid-travel is off until restart, whatever its source.
        obj.cruise_suspended.add("y")
        lines = []
        obj.cmd_STATUS(types.SimpleNamespace(respond_info=lines.append))
        self.assertIn("accel_homing: cruise threshold X off, Y off until restart, it fired mid-travel "
                      "(2.5 g (model))", lines)

    def test_status_says_why_a_saved_cruise_threshold_is_not_used(self):
        obj = make_homing()
        obj.workflows.model = types.SimpleNamespace(thresholds={"y": 8.0}, metadata={"y": {
            "cruise_threshold_g": 3.25, "cruise_threshold_calibration": {"worst_cruise_peak_g": 2.7}}})
        obj.workflows.manual_axes = {"x"}
        obj.cruise_threshold_set = set()
        obj.cruise_suspended.add("y")    # already off: the reason stays the saved margin
        lines = []
        obj.cmd_STATUS(types.SimpleNamespace(respond_info=lines.append))
        self.assertIn("accel_homing: cruise threshold X off, Y off (saved 3.25 g is below the 4.05 g now "
                      "required for the 2.7 g steady travel of its calibration; calibrate Y again)", lines)

    def test_mid_travel_spike_is_not_offered_and_the_normal_model_is_saved(self):
        rig = cruise_rig()
        rig.home_results[4]["cruise_peak_g"] = 7.96
        self.calibrate(rig)
        self.assertEqual(len(rig.home_calls), 11)
        self.assertEqual(rig.seen, [0.0] * 11)
        saved = metadata(rig)
        self.assertNotIn("cruise_threshold_g", saved)
        evidence = saved["cruise_threshold_calibration"]
        self.assertEqual((evidence["result"], evidence["worst_cruise_peak_g"], evidence["candidate_g"],
                          evidence["verification_homes"]), ("not_offered", 7.96, 12.0, 0))
        self.assertIsNone(rig.workflow.last_result["cruise_threshold_g"])
        # The same reading raises the saved threshold to 1.5 x 7.96 g; the 75% test uses that value.
        self.assertEqual((rig.workflow.last_result["saved_threshold_g"], evidence["threshold_g"]), (11.94, 11.94))
        self.assertTrue(any("cruise threshold not offered: steady travel peaked at 7.96 g, so the candidate "
                            "12 g is not below 75% of the 11.94 g threshold (8.955 g)" in line
                            for line in rig.output))
        self.assertIn("x", rig.toolhead.kin.get_status(0)["homed_axes"])

    def test_candidate_must_stay_below_three_quarters_of_the_saved_threshold(self):
        # 8 g saved: 6 g is not offered, 5.75 g is.
        for peak, homes in ((4.0, 11), (3.8, 16)):
            with self.subTest(peak=peak):
                rig = cruise_rig(*([{}] * 5))
                for result in list(rig.home_results)[:11]:
                    result["cruise_peak_g"] = peak
                self.calibrate(rig)
                self.assertEqual(len(rig.home_calls), homes)
                self.assertEqual(metadata(rig)["cruise_threshold_calibration"]["candidate_g"],
                                 6.0 if homes == 11 else 5.75)

    def test_candidate_lies_on_the_calibration_grid_and_never_below_one_g(self):
        for start, step, peak, expected in ((7.5, .25, 2.0, 3.0), (7.3, .25, 2.0, 3.05), (7.5, .3, 2.1, 3.3),
                                            (7.5, .25, 0.05, 1.0), (7.5, .25, 0.5, 1.0), (1.0, .25, 2.0, 3.0)):
            with self.subTest(start=start, step=step, peak=peak):
                rig = cruise_rig(*([{"cruise_peak_g": peak}] * 5), start=start, calibration_step=step)
                for result in list(rig.home_results)[:11]:
                    result["cruise_peak_g"] = peak
                with mock.patch.object(rig.workflow, "_calibration_saved_threshold", return_value=8.0):
                    self.calibrate(rig)
                evidence = metadata(rig)["cruise_threshold_calibration"]
                # The grid continues above the start, but the check homes cannot use such a candidate.
                self.assertEqual((evidence["candidate_g"], evidence["result"]),
                                 (expected, "verified" if expected < start else "not_offered"))

    def test_missing_measurement_saves_exactly_the_normal_model(self):
        for missing in (None, float("nan"), "2.0"):
            with self.subTest(missing=missing):
                rig = cruise_rig()
                rig.home_results[0]["cruise_peak_g"] = missing
                self.calibrate(rig)
                plain = Rig()
                plain.calibrate(save=0, START_THRESHOLD=7.5)
                self.assertEqual(len(rig.home_calls), 11)
                saved = metadata(rig)
                self.assertFalse(any(key.startswith("cruise") for key in saved))
                self.assertEqual(sorted(saved), sorted(metadata(plain)))
                self.assertTrue(any("steady travel was not measured on every qualified home" in line
                                    for line in rig.output))

    def assert_dropped(self, rig, homes, reason):
        self.assertEqual(len(rig.home_calls), homes)
        self.assertEqual(rig.seen, [0.0] * 11 + [3.0] * (homes - 11))
        result, saved = rig.workflow.last_result, metadata(rig)
        self.assertEqual(result["result"], "calibrated")
        self.assertEqual(float(rig.configfile.saved[(SECTION, "x_threshold")]), 8.0)
        self.assertEqual(float(rig.configfile.saved[("accel_homing", "x_threshold")]), 8.0)
        self.assertNotIn("cruise_threshold_g", saved)
        self.assertIsNone(result["cruise_threshold_g"])
        evidence = saved["cruise_threshold_calibration"]
        self.assertEqual((evidence["result"], evidence["verification_homes"]),
                         ("verification_failed", homes - 11))
        self.assertIn(reason, evidence["reason"])
        self.assertEqual(saved["max_commanded_travel_mm"], 150.0)
        self.assertNotIn("x", rig.toolhead.kin.get_status(0)["homed_axes"])
        self.assertTrue(any("cruise threshold dropped: " in line and "final back-off is skipped" in line
                            and "still saved, without a cruise threshold" in line for line in rig.output))
        self.assertIsNone(rig.workflow.session)

    def test_early_check_is_reversed_and_leaves_the_axis_unhomed_without_release(self):
        rig = cruise_rig({}, {"travel_mm": 60.0})
        moves = []
        rig.on_home = lambda axis: (rig.seen.append(rig.workflow.cruise_threshold(axis)),
                                    moves.append(len(rig.toolhead.moves)))
        release = self.calibrate(rig)
        self.assert_dropped(rig, 13, "premature trigger at 60")
        release.assert_not_called()
        # The last move reverses the recorded early travel from the endstop coordinate.
        self.assertEqual(len(rig.toolhead.moves), moves[-1] + 1)
        self.assertEqual(rig.toolhead.moves[-1][0], [60.0, None, None])
        self.assertEqual(rig.workflow.last_result["recovery"]["count"], 1)
        self.assertTrue(any("The early home was reversed by its recorded commanded travel and X is left unhomed"
                            in line for line in rig.output))

    def test_early_check_before_the_cruise_start_is_reported_as_a_start_up_trigger(self):
        rig = cruise_rig({"travel_mm": 1.069, "cruise_threshold_active": False})
        moves = []
        rig.on_home = lambda axis: (rig.seen.append(rig.workflow.cruise_threshold(axis)),
                                    moves.append(len(rig.toolhead.moves)))
        release = self.calibrate(rig)
        reason = ("start-up trigger at 1.069 mm on the normal 7.5 g threshold, before the cruise threshold "
                  "became active, so the cruise value was not tested; the normal threshold is too close to "
                  "the start-up jolt, and a lower homing_accel (now 5000 mm/s^2) softens it")
        self.assert_dropped(rig, 12, reason)
        self.assertEqual(metadata(rig)["cruise_threshold_calibration"]["reason"], reason)
        release.assert_not_called()
        self.assertEqual(len(rig.toolhead.moves), moves[-1] + 1)
        self.assertEqual(rig.toolhead.moves[-1][0], [1.069, None, None])
        self.assertTrue(any("X cruise check 1/5 at 3 g: failed (" + reason + ")" in line for line in rig.output))
        self.assertTrue(any("X cruise threshold dropped: " + reason + ". The early home was reversed" in line
                            for line in rig.output))
        self.assertFalse(any("early trigger at 1.069" in line for line in rig.output))

    def test_spread_or_inactive_cruise_leaves_the_carriage_where_it_stopped(self):
        for check, reason in (({"travel_mm": 152.5}, "spread 2.5 mm"),
                              ({"cruise_threshold_active": False}, "never became active")):
            with self.subTest(reason=reason):
                rig = cruise_rig({}, {}, check)
                moves = []
                rig.on_home = lambda axis: (rig.seen.append(rig.workflow.cruise_threshold(axis)),
                                            moves.append(len(rig.toolhead.moves)))
                release = self.calibrate(rig)
                self.assert_dropped(rig, 14, reason)
                release.assert_not_called()
                self.assertEqual(len(rig.toolhead.moves), moves[-1])
                self.assertTrue(any("X is left unhomed where that home stopped" in line for line in rig.output))

    def test_check_home_needs_the_same_margin_over_its_own_steady_travel(self):
        # Candidate 3 g: a check home may read up to 2 g (1.5 x 2 = 3), not 2.1 g (3.15).
        rig = cruise_rig({}, {"cruise_peak_g": 2.0}, {"cruise_peak_g": 2.1})
        moves = []
        rig.on_home = lambda axis: (rig.seen.append(rig.workflow.cruise_threshold(axis)),
                                    moves.append(len(rig.toolhead.moves)))
        release = self.calibrate(rig)
        reason = "steady travel read 2.1 g on this home, which needs a cruise threshold of at least 3.15 g"
        self.assert_dropped(rig, 14, reason)
        evidence = metadata(rig)["cruise_threshold_calibration"]
        self.assertEqual(evidence["reason"], reason)
        self.assertEqual(evidence["verification_cruise_peak_g"], [1.0, 2.0, 2.1])
        release.assert_not_called()
        self.assertEqual(len(rig.toolhead.moves), moves[-1])
        self.assertTrue(any("X cruise check 2/5 at 3 g: passed" in line for line in rig.output))
        self.assertTrue(any("X cruise check 3/5 at 3 g: failed (" + reason + ")" in line for line in rig.output))
        self.assertTrue(any("X is left unhomed where that home stopped" in line for line in rig.output))

    def test_check_home_without_a_steady_travel_reading_fails(self):
        for missing in (None, float("nan"), "1.0", True):
            with self.subTest(missing=missing):
                rig = cruise_rig({}, {"cruise_peak_g": missing})
                release = self.calibrate(rig)
                self.assert_dropped(rig, 13, "steady travel was not measured on this home")
                # Saved as JSON without NaN: an unusable reading is recorded as null.
                self.assertEqual(metadata(rig)["cruise_threshold_calibration"]["verification_cruise_peak_g"],
                                 [1.0, None])
                release.assert_not_called()

    def test_fatal_fault_or_cancel_during_checks_aborts_without_saving(self):
        for fault in ("sensor", "implausible", "cancel"):
            with self.subTest(fault=fault):
                rig = cruise_rig({}, {"result": "no_data"} if fault == "sensor" else
                                 {"travel_mm": 200.0} if fault == "implausible" else {})
                if fault == "cancel":
                    stop = rig.owner.stop_capture

                    def cancel_after_check():
                        capture = stop()
                        if len(rig.home_calls) == 13:
                            rig.workflow.cmd_CANCEL(GCmd())
                        return capture

                    rig.owner.stop_capture = cancel_after_check
                with self.assertRaises(CommandError):
                    rig.calibrate(save=1, START_THRESHOLD=7.5)
                self.assertEqual(len(rig.home_calls), 13)
                self.assertEqual(rig.configfile.saved, {})
                self.assertNotIn("SAVE_CONFIG", rig.scripts)
                self.assertNotEqual(rig.workflow.last_result["result"], "calibrated")
                self.assertEqual(rig.owner.threshold_g, {"x": 8.0, "y": 9.0})

    def test_qualification_window_still_rejects_changed_bookkeeping(self):
        def tamper_attempts(session):
            session["attempts"] -= 1

        def tamper_phase(session):
            session["cruise_verification"]["records"][-1]["workflow_phase"] = "validation"

        def tamper_order(session):
            records = session["records"]
            records[-6], records[-1] = records[-1], records[-6]

        def count_check_as_validation(session):
            session["validation_records"] = session["validation_records"][1:] + \
                [session["cruise_verification"]["records"][0]]

        def drop_check(session):
            session["cruise_verification"]["records"].pop()

        for tamper in (tamper_attempts, tamper_phase, tamper_order, count_check_as_validation, drop_check):
            with self.subTest(tamper=tamper.__name__):
                rig = cruise_rig({}, {}, {}, {}, {})
                verify = rig.workflow._verify_cruise_threshold

                def tampered():
                    verify()
                    tamper(rig.workflow.session)

                with mock.patch.object(rig.workflow, "_verify_cruise_threshold", side_effect=tampered), \
                        self.assertRaisesRegex(CommandError, "cannot save calibration"):
                    rig.calibrate(save=0, START_THRESHOLD=7.5)
                self.assertEqual(rig.configfile.saved, {})

    def test_recalibration_without_a_cruise_threshold_drops_the_old_one(self):
        rig = cruise_rig({}, {}, {}, {}, {})
        self.calibrate(rig)
        loaded = reload(rig)
        self.assertEqual(loaded.workflow.ordinary_cruise_threshold("x"), (3.0, "model"))
        loaded.owner.cruise_threshold_set, loaded.owner.cruise_threshold_g = set(), {"x": 0.0, "y": 0.0}
        loaded.home_results.extend([dict(MODEL, cruise_peak_g=7.96)] * 11)
        loaded.calibrate(save=0, START_THRESHOLD=7.5)
        self.assertEqual(len(loaded.home_calls), 11)
        self.assertNotIn("cruise_threshold_g", metadata(loaded))
        self.assertEqual(reload(loaded).workflow.ordinary_cruise_threshold("x"), (0.0, None))

    def test_models_saved_before_the_cruise_threshold_load_unchanged(self):
        rig = Rig()
        rig.calibrate(save=0, START_THRESHOLD=7.5)
        loaded = reload(rig)
        self.assertEqual(loaded.workflow.stale_model_axes, {})
        self.assertEqual(loaded.workflow.model.thresholds, {"x": 7.5})
        self.assertEqual(loaded.workflow.ordinary_cruise_threshold("x"), (0.0, None))

    def test_saved_value_must_be_positive_and_below_the_saved_threshold(self):
        rig = cruise_rig({}, {}, {}, {}, {})
        self.calibrate(rig)
        for value in (0, -1.0, 8.0, 9.0, True, "2.5"):
            with self.subTest(value=value):
                saved = {option: text for (section, option), text in rig.configfile.saved.items()
                         if section == SECTION}
                changed = dict(json.loads(saved["x_metadata"]), cruise_threshold_g=value)
                saved["x_metadata"] = json.dumps(changed)
                with self.assertRaisesRegex(ConfigError, "cruise_threshold_g"):
                    AccelHomingModel(Config(rig, saved, name=SECTION))

    def test_accuracy_recovery_rederives_or_drops_the_cruise_threshold(self):
        # 2.5 g of steady travel also raises the saved threshold to 1.5 x 2.5 g.
        for peak, homes, expected, saved_g in ((1.0, 17, 1.5, 3.0), (2.5, 12, None, 3.75)):
            with self.subTest(peak=peak), tempfile.TemporaryDirectory() as directory:
                rig = RecoveryRig({"charts_directory": directory})
                rig.owner.threshold_g["x"] = 2.25
                rig.home_results.extend([{"travel_mm": 51.175, "halt_travel_mm_signed": -53.175}] +
                                        [{"cruise_peak_g": peak} for _ in range(11)] +
                                        [dict(CHECK) for _ in range(5)])
                rig.accuracy()
                self.assertEqual(len(rig.home_calls), homes)
                result = rig.workflow.last_result
                self.assertEqual(result["result"], "calibrated")
                self.assertEqual(result["saved_threshold_g"], saved_g)
                self.assertEqual(result["cruise_threshold_g"], expected)
                saved = json.loads(rig.configfile.saved[(SECTION, "x_metadata")])
                self.assertEqual(saved.get("cruise_threshold_g"), expected)
                self.assertEqual(saved["cruise_threshold_calibration"]["result"],
                                 "verified" if expected else "not_offered")
                self.assertEqual(rig.scripts.count("SAVE_CONFIG"), 1)


class SavedCruiseMarginTests(unittest.TestCase):
    """A saved cruise threshold is used only when its saved evidence proves the current margin."""
    # Calibrated on the eleven-home worst peak with the earlier 1.2 x rule, no per-home peaks.
    OLD = {"cruise_threshold_g": 3.25, "cruise_threshold_calibration": {"worst_cruise_peak_g": 2.7}}
    THIN = ("saved 3.25 g is below the 4.05 g now required for the 2.7 g steady travel of its calibration")
    UNPROVEN = "saved 3 g has no usable record of the steady travel of its calibration"
    NOTICE = ("accel_homing: X cruise threshold is off: %s. X homes with its 8 g threshold only. "
              "Calibrate X again to look for a new cruise threshold.")

    def test_required_level_is_1_5_times_the_peak_and_at_least_one_g(self):
        floor = workflow_module.cruise_threshold_floor
        self.assertEqual([float(floor(peak)) for peak in (0.05, 0.5, 0.7, 2.0, 2.7, 7.96)],
                         [1.0, 1.0, 1.05, 3.0, 4.05, 11.94])

    def loaded(self, edit=None, **options):
        """Calibrate (worst peak 2 g, cruise threshold 3 g), optionally edit the saved metadata, reload."""
        rig = cruise_rig({}, {}, {}, {}, {})
        rig.calibrate(save=0, START_THRESHOLD=rig.start)
        if edit is not None:
            saved = metadata(rig)
            edit(saved)
            rig.configfile.saved[(SECTION, "x_metadata")] = json.dumps(saved)
        with mock.patch("logging.warning") as self.logged:
            return reload(rig, **options)

    def evidence(self, **changes):
        return lambda saved: saved["cruise_threshold_calibration"].update(changes)

    def test_value_at_or_above_the_required_level_is_used(self):
        workflow = self.loaded().workflow
        self.assertEqual(workflow.ordinary_cruise_threshold("x"), (3.0, "model"))
        self.assertEqual(workflow.describe_cruise_threshold("x"), "3 g (model)")
        # A model saved before the per-home peaks were recorded is judged on its worst peak alone.
        old = self.loaded(lambda saved: saved["cruise_threshold_calibration"].pop("verification_cruise_peak_g"))
        self.assertEqual(old.workflow.ordinary_cruise_threshold("x"), (3.0, "model"))
        # 2.3 * 1.5 is 3.4499999999999997 in binary floating point: exactly at the level still passes.
        exact = self.loaded(lambda saved: saved.update(
            cruise_threshold_g=2.3 * 1.5, cruise_threshold_calibration={"worst_cruise_peak_g": 2.3}))
        self.assertEqual(exact.workflow.ordinary_cruise_threshold("x"), (2.3 * 1.5, "model"))
        self.assertLess(2.3 * 1.5, 3.45)

    def test_value_without_the_margin_is_not_used(self):
        cases = {
            "worst peak of the eleven homes": lambda saved: saved.update(self.OLD),
            "just below the level": self.evidence(worst_cruise_peak_g=2.01),
            "a check home read more": self.evidence(verification_cruise_peak_g=[1.0, 1.0, 2.2, 1.0, 1.0]),
        }
        for name, edit in cases.items():
            with self.subTest(name):
                workflow = self.loaded(edit).workflow
                self.assertEqual(workflow.ordinary_cruise_threshold("x"), (0.0, "margin"))
                self.assertEqual(workflow.cruise_threshold("x"), 0.0)
        workflow = self.loaded(lambda saved: saved.update(self.OLD)).workflow
        self.assertEqual(workflow.describe_cruise_threshold("x"), "off (%s; calibrate X again)" % self.THIN)
        self.assertEqual(workflow.owner.threshold_g["x"], 8.0)

    def test_missing_or_malformed_evidence_counts_as_unproven(self):
        cases = {
            "no evidence": lambda saved: saved.pop("cruise_threshold_calibration"),
            "evidence is not an object": lambda saved: saved.update(cruise_threshold_calibration=[2.0]),
            "no worst peak": lambda saved: saved["cruise_threshold_calibration"].pop("worst_cruise_peak_g"),
            "null worst peak": self.evidence(worst_cruise_peak_g=None),
            "text worst peak": self.evidence(worst_cruise_peak_g="2.0"),
            "boolean worst peak": self.evidence(worst_cruise_peak_g=True),
            "check peaks are not a list": self.evidence(verification_cruise_peak_g=1.0),
            "null check peak": self.evidence(verification_cruise_peak_g=[1.0, None]),
            "text check peak": self.evidence(verification_cruise_peak_g=[1.0, "1.0"]),
            # The model loader accepts these; math.isfinite() raises OverflowError on them.
            "worst peak is an integer too large for a float": self.evidence(worst_cruise_peak_g=10 ** 400),
            "check peak is an integer too large for a float":
                self.evidence(verification_cruise_peak_g=[1.0, 10 ** 400]),
        }
        for name, edit in cases.items():
            with self.subTest(name):
                workflow = self.loaded(edit).workflow
                # The start-up advice names the ignored value here too.
                self.assertEqual(self.logged.call_args_list, [mock.call(self.NOTICE % self.UNPROVEN)])
                self.assertEqual(workflow.ordinary_cruise_threshold("x"), (0.0, "margin"))
                self.assertEqual(workflow.cruise_threshold("x"), 0.0)
                self.assertEqual(workflow.describe_cruise_threshold("x"),
                                 "off (%s; calibrate X again)" % self.UNPROVEN)
        # The model loader rejects non-finite numbers; the check does not rely on it.
        loaded = self.loaded()
        for peak in (float("nan"), float("inf")):
            loaded.workflow.model.metadata["x"]["cruise_threshold_calibration"]["worst_cruise_peak_g"] = peak
            self.assertEqual(loaded.workflow.ordinary_cruise_threshold("x"), (0.0, "margin"))

    def test_explicit_config_value_is_the_users_choice_and_is_not_checked(self):
        thin = lambda saved: saved.update(self.OLD)
        for options, expected, text in (({"x_cruise_threshold": 3.25}, (3.25, "config"), "3.25 g (config)"),
                                        ({"cruise_threshold": 2.8}, (2.8, "config"), "2.8 g (config)"),
                                        ({"x_cruise_threshold": 0.0}, (0.0, "config"), "off (config)")):
            with self.subTest(options=options):
                workflow = self.loaded(thin, **options).workflow
                self.assertEqual(workflow.ordinary_cruise_threshold("x"), expected)
                self.assertEqual(workflow.describe_cruise_threshold("x"), text)

    def test_describe_covers_every_other_source(self):
        loaded = self.loaded(lambda saved: saved.update(self.OLD))
        workflow = loaded.workflow
        self.assertEqual(workflow.describe_cruise_threshold("y"), "off")
        # The saved value is only judged while its model's calibrated threshold is in force.
        workflow.note_manual_threshold("x", 8.0)
        self.assertEqual(workflow.describe_cruise_threshold("x"), "off")
        gentle = Rig({"gentle_homing": True})
        gentle.owner.cruise_threshold_set, gentle.owner.cruise_threshold_g = {"x"}, {"x": 3.0, "y": 0.0}
        self.assertEqual(gentle.workflow.describe_cruise_threshold("x"), "off")

    def test_start_reports_an_ignored_value_once_as_advice(self):
        # Thin margin, and a value whose evidence is gone: both are ignored, so both are reported.
        for reason, edit in ((self.THIN, lambda saved: saved.update(self.OLD)),
                             (self.UNPROVEN, lambda saved: saved.pop("cruise_threshold_calibration"))):
            with self.subTest(reason=reason):
                message = self.NOTICE % reason
                # Without the interface warning list the advice goes to the log.
                loaded = self.loaded(edit)
                self.assertEqual(self.logged.call_args_list, [mock.call(message)])
                # Klipper and Kalico show runtime warnings in the interface.
                warnings = []
                loaded.configfile.runtime_warning = warnings.append
                with mock.patch("logging.warning") as logged:
                    loaded.workflow._validate_model_connection()
                logged.assert_not_called()
                self.assertEqual(warnings, [message])
                self.assertEqual(loaded.workflow.stale_model_axes, {})
                self.assertEqual(loaded.output, [])
        for options, edit in (({}, None), ({"x_cruise_threshold": 0.0}, lambda saved: saved.update(self.OLD))):
            with self.subTest(options=options):
                quiet, unexpected = self.loaded(edit, **options), []
                self.logged.assert_not_called()
                quiet.configfile.runtime_warning = unexpected.append
                quiet.workflow._validate_model_connection()
                self.assertEqual(unexpected, [])

    def test_start_advice_never_blocks_the_connection(self):
        loaded = self.loaded(lambda saved: saved.update(self.OLD))

        def broken(_message):
            raise RuntimeError("interface warning list is unavailable")

        loaded.configfile.runtime_warning = broken
        with mock.patch("logging.exception") as logged:
            loaded.workflow._validate_model_connection()
        logged.assert_called_once_with("accel_homing: cruise threshold margin notice failed")
        self.assertEqual(loaded.workflow.ordinary_cruise_threshold("x"), (0.0, "margin"))


class OtherCalibrationsTests(unittest.TestCase):
    def test_gentle_auto_and_beta_never_run_cruise_checks(self):
        def refuse():
            raise AssertionError("cruise threshold checks must not run")

        measured = {"cruise_peak_g": 0.2}
        with tempfile.TemporaryDirectory() as directory:
            rig = auto_tests.AutoRig(directory)
            rig.home_results.extend([dict(measured) for _ in range(30)])
            with mock.patch.object(rig.workflow, "_verify_cruise_threshold", side_effect=refuse), rig.helpers():
                rig.command(START_THRESHOLD=.5, STEP=.1)
            self.assertEqual(len(rig.home_calls), 22)
            self.assertEqual(rig.workflow.last_result["result"], "auto_notch_proposed")
        with tempfile.TemporaryDirectory() as directory:
            rig = GentleAutoRig(directory)
            auto_tests.AutoNotchWorkflowTests().native_config(rig, Path(directory), NativeShape)
            rig.home_results.extend([dict(measured) for _ in range(30)])
            with mock.patch.object(rig.workflow, "_verify_cruise_threshold", side_effect=refuse), rig.helpers():
                rig.command(axis="X", bare=True, SAVE_CONFIG=0, START_THRESHOLD=2.25)
            self.assertEqual(len(rig.home_calls), 11)
            self.assertNotIn("cruise_threshold_calibration", rig.workflow.last_result)
        rig = BetaRig()
        rig.home_results.extend([dict(measured) for _ in range(11)])
        with mock.patch.object(rig.workflow, "_verify_cruise_threshold", side_effect=refuse), \
                rig.native_current():
            rig.beta("X")
        self.assertEqual(len(rig.home_calls), 11)
        self.assertEqual(rig.workflow.last_result["result"], "beta_proposed")

    def test_gentle_homing_ignores_every_cruise_threshold(self):
        rig = Rig({"gentle_homing": True})
        rig.owner.cruise_threshold_set, rig.owner.cruise_threshold_g = {"x"}, {"x": 3.0, "y": 0.0}
        self.assertEqual(rig.workflow.cruise_threshold("x"), 0.0)
        self.assertEqual(rig.workflow.ordinary_cruise_threshold("x"), (0.0, None))
        rig.workflow.session = {"mode": "calibration", "state": "running", "axis": "x",
                                "cruise_verification": {"threshold_g": 2.5, "active": False}}
        self.assertEqual(rig.workflow.cruise_threshold("x"), 0.0)


if __name__ == "__main__":
    unittest.main()
