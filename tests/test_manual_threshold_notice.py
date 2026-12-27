"""Start-up advice for a manual threshold above the weakest calibrated impact; synthetic workflows only."""
import json
import types
import unittest
from unittest import mock

from test_cruise_calibration import SECTION, metadata
from test_pre_contact_margin import REPORT, report_rig
from test_workflows import Rig

NOTICE = ("accel_homing: X threshold 3.5 g, set by hand, is above the weakest impact (1.787 g) its calibration "
          "measured at the stop. A contact that weak does not trigger, so the motor can push on and lose steps "
          "before a stronger reading does. Calibrate X again instead, and follow any margin warning it prints.")


class ManualThresholdNoticeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rig = report_rig(REPORT)
        rig.calibrate(save=0, START_THRESHOLD=1.75)
        cls.saved = {option: value for (section, option), value in rig.configfile.saved.items() if section == SECTION}
        cls.metadata = metadata(rig)

    def loaded(self, edit=None, threshold=3.5, speed=50.0, model=True, options=None):
        """A restart with this manual threshold and the model that calibration saved at 50 mm/s."""
        saved = json.loads(json.dumps(self.metadata))
        if edit is not None:
            edit(saved)
        sections = {"printer": {"kinematics": "corexy"}}
        if model:
            sections[SECTION] = dict(self.saved, x_metadata=json.dumps(saved))
        rig = Rig({"x_threshold": threshold} if options is None else options, sections=sections)
        rig.owner.threshold_g["x"] = threshold
        rig.owner.homing_accel = 1000.0
        rig.owner.rails_by_axis["x"].info.speed = speed
        rig.warnings = []
        rig.configfile.runtime_warning = rig.warnings.append
        return rig

    def assert_silent(self, rig):
        with mock.patch("logging.exception") as failed, mock.patch("logging.warning") as logged:
            rig.workflow._validate_model_connection()
        failed.assert_not_called()
        self.assertEqual([call for call in logged.call_args_list if "set by hand" in call[0][0]], [])
        self.assertEqual(rig.warnings, [])

    def test_threshold_above_the_weakest_impact_warns_once_at_the_calibrated_speed_and_below(self):
        for speed in (50.0, 30.0):
            with self.subTest(speed=speed):
                rig = self.loaded(speed=speed)
                rig.workflow._validate_model_connection()
                self.assertEqual(rig.warnings, [NOTICE])
                # Advice only: the value is used as set, nothing is refused and homing adds no line.
                self.assertEqual(rig.owner.threshold_g["x"], 3.5)
                self.assertEqual(rig.workflow.stale_model_axes, {})
                rig.workflow.check_home_axes(["x"])
                self.assertEqual(rig.warnings, [NOTICE])
                self.assertEqual(rig.output, [])

    def test_shared_threshold_counts_as_set_by_hand(self):
        rig = self.loaded(options={"threshold": 3.5})
        rig.workflow._validate_model_connection()
        self.assertEqual(rig.warnings, [NOTICE])

    def test_threshold_not_above_the_weakest_impact_is_silent(self):
        for threshold in (1.0, 1.75, 1.787):
            with self.subTest(threshold=threshold):
                self.assert_silent(self.loaded(threshold=threshold))

    def test_faster_home_than_calibrated_is_silent(self):
        self.assert_silent(self.loaded(speed=80.0))

    def test_missing_or_invalid_evidence_is_silent(self):
        for key in ("weakest_impact_peak_g", "effective_homing_speed_mm_s"):
            for value in (None, "1.787", True, 0.0, -1.0, [1.787]):
                with self.subTest(key=key, value=value):
                    self.assert_silent(self.loaded(lambda saved: saved.update({key: value})))
            with self.subTest(key=key, value="missing"):
                self.assert_silent(self.loaded(lambda saved: saved.pop(key)))

    def test_model_of_another_context_is_silent(self):
        geometry = dict(self.metadata["geometry"])
        for name, edit in {
                "sensor": lambda saved: saved.update(sensor="other"),
                "backend": lambda saved: saved.update(backend="other"),
                "axes map": lambda saved: saved.update(sensor_axes_map=[[1, 1], [0, 1], [2, 1]]),
                "axes map missing": lambda saved: saved.pop("sensor_axes_map"),
                "geometry": lambda saved: saved.update(geometry=dict(geometry, endstop=2.0)),
                "impact metric": lambda saved: saved.update(impact_metric="selected_axis"),
                "invalidated mapping": lambda saved: saved.update(axis_mapping_invalidated={"by_axis": "y"})}.items():
            with self.subTest(name):
                self.assert_silent(self.loaded(edit))

    def test_different_notch_filter_is_silent(self):
        rig = self.loaded()
        rig.owner.filter_settings = lambda axis: {"type": "notch", "frequency_hz": 250.0, "q": 10.0}
        self.assert_silent(rig)

    def test_gentle_homing_is_silent(self):
        rig = self.loaded()
        rig.workflow.gentle_homing = True
        with mock.patch.object(rig.workflow, "_check_gentle_limits"):
            self.assert_silent(rig)

    def test_axis_without_a_model_or_without_a_manual_threshold_is_silent(self):
        self.assert_silent(self.loaded(model=False))
        other = self.loaded(options={"y_threshold": 9.0})
        self.assertEqual(other.workflow.manual_axes, {"y"})
        self.assert_silent(other)

    def test_without_the_interface_warning_list_the_advice_goes_to_the_log(self):
        rig = self.loaded()
        del rig.configfile.runtime_warning
        with mock.patch("logging.warning") as logged:
            rig.workflow._validate_model_connection()
        self.assertEqual(logged.call_args_list, [mock.call(NOTICE)])

    def test_a_failure_inside_is_logged_and_never_blocks_the_connection(self):
        rig = self.loaded()

        def broken(_message):
            raise RuntimeError("interface warning list is unavailable")

        rig.configfile = rig.objects["configfile"] = types.SimpleNamespace(runtime_warning=broken)
        with mock.patch("logging.exception") as logged:
            rig.workflow._validate_model_connection()
        logged.assert_called_once_with("accel_homing: manual threshold notice failed")
        self.assertEqual(rig.owner.threshold_g["x"], 3.5)


if __name__ == "__main__":
    unittest.main()
