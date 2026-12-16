"""Trigger position between samples: where the reading crossed the threshold.

The onset sample stays the first sample over the threshold in every record
and capture. Only the time Klipper takes the position from moves, by at most
one sample period.
"""
import unittest

from harness import arm_axis, batch, counts, make_homing, plugin
import test_mapped_detector as mapped
from test_trigger import feed_baseline, still, x_sample

HIT = plugin.mcu.MCU_trsync.REASON_ENDSTOP_HIT
PERIOD = 0.001      # the fake Beacon clock: one sample per ms, 8 per batch


class CrossingFractionTest(unittest.TestCase):
    def test_linear_between_the_sample_before_and_the_first_one_over(self):
        self.assertAlmostEqual(plugin.crossing_fraction(4.0, 12.0, 8.0), 0.5)
        self.assertAlmostEqual(plugin.crossing_fraction(0.0, 10.0, 8.0), 0.2)
        self.assertAlmostEqual(plugin.crossing_fraction(8.0, 10.0, 8.0), 1.0)   # crossed at that sample
        self.assertEqual(plugin.crossing_fraction(2.0, 8.0, 8.0), 0.0)          # at the limit: this sample

    def test_no_claim_without_a_sample_below_the_limit_before_it(self):
        self.assertEqual(plugin.crossing_fraction(None, 12.0, 8.0), 0.0)
        self.assertEqual(plugin.crossing_fraction(9.0, 12.0, 8.0), 0.0)     # the limit dropped in between
        self.assertEqual(plugin.crossing_fraction(float("nan"), 12.0, 8.0), 0.0)
        self.assertEqual(plugin.crossing_fraction(2.0, float("nan"), 8.0), 0.0)

    def test_result_is_always_within_one_sample(self):
        for before in (0.0, 1.0, 7.9, 8.0):
            for level in (8.01, 9.0, 16.0, 1000.0):
                fraction = plugin.crossing_fraction(before, level, 8.0)
                self.assertTrue(0.0 <= fraction <= 1.0, (before, level, fraction))


class SelectedAxisTest(unittest.TestCase):
    """The legacy detector of a native Beacon home, threshold 8 g."""

    def armed(self, options=None):
        obj = make_homing(options=options)
        feed_baseline(obj)
        attempt, trigger = arm_axis(obj, "x", 200, 9000)
        obj._inspect(batch(200, still()))
        return obj, attempt, trigger

    def hit(self, obj, attempt, rows, start=208):
        obj._inspect(batch(start, rows))
        self.assertEqual(attempt.reason, "impact")
        obj.disarm()
        return obj.trigger_time(attempt)

    def test_crossing_inside_a_batch(self):
        obj, attempt, trigger = self.armed()
        rows = still()
        rows[2], rows[3] = x_sample(-4.0), x_sample(-12.0)
        when = self.hit(obj, attempt, rows)
        self.assertEqual(attempt.onset_batch[2], 3)
        fraction = (attempt.onset_raw - attempt.limit_raw) / (attempt.onset_raw - counts(4.0))
        self.assertAlmostEqual(attempt.onset_fraction, fraction)
        self.assertAlmostEqual(fraction, 0.5, places=2)
        self.assertAlmostEqual(obj.onset_time(attempt), 0.211)
        self.assertAlmostEqual(when, 0.211 - fraction * PERIOD)
        self.assertEqual(trigger.messages, [[HIT]])

    def test_crossing_between_two_batches_uses_the_last_quiet_sample(self):
        obj, attempt, trigger = self.armed()
        quiet = still()
        quiet[7] = x_sample(6.0)
        obj._inspect(batch(208, quiet))
        self.assertIsNone(attempt.reason)
        when = self.hit(obj, attempt, [x_sample(-10.0)] + still(7), start=216)
        self.assertEqual(attempt.onset_batch[2], 0)
        fraction = (counts(10.0) - attempt.limit_raw) / (counts(10.0) - counts(6.0))
        self.assertAlmostEqual(attempt.onset_fraction, fraction)
        self.assertAlmostEqual(when, 0.216 - fraction * PERIOD)

    def test_first_armed_sample_has_nothing_before_it(self):
        obj = make_homing()
        feed_baseline(obj)
        attempt, trigger = arm_axis(obj, "x", 200, 9000)
        when = self.hit(obj, attempt, [x_sample(-12.0)] + still(7), start=200)
        self.assertEqual(attempt.onset_fraction, 0.0)
        self.assertAlmostEqual(when, 0.200)

    def test_missing_samples_before_the_batch_leave_the_sample_time(self):
        obj, attempt, trigger = self.armed()
        # Three samples are missing between the quiet batch and this one.
        when = self.hit(obj, attempt, [x_sample(-12.0)] + still(7), start=211)
        self.assertEqual(attempt.onset_fraction, 0.0)
        self.assertAlmostEqual(when, 0.211)

    def test_never_before_the_start_of_the_move(self):
        obj, attempt, trigger = self.armed()
        rows = still()
        rows[1] = x_sample(-12.0)
        self.hit(obj, attempt, rows)
        attempt.arm_time = obj.onset_time(attempt) - 0.0001
        self.assertAlmostEqual(obj.trigger_time(attempt), attempt.arm_time)

    def test_record_keeps_the_onset_sample_and_names_the_lead(self):
        obj, attempt, trigger = self.armed()
        rows = still()
        rows[2], rows[3] = x_sample(-4.0), x_sample(-12.0)
        self.hit(obj, attempt, rows)
        record = attempt.record
        self.assertAlmostEqual(record["onset_time_s"], 0.211)
        self.assertEqual(record["onset_sample"][2], 3)
        self.assertAlmostEqual(record["trigger_lead_ms"], attempt.onset_fraction, places=3)
        self.assertAlmostEqual(record["trigger_after_arm_s"], 0.011, places=4)

    def test_switched_off_takes_the_sample_itself(self):
        obj, attempt, trigger = self.armed({"trigger_interpolation": False})
        rows = still()
        rows[2], rows[3] = x_sample(-4.0), x_sample(-12.0)
        when = self.hit(obj, attempt, rows)
        self.assertEqual(attempt.onset_fraction, 0.0)
        self.assertEqual(when, obj.onset_time(attempt))
        self.assertEqual(attempt.record["trigger_lead_ms"], 0.0)

    def test_no_impact_has_no_lead(self):
        obj, attempt, trigger = self.armed()
        obj._inspect(batch(208, still()))
        obj.disarm()
        self.assertIsNone(attempt.record["trigger_lead_ms"])


class MappedAxisTest(unittest.TestCase):
    """The mapped-component detector, native and batch drivers, threshold 1 g."""

    def test_crossing_inside_and_between_batches(self):
        for backend in (False, True):
            with self.subTest(backend=backend, where="inside"):
                obj, attempt, _profile = mapped.prepared("x", 0, 1, backend)
                mapped.deliver(obj, attempt, [(.25, 0., 0.)] * 8)
                rows = [(.25, 0., 0.)] * 3 + [(.5, 0., 0.), (1.5, 0., 0.)] + [(.25, 0., 0.)] * 3
                mapped.deliver(obj, attempt, rows, offset=.0025 if backend else .008)
                self.assertEqual(attempt.reason, "impact")
                self.assertEqual(attempt.onset_sample[2], 4)
                self.assertAlmostEqual(attempt.onset_fraction, 0.5, places=2)
                obj.disarm()
                self.assertAlmostEqual(obj.trigger_time(attempt),
                                       obj.onset_time(attempt) - obj.onset_lead(attempt))
                self.assertAlmostEqual(obj.onset_lead(attempt),
                                       attempt.onset_fraction * attempt.sample_dt, places=6)
            with self.subTest(backend=backend, where="between"):
                obj, attempt, _profile = mapped.prepared("x", 0, 1, backend)
                mapped.deliver(obj, attempt, [(.25, 0., 0.)] * 7 + [(.5, 0., 0.)])
                mapped.deliver(obj, attempt, [(1.5, 0., 0.)] + [(.25, 0., 0.)] * 7,
                               offset=.0025 if backend else .008)
                self.assertEqual(attempt.reason, "impact")
                self.assertEqual(attempt.onset_sample[2], 0)
                self.assertAlmostEqual(attempt.onset_fraction, 0.5, places=2)

    def test_first_armed_sample_and_a_reading_at_the_limit(self):
        obj, attempt, _profile = mapped.prepared("x", 0, 1, False)
        mapped.deliver(obj, attempt, [(1.5, 0., 0.)] + [(.25, 0., 0.)] * 7)
        self.assertEqual(attempt.reason, "impact")
        self.assertEqual(attempt.onset_fraction, 0.0)
        obj, attempt, _profile = mapped.prepared("x", 0, 1, False)
        exact = attempt.limit_raw * attempt.count_g     # this detector triggers at the limit
        mapped.deliver(obj, attempt, [(.25, 0., 0.), (exact, 0., 0.)] + [(.25, 0., 0.)] * 6)
        self.assertEqual(attempt.reason, "impact")
        self.assertEqual(attempt.onset_fraction, 0.0)

    def test_switched_off(self):
        obj, attempt, _profile = mapped.prepared("x", 0, 1, False)
        obj.trigger_interpolation = False
        mapped.deliver(obj, attempt, [(.25, 0., 0.), (1.5, 0., 0.)] + [(.25, 0., 0.)] * 6)
        self.assertEqual(attempt.reason, "impact")
        obj.disarm()
        self.assertEqual(obj.trigger_time(attempt), obj.onset_time(attempt))


if __name__ == "__main__":
    unittest.main()
