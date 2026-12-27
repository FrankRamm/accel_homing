# Beacon accelerometer X/Y homing endstop for Klipper and Kalico
#
# Detects the bump of the toolhead against the X/Y stop with the Beacon's
# accelerometer and fires the stepper MCU trsync from the host. One sample over
# the threshold stops the move, so an ordinary home is confirmed by a second
# touch from a known distance (confirm_dist; 0 leaves a single touch). The
# homing axis is watched in either direction until the toolhead
# travels, then only against the travel (or in a configured direction). A
# legacy Beacon path recognizes pressed starts from commanded versus measured
# motion. Legacy configured batch sensors require startup motion proof. Simple
# calibration and its saved models use the mapped machine-axis component and
# commanded travel instead. Explicit Beta/EXPERIMENT modes retain XYZ magnitude.
#
# Experimental. The inherited upstream Beacon implementation reports use on
# three printers; these generic adapters have only been tested synthetically.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import collections
import json
import logging
import math
import struct
import sys
import threading

import mcu

if __package__:
    from .accel_homing_backends import (ConfiguredAccelBackend, motion_proof_window,
                                        motion_startup_timeout, select_sensor,
                                        _ah_compat_sibling_module, load_filter_module,
                                        load_stop_module)
else:  # Standalone offline replay harness; preserve package import failures.
    from accel_homing_backends import (ConfiguredAccelBackend, motion_proof_window,
                                       motion_startup_timeout, select_sensor,
                                       _ah_compat_sibling_module, load_filter_module,
                                       load_stop_module)

_axes_module = _ah_compat_sibling_module("accel_homing_axes", __package__, __file__)
validate_axis_mapping = _axes_module.validate_axis_mapping
normalize_configured_axes_map = _axes_module.normalize_configured_axes_map
CONFIGURED_METHOD = _axes_module.CONFIGURED_METHOD

_filter = load_filter_module()
CausalNotch, DISABLED = _filter.CausalNotch, _filter.DISABLED
coefficients, profile, replay, same_rate = _filter.coefficients, _filter.profile, _filter.replay, _filter.same_rate
RATE_TOLERANCE = _filter.RATE_TOLERANCE
_stop = load_stop_module()

SAMPLE = struct.Struct("<hhh")
CLIPPED = 0x7FFF
NATIVE_CLIP_POLICY = "beacon_previous_sensor_sign_v1"
POLARITY_POLICY = "absolute_after_reference_subtraction_v1"
NATIVE_LE = sys.byteorder == "little"
BEACON_ACCEL_DATA = "beacon_accel_data start_clock=%u delta_clock=%u data=%*s"
TRIGGER_CMD = "trsync_trigger oid=%c reason=%c"
MM_PER_S2_PER_G = 9806.65
WATCHDOG_INTERVAL = 0.010
STREAM_START_TIMEOUT = 0.5
BASELINE_MIN_SAMPLES = 50
BASELINE_MAX_SAMPLES = 65536  # bounded pre-arm history, never silently evicted
IMPACT_WINDOW = 0.015      # s after the onset in which the impact peak is kept
IDLE_CLEANUP = 3.0         # s, closes a homing session left open by an error
MAX_SHORT_HOME_RETRIES = 2     # re-homes after a G28 travel below min_home_dist
MAX_CONFIRM_REHOMES = 5        # re-homes of one G28 until a touch repeats an earlier one
CONFIRM_CRUISE_TIME = 0.040    # s after the ramp in which a trigger may still be the start of the move
CONFIRM_CRUISE_MARGIN = 2.0    # mm a confirmation approach travels beyond that
CONFIRM_SPEED_WINDOW = 0.010   # s, window for the commanded speed around a confirmation touch
CONFIRM_STEADY_RATIO = 0.95    # share of the trigger's speed the steps had CONFIRM_CRUISE_TIME earlier
CONFIRM_LENGTHEN_TIME = 0.030  # s of travel added when a confirmation touch was still accelerating
CONFIRM_LENGTHEN_STEPS = 5     # times an axis may add that until restart
SECOND_TOUCH_TOLERANCE = 1.5   # mm, a second or confirmation touch against its known distance
POST_TRIGGER_NOTICE_MM = 1.0   # mm commanded into the stop after the trigger sample
LOST_STEP_MIN_MM = 0.2         # mm a home is off its believed distance before lost steps are considered
LOST_STEP_GRID = 0.2           # share of 4 full steps that distance may be off a multiple of them
LOST_STEP_MIN_PERIOD = 0.3     # mm; a finer step grid is matched by chance too often
LOST_STEP_MAX_PERIODS = 3      # periods; beyond that the match says nothing
LOST_STEP_PUSH_MARGIN = 0.1    # mm of scatter allowed before a loss counts as more than a push explains
LOST_STEP_PUSH_TIME = 0.004    # s of travel allowed instead when more: a good trigger comes after contact
LOST_STEP_AGREE_MM = 0.5       # mm within which touches that each lost steps ran equally long
CRUISE_SETTLE = 0.25       # s after the acceleration ramp before a cruise threshold applies
CRUISE_PEAK_EXCLUSION = 0.020  # s before the trigger batch left out of the cruise peak
CRUISE_PEAK_QUEUE = 64     # batches held back from the cruise peak; older ones are counted early
MIN_SPEED = 50.0           # mm/s, below this impacts were too soft in testing
AUTO_DIRECTION_SPEED = 30.0    # mm/s of travel that fixes which way an impact points
PRESSED_MIN_SPEED = 40.0   # mm/s commanded before missing motion counts as pressed
PRESSED_RATIO = 0.25       # measured below this share of commanded: not moving
MOVING_RATIO = 0.5         # measured above this share: moving freely
MOTION_LAG = 0.015         # s, commanded speed is taken this much earlier, so step
                           # and sensor timing may be off by 11 ms without harm
COMMAND_WINDOW = 0.004     # s, window for the commanded speed
EARLY_INTERVAL = 0.003     # s, watchdog interval until the toolhead is seen moving
GAP_SAMPLES = 5            # missing samples that make the integrated speed untrustworthy
BEACON_BATCH_INTERVAL_TOLERANCE = 0.25  # packet-derived periods include native timestamp jitter
NOISE_WINDOW_RETRIES = 2   # fresh complete reacquisitions; stationary workflows only
NOISE_SESSION_RETRIES = 3  # shared by all requested stationary windows
ENABLE_SETTLE = 0.25       # s, motors switched on before homing settle before the reading
BASELINE_NOISE_RATIO = 0.20  # all-axis peak-to-peak / current impact threshold
NATIVE_BASELINE_NOISE_FLOOR = 0.5  # g peak-to-peak, also capped by the impact threshold
NATIVE_PROOF_HISTORY_SAMPLES = 4096  # bounded startup history, never silently evicted
NATIVE_PROOF_SCAN_BUDGET = 1024      # same-window comparisons per reactor event
STEP_EPOCH_PRECISION = 0.000050      # s, bound on the first commanded-step search
AXES = {"x": 0, "y": 1}
FAILURES = {
    "no_data": "no fresh accelerometer data",
    "no_baseline": "no fresh quiet accelerometer baseline before the move",
    "baseline_overflow": "stationary baseline exceeded its bounded sample capacity",
    "travel": "no impact within the expected travel",
    "frozen": "accelerometer readings did not change while the steps ran",
    "scale": "another Beacon accelerometer client changed the range during homing",
    "stale_data": "accelerometer sample timestamps are stale or in the future",
    "invalid_data": "invalid or repeated accelerometer samples",
    "data_error": "accelerometer reported errors or overflows",
    "sample_gap": "accelerometer samples are missing or irregular",
    "sample_rate": "accelerometer sample rate is too low",
    "filter_rate": "accelerometer sample rate changed or is invalid for the notch filter",
    "no_motion": "toolhead motion was not verified before the startup deadline",
    "proof_overflow": "native startup motion-proof history exceeded its bounded capacity",
    "raw_stop_unconfirmed": "the batch detector found no impact where the fast stop requested one",
    "push_limit": "the stepper MCU stopped the move because no fresh accelerometer data reached it in time",
    "mcu_stop_unconfirmed": "the batch detector found no impact where the accelerometer MCU stopped the move",
    "mcu_stop_early": "the accelerometer MCU stopped the move before the sample the batch detector triggered on",
}


class _NoiseAcquisitionFailure(Exception):
    """Only explicit stationary gaps/timeouts may request a fresh window."""

    def __init__(self, reason, message, latched_fault=None):
        super().__init__(message)
        self.reason, self.latched_fault = reason, latched_fault


def validate_threshold(value, name, error, full_scale=None):
    if not math.isfinite(value) or value <= 0.0:
        raise error("accel_homing: %s must be finite and greater than 0 g" % name)
    if full_scale is not None and value > 0.8 * full_scale:
        raise error("accel_homing: %s must be at most %.12g g (80%% of the"
                    " accelerometer range %.12g g)" % (name, 0.8 * full_scale, full_scale))


class QuietReference:
    """Bounded contiguous reference, optionally quiet, protected by the owner lock."""

    def __init__(self, axis, cutoff, duration, limit, threshold_g=None,
                 require_quiet=True, selected_mapping=None, raw_index=None):
        self.selected_mapping, self.raw_index = selected_mapping, raw_index
        self.axis, self.cutoff, self.duration, self.limit = axis, cutoff, duration, limit
        self.threshold_g = threshold_g
        self.require_quiet = require_quiet
        self.first = self.last = None
        self.last_receipt_time = None
        self.count = 0
        width = 3 if raw_index is None else 1
        self.totals = [0.0] * width
        self.low = self.high = None
        self._samples = collections.deque()
        self._observations = collections.deque()
        self._minimum = [collections.deque() for _ in range(width)]
        self._maximum = [collections.deque() for _ in range(width)]
        self.overflow = False
        # Diagnostic summaries only; none of these fields admit a baseline.
        self.accepted = self.pre_cutoff = self.resets = 0
        self.observed_low = self.observed_high = None
        self.best_count, self.best_span = 0, 0.0
        self.best_peak_to_peak = (0.0,) * width
        self.oldest_batch_age = self.newest_batch_age = None

    def add(self, when, values, observation=None):
        values = tuple(values)
        self.accepted += 1
        self.last = when
        self.observed_low = (list(values) if self.observed_low is None else
                             [min(a, b) for a, b in zip(self.observed_low, values)])
        self.observed_high = (list(values) if self.observed_high is None else
                              [max(a, b) for a, b in zip(self.observed_high, values)])
        if self.overflow:
            return "baseline_overflow"
        self._samples.append((self.accepted, when, values))
        self._observations.append(observation)
        self.totals = [a + b for a, b in zip(self.totals, values)]
        for value, minimum, maximum in zip(values, self._minimum, self._maximum):
            while minimum and minimum[-1][1] >= value:
                minimum.pop()
            while maximum and maximum[-1][1] <= value:
                maximum.pop()
            minimum.append((self.accepted, value))
            maximum.append((self.accepted, value))
        if self.require_quiet and any(high[0][1] - low[0][1] > self.limit
                                      for low, high in zip(self._minimum, self._maximum)):
            # Keep the longest contiguous suffix that is quiet on every axis.
            # Resetting to only the new sample would discard valid overlapping
            # windows whenever an old extremum is the sole offending sample.
            self.resets += 1
            while any(high[0][1] - low[0][1] > self.limit
                      for low, high in zip(self._minimum, self._maximum)):
                self._drop_first()
        # History older than a complete qualifying window is redundant. Keep
        # its boundary sample: dropping it must still leave both the minimum
        # count and the full duration, with the same tolerance as baseline().
        while (len(self._samples) > BASELINE_MIN_SAMPLES
               and when - self._samples[1][1] + 0.000000001 >= self.duration):
            self._drop_first()
        if len(self._samples) > BASELINE_MAX_SAMPLES:
            # At most one extra sample is held while pruning. Never silently
            # evict history needed to prove a complete window, or recover this
            # acquisition after its bounded capacity has been exceeded.
            self.overflow = True
            self._samples.clear()
            self._observations.clear()
            for queue in self._minimum + self._maximum:
                queue.clear()
            self.first, self.count = None, 0
            self.totals = [0.0] * len(self.totals)
            self.low = self.high = None
            return "baseline_overflow"
        self.first, self.count = self._samples[0][1], len(self._samples)
        self.low = [queue[0][1] for queue in self._minimum]
        self.high = [queue[0][1] for queue in self._maximum]
        span = self.last - self.first
        if (span, self.count) > (self.best_span, self.best_count):
            self.best_count, self.best_span = self.count, span
            self.best_peak_to_peak = tuple(b - a for a, b in zip(self.low, self.high))

    def _drop_first(self):
        number, _when, values = self._samples.popleft()
        self._observations.popleft()
        self.totals = [a - b for a, b in zip(self.totals, values)]
        for queue in self._minimum + self._maximum:
            if queue[0][0] == number:
                queue.popleft()

    def baseline(self):
        if (self.overflow or self.count < BASELINE_MIN_SAMPLES or self.first is None
                or self.last - self.first + 0.000000001 < self.duration):
            return None
        if self.raw_index is not None:
            # The detector uses raw sensor indices even for a scalar measurement.
            return tuple(self.totals[0] / self.count if i == self.raw_index else 0. for i in range(3))
        return tuple(value / self.count for value in self.totals)


def clock_after(clock, reference):
    """32-bit clock comparison that survives wraparound."""
    return ((clock - reference) & 0xFFFFFFFF) < 0x80000000


def crossing_fraction(before, level, limit):
    """How far before a sample, in sample periods, a reading rose through the limit.

    Linear between the sample before it, which was not over the limit, and
    this one. 0 when that sample is unknown or was over the limit itself.
    """
    if before is None or not before <= limit < level:
        return 0.0
    return (level - limit) / (level - before)


def lost_step_periods(difference, period):
    """Whole 4-full-step periods in a travel difference, or None if it does not look like them.

    One to LOST_STEP_MAX_PERIODS of them: a larger difference lands near some
    multiple by chance, and is a trigger away from the stop more often.
    """
    if (period is None or type(difference) not in (int, float) or not math.isfinite(difference)
            or period < LOST_STEP_MIN_PERIOD or abs(difference) < LOST_STEP_MIN_MM):
        return None
    periods = int(round(abs(difference) / period))
    if (not 1 <= periods <= LOST_STEP_MAX_PERIODS
            or abs(abs(difference) - periods * period) > LOST_STEP_GRID * period):
        return None
    return periods


def lost_beyond_push(difference, half, push, speed):
    """Whether a touch ran further than the push after the previous trigger explains.

    A motor pushed against the stop slips once it is 2 full steps behind
    (half: that much travel of the axis) and springs back a whole cycle. A push
    of p mm therefore explains a loss of at most p + half. Even a good trigger
    comes a few ms after contact, hence the margin that grows with the speed.
    Further off than _confirm_home allows a candidate, the previous trigger was
    elsewhere. None when the push, the speed or the geometry is not known.
    """
    if (not all(type(value) in (int, float) and math.isfinite(value)
                for value in (difference, half, push, speed))
            or half <= 0.0 or push < 0.0 or speed <= 0.0):
        return None
    margin = max(LOST_STEP_PUSH_MARGIN, LOST_STEP_PUSH_TIME * speed)
    return (push + half + margin < difference
            <= 2.0 * SECOND_TOUCH_TOLERANCE + min(push, SECOND_TOUCH_TOLERANCE))


def lost_before_trigger(records):
    """The cause to name when every confirmation touch lost more than a push explains, or None.

    One such touch can also be a single early or late trigger. Two or more in a
    row that ran long by about the same distance, each at steady speed, are most
    likely steps lost on every touch.
    """
    if len(records) < 2:
        return None
    lost = [record.get("lost_steps") or {} for record in records]
    if not all(item.get("beyond_push") is True and record.get("steady_before_trigger") is True
               for item, record in zip(lost, records)):
        return None
    differences = [item["difference_mm"] for item in lost]
    low, high = min(differences), max(differences)
    if high - low > LOST_STEP_AGREE_MM + 1e-9:
        return None
    return ("Each touch after the first ran %.2f to %.2f mm further than its back-off, more than the "
            "push after a trigger can explain: steps were probably lost while the motors pushed into "
            "the stop before the trigger. The threshold may be above the first contact: calibrate "
            "the axis again, do not raise the threshold by hand. See 'Steps lost before the trigger' "
            "in the troubleshooting guide" % (low, high))


def axis_values(data, index):
    """Raw samples of one sensor axis of a Beacon batch, without a Python loop."""
    if isinstance(data, tuple):
        return data[index::3]
    if NATIVE_LE:
        return memoryview(data).cast("h")[index::3]
    return [sample[index] for sample in SAMPLE.iter_unpack(data)]


def sample_count(data):
    return len(data) // (3 if isinstance(data, tuple) else 6)


def sample_slice(data, count):
    return data[:count * (3 if isinstance(data, tuple) else 6)]


def flat_values(data):
    """The x, y, z values of a batch as one flat tuple; batch drivers deliver that already."""
    return data if isinstance(data, tuple) else tuple(v for row in SAMPLE.iter_unpack(data) for v in row)


def decode_clips(raw, previous, clips):
    """Beacon sends a clip in either direction as 0x7FFF. As in beacon_klipper,
    a clip takes the sign of the sample before it on the same axis."""
    out = list(raw)
    last = list(previous)
    for i, value in enumerate(out):
        axis = i % len(last)
        if value == CLIPPED:
            value = out[i] = clips[0] if last[axis] >= 0 else clips[1]
        last[axis] = value
    return out


def native_clip_limits(values):
    """Require actual signed endpoints; 0x7FFF itself is never an endpoint."""
    if (not isinstance(values, (tuple, list)) or len(values) != 2
            or any(type(value) is not int for value in values)
            or not 0 < values[0] < CLIPPED or not -32768 <= values[1] < 0):
        raise ValueError("native marker decoding requires configured signed clip endpoints")
    return tuple(values)


def decode_native_values(raw, previous, clips):
    """Bounded Beacon substitutions preserve the prior SENSOR-axis sign.

    A zero seed selects the positive endpoint. Neither inferred sign nor
    substituted amplitude is an observed measurement of a clipped sample.
    """
    if len(raw) % 3 or len(previous) != 3:
        raise ValueError("invalid native decoder row width")
    if not all(math.isfinite(value) for value in tuple(raw) + tuple(previous)):
        raise ValueError("nonfinite native decoder input")
    if CLIPPED not in raw:
        return list(raw)
    return decode_clips(raw, previous, native_clip_limits(clips))


class _SignalQuality:
    """Original code observations, separate from baseline-subtracted decisions."""
    def __init__(self, native, mapping, count_g, full_scale, clips, scope, selected_axis=None):
        self.native, self.mapping = native, tuple(mapping)
        self.count_g, self.full_scale, self.clips = count_g, full_scale, clips
        self.scope = scope
        self.selected_axis = selected_axis
        self.axes = range(3) if selected_axis is None else (selected_axis,)
        self.markers, self.limits = [0, 0, 0], [0, 0, 0]
        self.first = self.last = None
        self.nonfinite = 0

    def observe(self, values, identity=None):
        if self.selected_axis is not None and isinstance(values, (int, float)):
            self.observe_axis(self.selected_axis, values, identity)
            return
        for axis in self.axes:
            self.observe_axis(axis, values[self.mapping[axis][0]], identity)

    def observe_axis(self, axis, value, identity=None):
        if not math.isfinite(value):
            self.nonfinite += 1
        elif self.native and value == CLIPPED:
            self.markers[axis] += 1
            self.first = self.first or identity
            self.last = identity
        elif ((self.native and self.clips is not None and value in self.clips)
              or self.full_scale is not None and abs(value * self.count_g) >= self.full_scale):
            self.limits[axis] += 1

    def summary(self):
        count, limited = sum(self.markers), bool(sum(self.markers) or sum(self.limits))
        markers = {"xyz"[axis]: self.markers[axis] for axis in self.axes}
        limits = {"xyz"[axis]: self.limits[axis] for axis in self.axes}
        decoding = None
        if count:
            decoding = {"policy": NATIVE_CLIP_POLICY, "marker_axis_values": count,
                        "marker_axis_values_xyz": dict(markers),
                        "clip_values": list(self.clips), "count_g": self.count_g,
                        "sign_inferred": True, "true_amplitude_unknown": True,
                        "zero_seed_selects": "positive", "scope": self.scope,
                        "first_sample": None if self.first is None else list(self.first),
                        "last_sample": None if self.last is None else list(self.last)}
        selection = {} if self.selected_axis is None else {"selected_sensor_axis": "xyz"[self.selected_axis]}
        return {**selection, "amplitude_limited": limited, "excess_amplitude_unknown": limited,
                "peak_semantics": "bounded_native_endpoint_estimate" if count else "reported_sensor_derived",
                "signal_scope": self.scope, "native_clip_decode": decoding,
                "clipped_axis_values": count,
                "clipped_axis_counts": markers,
                "range_limit_axis_values": sum(self.limits),
                "range_limit_axis_counts": limits}


def describe(r):
    """One line per homing pass, for the status command and klippy.log."""
    uncertainty = (" (bounded endpoint estimate; true sign/peak unknown)"
                   if (r.get("native_clip_decode") or {}).get("marker_axis_values") else
                   " (range reached; true peak may be higher)" if r.get("amplitude_limited") else "")
    post = r.get("post_trigger_mm")
    request = r.get("stop_request_after_onset_ms")
    lost = r.get("lost_steps") or {}
    return ("%s pass %d: %s, onset %s g, peak %s g%s, noise +%.1f/-%.1f g, travel %s mm%s%s%s%s%s%s%s%s%s%s%s"
            % (r["axis"].upper(), r["pass"], r["result"], r["onset_g"], r["impact_peak_g"],
               uncertainty,
               r["noise_pos_g"], r["noise_neg_g"], r.get("travel_mm"),
               ", cruise threshold %s g" % r["cruise_threshold_g"] if r.get("cruise_threshold_active") else "",
               "" if r.get("cruise_peak_g") is None else ", cruise peak %s g" % r["cruise_peak_g"],
               "" if post is None else ", post-trigger %.3f mm" % post,
               "" if request is None else ", stop request %.1f ms after onset" % request,
               ", fast stop" if (r.get("fast_stop") or {}).get("requested") else "",
               ", MCU stop" if (r.get("mcu_trigger") or {}).get("first") == "mcu" else "",
               "" if (r.get("push_limit") or {}).get("min_headroom_ms") is None else
               ", push limit headroom %.1f ms" % r["push_limit"]["min_headroom_ms"],
               "" if not lost.get("periods") else
               ", %d x 4 full steps off its start position" % lost["periods"],
               "" if lost.get("beyond_push") is not True else
               ", %.2f mm further than its start position said, more than the push before explains"
               % lost["difference_mm"],
               ", origin kept" if r.get("kept_origin") else "",
               ", stop confirmed by a second touch" if r.get("stop_confirmed") else ""))


def describe_reference(status):
    """Bounded, machine-axis diagnostic; raw sensor samples are not included."""
    def components(values):
        return "/".join("%.3f" % value for value in values.values())
    label = status["axis"].upper() if status.get("selected_sensor_axis") is not None else "XYZ"
    def age(value):
        return "unknown" if value is None else "%.2f" % value
    require_quiet = status.get("quiet_range_enforced", True)
    limit = ("limit %.3f g" % status["quiet_limit_g"] if require_quiet else
             "quiet range not required for calibration")
    age_policy = ("past-age limit disabled" if status["max_sample_age_ms"] is None else
                  "max %.2f ms" % status["max_sample_age_ms"])
    result = ("baseline %s: %s (%s); best %s %d/%d samples, %.2f/%.2f ms,"
            " p-p %s %s g (%s); observed p-p %s %s g;"
            " accepted %d, pre-cutoff %d, resets %d; sample age %s ms"
            " (%s), batch oldest/newest %s/%s ms"
            % (status["axis"].upper(), status["result"].replace("_", " "), status["phase"].replace("_", " "),
               "quiet" if require_quiet else "reference",
               status["best_quiet_samples"], status["required_samples"],
               status["best_quiet_span_ms"], status["required_span_ms"],
               label, components(status["best_quiet_peak_to_peak_g"]), limit,
               label, components(status["observed_peak_to_peak_g"]), status["accepted_samples"],
               status["pre_cutoff_samples"], status["quiet_resets"],
               age(status["sample_age_ms"]), age_policy,
               age(status["oldest_batch_age_ms"]), age(status["newest_batch_age_ms"])))
    if status["motion_proof_noise_bound_g"] is not None:
        result += "; motion-proof noise bound XYZ %s g" % components(status["motion_proof_noise_bound_g"])
    if status.get("impact_threshold_g") is not None:
        result += "; trial impact threshold %.6g g" % status["impact_threshold_g"]
    return result


def describe_motion_proof(proof):
    """Short generic proof summary for a stopped move and STATUS."""
    def value(name):
        item = proof.get(name)
        return "unknown" if item is None else "%.3f" % item
    noise = proof.get("noise_bound_xyz_g")
    noise = "none" if noise is None else "/".join(
        "unknown" if item is None else "%.4f" % item for item in noise)
    return ("motion proof %s (%s, %s); raw/lower/upper %s/%s/%s mm/s,"
            " peak %s mm/s; command %s mm/s eligible %s;"
            " sample/request/deadline %s/%s/%s ms after arm; noise XYZ %s g"
            % (proof["result"], proof["backend"], proof["method"],
               value("raw_speed_mm_s"), value("lower_speed_mm_s"), value("upper_speed_mm_s"),
               value("full_arm_peak_mm_s"), value("commanded_speed_mm_s"), proof["command_eligible"],
               value("evaluated_sample_after_arm_ms"), value("request_after_arm_ms"),
               value("deadline_after_arm_ms"), noise))


def _back_off_speed(info, workflows):
    speed = getattr(info, "retract_speed", None) or info.speed
    return min(speed, info.speed) if getattr(workflows, "gentle_homing", False) else speed


def homing_warnings(name, info):
    """Rail settings known to weaken detection. Advice only, never an error."""
    warnings = []
    retract = info.retract_dist
    rehome = getattr(info, "min_home_dist", 0.0) or 0.0
    speeds = [info.speed] + ([info.second_homing_speed] if retract or rehome else [])
    if min(speeds) < MIN_SPEED:
        warnings.append(
            "beacon_accel_homing: %s homes at %.0f mm/s. Impacts below about %.0f mm/s"
            " can be too soft to detect, and the travel stop then ends homing with an error."
            % (name, min(speeds), MIN_SPEED))
    if (retract or rehome) and info.second_homing_speed < 0.6 * info.speed:
        warnings.append(
            "beacon_accel_homing: %s second_homing_speed is much lower than homing_speed."
            " A slow second touch can be too soft to detect. Use the same speed for both."
            % (name,))
    return warnings


def threshold_ramp_warning(axis, threshold, accel):
    """Manual threshold the homing acceleration alone can reach. Advice only."""
    ramp = accel / MM_PER_S2_PER_G
    limit = round(2.0 * ramp, 1)
    if not threshold < limit:
        return None
    return ("accel_homing: %s threshold %.3g g is below %.1f g, twice the %.2f g that the"
            " homing acceleration of %.0f mm/s^2 produces on its own. The start of a homing"
            " move can trigger it and leave the origin at the start position. Raise the"
            " threshold or calibrate the axis." % (axis.upper(), threshold, limit, ramp, accel))


class Attempt:
    """State of one armed homing move. The trigger path runs in the Beacon serial thread."""

    def __init__(self, endstop, pass_no, arm_time, arm_clock, deadline, deadline_clock,
                 index, map_sign, direction, limit_raw, count_g):
        self.endstop = endstop
        self.axis = endstop.axis
        self.pass_no = pass_no
        self.arm_time = arm_time
        self.arm_clock = arm_clock
        self.deadline = deadline
        self.deadline_clock = deadline_clock
        self.index = index
        self.map_sign = map_sign
        self.direction = direction
        self.limit_raw = self.configured_limit_raw = limit_raw
        self.cruise_limit_raw = self.cruise_clock = None
        self.cruise_active = self.cruise_measuring = False
        self.cruise_queue = collections.deque()  # (batch end clock, batch peak) not yet counted
        self.cruise_peak = None    # largest detector reading of steady travel, raw units
        self.count_g = count_g
        self.baseline = None
        self.done = False
        self.reason = None  # "impact", "travel", "no_data", "no_baseline"
        self.last_data = 0.0
        self.last_samples = [0, 0, 0]  # previous sample per sensor axis, clips decoded
        self.noise_pos = self.noise_neg = 0.0
        self.noise_checked = 0.0   # highest reading compared with the threshold
        self.pending_noise = (0.0, 0.0, 0.0)
        self.bases = None           # resting reading of all three sensor axes
        self.sums = [0.0, 0.0, 0.0]  # integrated readings since the pass started
        self.vector_mode = False   # fresh-reference policy; no acceleration motion proof
        self.axis_mapping = None   # frozen configured-stream -> machine-axis mapping
        self.quality_axis = None   # configured-stream channel monitored during gentle homing
        self.capture_axes_map = None  # raw sensor -> configured-stream coordinates
        self.capture_sensor_context = None  # source identity frozen before arming
        self.driver_axes_map = None  # batch driver must not change its delivered frame
        self.experimental = None  # runtime-only immutable snapshot for this home
        self.experimental_weights = None
        self.experimental_pending_time = self.experimental_evidence_sample = None
        self.experimental_evidence_time = self.experimental_route = None
        self.experimental_decision_time = None
        self.mapped_compare_max_age_s = None
        self.experimental_age_oldest = self.experimental_age_newest = None
        self.experimental_observe = False
        self.experimental_envelope = {"eligible_batches": 0, "max_oldest_eligible_age_s": None,
                                      "max_newest_eligible_age_s": None, "future_sample_seen": False,
                                      "first_eligible_sample": None, "first_eligible_after_arm_s": None}
        self.notch = None
        self.filter_first_sample = None
        self.filter_last_time = self.filter_tail_error = None
        self.filter_last_clock = None
        self.filter_last_interval = self.filter_last_packet = None
        self.first_armed_sample = None
        self.reference_sampling = None
        self.signal_quality = None
        self.signal_packet = None
        self.reference_signal_quality = None
        self.vector_unchanged_since = None
        self.proof_noise = None    # measured uncertainty for calibration/expanded references
        self.proof_state = None    # atomic (sums, sample count, dt, end clock) for that proof
        self.proof_speed_peak = 0.0  # conservative lower bound, before the startup deadline
        self.proof_speed_peak_time = None
        self.proof_deadline = None  # configured-sensor deadline; no native step-history policy
        self.motion_deadline = None  # expanded native references must prove motion or pressed
        self.proof_history = []     # bounded coherent (time, sample count, XYZ prefix sums)
        self.proof_prefix = (0.0, 0.0, 0.0)
        self.proof_history_count = 0
        self.proof_overflow = False
        self.proof_step_positions = None
        self.proof_step_error = None
        self.proof_step_epoch = None
        self.proof_interval_peak = 0.0
        self.proof_interval = None
        self.proof_scan_end = self.proof_scan_start = 0
        self.proof_scan_event = None
        self.proof_scan_comparisons = 0
        self.proof_lower = self.proof_upper = self.proof_commanded = None
        self.proof_raw = None
        self.proof_command_eligible = False
        self.proof_measured_at = None
        self.proof_first_sample_time = self.proof_sample_time = None
        self.proof_method = None
        self.request_time = None
        self.stop_sent = False      # the stop command of this move has left the host
        self.raw_stop = None        # accel_homing_stop state when the fast stop may act
        self.raw_stop_skipped = None
        self.mcu_trigger = None     # accel_homing_stop state when the accelerometer MCU may stop it
        self.mcu_trigger_skipped = None
        self.lease = None           # accel_homing_stop stop timer when max_push bounds this move
        self.lease_duration = self.lease_clock = None
        self.sample_dt = 0.0
        self.first_clock = self.last_end_clock = None
        self.auto_direction = 0     # impact direction found from the travel
        self.moving = False         # toolhead seen moving with the steps
        self.motion_seen = False    # relative motion proof, including slow homes
        self.effective_speed = self.effective_accel = None
        self.varied = False         # readings changed at least once (sensor not frozen)
        self.gap = False            # samples were missing, so the speed is not known
        self.pressed_checks = 0
        self.checked_clock = None
        self.steppers = []
        self.halt_delta = None      # axis movement from start to halt, signed
        self.onset_batch = None
        self.onset_sample = None    # original captured packet and selected sample
        self.onset_raw = 0.0
        self.onset_fraction = 0.0   # sample periods before that sample at which the limit was crossed
        self.last_level2 = None     # squared detector reading of the newest quiet sample
        self.impact_peak = 0.0
        self.impact_until = None
        self.record = None
        self.start_position = self.expected_travel = None
        self.believed_distance = None  # to the stop, from the real position before homing


class BeaconAccelEndstop:
    """Endstop object returned for endstop_pin: beacon_accel:x or beacon_accel:y."""

    def __init__(self, owner, axis):
        self._owner = owner
        self.axis = axis
        self._mcu = None
        self._dispatch = None
        self._triggers = []

    # Endstop interface used by the homing code
    def get_mcu(self):
        return self._mcu

    def add_stepper(self, stepper):
        # The trigger sync lives on the stepper MCU, taken from the first stepper.
        if self._dispatch is None:
            self._mcu = stepper.get_mcu()
            # With mcu_trigger it lives on the accelerometer's MCU, which then
            # triggers it itself; the stepper MCUs get their own trsync below.
            trigger = getattr(self._owner, "mcu_trigger", None)
            self._dispatch = mcu.TriggerDispatch(
                self._mcu if trigger is None else trigger.dispatch_mcu(self._mcu))
        self._dispatch.add_stepper(stepper)

    def get_steppers(self):
        return self._dispatch.get_steppers() if self._dispatch is not None else []

    def setup_trigger(self, command_for):
        # One trsync per stepper MCU, each triggered on a dedicated command queue
        # of its MCU, so the stop never waits behind queued trsync or stepper
        # traffic (measured 20-74 ms delays on the shared queue).
        if self._dispatch is None:
            return
        trsyncs = getattr(self._dispatch, "_trsyncs", None)
        if trsyncs:
            self._triggers = [(command_for(t.get_mcu()), t.get_oid()) for t in trsyncs]
        else:
            self._triggers = [(command_for(self._mcu), self._dispatch.get_oid())]

    def home_start(self, print_time, sample_time, sample_count, rest_time, triggered=True):
        attempt = self._owner.prepare(self, print_time)
        push_limit = getattr(self._owner, "push_limit", None)
        completion = (self._dispatch.start(print_time) if push_limit is None
                      else push_limit.start(self, attempt, print_time))
        self._owner.arm(attempt)
        trigger = getattr(self._owner, "mcu_trigger", None)
        if trigger is not None:
            trigger.arm(self, attempt, mcu.MCU_trsync.REASON_ENDSTOP_HIT)
        return completion

    def home_wait(self, home_end_time):
        try:
            self._dispatch.wait_end(home_end_time)
            # A fast stop only asked the steppers to stop. The batch detector
            # must still reach that sample before the move is disarmed.
            await_early_stop = getattr(self._owner, "await_early_stop", None)
            if await_early_stop is not None:
                await_early_stop()
        finally:
            attempt = self._owner.disarm()
        result = self._dispatch.stop()
        # The dispatcher is already stopped. Native homing may rewrite the
        # toolhead position (and trim its trapq history) as soon as we return.
        observer = getattr(self._owner, "contact_timing_observer", None)
        if observer is not None and attempt is not None:
            try:
                observer(attempt, home_end_time)
            except Exception:
                logging.exception("accel_homing: could not retain contact planner timing")
        if attempt is not None:
            workflows = getattr(self._owner, "workflows", None)
            if workflows is not None and getattr(workflows, "gentle_homing", False):
                workflows.observe_saved_gentle_seek(attempt, home_end_time)
        trigger_time = self._owner.finish(self, attempt, result)
        if (not trigger_time and observer is not None and attempt is not None
                and getattr(attempt, "reason", None) is None):
            session = getattr(workflows, "session", None) or {}
            controller = session.get("auto_notch_controller")
            if controller is not None and session.get("gentle_frozen_candidate"):
                try:
                    controller.collect_missed_contact_tail(attempt, home_end_time)
                except Exception:
                    logging.exception("accel_homing: could not retain missed-contact tail")
        return trigger_time

    def query_endstop(self, print_time):
        return 0

    def trigger(self, reason):
        for command, oid in self._triggers:
            command.send([oid, reason])


class BeaconAccelHoming:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.name = config.get_name()
        if not callable(getattr(mcu, "TriggerDispatch", None)):
            raise config.error("accel_homing: this fork/version has no MCU TriggerDispatch;"
                               " update to a compatible Klipper or Kalico version")
        other = "accel_homing" if self.name == "beacon_accel_homing" else "beacon_accel_homing"
        if config.has_section(other):
            raise config.error("Use only one [accel_homing] or [beacon_accel_homing] section")
        self.sensor_name = select_sensor(config)
        self.is_beacon = self.sensor_name.split()[0] == "beacon"
        self.beacon_name = self.sensor_name
        if config.get("mcu", None) is not None:
            config.deprecate("mcu")  # the stepper MCU now comes from the steppers
        threshold = config.getfloat("threshold", 8.0)
        self.threshold_g = {a: config.getfloat("%s_threshold" % a, threshold) for a in AXES}
        validate_threshold(threshold, "threshold", config.error)
        for axis, value in self.threshold_g.items():
            validate_threshold(value, axis + "_threshold", config.error)
        self.impact_sign = {a: config.getint("%s_impact_sign" % a, 0, minval=-1, maxval=1)
                            for a in AXES}
        shared_cruise = config.getfloat("cruise_threshold", 0.0, minval=0.0)
        self.cruise_threshold_g = {a: config.getfloat("%s_cruise_threshold" % a, shared_cruise,
                                                      minval=0.0) for a in AXES}
        for axis, value in self.cruise_threshold_g.items():
            if value:
                validate_threshold(value, axis + "_cruise_threshold", config.error)
        # An explicit value, 0 included, replaces a cruise threshold saved by calibration.
        self.cruise_threshold_set = {a for a in AXES if config.get("cruise_threshold", None) is not None
                                     or config.get("%s_cruise_threshold" % a, None) is not None}
        self.homing_accel = config.getfloat("homing_accel", 5000.0, minval=0.0)
        shared_back_off = config.getfloat("back_off_dist", 5.0, minval=0.0)
        self.back_off_dist = {a: config.getfloat("%s_back_off_dist" % a, shared_back_off,
                                                 minval=0.0) for a in AXES}
        shared_min_home = config.getfloat("min_home_dist", 0.0, minval=0.0)
        self.min_home_dist = {a: config.getfloat("%s_min_home_dist" % a, shared_min_home,
                                                 minval=0.0) for a in AXES}
        # One trigger is not proof of the stop: a single sample over the limit
        # also stops the move mid-travel. A home counts once a second touch from
        # this far away triggers at the same place.
        shared_confirm = config.getfloat("confirm_dist", 10.0, minval=0.0)
        self.confirm_dist = {a: config.getfloat("%s_confirm_dist" % a, shared_confirm,
                                                minval=0.0) for a in AXES}
        # Take the trigger position where the reading crossed the threshold
        # between two samples, instead of at the first sample over it.
        self.trigger_interpolation = _stop.flag(config, "trigger_interpolation", True)
        # Let patched accelerometer firmware stop the move itself; off unless set.
        self.mcu_trigger_enabled = _stop.flag(config, "mcu_trigger", False)
        # Or the chip's own interrupt output, on boards that connect it; off unless set.
        self.interrupt_pin = _stop.interrupt_option(config)
        if self.interrupt_pin is not None and self.mcu_trigger_enabled:
            raise config.error("accel_homing: set mcu_trigger or interrupt_pin, not both")
        # Largest commanded travel in mm without fresh accelerometer data; 0 is off.
        shared_push = config.getfloat("max_push", 0.0, minval=0.0)
        self.max_push = {a: config.getfloat("%s_max_push" % a, shared_push, minval=0.0)
                         for a in AXES}
        for name, value in [("max_push", shared_push)] + [
                (a + "_max_push", v) for a, v in self.max_push.items()]:
            if not math.isfinite(value) or (value and not _stop.MIN_PUSH <= value <= _stop.MAX_PUSH):
                raise config.error("accel_homing: %s must be 0 (off) or between %.12g and %.12g mm"
                                   % (name, _stop.MIN_PUSH, _stop.MAX_PUSH))
        self.baseline_batches = config.getint("baseline_batches", 25, minval=10, maxval=200)
        self.baseline_time = config.getfloat("baseline_time", 0.1, minval=0.05, maxval=1.0)
        self.baseline_noise_floor = config.getfloat("baseline_noise_floor", 0.7,
                                                    minval=0.0, maxval=0.7)
        self.enable_settle_time = config.getfloat("enable_settle_time", ENABLE_SETTLE,
                                                  minval=0.0, maxval=2.0)
        self.stream_timeout = config.getfloat("stream_timeout", 0.05, minval=0.01, maxval=0.5)
        self.travel_margin = config.getfloat("travel_margin", 1.1, minval=1.0, maxval=2.0)
        self.watchdog_margin = config.getfloat("watchdog_margin", 0.15, minval=0.0, maxval=2.0)
        scalar_options = {"homing_accel": self.homing_accel,
                          "back_off_dist": shared_back_off, "baseline_time": self.baseline_time,
                          "baseline_noise_floor": self.baseline_noise_floor,
                          "enable_settle_time": self.enable_settle_time,
                          "stream_timeout": self.stream_timeout, "travel_margin": self.travel_margin,
                          "watchdog_margin": self.watchdog_margin}
        for axis, value in self.back_off_dist.items():
            scalar_options["%s_back_off_dist" % axis] = value
        scalar_options["min_home_dist"] = shared_min_home
        for axis, value in self.min_home_dist.items():
            scalar_options["%s_min_home_dist" % axis] = value
        scalar_options["confirm_dist"] = shared_confirm
        for axis, value in self.confirm_dist.items():
            scalar_options["%s_confirm_dist" % axis] = value
        for option, value in scalar_options.items():
            if not math.isfinite(value):
                raise config.error("accel_homing: %s must be finite" % option)
        # Load the sensor first so its MCU is configured before our connect handler.
        self.sensor = self.printer.load_object(config, self.sensor_name)
        # This wrapper represents the merged loaded section, including includes.
        # Driver runtime maps cannot distinguish an explicit identity from defaults.
        self.sensor_config = config.getsection(self.sensor_name)
        self.backend = None if self.is_beacon else ConfiguredAccelBackend(self, config, self.sensor)
        self.mcu_trigger = (_stop.McuTrigger(self, self.mcu_trigger_enabled)
                            if self.interrupt_pin is None
                            else _stop.InterruptTrigger(self, *self.interrupt_pin))
        option = self.mcu_trigger.OPTION
        problem = ("%s needs a configured accelerometer, not Beacon" % option if self.is_beacon
                   and self.mcu_trigger.off is None else
                   self.mcu_trigger.setup(self.sensor, self.sensor_name))
        if problem:
            raise config.error("accel_homing: %s. Remove %s" % (problem, option))
        frequency = config.getfloat("notch_frequency", 0.0)
        q = config.getfloat("notch_q", 10.0)
        try:
            profile(frequency, q)  # Validate shared values even if both axes override them.
            self.notch_profiles = {
                axis: profile(config.getfloat(axis + "_notch_frequency", frequency),
                              config.getfloat(axis + "_notch_q", q)) for axis in AXES}
            if self.backend is not None and self.backend.rate is not None:
                for settings in self.notch_profiles.values():
                    if settings != DISABLED:
                        coefficients(settings, self.backend.rate)
        except ValueError as exc:
            raise config.error("accel_homing: %s" % exc)
        if self.backend is not None and config.get("threshold", None) is None:
            default_threshold = min(8.0, self.backend.full_scale * 0.5)
            for axis in AXES:
                if config.get(axis + "_threshold", None) is None:
                    self.threshold_g[axis] = default_threshold

        self.lock = threading.Lock()
        self.sensor_fault_lock = threading.Lock()
        self.endstops = {}
        self.trigger_cmds = {}
        self.trigger_queues = {}
        self.push_limit = _stop.PushLimit(self, self.max_push)
        self.beacon = self.helper = self.toolhead = self.main_mcu = None
        self.impact_window = self.cruise_exclusion = 0
        self.beacon_freq = 1.0
        self.saved_handler = None
        self.sensor_clock = self.clock_to_time = None
        self.sensor_fault = None
        self.sample_timing_fault = None
        # Set only by the opt-in troubleshooting workflow. Callbacks retain
        # bounded observations in memory; export stays outside the move.
        self.troubleshoot = None
        self.experimental_profile = None  # only ACCEL_HOMING_EXPERIMENT sets this
        self.scale = self.session_scale = None
        self.clip_values = (CLIPPED, -CLIPPED - 1)
        self.native_decode_previous = (0, 0, 0)
        self.native_stream_clip_values = None
        self.native_stream_generation = 0
        self.stream_alone = False
        self.full_scale_g = None
        self.recent = collections.deque(maxlen=self.baseline_batches)
        self.attempt = self.tail = self.pending_move = None
        self.homing_active = self.stream_on = False
        self.preparing = False
        self.preparation = None
        self.baseline_status = None
        self.session_axes = {}
        self.rails_by_axis = {}
        self.passes = 0
        self.saved_accel = None
        self.last_batch = None
        self.last_activity = 0.0
        self.homed_before = self.last_pass = self.first_pass = None
        self.start_homed = self.start_believed_distance = self.start_previous_push = None
        self.last = {}
        self.history = collections.deque(maxlen=20)
        self.capture_batches = None
        self.capture_decode_contexts = None
        self.capture_decode_previous = (0, 0, 0)
        self.capture_samples = self.capture_dropped = 0
        self.capture_limit = 200000
        self.capture_baseline = None
        self.capture_projection = None
        self.capture_attempt = None
        self.capture_attempts = 0
        self.beta_capture = self.beta_motion_capture = None
        self.beta_last_diagnostics = {}
        self.kinematics_home = None
        self.kinematics_home_owner = None
        self.ordinary_home = None
        self.cruise_suspended = set()  # axes whose cruise threshold proved too low, until restart
        self.confirm_extra = {}  # mm added to the confirmation back-off of an axis, until restart
        self.operation_generation = 0
        self.noise_session = self.noise_window = None
        self.owned_sensor_clients = collections.deque(maxlen=8)
        self.watchdog = self.reactor.register_timer(self._watchdog)
        self.idle_timer = self.reactor.register_timer(self._idle_check)
        self.stall_guard = _stop.StallGuard(self.reactor, _stop.flag(config, "stall_guard", True))

        self.printer.lookup_object("pins").register_chip("beacon_accel", self)
        self.printer.lookup_object("pins").register_chip("accel_homing", self)
        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.printer.register_event_handler("homing:home_rails_begin", self._handle_rails_begin)
        self.printer.register_event_handler("homing:home_rails_end", self._handle_rails_end)
        self.printer.register_event_handler("homing:homing_move_begin", self._handle_move_begin)
        self.printer.register_event_handler("homing:homing_move_end", self._handle_move_end)
        self.printer.register_event_handler("stepper_enable:motor_off", self._end_session)
        self.printer.register_event_handler("klippy:shutdown", self._end_session)
        for event in ("stepper_enable:motor_off", "klippy:shutdown", "klippy:disconnect"):
            self.printer.register_event_handler(event, self._cancel_pending_operations)
        self.printer.register_event_handler("klippy:disconnect", self.stall_guard.exit)
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("BEACON_ACCEL_HOMING_STATUS", self.cmd_STATUS,
                               desc="Report the last Beacon accelerometer homing results")
        gcode.register_command("SET_BEACON_ACCEL_HOMING", self.cmd_SET,
                               desc="Change the threshold or impact sign until restart")
        gcode.register_command("SET_ACCEL_HOMING", self.cmd_SET,
                               desc="Change independent X/Y thresholds until restart")
        if __package__:
            from .accel_homing_workflows import AccelHomingWorkflows
        else:
            from accel_homing_workflows import AccelHomingWorkflows
        self.workflows = AccelHomingWorkflows(self, config)

    # Pin chip
    def setup_pin(self, pin_type, pin_params):
        if pin_type != "endstop" or pin_params["pin"] not in AXES:
            raise self.printer.config_error("beacon_accel pins are 'x' and 'y' endstops only")
        if pin_params["invert"] or pin_params["pullup"]:
            raise self.printer.config_error("beacon_accel endstops cannot be inverted or pulled up")
        axis = pin_params["pin"]
        if axis in self.endstops:
            raise self.printer.config_error("beacon_accel:%s is used twice" % axis)
        self.endstops[axis] = BeaconAccelEndstop(self, axis)
        return self.endstops[axis]

    # Startup checks: problems show at restart, not in the middle of a home
    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")
        self.main_mcu = self.printer.lookup_object("mcu")
        if self.is_beacon:
            self._attach_beacon()
            self.sensor_clock = self.beacon._mcu
            self.clock_to_time = self.beacon._clock32_to_time
        else:
            self.helper = self.backend.helper
            self.scale = {"name": "normalized_g", "id": None, "scale": 1.0}
            self.sensor_clock = self.backend
            self.clock_to_time = self.backend.clock_to_time
        self.impact_window = int(self.sensor_clock.seconds_to_clock(IMPACT_WINDOW))
        self.cruise_exclusion = int(self.sensor_clock.seconds_to_clock(CRUISE_PEAK_EXCLUSION))
        self.beacon_freq = float(self.sensor_clock.seconds_to_clock(1.0))
        full_scale = self._full_scale_g(self.scale)
        for axis, value in self.threshold_g.items():
            validate_threshold(value, axis + "_threshold", self.printer.config_error, full_scale)
        for endstop in self.endstops.values():
            endstop.setup_trigger(self._trigger_command)
        missing = self.mcu_trigger.connect(self._stop_queue)
        if missing:
            raise self.printer.config_error("accel_homing: " + self.mcu_trigger.MISSING % missing)
        missing = self.push_limit.connect(self.endstops, self._stop_queue)
        if missing:
            raise self.printer.config_error(
                "accel_homing: max_push cannot be used here: %s. Remove max_push (and"
                " x_max_push, y_max_push) to home without that limit" % missing)
        if self.homing_accel and not any(hasattr(self.toolhead, n) for n in (
                "set_max_velocities", "set_accel", "_calc_junction_deviation")):
            raise self.printer.config_error(
                "beacon_accel_homing: this Klipper version cannot change the homing"
                " acceleration. Update it or set homing_accel: 0")
        configfile = self.printer.lookup_object("configfile")
        for rail in getattr(self.toolhead.get_kinematics(), "rails", []):
            axes = [axis for axis, es in self.endstops.items()
                    if any(es is candidate for candidate, _name in rail.get_endstops())]
            if axes:
                for axis in axes:
                    self.rails_by_axis[axis] = rail
                if self.backend is not None:
                    self.backend.validate_rail(rail.get_homing_info(), self.printer.config_error)
                for msg in homing_warnings(rail.get_name(), rail.get_homing_info()):
                    configfile.runtime_warning(msg)
        for axis in sorted(self.workflows.manual_axes):
            msg = threshold_ramp_warning(axis, self.threshold_g[axis], self._ramp_accel())
            if msg:
                configfile.runtime_warning(msg)
        kin = self.toolhead.get_kinematics()
        home = getattr(kin, "home", None)
        if (getattr(home, "__self__", None) is self
                and getattr(home, "__func__", None) is BeaconAccelHoming._home_with_retract):
            return  # A repeated connect must not stack the synchronous hook.
        if callable(home):
            self.kinematics_home_owner, self.kinematics_home = kin, home
            kin.home = self._home_with_retract

    def _cancel_pending_operations(self, *args):
        self.operation_generation += 1
        if self.ordinary_home is not None:
            self.ordinary_home["valid"] = False
        if self.noise_session is not None:
            self.stop_noise_measurement()
        if self.beta_capture is not None:
            self.beta_capture["cancelled"] = True
            self._stop_stream()

    def _home_with_retract(self, homing):
        """Retract synchronously after kinematics finishes final coordinate fixes.

        home_rails_end precedes Klipper/Kalico's adjust_pos correction. Moving
        from that event changes the correction itself. Public G28 handlers and
        safe_z_home/override chains remain untouched by this kinematics hook.
        """
        if self.ordinary_home is not None:
            self.ordinary_home["valid"] = False
            return self.kinematics_home(homing)
        suppressed = (self.workflows.session is not None or self.workflows.in_home
                      or self.noise_session is not None)
        context = {"homing": homing, "rails": {}, "homed": {}, "valid": not suppressed}
        self.ordinary_home = context
        restore = None
        try:
            if context["valid"]:
                restore = self._verify_after_each_rail(homing, context)
            workflows = self.workflows
            if workflows.in_home and workflows.session:
                result = workflows.centered_gentle_home(homing)
            else:
                result = self.kinematics_home(homing)
            if context["valid"]:
                self._rehome_short_axes(context)
                self._retract_completed_home(context)
            return result
        finally:
            if restore is not None:
                restore()
            context["valid"] = False
            self.ordinary_home = None

    def _verify_after_each_rail(self, homing, context):
        """Verify each plugin axis as soon as its own home_rails call returns.

        Stock kinematics home X, Y and Z in one call. Verifying only after that
        call would let Y, and a probe-homed Z, start from an X that is not yet
        confirmed. home_rails has applied its final coordinate fixes when it
        returns, so moving here is as safe as after kinematics.home. Returns
        the function that removes the hook, or None if it could not be set.
        """
        original = getattr(homing, "home_rails", None)
        if not callable(original):
            return None
        own = "home_rails" in getattr(homing, "__dict__", {})

        def home_rails(*args, **kwargs):
            result = original(*args, **kwargs)
            if context["valid"] and self.ordinary_home is context:
                self._rehome_short_axes(context)
            return result

        try:
            homing.home_rails = home_rails
        except Exception:
            return None  # verified after kinematics.home instead

        def restore():
            try:
                if own:
                    homing.home_rails = original
                else:
                    del homing.home_rails
            except Exception:
                pass
        return restore

    def _retract_completed_home(self, context):
        if (not context["rails"]
                or (hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown())):
            return
        position = self.toolhead.get_position()
        coord, speeds = [None, None, None], []
        for axis, (rail, record) in context["rails"].items():
            if self.last.get(axis) is not record or self._homed(axis) is not True:
                continue
            distance = context.get("distance", self.back_off_dist[axis])
            if not distance:
                continue
            if not math.isfinite(distance) or distance < 0.0:
                raise self.printer.command_error("accel_homing: invalid final back-off distance")
            info = rail.get_homing_info()
            low, high = rail.get_range()
            speed = _back_off_speed(info, self.workflows)
            current = position[AXES[axis]]
            if (not all(math.isfinite(value) for value in
                        (low, high, info.position_endstop, speed, current))
                    or low >= high or speed <= 0.0):
                raise self.printer.command_error("accel_homing: invalid final back-off geometry/speed")
            away = -1.0 if info.positive_dir else 1.0
            target = info.position_endstop + away * distance
            self._check_back_off_range(axis, target, low, high)
            target_free = (target - info.position_endstop) * away
            free = (current - info.position_endstop) * away
            # Kalico may already have retracted. Never move back toward a stop
            # or add another configured distance to an existing final retract.
            if target_free <= 0.0 or free >= target_free - 0.000001:
                continue
            coord[AXES[axis]] = target
            speeds.append(speed)
        workflow_session = context.get("workflow_session")
        if (speeds and context["valid"] and (workflow_session is None
                                            or self.workflows.session is workflow_session)):
            generation = self.operation_generation
            def current():
                return (context["valid"] and self.operation_generation == generation
                        and (workflow_session is None or self.workflows.session is workflow_session)
                        and not (hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown())
                        and all(self.last.get(axis) is record and self._homed(axis) is True
                                for axis, (_rail, record) in context["rails"].items()))
            try:
                self._limit_accel()
                # Velocity setters can flush/yield. A motor-off or cancellation
                # during the cap change must not authorize a later move.
                if not current():
                    raise self.printer.command_error("accel_homing: final back-off was interrupted")
                self.toolhead.manual_move(coord, min(speeds))
                self.toolhead.wait_moves()
                if not current():
                    raise self.printer.command_error("accel_homing: final back-off was interrupted")
            finally:
                self._restore_accel()

    def _rehome_short_axes(self, context):
        """Verify the plugin axes this G28 has homed so far.

        With confirm_dist every home is confirmed by a second touch, see
        _confirm_home. Without it only min_home_dist applies: an axis whose
        G28 travel was shorter backs off that distance and homes again.
        """
        if context.get("verifying") or (hasattr(self.printer, "is_shutdown")
                                        and self.printer.is_shutdown()):
            return
        generation = self.operation_generation

        def current():
            return (context["valid"] and self.operation_generation == generation
                    and not (hasattr(self.printer, "is_shutdown")
                             and self.printer.is_shutdown()))

        def interrupted():
            return self.printer.command_error("accel_homing: re-home was interrupted")

        # Every plugin-axis home counts, also one that was not accepted for the
        # final back-off: an unconfirmed short home must never be kept.
        verified = context.setdefault("verified", {})
        for axis, (rail, record) in list(context.get("homed", {}).items()):
            if verified.get(axis) is record:
                continue
            minimum = self.min_home_dist[axis]
            confirm = self._confirm_distance(axis, rail)
            if confirm and rail.get_homing_info().retract_dist and (record.get("pass") or 1) >= 2:
                # Klipper touched twice itself, and _handle_move_end held that
                # second touch to its retract distance.
                confirm = 0.0
            if not minimum and not confirm:
                continue
            if not callable(getattr(context.get("homing"), "home_rails", None)):
                # Nothing has moved yet. Without home_rails the axis cannot be homed again.
                raise self.printer.command_error(
                    "accel_homing: %s cannot be confirmed: this homing code offers no home_rails "
                    "to home the axis again. confirm_dist: 0 and min_home_dist: 0 accept a "
                    "single unconfirmed touch" % axis.upper())
            # home_rails of a re-home must not start another verification.
            context["verifying"] = True
            try:
                if confirm:
                    self._confirm_home(context, axis, rail, record, confirm, current, interrupted)
                else:
                    self._rehome_short_axis(context, axis, rail, record, minimum, current, interrupted)
            finally:
                context["verifying"] = False
                context.get("travel_budget", {}).pop(axis, None)
            verified[axis] = context["homed"][axis][1]

    def _homing_ramp(self, axis, rail):
        """Speed and acceleration the planner gives this axis' homing move."""
        info = rail.get_homing_info()
        max_velocity, accel = self.toolhead.get_max_velocity()
        if self.homing_accel:
            accel = min(accel, self.homing_accel)
        rail_accel = getattr(info, "accel", None)  # Kalico replaces the limit with a rail value
        if type(rail_accel) in (int, float) and math.isfinite(rail_accel) and rail_accel > 0.0:
            accel = rail_accel
        speed = min(info.speed, max_velocity)
        # Kalico's limited_cartesian and limited_corexy cap each axis on top.
        kin = self.toolhead.get_kinematics()
        limits = getattr(kin, "max_accels", None)
        if not isinstance(limits, (list, tuple)) or len(limits) < 2:
            limits = (getattr(kin, "max_x_accel", None), getattr(kin, "max_y_accel", None))
        limits = tuple(limits[:2])
        if all(type(value) in (int, float) and math.isfinite(value) and value > 0.0
               for value in limits):
            if getattr(kin, "scale_per_axis", False) is True:
                # Scaled with the live limit; this is the lower of both kinematics.
                accel = accel * limits[AXES[axis]] / math.hypot(*limits)
            else:
                accel = min(accel, limits[AXES[axis]])
        velocities = getattr(kin, "max_velocities", None)
        if (isinstance(velocities, (list, tuple)) and len(velocities) >= 2
                and type(velocities[AXES[axis]]) in (int, float)
                and math.isfinite(velocities[AXES[axis]]) and velocities[AXES[axis]] > 0.0):
            speed = min(speed, velocities[AXES[axis]])
        return speed, accel

    def _start_of_move(self, axis, rail):
        """Travel in mm within which a trigger may still be the start of the move.

        The acceleration ramp and the vibration it leaves behind for a moment:
        false triggers of the start of a move repeat at about the same travel.
        """
        speed, accel = self._homing_ramp(axis, rail)
        if not all(math.isfinite(value) and value > 0.0 for value in (speed, accel)):
            return 0.0
        return speed * speed / (2.0 * accel) + CONFIRM_CRUISE_TIME * speed

    def _confirm_distance(self, axis, rail):
        """Back-off before a confirmation touch in mm; 0 when the axis has none.

        The approach has to reach the homing speed and leave the start of the
        move behind before the stop. Otherwise the confirmation would be a
        softer impact, inside the part of a move that false-triggers most.
        """
        distance = self.confirm_dist[axis]
        if not distance:
            return 0.0
        # What _steady_before_trigger asks of the touch, and a margin.
        speed, _accel = self._homing_ramp(axis, rail)
        window = CONFIRM_SPEED_WINDOW * speed if math.isfinite(speed) and speed > 0.0 else 0.0
        needed = self._start_of_move(axis, rail) + window + CONFIRM_CRUISE_MARGIN
        # A Kalico rail min_home_dist would add its own re-home to a shorter approach.
        rail_minimum = getattr(rail.get_homing_info(), "min_home_dist", 0.0) or 0.0
        if rail_minimum:
            needed = max(needed, rail_minimum + SECOND_TOUCH_TOLERANCE)
        # Plus what earlier homes showed this axis needs on top of the estimate.
        return max(distance, self.min_home_dist[axis], needed) + self.confirm_extra.get(axis, 0.0)

    @staticmethod
    def _room_behind_stop(rail):
        """mm from the stop to the far limit of the rail: the longest back-off there is."""
        info = rail.get_homing_info()
        low, high = rail.get_range()
        return info.position_endstop - low if info.positive_dir else high - info.position_endstop

    def _lengthen_confirmation(self, axis, rail, distance):
        """A touch found the stop again while the move still accelerated: come from further back.

        The planner ramps longer than estimated (input shaping, a limit the
        plugin cannot see). The axis keeps the longer back-off until restart.
        """
        speed, _accel = self._homing_ramp(axis, rail)
        extra = CONFIRM_CRUISE_MARGIN
        if math.isfinite(speed) and speed > 0.0:
            extra = max(extra, CONFIRM_LENGTHEN_TIME * speed)
        grown = self.confirm_extra.get(axis, 0.0)
        if (grown + extra > CONFIRM_LENGTHEN_STEPS * extra + 1e-9
                or distance + extra > self._room_behind_stop(rail) + 1e-9):
            # Something else keeps the touches from steady speed, or the rail
            # ends before a longer back-off: more room does not help, or is not there.
            return distance
        self.confirm_extra[axis] = grown + extra
        logging.info("accel_homing: %s confirmation touch was still accelerating at the stop; "
                     "its back-off is %.2f mm until restart (was %.2f mm)",
                     axis.upper(), distance + extra, distance)
        return distance + extra

    def _steady_before_trigger(self, attempt, record):
        """Whether the steps ran at the trigger's speed for a moment before it.

        A trigger while the move still accelerates, or right after, may be the
        start of the move and proves no stop. Measured from the step history,
        so it holds whatever limits the planner applied. None if it cannot say.
        """
        onset, steppers = record.get("onset_time_s"), getattr(attempt, "steppers", None)
        if record.get("result") != "impact" or type(onset) not in (int, float) or not steppers:
            return None
        try:
            at_trigger = self._commanded_speed(attempt, onset, CONFIRM_SPEED_WINDOW)
            before = self._commanded_speed(attempt, onset - CONFIRM_CRUISE_TIME, CONFIRM_SPEED_WINDOW)
            step = max(stepper.get_step_dist() for stepper in steppers) / CONFIRM_SPEED_WINDOW
        except Exception:
            return None
        if (not all(type(value) in (int, float) and math.isfinite(value)
                    for value in (at_trigger, before, step)) or at_trigger <= 2.0 * step):
            return None
        return before + step >= CONFIRM_STEADY_RATIO * at_trigger

    @staticmethod
    def _past_start_of_move(record, travel, zone):
        steady = record.get("steady_before_trigger")
        return travel > zone if steady is None else steady is True

    @staticmethod
    def _lost_step_allowance(record):
        """Steps lost while a touch pushed into the stop lengthen the next approach.

        The window allows for that push, which the record has as post_trigger_mm.
        The loss itself can be larger: a slipping motor springs back up to 2 full
        steps further, and it may have pushed before the trigger too, see
        lost_beyond_push.
        """
        push = record.get("post_trigger_mm")
        if type(push) not in (int, float) or not math.isfinite(push) or push <= 0.0:
            return 0.0
        return min(push, SECOND_TOUCH_TOLERANCE)

    def _rehome_axis(self, context, axis, rail, distance, current, interrupted, settle=False):
        """Back off this far from where the axis has its stop and home it again."""
        info = rail.get_homing_info()
        low, high = rail.get_range()
        away = -1.0 if info.positive_dir else 1.0
        target = info.position_endstop + away * distance
        self._check_back_off_range(axis, target, low, high)
        coord = [None, None, None]
        coord[AXES[axis]] = target
        try:
            self._limit_accel()
            if not current():
                raise interrupted()
            self.toolhead.manual_move(coord, _back_off_speed(info, self.workflows))
            if settle:
                # A mapped model takes its reference without a quiet-range limit.
                self.toolhead.dwell(self.baseline_time)
            self.toolhead.wait_moves()
        finally:
            self._restore_accel()
        if not current():
            raise interrupted()
        homepos = [None] * 4
        homepos[AXES[axis]] = info.position_endstop
        forcepos = list(homepos)
        forcepos[AXES[axis]] += (-1.5 * (info.position_endstop - low) if info.positive_dir
                                 else 1.5 * (high - info.position_endstop))
        context["rails"].pop(axis, None)
        context["homed"].pop(axis, None)
        context.setdefault("first_travel", {}).pop(axis, None)
        context["homing"].home_rails([rail], forcepos, homepos)
        if not current():
            raise interrupted()
        entry = context["rails"].get(axis)
        if entry is None:
            raise self.printer.command_error(
                "accel_homing: %s re-home was not accepted" % axis.upper())
        return entry

    def _rehome_short_axis(self, context, axis, rail, record, minimum, current, interrupted):
        """min_home_dist without confirm_dist: re-home an axis whose G28 travel was short.

        A genuine short home (carriage already near the stop) is confirmed by
        a second home from min_home_dist away; a false early trigger is
        recovered by the longer re-home. Repeated short homes are an error.
        """
        accepted = (context["rails"].get(axis) or (None, None))[1] is record
        first_travel = context.setdefault("first_travel", {})
        travels = [first_travel.get(axis, record.get("travel_mm_exact"))]
        limit = minimum
        while not accepted or travels[-1] is None or travels[-1] < limit:
            if len(travels) > MAX_SHORT_HOME_RETRIES:
                raise self.printer.command_error(
                    "accel_homing: %s homed after %s mm, less than min_home_dist %.1f mm, "
                    "%d times. The stop was not confirmed, homing stopped"
                    % (axis.upper(), "/".join("?" if t is None else "%.2f" % t
                                              for t in travels), minimum, len(travels)))
            if not current():
                raise interrupted()
            logging.info("accel_homing: %s homed short (travels %s mm, need %.1f mm), "
                         "backing off %.1f mm for re-home %d of %d", axis.upper(),
                         "/".join("?" if t is None else "%.2f" % t for t in travels),
                         limit, minimum, len(travels), MAX_SHORT_HOME_RETRIES)
            rail, record = self._rehome_axis(context, axis, rail, minimum, current, interrupted)
            accepted = True
            travels.append(first_travel.get(axis, record.get("travel_mm_exact")))
            limit = minimum - SECOND_TOUCH_TOLERANCE
        if len(travels) > 1:
            logging.info("accel_homing: %s re-home accepted, stop confirmed "
                         "(travels %s mm)", axis.upper(),
                         "/".join("?" if t is None else "%.2f" % t for t in travels))

    def _confirm_home(self, context, axis, rail, record, distance, current, interrupted):
        """Accept a home only once a second touch triggers where an earlier one did.

        The detector stops the move on one sample over its limit, so a trigger
        can come from vibration during travel or from the start of the move.
        The carriage backs off a known distance from the trigger, the
        candidate, and touches again:

        - The real stop triggers again after that distance: confirmed.
        - A touch that runs past the candidate shows it was false. The new
          trigger is the candidate.
        - A touch that stops short was a false trigger in free space, or the
          candidate was taken late (carriage resting on the stop, belts wound
          up). It is repeated from the same start. Two touches from one start
          that stop at the same place, both past the start of the move,
          confirm that place.
        - A touch at the stop while the move still accelerated shows the
          back-off is too short for this machine: it grows, see
          _lengthen_confirmation. Within the window of the candidate that
          touch is the candidate from then on. Short of it (only after the
          longer first back-off below) it may as well be a false trigger: the
          candidate stays and the approaches start that much further back.

        A first touch that travelled less than the confirmation distance may
        be a home that began on the stop, its trigger late by up to that
        travel. The back-off then goes that much further, to the confirmation
        distance behind where the home began (as far as the rail has room),
        so that the touch which follows is past the start of its move
        wherever the stop is.

        A trigger at the start of a move confirms nothing: those repeat at
        the same travel. The origin is the last touch.
        """
        first_travel = context.setdefault("first_travel", {})
        travels = [first_travel.get(axis, record.get("travel_mm_exact"))]
        zone = self._start_of_move(axis, rail)
        low, high = rail.get_range()
        # Commanded travel the stop can still be away; a missed contact must
        # not push for the time a whole rail takes.
        budget = (high - low) * self.travel_margin
        # candidate: the trigger being confirmed. expected: how far behind it
        # the approaches start. back: how far behind the last trigger the next
        # one starts. tried: the touches from that start which stopped short,
        # as (travel, record, past the start of the move).
        first, candidate, expected, tried = record, record, distance, []
        room = self._room_behind_stop(rail)
        short_first = travels[0] is not None and 0.0 <= travels[0] < distance
        if short_first:
            # That much further, as far as the rail has room behind the stop.
            expected = max(distance, min(distance + travels[0], room))
        back = expected
        # allowed: how much closer than the first trigger the stop can be
        # without a false trigger: only a first trigger that came late puts it
        # closer, by no more than it travelled. nearer: how much closer the
        # candidate has moved through touches that lengthened the back-off.
        allowed = SECOND_TOUCH_TOLERANCE + (travels[0] if short_first else 0.0)
        nearer = 0.0
        # false_trigger: some touch was not at the stop. late: the home began
        # on its stop, so the first trigger came late and the stop is closer.
        # unplaced: the touch that lengthened the back-off short of the
        # candidate, as (its distance from the start in use, record, how many
        # short touches were remembered before it).
        false_trigger, late, unplaced = False, False, None
        touches = []    # records of the confirmation touches, only for the messages

        def listed():
            return "/".join("?" if t is None else "%.2f" % t for t in travels)

        def within(travel, target, source):
            return (-SECOND_TOUCH_TOLERANCE <= travel - target
                    <= SECOND_TOUCH_TOLERANCE + self._lost_step_allowance(source))

        while True:
            if len(travels) > MAX_CONFIRM_REHOMES:
                cause = lost_before_trigger(touches) or (
                    "Either the trigger keeps firing away from the stop "
                    "(threshold too close to the vibration before contact), or steps are lost "
                    "against the stop (lower homing_speed), or the touches still accelerated at "
                    "the stop (raise confirm_dist)")
                raise self.printer.command_error(
                    "accel_homing: %s stop not confirmed: %d touches travelled %s mm and none "
                    "repeated an earlier trigger from the %.1f mm confirmation distance within "
                    "%.1f mm at steady speed. %s. Homing stopped"
                    % (axis.upper(), len(travels), listed(), distance, SECOND_TOUCH_TOLERANCE, cause))
            if not current():
                raise interrupted()
            logging.info("accel_homing: %s backing off %.2f mm for confirmation touch %d of at "
                         "most %d (travels %s mm)", axis.upper(), back, len(travels),
                         MAX_CONFIRM_REHOMES, listed())
            budget = None if budget is None or travels[-1] is None else budget - travels[-1] + back
            context.setdefault("travel_budget", {})[axis] = (
                None if budget is None else max(budget, 2.0 * distance + 3.0))
            rail, record = self._rehome_axis(context, axis, rail, back, current, interrupted,
                                             settle=True)
            travel = first_travel.get(axis, record.get("travel_mm_exact"))
            travels.append(travel)
            touches.append(record)
            past = travel is not None and self._past_start_of_move(record, travel, zone)
            again = travel is not None and within(travel, expected, candidate)  # the candidate
            repeat = travel is not None and any(  # an earlier touch from this start, also past it
                item[2] and within(travel, item[0], item[1]) for item in tried)
            # The touch that lengthened the back-off short of the candidate was at
            # the stop if a later touch from its start stopped where it did; each
            # push in between may have lost steps of its own. A short touch from
            # before it, kept because the start could not move, does not place it.
            strayed = unplaced is not None and travel is not None and not any(
                within(later, *unplaced[:2])
                for later in [item[0] for item in tried[unplaced[2]:]] + [travel])
            if strayed and (again or (past and repeat)):
                # This touch is at the stop, so that one stopped short of it.
                false_trigger = True
            if past and again:
                # Short touches this one repeats as well were at the stop too: a
                # first trigger that came late leaves them a little short of
                # the back-off. Any other short touch was not at the stop, and
                # neither was a candidate that crept closer than is allowed.
                same = short_first and candidate is first and all(
                    within(travel, item[0], item[1]) for item in tried)
                false_trigger = (false_trigger or (bool(tried) and not same)
                                 or nearer + expected - travel > allowed + 1e-9)
                break
            if past and repeat:
                # Two short touches that agree put the stop closer than the
                # candidate. Only a first trigger that came late explains that
                # without a false trigger; after any other first touch 'allowed'
                # is the window, which a short touch is always outside of.
                late = len(tried) == 1 and candidate is first and expected - travel <= allowed
                false_trigger = false_trigger or not late
                break
            # After a short first touch the stop lies anywhere from the
            # confirmation distance to 'expected' from this start.
            at_stop = again or (travel is not None
                                and distance - SECOND_TOUCH_TOLERANCE <= travel < expected)
            if at_stop and record.get("steady_before_trigger") is False:
                # The stop again, but nothing is proven while the move accelerates.
                grown = self._lengthen_confirmation(axis, rail, distance)
                # Short touches were not at the stop, unless this touch stops short
                # of the candidate where they did at steady speed: then they are
                # judged with it, as the touch it replaces has just been.
                false_trigger = false_trigger or (bool(tried) if again else strayed or not all(
                    item[2] and within(travel, item[0], item[1]) for item in tried))
                if again:
                    nearer += expected - travel
                    candidate, expected, back, tried, unplaced = record, grown, grown, [], None
                else:
                    # Short of the candidate: the stop if the first trigger came
                    # late, a false trigger otherwise. The candidate stays and
                    # the approaches start that much further back, as far as
                    # the rail has room behind the candidate, so that any other
                    # place still takes two touches at steady speed.
                    moved = max(0.0, min(grown - distance, room - expected))
                    back, expected = travel + moved, expected + moved
                    if moved > 0.0:
                        # The short touches of the old start say nothing from the
                        # new one. With no room to move it they still count.
                        tried = []
                    unplaced = (back, record, len(tried))
                distance = grown
            elif travel is not None and travel < expected:
                # Return to where this approach started and touch again.
                back = travel
                tried.append((travel, record, past))
            else:
                if (travel is not None and travel - expected
                        > 2.0 * SECOND_TOUCH_TOLERANCE + self._lost_step_allowance(candidate)):
                    # Ran clearly past the candidate, so that trigger was not the stop.
                    self._note_false_cruise_trigger(axis, candidate)
                false_trigger = True
                candidate, expected, back, tried, unplaced = record, distance, distance, [], None
        record["stop_confirmed"] = True
        record["confirm_dist_mm"] = distance
        record["confirm_travels_mm"] = tuple(None if t is None else round(t, 3) for t in travels)
        cause = lost_before_trigger(touches) if false_trigger else None
        if cause:
            self._notice("accel_homing: %s needed %d touches to confirm the stop. Touches travelled "
                         "%s mm; the last one repeated an earlier trigger from a known distance, so "
                         "the stop is confirmed there. %s"
                         % (axis.upper(), len(travels), listed(), cause))
        elif false_trigger:
            self._notice("accel_homing: %s triggered away from the stop and was re-homed. Touches "
                         "travelled %s mm; the last one repeated an earlier trigger from a known "
                         "distance, so the stop is confirmed there. A trigger away from the stop "
                         "means the threshold is too close to the vibration before contact: see "
                         "'A home triggers before the stop' in the troubleshooting guide"
                         % (axis.upper(), listed()))
        elif late:
            logging.info("accel_homing: %s began on its stop: the first trigger came late, and two "
                         "touches from one start then stopped at the same place (travels %s mm). "
                         "Stop confirmed", axis.upper(), listed())
        else:
            logging.info("accel_homing: %s stop confirmed by a second touch (travels %s mm)",
                         axis.upper(), listed())

    def _note_false_cruise_trigger(self, axis, record):
        """Switch off, until restart, a cruise threshold that fired away from the stop."""
        onset, threshold = record.get("onset_g"), record.get("threshold_g")
        if (axis in self.cruise_suspended or record.get("cruise_threshold_active") is not True
                or type(onset) not in (int, float) or type(threshold) not in (int, float)
                or not onset < threshold):
            return  # the normal threshold would have fired on that sample too
        self.cruise_suspended.add(axis)
        self._notice("accel_homing: %s cruise threshold %s g fired mid-travel on a %s g reading that "
                     "the %s g threshold would have ignored. Ordinary homes of %s run without a "
                     "cruise threshold until Klipper restarts; calibrate %s again, or set "
                     "%s_cruise_threshold: 0"
                     % (axis.upper(), record.get("cruise_threshold_g"), onset, threshold,
                        axis.upper(), axis.upper(), axis))

    def _notice(self, message):
        """Console line that must never fail a home. respond_info writes it to the log as well."""
        try:
            self.printer.lookup_object("gcode").respond_info(message)
        except Exception:
            logging.exception("accel_homing: could not report a homing notice: %s", message)

    def _check_back_off_range(self, axis, target, low, high):
        # Kalico's retract fails a target outside the rail limits; never clamp.
        if target < low - 1e-9 or target > high + 1e-9:
            raise self.printer.command_error(
                "accel_homing: Move out of range: %s back-off target %.3f outside %.3f..%.3f"
                % (axis.upper(), target, low, high))

    def release_workflow_home(self, axis, source_record, distance, session):
        """Release only a terminal workflow home after its caller qualifies it."""
        if (self.workflows.session is not session or session.get("state") != "running"
                or axis not in self.rails_by_axis or self.last.get(axis) is not source_record
                or self._homed(axis) is not True):
            raise self.printer.command_error("accel_homing: terminal workflow home is no longer current")
        context = {"rails": {axis: (self.rails_by_axis[axis], source_record)},
                   "valid": True, "distance": distance, "workflow_session": session}
        self._retract_completed_home(context)

    def _trigger_command(self, stepper_mcu):
        command = self.trigger_cmds.get(stepper_mcu)
        if command is None:
            queue = self.trigger_queues[stepper_mcu] = stepper_mcu.alloc_command_queue()
            command = stepper_mcu.lookup_command(TRIGGER_CMD, cq=queue)
            self.trigger_cmds[stepper_mcu] = command
        return command

    def _stop_queue(self, stepper_mcu):
        """The dedicated queue the stop command of this MCU is sent on."""
        self._trigger_command(stepper_mcu)
        return self.trigger_queues[stepper_mcu]

    def _attach_beacon(self):
        error = self.printer.config_error
        beacon = self.printer.lookup_object(self.beacon_name)
        helper = getattr(beacon, "accel_helper", None)
        if helper is None:
            raise error("beacon_accel_homing: the Beacon reports no accelerometer."
                        " A Beacon RevH (or newer) with current firmware is required")
        # Internal names of beacon_klipper this module relies on.
        missing = [n for n, obj in (
            ("accel_stream_cmd", helper), ("_scale", helper), ("_stream_en", helper),
            ("config", helper), ("_handle_accel_data", helper), ("_mcu", beacon),
            ("compat_mcu_register_response", beacon), ("_clock32_to_time", beacon))
            if not hasattr(obj, n)]
        if missing or not hasattr(helper.config, "axes_map"):
            raise error("beacon_accel_homing: this beacon_klipper version is not supported"
                        " (missing %s)" % ", ".join(missing or ["axes_map"]))
        scales = list(getattr(helper, "_scales", {}).values()) or [helper._scale]
        widest = max(scales, key=lambda s: s.get("scale", 0.0))
        if not 0.01 < widest.get("scale", 0.0) < 100.0:
            raise error("beacon_accel_homing: implausible Beacon accelerometer scale %r" % (widest,))
        self.beacon, self.helper, self.scale = beacon, helper, widest
        clips = getattr(helper, "_clip_values", None)
        self.clip_values = tuple(clips) if clips else (CLIPPED, -CLIPPED - 1)
        serial = getattr(beacon._mcu, "_serial", None)
        self.saved_handler = getattr(serial, "handlers", {}).get(
            ("beacon_accel_data", None), helper._handle_accel_data)
        beacon.compat_mcu_register_response(self._batch_hook, BEACON_ACCEL_DATA)

    def _full_scale_g(self, scale):
        if self.backend is not None:
            return self.backend.full_scale
        clip = getattr(self.helper, "_clip_values", (None,))[0]
        return clip * scale["scale"] / 1000.0 if clip else None

    def _raw_axis(self, axis):
        """Sensor index and sign of a machine axis, from Beacon's accel_axes_map."""
        if self.backend is not None:
            return AXES[axis], 1  # The configured driver already applies axes_map.
        index, sign = self.helper.config.axes_map[AXES[axis]]
        return index, sign

    def _capture_axes_mapping(self):
        """Raw detector coordinates to the configured sensor stream, exactly once."""
        mapping = (((0, 1), (1, 1), (2, 1)) if self.backend is not None
                   else self.helper.config.axes_map)
        if (not isinstance(mapping, (tuple, list)) or len(mapping) != 3
                or any(not isinstance(pair, (tuple, list)) or len(pair) != 2
                       or type(pair[0]) is not int or pair[0] not in (0, 1, 2)
                       or type(pair[1]) is not int or pair[1] not in (-1, 1)
                       for pair in mapping)
                or len({pair[0] for pair in mapping}) != 3):
            raise self.printer.command_error("accel_homing: invalid accelerometer axes map")
        return tuple(tuple(pair) for pair in mapping)

    def configured_axis_mapping(self, axis):
        """Trust only an explicit selected-sensor map, applied by its driver once."""
        if axis not in AXES:
            raise self.printer.command_error("accel_homing: configured mapping requires X or Y")
        option = "accel_axes_map" if self.is_beacon else "axes_map"
        # note_valid=False preserves the driver's typed access-tracking entry.
        declared = self.sensor_config.get(option, None, note_valid=False)
        if declared is None:
            return None
        try:
            tokens = normalize_configured_axes_map(declared)
            mapping = validate_axis_mapping({
                "version": 1, "axis": axis, "source_axis": AXES[axis], "sign": 1,
                "coordinate_frame": _axes_module.FRAME, "method": CONFIGURED_METHOD,
                "configuration": {"sensor_section": self.sensor_name,
                                  "option": option, "axes_map": tokens}}, axis)
            runtime = (self._capture_axes_mapping() if self.backend is None
                       else getattr(self.backend.sensor, "axes_map", None))
            if (not isinstance(runtime, (list, tuple)) or len(runtime) != 3
                    or any(not isinstance(pair, (list, tuple)) or len(pair) != 2
                           or type(pair[0]) is not int or pair[0] not in (0, 1, 2)
                           or type(pair[1]) not in (int, float)
                           or not math.isfinite(pair[1]) or pair[1] == 0
                           for pair in runtime)):
                raise ValueError("driver does not expose a valid axes map")
            expected = [("xyz".index(token[-1]), -1 if token.startswith("-") else 1)
                        for token in tokens]
            observed = [(index, -1 if scale < 0 else 1) for index, scale in runtime]
            if observed != expected:
                raise ValueError("explicit axes map disagrees with the active driver map")
            return mapping
        except (ValueError, TypeError, AttributeError) as exc:
            raise self.printer.command_error("accel_homing: invalid explicit [%s] %s: %s" % (
                self.sensor_name, option, exc)) from exc

    @staticmethod
    def _impact_metric(attempt):
        if attempt.axis_mapping is not None:
            return "mapped_axis"
        return "xyz_magnitude" if attempt.vector_mode else "selected_axis"

    def _detection_mapping(self, axis):
        """Obtain a detached validated profile before an ordinary move can arm."""
        getter = getattr(self.workflows, "detection_axis_mapping", None)
        mapping = None if getter is None else getter(axis)
        if mapping is not None:
            try:
                return json.loads(json.dumps(validate_axis_mapping(mapping, axis), allow_nan=False))
            except (ValueError, TypeError) as exc:
                raise self.printer.command_error("accel_homing: invalid axis mapping: %s" % exc)
        if getattr(self.workflows, "gentle_homing", False):
            raise self.printer.command_error("accel_homing: gentle homing requires a qualified axis mapping")
        session = self.workflows.session
        if (isinstance(session, dict) and session.get("mode") == "calibration"
                and not session.get("beta") and not session.get("experiment")):
            raise self.printer.command_error("accel_homing: calibration requires a qualified axis mapping")
        return None

    def _native_decode_context(self, params):
        return (tuple(params.get("_native_decode_previous", self.native_decode_previous)),
                params.get("_native_clip_values", getattr(self.helper, "_clip_values", None)))

    def _signal_quality(self, scope, count_g=None, clips=None, mapping=None, selected_axis=None):
        mapping = self._capture_axes_mapping() if mapping is None else mapping
        if self.backend is None:
            clips = getattr(self.helper, "_clip_values", None) if clips is None else clips
            clips = native_clip_limits(clips) if clips is not None else None
        return _SignalQuality(self.backend is None, mapping,
                              self.session_scale["scale"] / 1000.0 if count_g is None else count_g,
                              self.full_scale_g, clips, scope, selected_axis)

    def _observe_response(self, attempt, params, original, count):
        identity = (params["start_clock"], params["delta_clock"], count)
        if attempt.signal_packet == identity:
            return
        if attempt.signal_quality is None:
            clips = self._native_decode_context(params)[1] if self.backend is None else None
            attempt.signal_quality = self._signal_quality("armed_response", attempt.count_g, clips,
                                                          attempt.capture_axes_map, attempt.quality_axis)
        for number in range(count):
            attempt.signal_quality.observe(original[number * 3:number * 3 + 3],
                (params["start_clock"], params["delta_clock"], number, count))
        attempt.signal_packet = identity
        if attempt.record is not None:
            attempt.record.update(attempt.signal_quality.summary())
            if attempt.reference_signal_quality and attempt.reference_signal_quality["amplitude_limited"]:
                attempt.record.update(amplitude_limited=True, excess_amplitude_unknown=True)

    # Stream and acceleration, owned only for the duration of a homing session
    def _start_stream(self):
        self.sensor_fault = None
        self.sample_timing_fault = None
        if self.backend is not None:
            self.session_scale = self.scale
            self.full_scale_g = self.backend.full_scale
            self.backend.start()
            if not any(client is self.backend.client for client in self.owned_sensor_clients):
                self.owned_sensor_clients.append(self.backend.client)
            self.stream_on = True
            return
        helper = self.helper
        clips = getattr(helper, "_clip_values", None)
        clips = native_clip_limits(clips) if clips is not None else None
        if not self.stream_on:
            with self.lock:
                self.native_stream_generation += 1
                self.native_decode_previous = (0, 0, 0)
                self.native_stream_clip_values = clips
        # Streaming alone at our own scale: a Beacon client starting later
        # (the web API dump) would switch the sensor range mid-move.
        self.stream_alone = not helper._stream_en
        if helper._stream_en:
            # Already streaming for someone else, at their scale.
            self.session_scale = helper._scale
        else:
            self.session_scale = self.scale
            helper.accel_stream_cmd.send([1, self.scale["id"]])
        self.stream_on = True
        self.full_scale_g = self._full_scale_g(self.session_scale)

    def _stop_stream(self):
        if self.backend is not None:
            self.stream_on = False
            self.backend.stop()
            return
        if self.stream_on:
            self.stream_on = False
            if not self.helper._stream_en:
                self.helper.accel_stream_cmd.send([0, 0])

    def _limit_accel(self):
        accel = self.toolhead.get_max_velocity()[1]
        if self.homing_accel and accel > self.homing_accel and self.saved_accel is None:
            self.saved_accel = accel
            self._set_accel(self.homing_accel)

    def _ramp_accel(self):
        accel = self.toolhead.get_max_velocity()[1]
        return min(accel, self.homing_accel) if self.homing_accel else accel

    def _restore_accel(self):
        if self.saved_accel is not None:
            accel, self.saved_accel = self.saved_accel, None
            self._set_accel(accel)

    def _set_accel(self, accel):
        toolhead = self.toolhead
        if hasattr(toolhead, "set_max_velocities"):   # Klipper since 2024
            toolhead.set_max_velocities(None, accel, None, None)
        elif hasattr(toolhead, "set_accel"):          # Kalico
            toolhead.set_accel(accel)
        else:                                         # older Klipper
            toolhead.max_accel = accel
            toolhead._calc_junction_deviation()

    def _end_session(self, *args, beta_tail=False):
        """Stop the stream and restore the acceleration. Safe to call any time."""
        self.homing_active = False
        with self.lock:
            self.preparation = None
        self.preparing = False
        self.session_axes = {}
        self.stall_guard.exit()
        self.reactor.update_timer(self.idle_timer, self.reactor.NEVER)
        state = self.beta_capture
        keep_tail = (beta_tail and state is not None and not state.get("cancelled")
                     and not state.get("fault") and self.sensor_fault is None
                     and self.capture_batches is not None
                     and self.capture_attempt is self.last_pass
                     and self.last_pass is not None and self.last_pass.reason == "impact"
                     and not (hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown()))
        if keep_tail:
            state["tail_retained"] = True
        elif self.helper is not None:
            self._stop_stream()
        if self.toolhead is not None:
            self._restore_accel()

    def _idle_check(self, eventtime):
        # Klipper sends no event when homing fails outside G28, so a session
        # left open closes itself once nothing has been armed for a while.
        if not self.homing_active:
            return self.reactor.NEVER
        if not self.preparing and self.attempt is None and eventtime - self.last_activity > IDLE_CLEANUP:
            logging.info("beacon_accel_homing: closing a homing session left open")
            self._end_session()
            return self.reactor.NEVER
        return eventtime + 0.5

    def preflight_motion_policy(self, axes, error=None):
        """Check configured X/Y plans against live limits without any effects.

        Workflow callers run this before their first motion. Rail-begin and
        prepare() still revalidate because limits may change after preflight.
        """
        if self.backend is None:
            return
        if error is None:
            error = self.printer.command_error
        if self.toolhead is None:
            raise error("accel_homing: printer is not connected")
        for axis in axes:
            if axis not in AXES:
                continue
            rail = self.rails_by_axis.get(axis)
            if rail is None or axis not in self.endstops:
                raise error("accel_homing: axis %s must use this module's accelerometer endstop"
                            % axis.upper())
            self.backend.validate_rail(rail.get_homing_info(), error)

    # Homing lifecycle
    def _handle_rails_begin(self, homing, rails):
        # Rails come from the homing call itself, so no kinematics or rail order
        # is assumed.
        axes = {}
        for rail in rails:
            for es, _name in rail.get_endstops():
                for axis, endstop in self.endstops.items():
                    if es is endstop:
                        axes[axis] = rail
        if not axes:
            return
        self.workflows.check_home_axes(axes)
        self._end_session()
        if len(axes) > 1:
            raise self.printer.command_error("beacon_accel_homing homes one axis at a time")
        if self.helper is None:
            raise self.printer.command_error("beacon_accel_homing: accelerometer is not available")
        if self.backend is not None:
            for rail in axes.values():
                self.backend.validate_rail(rail.get_homing_info(), self.printer.command_error)
        self.rails_by_axis.update(axes)
        self.session_axes = axes
        self.passes = 0
        self.recent.clear()
        self.tail = self.last_pass = self.first_pass = None
        self.homed_before = self._homed_at_stop(*list(axes.items())[0])
        # Klipper applies the forced start position only after this event.
        axis, rail = list(axes.items())[0]
        self.start_homed, self.start_believed_distance = self._homed(axis), None
        # self.last still has the touch before this one until this one ends.
        before = self.last.get(axis) or {}
        self.start_previous_push = (before.get("post_trigger_mm")
                                    if before.get("result") == "impact" else None)
        if self.start_homed and hasattr(self.toolhead, "get_position"):
            info = rail.get_homing_info()
            position = self.toolhead.get_position()[AXES[axis]]
            distance = (info.position_endstop - position if info.positive_dir
                        else position - info.position_endstop)
            if math.isfinite(distance):
                self.start_believed_distance = distance
        self.homing_active = True
        self.last_activity = started = self.reactor.monotonic()
        self.reactor.update_timer(self.idle_timer, started + 0.5)
        self.preparing = True
        try:
            self._limit_accel()
            enabled_at = self._enable_motors(list(axes)[0], settle=False)
            self._back_off_others(list(axes)[0])
            if enabled_at is not None:
                # The motors settle while another axis backs off its stop and
                # that move settles, not before it: both waits end together.
                queued = self.toolhead.get_last_move_time() - enabled_at
                if queued <= 0.0:
                    self.toolhead.dwell(self.enable_settle_time)
                elif queued < self.enable_settle_time:
                    self.toolhead.dwell(self.enable_settle_time - queued)
            if not self.homing_active or self.session_axes is not axes:
                raise self.printer.command_error("accel_homing: homing preparation cancelled")
            self.last_batch = None
            # Enabling/backoff may itself yield while the toolhead drains a
            # large queue. Sensor startup gets its own actual start time.
            self.last_activity = started = self.reactor.monotonic()
            self._start_stream()
        except Exception:
            self._end_session()
            raise
        finally:
            self.preparing = False
        # Wait in real time until accelerometer data actually flows.
        while self.last_batch is None or self.last_batch < started:
            now = self.reactor.monotonic()
            if self.sensor_fault is not None:
                reason = self.sensor_fault
                self._end_session()
                raise self.printer.command_error("accel_homing: %s" % FAILURES[reason])
            if now - started > STREAM_START_TIMEOUT:
                self._end_session()
                raise self.printer.command_error(
                    "beacon_accel_homing: accelerometer stream did not start")
            self.reactor.pause(now + 0.005)

    def _homed(self, axis):
        kin = self.toolhead.get_kinematics()
        try:
            return axis in kin.get_status(self.reactor.monotonic())["homed_axes"]
        except Exception:
            return None

    def _enable_motors(self, axis, settle=True):
        """Switch on the motors of the homing move before the resting reading.
        Klipper switches a motor on with its first step, and the snap of motors
        that were off (after M84 or a failed home) fired the trigger at the start
        of the move. Returns the print time they switch on at, None if all were
        on. Without settle the caller lets enable_settle_time pass after it."""
        stepper_enable = self.printer.lookup_object("stepper_enable", None)
        kin = self.toolhead.get_kinematics()
        if stepper_enable is None or kin is None:
            return
        lines = []
        for stepper in kin.get_steppers():
            try:
                if stepper.is_active_axis(axis):
                    line = stepper_enable.lookup_enable(stepper.get_name())
                    if not line.is_motor_enabled():
                        lines.append(line)
            except Exception:
                continue
        if not lines:
            return
        self.toolhead.flush_step_generation()
        print_time = self.toolhead.get_last_move_time()
        for line in lines:
            line.motor_enable(print_time)
        logging.info("beacon_accel_homing: switched on %d motors before homing %s",
                     len(lines), axis.upper())
        if settle:
            self.toolhead.dwell(self.enable_settle_time)
        return print_time

    def _back_off_others(self, homing_axis):
        """Move axes this module homed off their stops before homing another one.
        An axis left pushed into its stop keeps the belts and the gantry loaded,
        which disturbs the next axis (false triggers, lost steps)."""
        others = [(axis, rail) for axis, rail in self.rails_by_axis.items()
                  if axis != homing_axis and self.back_off_dist[axis] and self._homed(axis)]
        if not others:
            return
        coord, speeds = [None, None, None], []
        position = self.toolhead.get_position()
        for axis, rail in others:
            info = rail.get_homing_info()
            away = -1.0 if info.positive_dir else 1.0
            # Distance from the stop into the travel range, negative past the stop.
            free = (position[AXES[axis]] - info.position_endstop) * away
            distance = self.back_off_dist[axis]
            if free >= distance - 0.01:
                continue
            low, high = rail.get_range()
            target = info.position_endstop + away * distance
            self._check_back_off_range(axis, target, low, high)
            coord[AXES[axis]] = target
            speeds.append(_back_off_speed(info, self.workflows))
        if speeds:
            self.toolhead.manual_move(coord, min(speeds))
            # Let the gantry settle before the resting reading is taken.
            self.toolhead.dwell(self.baseline_time)

    def _homed_at_stop(self, axis, rail):
        """Position before homing if the axis is homed and Klipper already has the
        toolhead at the stop, or within 5 mm past it in the homing direction."""
        homed = self._homed(axis)
        if homed is None:
            return None
        info = rail.get_homing_info()
        position = self.toolhead.get_position()[AXES[axis]]
        past = position - info.position_endstop
        past = past if info.positive_dir else -past
        return position if homed and -0.01 <= past <= 5.0 else None

    def _handle_rails_end(self, homing, rails):
        if not self.homing_active:
            return
        attempt = self.last_pass
        if (attempt is not None and attempt.reason == "pressed" and self.homed_before is not None
                and attempt.halt_delta is not None):
            # Pressed start on an axis that was already homed at the stop, for
            # example G28 twice in a row. The accelerometer cannot measure how
            # far the belts were already stretched, so the previous origin is
            # kept instead of moving it by that stretch on every home.
            position = self.toolhead.get_position()
            position[AXES[attempt.axis]] = self.homed_before + attempt.halt_delta
            self.toolhead.set_position(position)
            attempt.record["kept_origin"] = True
        context = self.ordinary_home
        if (context is not None and context["valid"] and context["homing"] is homing
                and attempt is not None and attempt.axis in self.session_axes
                and any(rail is self.session_axes[attempt.axis] for rail in rails)):
            record = attempt.record
            context.setdefault("homed", {})[attempt.axis] = (
                self.session_axes[attempt.axis], record)
            # A second touch only travels the retract; the first pass is the
            # approach that min_home_dist judges.
            first = self.first_pass
            source = first.record if first is not None and first.axis == attempt.axis else record
            context.setdefault("first_travel", {})[attempt.axis] = source.get("travel_mm_exact")
            accepted = (attempt.reason == "impact" and
                        (record.get("moving") or record.get("motion_seen")
                         or record.get("impact_metric") in ("xyz_magnitude", "mapped_axis"))) or (
                            attempt.reason == "pressed" and record.get("kept_origin"))
            if accepted and self.last.get(attempt.axis) is record:
                context["rails"][attempt.axis] = (self.session_axes[attempt.axis], record)
        # Only this successful, exact beta home transition may retain a stream
        # for diagnostics. Error/shutdown callers keep unconditional teardown.
        if (self.beta_capture is not None and attempt is not None
                and attempt is self.capture_attempt and attempt.reason == "impact"):
            self._end_session(beta_tail=True)
        else:
            self._end_session()

    def _handle_move_begin(self, hmove):
        # A standstill right before every pass (first touch and second touch)
        # gives the resting reading the impact is compared against.
        if self.homing_active and any(es in self.endstops.values() for es in hmove.get_mcu_endstops()):
            self._prepare_reference()

    def _prepare_reference(self):
        """Finish queued enable/backoff/retract, then acquire before trsync/motion.

        Stock homing captures the move's print time only after this event.
        A queued dwell alone does not establish that the physical enable time
        has passed or that delivered sensor data was sampled afterwards.
        """
        self.preparing = True
        session_axes = self.session_axes
        try:
            self.toolhead.flush_step_generation()
            self.toolhead.wait_moves()
            if not self.homing_active or self.session_axes is not session_axes:
                raise self.printer.command_error("accel_homing: homing preparation cancelled")
            # Once per start, at rest: is interrupt_pin really the chip's output?
            self.mcu_trigger.check_wiring()
            axis = next(iter(self.session_axes))
            # The toolhead stands still: collect garbage now if it is due, and
            # hold collection until this move is disarmed. EXPERIMENT applies
            # its own GC_GUARD choice to its homes.
            experiment = getattr(self.workflows, "_experimental_home", None)
            if experiment is None or not experiment(axis):
                self.stall_guard.enter()
            self.push_limit.begin_reference(axis)
            started = self.reactor.monotonic()
            cutoff = self.main_mcu.estimated_print_time(started)
            count_g = self.session_scale["scale"] / 1000.0
            selected = (self._detection_mapping(axis)
                        if getattr(self.workflows, "gentle_homing", False) else None)
            raw_index = self._capture_axes_mapping()[selected["source_axis"]][0] if selected is not None else None
            reference = QuietReference(axis, cutoff, self.baseline_time,
                                       self._reference_noise_limit(axis) / count_g,
                                       threshold_g=self.threshold_g[axis],
                                       selected_mapping=selected, raw_index=raw_index,
                                       require_quiet=(selected is None and not (
                                           self.workflows.calibration_reference(axis) or self._uses_vector_detector(axis))))
            with self.lock:
                self.recent.clear()
                self.tail = None
                self.preparation = reference
                if self.backend is not None:
                    self.backend.prepare_reference()
            while True:
                now = self.reactor.monotonic()
                self.last_activity = now
                if not self.homing_active or self.session_axes is not session_axes:
                    raise self.printer.command_error("accel_homing: homing preparation cancelled")
                if self.sensor_fault is not None:
                    sensor_now = self.main_mcu.estimated_print_time(now)
                    self._remember_reference(reference, sensor_now, "acquisition", self.sensor_fault)
                    raise self.printer.command_error("accel_homing: %s; %s"
                                                     % (FAILURES[self.sensor_fault],
                                                        describe_reference(self.baseline_status)))
                with self.lock:
                    ready = reference.baseline() is not None
                    last = reference.last
                sensor_now = self.main_mcu.estimated_print_time(now)
                if (ready and last is not None and self._sample_time_valid(sensor_now, last)
                        and self._reference_receiving(reference, now)):
                    self._remember_reference(reference, sensor_now, "acquisition", "ready")
                    return
                if now - started > self.baseline_time + STREAM_START_TIMEOUT:
                    raise self._baseline_error(reference, sensor_now, "acquisition", "acquisition_timeout")
                self.reactor.pause(now + 0.005)
        except Exception:
            self._end_session()
            raise
        finally:
            self.preparing = False

    def _remember_reference(self, reference, sensor_now, phase, result, axis=None):
        """Keep one constant-size summary through workflow/session cleanup."""
        axis = reference.axis if reference is not None else axis
        count_g = self.session_scale["scale"] / 1000.0
        mapping = ([(0, 1), (1, 1), (2, 1)] if self.backend is not None
                   else self.helper.config.axes_map)
        selected = (reference.selected_mapping if reference is not None else
                    self.capture_projection[0] if self.capture_projection is not None else None)
        def mapped(values):
            if selected is not None:
                return {axis: round(values[0] * count_g, 6)}
            return {name: round(values[index] * count_g, 6)
                    for name, (index, sign) in zip(("x", "y", "z"), mapping)}
        with self.lock:
            span = (0.0 if reference is None or reference.first is None
                    else reference.last - reference.first)
            observed = ((0.0, 0.0, 0.0) if reference is None or reference.observed_low is None
                        else tuple(b - a for a, b in zip(reference.observed_low, reference.observed_high)))
            bases = None if reference is None else reference.baseline()
            proof_noise = self._reference_motion_noise(reference, bases, axis)
            self.baseline_status = {
                "axis": axis, "phase": phase, "result": result,
                **({"selected_sensor_axis": "xyz"[selected["source_axis"]]} if selected is not None else {}),
                "quiet_range_enforced": reference is None or reference.require_quiet,
                "motion_proof_noise_bound_g": None if proof_noise is None else mapped(proof_noise),
                "quiet_samples": 0 if reference is None else reference.count,
                "quiet_span_ms": round(span * 1000.0, 3),
                "required_samples": BASELINE_MIN_SAMPLES,
                "required_span_ms": self.baseline_time * 1000.0,
                "best_quiet_samples": 0 if reference is None else reference.best_count,
                "best_quiet_span_ms": 0.0 if reference is None else round(reference.best_span * 1000.0, 3),
                "best_quiet_peak_to_peak_g": mapped((0.0, 0.0, 0.0) if reference is None
                                                    else reference.best_peak_to_peak),
                "observed_peak_to_peak_g": mapped(observed),
                "quiet_limit_g": (self._reference_noise_limit(axis) if reference is None
                                  else reference.limit * count_g),
                "impact_threshold_g": None if reference is None else reference.threshold_g,
                "accepted_samples": 0 if reference is None else reference.accepted,
                "pre_cutoff_samples": 0 if reference is None else reference.pre_cutoff,
                "quiet_resets": 0 if reference is None else reference.resets,
                "sample_age_ms": (None if reference is None or reference.last is None
                                  else round((sensor_now - reference.last) * 1000.0, 3)),
                "max_sample_age_ms": (None if self.backend is not None else self.stream_timeout * 1000.0),
                "sample_age_limit_enforced": self.backend is None,
                "configured_max_sample_age_ms": (None if self.backend is None else self.backend.max_age * 1000.0),
                "last_receipt_time_s": None if reference is None else reference.last_receipt_time,
                "receipt_timeout_ms": self.stream_timeout * 1000.0,
                "oldest_batch_age_ms": (None if reference is None or reference.oldest_batch_age is None
                                        else round(reference.oldest_batch_age * 1000.0, 3)),
                "newest_batch_age_ms": (None if reference is None or reference.newest_batch_age is None
                                        else round(reference.newest_batch_age * 1000.0, 3)),
            }

    def _baseline_error(self, reference, sensor_now, phase, result, axis=None):
        self._remember_reference(reference, sensor_now, phase, result, axis)
        detail = describe_reference(self.baseline_status)
        logging.info("accel_homing: %s", detail)
        message = (FAILURES["no_baseline"] if reference is None or reference.require_quiet else
                   "no fresh accelerometer reference before the move")
        return self.printer.command_error("accel_homing: %s; %s. Inspect stationary"
                                          " sensor readings and delivery timing; see ACCEL_HOMING_STATUS"
                                          % (message, detail))

    def _uses_vector_detector(self, axis):
        profile = getattr(self, "experimental_profile", None)
        return (self.filter_settings(axis) != DISABLED
                or isinstance(profile, dict) and profile.get("axis") == axis
                or self.workflows.simple_detection(axis))

    def _configure_experimental(self, attempt):
        profile = getattr(self, "experimental_profile", None)
        observing = getattr(self.workflows, "_experimental_home", None)
        attempt.experimental_observe = (profile is not None or
            bool(observing is not None and observing(attempt.axis)))
        session = getattr(self.workflows, "session", None)
        experiment = session.get("experiment") if isinstance(session, dict) else None
        if (attempt.experimental_observe and isinstance(experiment, dict)
                and experiment.get("impact_metric") == "mapped_axis"):
            if attempt.axis_mapping is None or profile is not None:
                raise self.printer.command_error(
                    "accel_homing: mapped comparison requires its mapped detector without an XYZ profile")
            maximum = experiment.get("max_sample_age_s")
            if (type(maximum) not in (int, float) or not math.isfinite(maximum)
                    or not .001 <= maximum <= .5):
                raise self.printer.command_error("accel_homing: invalid mapped comparison sample age limit")
            if attempt.mapped_compare_max_age_s is None:
                attempt.mapped_compare_max_age_s = maximum
                attempt.experimental_envelope.update(
                    max_sample_age_s=maximum, sample_age_limit_enforced=True,
                    age_observation="current_host_dispatch", detector_metric="mapped_axis")
        if profile is None or attempt.experimental is not None:
            return
        if attempt.axis_mapping is not None:
            raise self.printer.command_error("accel_homing: experimental XYZ profile cannot replace a mapped-axis detector")
        # Ordinary boot/homing never imports the experimental module.
        if __package__:
            from .accel_homing_experiment import validate_profile
        else:
            from accel_homing_experiment import validate_profile
        try:
            frozen = validate_profile(profile, attempt.axis,
                                      attempt.limit_raw * attempt.count_g)
        except (ValueError, TypeError) as exc:
            raise self.printer.command_error("accel_homing: %s" % exc)
        mapping = (self.helper.config.axes_map if self.backend is None
                   else ((0, 1), (1, 1), (2, 1)))
        sensor_weights = [0., 0., 0.]
        for machine_axis, (sensor_axis, _sign) in enumerate(mapping):
            sensor_weights[sensor_axis] = frozen["weights_xyz"][machine_axis]
        attempt.experimental = frozen
        attempt.experimental_weights = tuple(sensor_weights)
        attempt.experimental_limit2 = (frozen["threshold_g"] / attempt.count_g) ** 2
        attempt.experimental_raw_limit2 = attempt.limit_raw * attempt.limit_raw
        attempt.vector_mode = True

    def filter_settings(self, axis):
        return dict(self.notch_profiles[axis])

    def _prepare_notch(self, attempt, reference):
        settings = self.filter_settings(attempt.axis)
        if settings == DISABLED:
            return
        rate = (reference.count - 1) / (reference.last - reference.first)
        try:
            attempt.notch = CausalNotch(settings, rate)
        except ValueError as exc:
            raise self.printer.command_error("accel_homing: %s" % exc)
        self.workflows.check_filter_rate(attempt.axis, rate)

    @staticmethod
    def _filter_metadata(attempt):
        if attempt.notch is None:
            return dict(DISABLED)
        result = attempt.notch.metadata()
        result.update(impact_metric=BeaconAccelHoming._impact_metric(attempt),
                      coordinate_frame="configured_sensor_stream",
                      axis_mapping=(None if attempt.axis_mapping is None else
                                    json.loads(json.dumps(attempt.axis_mapping))))
        return result

    def _filter_packet_valid(self, attempt, params, count, skip=0):
        start, interval = self._batch_timing(params, count)
        rate = attempt.notch.rate
        if interval <= 0:
            return False
        first = start + skip * interval
        if self.backend is None:
            # Clock synchronization may adjust the print-time offset between
            # callbacks. Sensor-clock differences preserve continuity through
            # those adjustments and through the 32-bit clock wrap. A single
            # packet period carries native timestamp jitter; the span of two
            # consecutive packets must still match the filter rate.
            if abs(1.0 / (interval * rate) - 1) > BEACON_BATCH_INTERVAL_TOLERANCE:
                return False
            ticks = params["delta_clock"] / (count - 1.0)
            first_clock = params["start_clock"] + skip * ticks
            end_clock = params["start_clock"] + params["delta_clock"]
            if attempt.filter_last_clock is not None:
                gap = ((first_clock - attempt.filter_last_clock) % 0x100000000) / ticks
                previous_clock, previous_count = attempt.filter_last_packet
                span = ((end_clock - previous_clock) % 0x100000000) / self.beacon_freq
                if (abs(gap - 1) > BEACON_BATCH_INTERVAL_TOLERANCE or span <= 0
                        or not same_rate((previous_count + count - 1) / span, rate)):
                    return False
            attempt.filter_last_packet = (params["start_clock"], count)
            attempt.filter_last_clock = end_clock & 0xFFFFFFFF
        else:
            if not same_rate(1.0 / interval, rate):
                return False
            if (attempt.filter_last_time is not None
                    and abs((first - attempt.filter_last_time) / interval - 1.0) > 0.02):
                # Same acceptance as the offline gentle analysis of decoded
                # batches: one isolated boundary interval may deviate up to
                # twice the rate tolerance if both two-period spans agree.
                tolerance = RATE_TOLERANCE + 1e-8
                boundary = (first - attempt.filter_last_time) * rate
                previous = attempt.filter_last_interval
                if (abs(boundary - 1) > 2 * tolerance or previous is None
                        or any(abs((boundary + neighbor * rate) / 2 - 1) > tolerance
                               for neighbor in (previous, interval))):
                    return False
            attempt.filter_last_interval = interval if count - skip > 1 else None
        attempt.filter_last_time = start + (count - 1) * interval
        return True

    def _reference_noise_limit(self, axis):
        original = BASELINE_NOISE_RATIO * self.threshold_g[axis]
        floor = (min(NATIVE_BASELINE_NOISE_FLOOR, self.threshold_g[axis])
                 if self.backend is None else self.baseline_noise_floor)
        return max(original, floor)

    def _reference_motion_noise(self, reference, bases, axis):
        """Measured envelope for calibration and expanded quiet references."""
        if reference is None or bases is None or reference.raw_index is not None or self._uses_vector_detector(axis):
            return None
        original = BASELINE_NOISE_RATIO * self.threshold_g[axis] / (self.session_scale["scale"] / 1000.0)
        if reference.require_quiet and not any(
                high - low > original for low, high in zip(reference.low, reference.high)):
            return None
        # Calibration omits the quiet-range gate, so its measured uncertainty
        # remains active even if a later impact candidate exceeds that range.
        # The mean need not lie at the midpoint, so half the range is unsafe.
        return tuple(max(abs(low - base), abs(high - base))
                     for low, high, base in zip(reference.low, reference.high, bases))

    def _reference_max_age(self):
        return self.stream_timeout if self.backend is None else None

    def _sample_time_valid(self, sensor_now, when):
        age = sensor_now - when
        return (math.isfinite(age) and age >= -0.005
                and (self.backend is not None or age <= self.stream_timeout))

    def _reference_receiving(self, reference, eventtime):
        return (self.backend is None or (reference.last_receipt_time is not None
                and eventtime - reference.last_receipt_time <= self.stream_timeout))

    def _batch_timing(self, params, count):
        if self.backend is not None and "_sample_start_time_s" in params:
            start, end = params["_sample_start_time_s"], params["_sample_end_time_s"]
            return start, (end - start) / max(count - 1.0, 1.0)
        return (self.clock_to_time(params["start_clock"]),
                params["delta_clock"] / max(count - 1.0, 1.0) / self.beacon_freq)

    def _batch_interval_change_limit(self, interval):
        # Beacon supplies one span for a small packet, not individual sample
        # timestamps. Allow its packet-to-packet period jitter independently
        # of the missing-sample guard. Decoded drivers keep their stricter gate.
        ratio = BEACON_BATCH_INTERVAL_TOLERANCE if self.backend is None else 0.10
        return max(0.000003, interval * ratio)

    def _sample_time_advances(self, when, previous):
        # Interpolating a native packet endpoint and converting the next
        # packet's start clock can differ by floating roundoff at the same
        # MCU tick. Half a tick rejects that duplicate without rejecting an
        # actual one-tick advance. Decoded timestamps keep exact comparisons.
        minimum = 0.5 / self.beacon_freq if self.backend is None else 0.0
        return when - previous > minimum

    def _collect_reference(self, params, data, count, now):
        """Validate sensor time and every axis while no homing move is armed."""
        start, interval = self._batch_timing(params, count)
        if not math.isfinite(interval) or interval <= 0.0 or not math.isfinite(start):
            return "invalid_data"
        sensor_now = self.main_mcu.estimated_print_time(now)
        raw = [axis_values(sample_slice(data, count), index) for index in range(3)]
        decoded = (decode_native_values(tuple(value for row in zip(*raw) for value in row),
                                       *self._native_decode_context(params))
                   if self.backend is None else None)
        with self.lock:
            reference = self.preparation
            if reference is None:
                return None
            if (self.backend is None and self.helper._stream_en
                    and self.helper._scale.get("id") != self.session_scale.get("id")):
                return "scale"
            first_eligible = True
            for number in range(count):
                when = start + number * interval
                if when <= reference.cutoff:
                    reference.pre_cutoff += 1
                    continue
                if self.backend is None:
                    if first_eligible:
                        reference.oldest_batch_age = sensor_now - when
                        reference.newest_batch_age = sensor_now - (start + (count - 1) * interval)
                        first_eligible = False
                if not self._sample_time_valid(sensor_now, when):
                    return "stale_data"
                if reference.last is not None:
                    if when <= reference.last:
                        return "invalid_data"
                    if when - reference.last > 5.0 * interval + 0.000003:
                        return "sample_gap"
                original = tuple(axis[number] for axis in raw)
                values = original if decoded is None else tuple(decoded[number * 3:number * 3 + 3])
                if not all(math.isfinite(value) for value in values):
                    return "invalid_data"
                if reference.raw_index is not None:
                    values = (values[reference.raw_index],)
                    original = original[reference.raw_index]
                reference_error = reference.add(when, values,
                    (original, (params["start_clock"], params["delta_clock"], number, count)))
                if reference_error is not None:
                    return reference_error
                reference.last_receipt_time = now
        self.push_limit.note_delivery("batch", start + (count - 1) * interval)
        return None

    def _handle_move_end(self, hmove):
        diagnostic_time = (self._troubleshoot_now()
                           if getattr(self, "troubleshoot", None) is not None else None)
        attempt, self.pending_move = self.pending_move, None
        if attempt is None or attempt.endstop not in hmove.get_mcu_endstops():
            return
        record = attempt.record
        positions = [sp for sp in getattr(hmove, "stepper_positions", []) if sp.trig_pos is not None]
        record["trigger_position_mm"] = {
            sp.stepper_name: round(sp.trig_pos * sp.stepper.get_step_dist(), 4) for sp in positions}
        travel = self._travel(positions, attempt.axis)
        record["travel_mm"] = None if travel is None else round(abs(travel), 3)
        record["travel_mm_exact"] = None if travel is None else abs(travel)
        record["trigger_travel_mm_signed"] = travel
        record["halt_travel_mm_signed"] = halt = self._travel(positions, attempt.axis, halt=True)
        attempt.halt_delta = self._travel(positions, attempt.axis, halt=True)
        post = (None if travel is None or halt is None or not math.isfinite(halt - travel)
                else round(abs(halt - travel), 3))
        record["post_trigger_mm"] = post
        believed = record.get("believed_distance_to_stop_mm")
        record["believed_minus_trigger_travel_mm"] = (
            None if believed is None or travel is None or not math.isfinite(travel)
            else round(believed - abs(travel), 3))
        record["steady_before_trigger"] = self._steady_before_trigger(attempt, record)
        record["lost_steps"] = self._lost_step_check(attempt, record, travel)
        self.last_pass = attempt
        if attempt.pass_no == 1:
            self.first_pass = attempt
        if getattr(self, "troubleshoot", None) is not None:
            self._troubleshoot_home_end(attempt, hmove, diagnostic_time)
        self.workflows.note_calibration_halt(record, positions)
        self.workflows.check_home_result(record)
        logging.info("beacon_accel_homing: %s, %.4f s after arm", describe(record),
                     record["trigger_after_arm_s"] or 0.0)
        speed = attempt.effective_speed if post is not None and post > POST_TRIGGER_NOTICE_MM else None
        if record.get("result") == "impact" and speed:
            try:
                self.printer.lookup_object("gcode").respond_info(
                    "accel_homing: %s pass %d: after contact the motor was still commanded"
                    " %.2f mm into the stop (about %.0f ms at %.0f mm/s). This is where steps"
                    " are lost. A lower %s reduces it."
                    % (attempt.axis.upper(), attempt.pass_no, post, post / speed * 1000.0, speed,
                       "homing_speed" if attempt.pass_no == 1 else "second_homing_speed"))
            except Exception:
                logging.exception("accel_homing: could not report the post-contact travel")
        if travel is not None:
            travel = abs(travel)
        if attempt.reason != "impact" or travel is None:
            return
        if attempt.pass_no >= 2:
            info = self.session_axes[attempt.axis].get_homing_info()
            # The second touch starts one retract away from the stop. A trigger
            # much later came from somewhere else, for example the end of a
            # second touch that followed an early first trigger.
            dists = [d for d in (info.retract_dist, getattr(info, "min_home_dist", 0.0)) if d]
            if dists and not (min(dists) - SECOND_TOUCH_TOLERANCE <= travel
                              <= max(dists) + SECOND_TOUCH_TOLERANCE):
                raise self.printer.command_error(
                    "beacon_accel_homing: second touch on %s triggered after %.2f mm instead"
                    " of about %.1f mm. The trigger was not at the stop, homing stopped"
                    % (attempt.axis.upper(), travel,
                       min(dists) if travel < min(dists) else max(dists)))

    def _lost_step_shifts(self, axis):
        """Travel of this axis when each of its motors in turn is off by 4 full steps."""
        try:
            kin = self.toolhead.get_kinematics()
            settings = self.printer.lookup_object("configfile").get_status(
                self.reactor.monotonic())["settings"]
            steppers = kin.get_steppers()
            rest = {stepper.get_name(): 0.0 for stepper in steppers}
            origin = kin.calc_position(rest)[AXES[axis]]
            shifts = []
            for stepper in steppers:
                microsteps = settings[stepper.get_name().lower()]["microsteps"]
                moved = dict(rest)
                moved[stepper.get_name()] = 4.0 * microsteps * stepper.get_step_dist()
                shift = abs(kin.calc_position(moved)[AXES[axis]] - origin)
                if math.isfinite(shift) and shift > 1e-9:
                    shifts.append(shift)
            return shifts
        except Exception:
            return []

    def _lost_step_period(self, axis):
        """Travel of this axis when one of its motors is off by 4 full steps, or None."""
        return min(self._lost_step_shifts(axis), default=None)

    def _lost_step_check(self, attempt, record, travel):
        """Compare a home that began at a known position with the motors' step grid.

        A motor that loses steps ends up whole electrical cycles away, 4 full
        steps each. A home whose travel differs from the distance its start
        position gave by one to three of them says so on the console. After a
        confirmation touch the push of the touch before it is known, and a loss
        beyond what that explains is marked, see lost_beyond_push.
        Diagnostic only: nothing about the home changes.
        """
        believed = record.get("believed_distance_to_stop_mm")
        if (attempt.pass_no != 1 or record.get("result") != "impact" or travel is None
                or type(believed) not in (int, float) or not math.isfinite(believed)
                or believed <= 0.0 or not math.isfinite(travel)):
            return None
        difference = abs(travel) - believed
        period = self._lost_step_period(attempt.axis)
        periods = lost_step_periods(difference, period)
        context = self.ordinary_home
        verifying = context is not None and bool(context.get("verifying"))
        if periods is not None and difference < 0.0 and verifying:
            # A touch that stops short of the one before it is a trigger that
            # came late or early; the confirmation judges that.
            periods = None
        result = {"difference_mm": round(difference, 3),
                  "period_mm": None if period is None else round(period, 4), "periods": periods}
        push, beyond = self.start_previous_push, None
        if verifying and type(push) in (int, float) and math.isfinite(push):
            # 2 full steps of every motor that moves the axis; the shifts are for 4 of one.
            half = 0.5 * sum(self._lost_step_shifts(attempt.axis))
            beyond = lost_beyond_push(difference, half, push, attempt.effective_speed)
            result.update(previous_push_mm=push, beyond_push=beyond)
        if periods is not None:
            if beyond:
                # One touch does not tell which of the two triggers was off, or why.
                cause = ("more than the %.2f mm push after the trigger of the touch before explains."
                         " Either the motors pushed into the stop, and lost steps, before one of these"
                         " two touches triggered, or one of them triggered away from the stop. This"
                         " home is taken from its own trigger. If it repeats on every home, see 'Steps"
                         " lost before the trigger'" % push)
            else:
                cause = ("steps were probably lost since that position was set%s. This home is taken"
                         " from its own trigger. See 'The axis loses position or skips steps after"
                         " homing'" % (", most likely while the home before pushed into the stop"
                                       if difference > 0.0 else ""))
            self._notice(
                "accel_homing: %s travelled %.2f mm %s to the stop than its position said (%.2f mm"
                " instead of %.2f mm). %d x 4 full steps of a motor is %.2f mm on this axis: %s in the"
                " troubleshooting guide"
                % (attempt.axis.upper(), abs(difference), "further" if difference > 0.0 else "less",
                   abs(travel), believed, periods, periods * period, cause))
        return result

    def _travel(self, positions, axis, halt=False):
        """Signed distance moved along the homing axis until the trigger (or the
        halt), from the steppers."""
        try:
            kin = self.toolhead.get_kinematics()
            moved = {s.get_name(): 0.0 for s in kin.get_steppers()}
            for sp in positions:
                end = sp.halt_pos if halt else sp.trig_pos
                moved[sp.stepper_name] = (end - sp.start_pos) * sp.stepper.get_step_dist()
            return kin.calc_position(moved)[AXES[axis]]
        except Exception:
            logging.exception("beacon_accel_homing: travel calculation failed")
            return None

    def prepare(self, endstop, print_time):
        axis = endstop.axis
        rail = self.session_axes.get(axis)
        if rail is None or not self.homing_active:
            raise self.printer.command_error(
                "beacon_accel_homing: %s can only be homed with G28" % axis.upper())
        self.passes += 1
        info = rail.get_homing_info()
        max_velocity, accel = self.toolhead.get_max_velocity()
        if not all(math.isfinite(value) and value > 0 for value in
                   (max_velocity, accel, info.speed, info.second_homing_speed)):
            raise self.printer.command_error("accel_homing: homing speed, acceleration"
                                             " and threshold must be finite positive values")
        if self.passes == 1:
            low, high = rail.get_range()
            travel, speed = (high - low) * self.travel_margin, info.speed
            context = self.ordinary_home
            if context is not None and context.get("verifying"):
                # A confirmation touch: the stop cannot be further away than
                # what the touches before it have left of the rail.
                budget = context.get("travel_budget", {}).get(axis)
                if budget is not None:
                    travel = min(travel, budget)
        else:
            retract = max(info.retract_dist, getattr(info, "min_home_dist", 0.0) or 0.0)
            travel, speed = 2.0 * retract + 3.0, info.second_homing_speed
        # The toolhead never moves faster than its max_velocity.
        speed = min(speed, max_velocity)
        if self.backend is not None:
            self.backend.validate_motion_plan(speed, accel, self.printer.command_error)
        # Cruise time plus the time lost while ramping up to speed.
        deadline = print_time + travel / speed + speed / accel + self.watchdog_margin
        if self.backend is not None and not math.isfinite(deadline):
            raise self.printer.command_error("accel_homing: derived homing deadline must be finite")
        count_g = self.session_scale["scale"] / 1000.0
        threshold = self.threshold_g[axis]
        validate_threshold(threshold, axis + "_threshold", self.printer.command_error,
                           self.full_scale_g)
        if not math.isfinite(count_g) or count_g <= 0.0:
            raise self.printer.command_error("accel_homing: active accelerometer scale"
                                             " must be finite and positive")
        limit_raw = threshold / count_g
        if not math.isfinite(limit_raw) or limit_raw <= 0.0:
            raise self.printer.command_error("accel_homing: %s_threshold cannot produce a finite"
                                             " positive trigger limit at the active accelerometer scale"
                                             % axis)
        axis_mapping = self._detection_mapping(axis)
        capture_axes_map = self._capture_axes_mapping()
        projection = self.capture_projection
        if projection is not None and (projection[0] != axis_mapping or projection[1] != capture_axes_map):
            raise self.printer.command_error("accel_homing: selected capture mapping changed before arming")
        vector_mode = axis_mapping is not None or self._uses_vector_detector(axis)
        if vector_mode:
            limit_squared = limit_raw * limit_raw
            if not math.isfinite(limit_squared) or limit_squared <= 0.0:
                raise self.printer.command_error(
                    "accel_homing: %s_threshold cannot produce a finite positive squared XYZ"
                    " trigger limit at the active accelerometer scale" % axis)
        index, map_sign = self._raw_axis(axis)
        if axis_mapping is not None:
            index, map_sign = capture_axes_map[axis_mapping["source_axis"]]
            map_sign *= axis_mapping["sign"]
        direction = self.impact_sign[axis]
        if self.sensor_fault is not None:
            raise self.printer.command_error("accel_homing: %s" % FAILURES[self.sensor_fault])
        eventtime = self.reactor.monotonic()
        now = self.main_mcu.estimated_print_time(eventtime)
        with self.lock:
            reference = self.preparation
            bases = reference.baseline() if reference is not None and reference.axis == axis else None
            if (reference is not None and reference.selected_mapping is not None
                    and (reference.selected_mapping != axis_mapping or reference.raw_index != index)):
                raise self.printer.command_error("accel_homing: selected mapping changed during the homing reference")
            result = ("missing_before_arm" if reference is None else
                      "calibration_reference_outside_trial" if not reference.require_quiet
                      and not (self.workflows.calibration_reference(axis)
                               or self._uses_vector_detector(axis)) else
                      "quiet_window_invalidated_before_arm" if bases is None else
                      "expired_before_arm" if self.backend is None and (reference.last is None
                      or not self._sample_time_valid(now, reference.last)) else
                      "future_before_arm" if reference.last is None
                      or not self._sample_time_valid(now, reference.last) else
                      "no_data_before_arm" if not self._reference_receiving(reference, eventtime) else "ready")
            if result != "ready":
                bases = None
            proof_noise = self._reference_motion_noise(reference, bases, axis)
            self.preparation = None
        if bases is None:
            error = self._baseline_error(reference, now, "before_arm", result, axis)
            self._end_session()
            raise error
        motion_deadline = None
        if self.backend is None and proof_noise is not None:
            timeout = motion_startup_timeout(speed, accel, self.stream_timeout, EARLY_INTERVAL)
            if not math.isfinite(timeout) or not math.isfinite(deadline):
                raise self.printer.command_error("accel_homing: derived native startup"
                                                 " and homing deadlines must be finite")
            motion_deadline = min(deadline, print_time + timeout)
        self._remember_reference(reference, now, "before_arm", "ready", axis)
        beacon_mcu = self.sensor_clock
        attempt = Attempt(endstop, self.passes, print_time,
                          beacon_mcu.print_time_to_clock(print_time) & 0xFFFFFFFF,
                          deadline, beacon_mcu.print_time_to_clock(deadline) & 0xFFFFFFFF,
                          index, map_sign, direction, limit_raw, count_g)
        attempt.vector_mode = vector_mode
        attempt.axis_mapping = axis_mapping
        if getattr(self.workflows, "gentle_homing", False):
            attempt.quality_axis = axis_mapping["source_axis"]
        attempt.capture_axes_map = capture_axes_map
        attempt.capture_sensor_context = json.loads(json.dumps(self.noise_sensor_context(), allow_nan=False))
        if self.backend is not None:
            attempt.driver_axes_map = self.backend.axes_map_snapshot()
        if vector_mode:
            attempt.reference_sampling = {
                "sample_rate_hz": (reference.count - 1) / (reference.last - reference.first),
                "sample_rate_source": "fresh_reference_timestamps",
                "reference_sample_count": reference.count,
                "reference_first_time_s": reference.first, "reference_last_time_s": reference.last,
                "reference_validation": {"source": "live_prepare_reference_check",
                    "clock_domain": "main_mcu_print_time", "result": "ready",
                    "time_s": now, "scheduled_arm_time_s": print_time}}
        self._prepare_notch(attempt, reference)
        reference_quality = self._signal_quality("stationary_reference", count_g,
                                                  mapping=capture_axes_map, selected_axis=attempt.quality_axis)
        for observation in reference._observations:
            if observation is not None:
                reference_quality.observe(*observation)
        attempt.reference_signal_quality = reference_quality.summary()
        attempt.steppers = endstop.get_steppers()
        attempt.bases = bases
        attempt.proof_noise = proof_noise
        attempt.baseline = bases[index]
        attempt.last_samples = list(bases)
        attempt.effective_speed, attempt.effective_accel = speed, accel
        attempt.motion_deadline = motion_deadline
        if self.backend is not None and not attempt.vector_mode:
            attempt.proof_deadline = print_time + self.backend.motion_startup_timeout(speed, accel)
            attempt.proof_method = "full_arm_lower" if proof_noise is not None else "raw_integral"
        if motion_deadline is not None:
            try:
                attempt.proof_step_positions = tuple(
                    stepper.get_past_mcu_position(print_time) for stepper in attempt.steppers)
            except Exception as exc:
                attempt.proof_step_error = type(exc).__name__
        if hasattr(self.toolhead, "get_position"):
            start_position = self.toolhead.get_position()
            attempt.start_position = start_position[AXES[axis]]
            if getattr(self, "troubleshoot", None) is not None:
                try:
                    attempt.troubleshoot_start_position = tuple(start_position)
                except Exception:
                    pass
            attempt.expected_travel = abs(attempt.start_position - info.position_endstop)
        if self.passes == 1:
            attempt.believed_distance = self.start_believed_distance
        self._configure_experimental(attempt)
        if self.passes == 1 and attempt.experimental is None:
            # The start of the move shakes the sensor more than steady travel.
            # Only samples after the ramp has settled use the lower limit.
            attempt.cruise_clock = beacon_mcu.print_time_to_clock(
                print_time + speed / accel + CRUISE_SETTLE) & 0xFFFFFFFF
            # A re-home verifies a trigger, so it keeps the normal threshold.
            # So does an axis whose cruise threshold already fired mid-travel.
            context = self.ordinary_home
            verifying = context is not None and context.get("verifying")
            # Calibration tests its own candidate, whatever ordinary homes showed.
            session = self.workflows.session
            calibrating = isinstance(session, dict) and session.get("mode") == "calibration"
            cruise = (0.0 if verifying or (axis in self.cruise_suspended and not calibrating)
                      else self.workflows.cruise_threshold(axis))
            if cruise and cruise < threshold:
                attempt.cruise_limit_raw = cruise / count_g
        if self.push_limit.enabled(axis):
            raw = None if self.backend is None else self.backend.raw_stop
            path = "raw" if raw is not None and raw.live_for(attempt) else "batch"
            attempt.lease_duration, problem, notice = self.push_limit.check(
                axis, speed, path, checking=raw is not None and raw.checking_for(attempt),
                longest=self.stream_timeout)
            if problem is not None:
                self._end_session()
                raise self.printer.command_error("accel_homing: %s" % problem)
            if notice is not None:
                self._notice(notice)
        return attempt

    def arm(self, attempt):
        if attempt.capture_axes_map is None:
            attempt.capture_axes_map = self._capture_axes_mapping()
        if attempt.capture_sensor_context is None:
            attempt.capture_sensor_context = json.loads(json.dumps(self.noise_sensor_context(), allow_nan=False))
        self._configure_experimental(attempt)
        if self.backend is not None:
            self.backend.raw_stop.prepare(attempt)
        attempt.last_data = self.last_activity = self.reactor.monotonic()
        with self.lock:
            self.tail = None
            self.attempt = attempt
            if self.capture_batches is not None:
                # Bind the capture to this detector instance, never a previous
                # last_pass observed while an already-running sensor streams.
                if self.capture_attempt is not attempt:
                    self.capture_attempts += 1
                self.capture_attempt = attempt
        self.reactor.update_timer(self.watchdog, self.reactor.NOW)
        if getattr(self, "troubleshoot", None) is not None:
            self._troubleshoot_arm(attempt)

    def disarm(self):
        with self.lock:
            attempt, self.attempt = self.attempt, None
            if attempt is not None:
                attempt.done = True
        self.reactor.update_timer(self.watchdog, self.reactor.NEVER)
        self.stall_guard.exit()
        self.last_activity = self.reactor.monotonic()
        if attempt is not None:
            if attempt.reason is None and getattr(self, "contact_timing_observer", None) is not None:
                try:
                    attempt.last_capture_time_at_disarm = self.last_captured_sample_time(attempt)
                except Exception:
                    logging.exception("accel_homing: could not timestamp the final armed batch")
            self._record(attempt)
            self.mcu_trigger.release(attempt)
            self.pending_move = attempt
            if attempt.onset_batch is not None:
                self.tail = attempt
        return attempt

    def finish(self, endstop, attempt, result):
        if getattr(self, "troubleshoot", None) is not None:
            self._troubleshoot_event("endstop_result", axis=endstop.axis,
                pass_no=None if attempt is None else attempt.pass_no,
                arm_print_time_s=None if attempt is None else attempt.arm_time,
                result_code=result, host_monotonic_s=self._troubleshoot_now())
        timed_out = result >= mcu.MCU_trsync.REASON_COMMS_TIMEOUT
        lease = getattr(attempt, "lease", None)
        if lease is not None:
            self.push_limit.finished(attempt, timed_out)
            if timed_out:
                raise self.printer.command_error(
                    "accel_homing: %s on %s, homing stopped. It had no renewal for %.1f ms"
                    " (push limit %.12g mm at %.12g mm/s): the data arrived late or the host"
                    " paused. See ACCEL_HOMING_STATUS"
                    % (FAILURES["push_limit"], endstop.axis.upper(), lease.duration * 1000.0,
                       lease.duration * attempt.effective_speed, attempt.effective_speed))
        if timed_out:
            raise self.printer.command_error("Communication timeout during homing")
        if attempt is not None and attempt.reason in FAILURES:
            detail = ("; " + describe_motion_proof(self._motion_proof_status(attempt))
                      if attempt.reason == "no_motion" else "")
            raise self.printer.command_error(
                "beacon_accel_homing: %s on %s, homing stopped%s"
                % (FAILURES[attempt.reason], endstop.axis.upper(), detail))
        if result != mcu.MCU_trsync.REASON_ENDSTOP_HIT or attempt is None:
            return 0.0
        return self.trigger_time(attempt)

    def trigger_time(self, attempt):
        """Time Klipper takes the trigger position from.

        A toolhead that never moved with the steps was already pressed against
        the stop, so the origin is where the move started. Otherwise it is the
        first accelerometer sample over the threshold."""
        if not attempt.vector_mode and attempt.reason == "impact" and self._motion_state(attempt) is True:
            attempt.reason = "pressed"
            if attempt.record is not None:
                attempt.record["result"] = "pressed"
        if attempt.record is not None:
            attempt.record["moving"] = attempt.moving
            attempt.record["motion_seen"] = attempt.motion_seen or attempt.moving
            if attempt.motion_deadline is not None or self.backend is not None:
                attempt.record["motion_proof"] = self._motion_proof_status(attempt)
        if attempt.reason == "pressed":
            return attempt.arm_time
        if attempt.onset_batch is None:
            return 0.0
        return max(attempt.arm_time, self.onset_time(attempt) - self.onset_lead(attempt))

    def _commanded_speed(self, attempt, print_time, window=COMMAND_WINDOW):
        """Stepper speed along the move at a print time, from the step history."""
        speed = 0.0
        for stepper in attempt.steppers:
            moved = (stepper.get_past_mcu_position(print_time)
                     - stepper.get_past_mcu_position(print_time - window))
            speed = max(speed, abs(moved) * stepper.get_step_dist() / window)
        return speed

    def _measured_speed(self, attempt, proof_state=None):
        """Speed of the toolhead in any direction, integrated from all three axes."""
        sums, dt = ((attempt.sums, attempt.sample_dt) if proof_state is None else
                    (proof_state[0], proof_state[2]))
        scale = attempt.count_g * MM_PER_S2_PER_G * dt
        return sum((v * scale) ** 2 for v in sums) ** 0.5

    def _motion_speed_bounds(self, attempt, proof_state):
        """Integrated speed bounds if disturbance stays within the pre-arm envelope."""
        sums, integrated_count, dt, _end_clock = proof_state
        scale = attempt.count_g * MM_PER_S2_PER_G * dt
        lower = sum((max(0.0, abs(value) - bound * integrated_count) * scale) ** 2
                    for value, bound in zip(sums, attempt.proof_noise)) ** 0.5
        upper = sum(((abs(value) + bound * integrated_count) * scale) ** 2
                    for value, bound in zip(sums, attempt.proof_noise)) ** 0.5
        return lower, upper

    def _append_motion_history(self, attempt, raw, count, start_clock, interval):
        """Keep sample-resolution prefixes; the serial thread never queries steps."""
        if attempt.motion_seen or attempt.moving or attempt.proof_interval_peak >= 0.5 * attempt.effective_speed:
            return True
        with self.lock:
            if attempt.done or attempt is not self.attempt:
                return True
            needed = count + (not attempt.proof_history)
            if len(attempt.proof_history) + needed > NATIVE_PROOF_HISTORY_SAMPLES:
                attempt.proof_overflow = True
                return False
            history = attempt.proof_history
            prefix = attempt.proof_prefix
            number = attempt.proof_history_count
            if not history:
                first = self.clock_to_time(start_clock) - attempt.sample_dt
                history.append((first, number, prefix))
            for position in range(count):
                offset = position * 3
                prefix = tuple(prefix[axis] + raw[offset + axis] - attempt.bases[axis]
                               for axis in range(3))
                number += 1
                when = self.clock_to_time(start_clock + int(round(position * interval)))
                history.append((when, number, prefix))
            attempt.proof_prefix, attempt.proof_history_count = prefix, number
        return True

    def _find_step_epoch(self, attempt, measured_at):
        """Freeze the first actual step-history transition, on the reactor only."""
        if attempt.proof_step_epoch is not None or attempt.proof_step_error is not None:
            return
        if not attempt.proof_step_positions:
            return
        latest = min(measured_at, self.main_mcu.estimated_print_time(self.reactor.monotonic()))
        epochs = []
        try:
            for stepper, initial in zip(attempt.steppers, attempt.proof_step_positions):
                if stepper.get_past_mcu_position(latest) == initial:
                    continue
                low, high = attempt.arm_time, latest
                while high - low > STEP_EPOCH_PRECISION:
                    middle = 0.5 * (low + high)
                    if stepper.get_past_mcu_position(middle) == initial:
                        low = middle
                    else:
                        high = middle
                epochs.append(high)
        except Exception as exc:
            attempt.proof_step_error = type(exc).__name__
            return
        if epochs:
            attempt.proof_step_epoch = min(epochs)

    def _scan_step_motion(self, attempt, measured_at, eventtime):
        """Additional startup evidence, bounded by first steps and the original deadline.

        Prefix differences remove stationary arm-to-motion dwell without
        treating an arbitrary later ringing interval as a new startup.
        Every lower bound uses one complete XYZ interval and its own count.
        """
        if attempt.proof_scan_event == eventtime:
            return
        attempt.proof_scan_event = eventtime
        self._find_step_epoch(attempt, measured_at)
        epoch = attempt.proof_step_epoch
        if (epoch is None or attempt.proof_step_error is not None or attempt.proof_overflow
                or attempt.proof_interval_peak >= 0.5 * attempt.effective_speed):
            return
        with self.lock:
            history = tuple(attempt.proof_history)
        start_min = max(attempt.arm_time, epoch - MOTION_LAG)
        start_max = epoch + MOTION_LAG
        end_max = min(attempt.motion_deadline, epoch + attempt.effective_speed / attempt.effective_accel
                      + MOTION_LAG + attempt.sample_dt)
        origins = [entry for entry in history if start_min <= entry[0] <= start_max]
        budget = NATIVE_PROOF_SCAN_BUDGET
        end_index, start_index = attempt.proof_scan_end, attempt.proof_scan_start
        scale = attempt.count_g * MM_PER_S2_PER_G * attempt.sample_dt
        bounds = attempt.proof_noise
        while end_index < len(history) and budget:
            end_time, end_count, end_sums = history[end_index]
            if end_time > end_max:
                break
            if end_time <= start_min:
                end_index, start_index = end_index + 1, 0
                continue
            while start_index < len(origins) and budget:
                start_time, start_count, start_sums = origins[start_index]
                if start_time >= end_time:
                    break
                number = end_count - start_count
                lower_squared = 0.0
                for axis in range(3):
                    lower = max(0.0, abs(end_sums[axis] - start_sums[axis]) - bounds[axis] * number)
                    lower_squared += (lower * scale) ** 2
                lower = lower_squared ** 0.5
                budget -= 1
                attempt.proof_scan_comparisons += 1
                start_index += 1
                if lower > attempt.proof_interval_peak:
                    attempt.proof_interval_peak = lower
                    attempt.proof_interval = (start_time, end_time, number)
                if lower >= 0.5 * attempt.effective_speed:
                    attempt.proof_scan_end, attempt.proof_scan_start = end_index, start_index
                    return
            if not budget:
                break
            end_index, start_index = end_index + 1, 0
        attempt.proof_scan_end, attempt.proof_scan_start = end_index, start_index

    def _motion_state(self, attempt, eventtime=None):
        """True when the steps run but the toolhead does not move, False once it
        moves with them, None while that cannot be told yet."""
        if attempt.moving:
            return False
        if (attempt.last_end_clock is None or attempt.gap
                or (attempt.motion_deadline is not None
                    and (attempt.proof_overflow or attempt.proof_step_error is not None))):
            # Missing samples leave the integrated speed too low, so a moving
            # toolhead could look pressed. Only an impact can end such a move.
            return None
        proof_state = attempt.proof_state
        if attempt.proof_noise is not None:
            if proof_state is None:
                return None
            _sums, _integrated_count, _dt, end_clock = proof_state
            measured_at = self.clock_to_time(end_clock)
            measured, measured_upper = self._motion_speed_bounds(attempt, proof_state)
            attempt.proof_raw = self._measured_speed(attempt, proof_state)
            attempt.proof_lower, attempt.proof_upper = measured, measured_upper
            attempt.proof_measured_at = measured_at
            if self.backend is None:
                self._scan_step_motion(attempt, measured_at,
                                       self.reactor.monotonic() if eventtime is None else eventtime)
                if attempt.proof_step_error is not None or attempt.proof_overflow:
                    return None
        else:
            measured_at = self.clock_to_time(attempt.last_end_clock)
            measured = self._measured_speed(attempt)
            measured_upper = measured
            if self.backend is not None:
                attempt.proof_raw = attempt.proof_lower = attempt.proof_upper = measured
                attempt.proof_measured_at = measured_at
        commanded = self._commanded_speed(attempt, measured_at - MOTION_LAG)
        # Workflow proof must also work when the configured rail or toolhead
        # velocity limit is below the legacy pressed-start cutoff.  A slightly
        # wider step-history window avoids single-step quantization at very low
        # speeds.  This does not alter Beacon's pressed-start decision below.
        effective = attempt.effective_speed
        if effective is None:
            effective = self.toolhead.get_max_velocity()[0] if self.backend is not None else PRESSED_MIN_SPEED
        proof_min_speed = min(PRESSED_MIN_SPEED, 0.5 * effective)
        window = motion_proof_window(effective)
        proof_commanded = (commanded if window == COMMAND_WINDOW else
                           self._commanded_speed(attempt, measured_at - MOTION_LAG, window))
        # Preserve valid early motion evidence across watchdog/report phases.
        # Unlike the instantaneous test, a historical lower bound must exceed
        # half the full effective speed, never half a later smaller command.
        full_arm_peak = (attempt.proof_noise is not None and effective > 0.0
                         and attempt.proof_speed_peak >= MOVING_RATIO * effective)
        native_interval = (self.backend is None and attempt.proof_noise is not None
                           and attempt.proof_interval_peak >= MOVING_RATIO * effective)
        if self.backend is not None or attempt.proof_noise is not None:
            attempt.proof_commanded = proof_commanded
            attempt.proof_command_eligible = proof_commanded >= proof_min_speed
        if (proof_commanded >= proof_min_speed
                and (measured >= MOVING_RATIO * proof_commanded or full_arm_peak or native_interval)):
            attempt.motion_seen = True
            if attempt.proof_noise is not None:
                attempt.proof_method = ("step_epoch_interval" if native_interval else
                                        "full_arm_peak" if full_arm_peak else "full_arm_lower")
        if self.backend is not None:
            # A generic stream may prove motion at its actual homing speed,
            # but missing motion is never a successful pressed-start home.
            if attempt.motion_seen:
                attempt.moving = True
                return False
            return None
        if commanded < PRESSED_MIN_SPEED:
            return None
        if measured >= MOVING_RATIO * commanded or full_arm_peak or native_interval:
            attempt.moving = True
            return False
        # An uncertain lower bound cannot establish a successful pressed home.
        return True if measured_upper < PRESSED_RATIO * commanded else None

    def _motion_startup_plan(self, attempt):
        speed, accel = self.toolhead.get_max_velocity()
        speed = attempt.effective_speed or speed
        accel = attempt.effective_accel or (min(accel, self.homing_accel)
                                           if self.homing_accel else accel)
        timeout = (motion_startup_timeout(speed, accel, self.stream_timeout, EARLY_INTERVAL)
                   if self.backend is None else self.backend.motion_startup_timeout(speed, accel))
        return speed, accel, timeout

    def _motion_proof_deadline(self, attempt):
        if attempt.motion_deadline is not None:
            return attempt.motion_deadline
        if attempt.proof_deadline is not None:
            return attempt.proof_deadline
        # Standalone replay attempts do not pass through prepare().
        return attempt.arm_time + self._motion_startup_plan(attempt)[2]

    def _check_no_motion(self, attempt, print_time, eventtime=None):
        """Fail-closed startup check for configured or expanded native references.

        The reporting/lag allowance leaves the complete acceleration ramp in
        fresh samples before proof is required.  If proof is still absent,
        stop with an error instead of pushing until the full-travel watchdog.
        """
        self._motion_state(attempt, eventtime)
        if attempt.motion_seen or attempt.moving:
            return False
        deadline = self._motion_proof_deadline(attempt)
        if print_time < deadline:
            return False
        self._fire(attempt, "no_motion", mcu.MCU_trsync.REASON_HOST_REQUEST)
        return True

    def _fire(self, attempt, reason, code):
        diagnostic = None
        try:
            with self.lock:
                # A move that already ended must never stop the next one.
                if attempt.done or attempt is not self.attempt:
                    return
                attempt.done = True
                attempt.reason = reason
                if attempt.stop_sent:
                    # The fast stop already requested it; keep its request time.
                    return
                attempt.stop_sent = True
                if getattr(self, "troubleshoot", None) is None:
                    attempt.endstop.trigger(code)
                else:
                    # Only read the host clock before the existing request.
                    returned = False
                    before = self._troubleshoot_now()
                    try:
                        attempt.endstop.trigger(code)
                        returned = True
                    finally:
                        diagnostic = (before, self._troubleshoot_now(), returned)
            # Preserve the existing observation before the optional sink.
            try:
                attempt.request_time = self.main_mcu.estimated_print_time(self.reactor.monotonic())
            except Exception:
                attempt.request_time = None
        finally:
            if diagnostic is not None:
                self._troubleshoot_stop(attempt, reason, code, *diagnostic)

    def request_stop_early(self, attempt):
        """Send the stop of an armed move without ending its detection.

        The batch detector keeps running on the same samples: it still has to
        find the onset, and still raises every data fault. Serial thread."""
        with self.lock:
            if attempt.done or attempt is not self.attempt or attempt.stop_sent:
                return False
            attempt.stop_sent = True
            attempt.endstop.trigger(mcu.MCU_trsync.REASON_ENDSTOP_HIT)
        try:
            attempt.request_time = self.main_mcu.estimated_print_time(self.reactor.monotonic())
        except Exception:
            attempt.request_time = None
        return True

    def await_early_stop(self):
        attempt = self.attempt
        if attempt is not None and self.backend is not None:
            self.backend.raw_stop.await_validation(attempt)
            self.mcu_trigger.await_validation(attempt)

    def fail_unconfirmed_stop(self, attempt, reason):
        self._fire(attempt, reason, mcu.MCU_trsync.REASON_HOST_REQUEST)

    def _troubleshoot_now(self):
        try:
            return self.reactor.monotonic()
        except Exception:
            return None

    def _troubleshoot_event(self, kind, **fields):
        try:
            recorder = getattr(self, "troubleshoot", None)
            if recorder is not None:
                recorder.record_event(kind, **fields)
        except Exception:
            pass

    def _troubleshoot_arm(self, attempt):
        try:
            self._troubleshoot_event("arm", axis=attempt.axis, pass_no=attempt.pass_no,
                host_monotonic_s=attempt.last_data, arm_print_time_s=attempt.arm_time,
                deadline_print_time_s=attempt.deadline, arm_sensor_clock=attempt.arm_clock,
                sensor_name=self.sensor_name,
                backend="beacon_native" if self.backend is None else self.backend.kind,
                baseline_raw=attempt.bases, count_g=attempt.count_g,
                threshold_raw=attempt.limit_raw, threshold_g=attempt.limit_raw * attempt.count_g,
                raw_axis_index=attempt.index, map_sign=attempt.map_sign,
                vector_mode=attempt.vector_mode, speed_mm_s=attempt.effective_speed,
                signal_filter=self._filter_metadata(attempt),
                accel_mm_s2=attempt.effective_accel,
                start_position_mm=getattr(attempt, "troubleshoot_start_position", None),
                axis_start_position_mm=attempt.start_position,
                proof_start_step_counts=attempt.proof_step_positions,
                reference_signal_quality=attempt.reference_signal_quality)
        except Exception:
            pass

    def _troubleshoot_stop(self, attempt, reason, code, before, after, returned):
        try:
            # estimated_print_time is a local clocksync conversion, not an MCU
            # query. Evaluate it after dispatch using the captured host time.
            print_time = (None if before is None else
                          self.main_mcu.estimated_print_time(before))
            self._troubleshoot_event("stop_request", axis=attempt.axis,
                pass_no=attempt.pass_no, reason=reason, result_code=code,
                arm_print_time_s=attempt.arm_time, arm_sensor_clock=attempt.arm_clock,
                request_before_host_monotonic_s=before,
                request_after_host_monotonic_s=after,
                request_estimated_print_time_s=print_time,
                dispatch_returned=returned,
                onset_print_time_s=(None if attempt.onset_batch is None else self.onset_time(attempt)),
                onset_sample=attempt.onset_sample, onset_batch=attempt.onset_batch,
                timestamp_provenance="host_stop_dispatch; local_main_mcu_clocksync_estimate",
                mcu_halt_print_time_s=None)
        except Exception:
            pass

    def _troubleshoot_onset(self, attempt, params, source):
        try:
            count = sample_count(params["data"])
            first, interval = self._batch_timing(params, count)
            self._troubleshoot_event("threshold_crossing", axis=attempt.axis,
                pass_no=attempt.pass_no,
                arm_print_time_s=attempt.arm_time, arm_sensor_clock=attempt.arm_clock,
                onset_print_time_s=first + attempt.onset_batch[2] * interval,
                onset_sample=attempt.onset_sample, onset_batch=attempt.onset_batch,
                source_sample_count=sample_count(source["data"]),
                threshold_g=attempt.limit_raw * attempt.count_g,
                onset_g=attempt.onset_raw * attempt.count_g,
                vector_mode=attempt.vector_mode,
                sample_time_provenance=("native_sensor_clock" if self.backend is None
                                        else "configured_full_precision_sample_times"))
        except Exception:
            pass

    def _troubleshoot_home_end(self, attempt, hmove, eventtime):
        try:
            positions = []
            for sp in getattr(hmove, "stepper_positions", ()):
                distance = sp.stepper.get_step_dist()
                start, trigger, halt = sp.start_pos, sp.trig_pos, sp.halt_pos
                positions.append({"stepper": sp.stepper_name, "step_distance_mm": distance,
                    "start_steps": start, "trigger_steps": trigger, "halt_steps": halt,
                    "start_mm": None if start is None else start * distance,
                    "trigger_mm": None if trigger is None else trigger * distance,
                    "halt_mm": None if halt is None else halt * distance})
            get_position = getattr(self.toolhead, "get_position", None)
            self._troubleshoot_event("home_end", axis=attempt.axis, pass_no=attempt.pass_no,
                arm_print_time_s=attempt.arm_time, arm_sensor_clock=attempt.arm_clock,
                callback_host_monotonic_s=eventtime, result=attempt.reason,
                steppers=positions, trigger_travel_mm_signed=attempt.record.get("trigger_travel_mm_signed"),
                halt_travel_mm_signed=attempt.record.get("halt_travel_mm_signed"),
                start_position_mm=getattr(attempt, "troubleshoot_start_position", None),
                host_observed_position_mm=None if get_position is None else tuple(get_position()),
                position_provenance="homing_move_end_before_final_coordinate_assignment",
                halt_time_provenance="unavailable; callback_time_is_host_observation_only",
                mcu_halt_print_time_s=None)
        except Exception:
            pass

    def _watchdog(self, eventtime):
        """Data-independent safety net: stops the move if the stream dies or travel runs out."""
        attempt = self.attempt
        if attempt is None or attempt.done:
            return self.reactor.NEVER
        print_time = self.main_mcu.estimated_print_time(eventtime)
        if print_time < attempt.arm_time:
            attempt.last_data = max(attempt.last_data, eventtime)
            return eventtime + WATCHDOG_INTERVAL
        last_data = attempt.last_data
        if eventtime - last_data > self.stream_timeout:
            self._fire(attempt, "no_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
            # Observe only after stop dispatch; do not delay or change the check.
            self._troubleshoot_event("watchdog_no_data", axis=attempt.axis,
                arm_print_time_s=attempt.arm_time, host_monotonic_s=eventtime,
                last_data_host_monotonic_s=last_data, elapsed_s=eventtime - last_data,
                timeout_s=self.stream_timeout, nominal_interval_s=WATCHDOG_INTERVAL,
                evaluation_estimated_print_time_s=print_time)
            return self.reactor.NEVER
        if print_time > attempt.deadline + self.stream_timeout:
            self._fire(attempt, "travel", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return self.reactor.NEVER
        if attempt.vector_mode:
            if (self.backend is None and attempt.vector_unchanged_since is not None
                    and attempt.proof_sample_time is not None
                    and attempt.proof_sample_time - attempt.vector_unchanged_since > 0.025
                    and self._commanded_speed(attempt, attempt.proof_sample_time - MOTION_LAG) >= 40.0):
                self._fire(attempt, "frozen", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return self.reactor.NEVER
            return eventtime + WATCHDOG_INTERVAL
        if attempt.moving:
            return eventtime + WATCHDOG_INTERVAL
        if self.backend is not None:
            if self._check_no_motion(attempt, print_time, eventtime):
                return self.reactor.NEVER
            return eventtime + EARLY_INTERVAL
        if self._check_pressed(attempt, eventtime):
            return self.reactor.NEVER
        if attempt.proof_noise is not None and self._check_no_motion(attempt, print_time, eventtime):
            return self.reactor.NEVER
        return eventtime + EARLY_INTERVAL

    def _check_pressed(self, attempt, eventtime=None):
        """Pressed against the stop: the steps run but the toolhead does not
        move. Stops the move after two checks on different data."""
        if attempt.checked_clock == attempt.last_end_clock:
            return False
        attempt.checked_clock = attempt.last_end_clock
        if self._motion_state(attempt, eventtime) is not True:
            attempt.pressed_checks = 0
            return False
        attempt.pressed_checks += 1
        if attempt.pressed_checks < 2:
            return False
        if not attempt.varied:
            # A live sensor always shows some noise. Identical readings mean a
            # frozen stream, which would make a moving toolhead look pressed and
            # set the origin wherever the move started.
            self._fire(attempt, "frozen", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return True
        self._fire(attempt, "pressed", mcu.MCU_trsync.REASON_ENDSTOP_HIT)
        return True

    # Sample path: Beacon serial thread, every batch (about 400 per second).
    def _batch_hook(self, params):
        trace = None
        if getattr(self, "troubleshoot", None) is not None:
            entry, attempt = self._troubleshoot_now(), self.attempt
            trace = {"stream_generation": self.native_stream_generation,
                     "backend_generation": getattr(self.backend, "generation", None)}
        try:
            try:
                if trace is None:
                    self._inspect(params)
                else:
                    self._inspect_data(params, trace)
            except Exception:
                logging.exception("beacon_accel_homing: batch inspection failed")
                self._sensor_fault("invalid_data")
                if trace is not None:
                    trace["stage"] = "callback_exception"
            if self.helper._stream_en:
                self.saved_handler(params)
        finally:
            if trace is not None:
                self._troubleshoot_inspect(params, trace, attempt, entry, self._troubleshoot_now())

    def _inspect(self, params):
        if getattr(self, "troubleshoot", None) is None:
            return self._inspect_data(params)
        entry = self._troubleshoot_now()
        attempt = self.attempt
        trace = {"stream_generation": self.native_stream_generation,
                 "backend_generation": getattr(self.backend, "generation", None)}
        completed = False
        try:
            result = self._inspect_data(params, trace)
            completed = True
            return result
        finally:
            # Production callback exception handlers must issue their normal
            # fault stop before any rejected-batch diagnostics are appended.
            if completed:
                exit_time = self._troubleshoot_now()
                self._troubleshoot_inspect(params, trace, attempt, entry, exit_time)

    def _troubleshoot_inspect(self, params, trace, attempt, entry, exit_time):
        try:
            fields = {"callback_entry_host_monotonic_s": entry,
                "callback_exit_host_monotonic_s": exit_time,
                "callback_entry_estimated_print_time_s": (None if entry is None else
                    self.main_mcu.estimated_print_time(entry)),
                "callback_time_domain": "host_monotonic",
                "sample_time_domain": "main_mcu_print_time",
                "hardware_receipt_time_available": False,
                "timestamp_provenance": ("native_sensor_clock_and_driver_host_fields"
                    if self.backend is None else "configured_adapter_detector_dispatch"),
                "driver_timestamp_fields": {key: params[key] for key in
                    ("#receive_time", "#sent_time") if key in params},
                "receive_time_field_provenance": ("driver_host_receive_field"
                    if self.backend is None else "adapter_generated_host_time_before_detector"),
                "sensor_fault": self.sensor_fault,
                "axis": None if attempt is None else attempt.axis,
                "pass_no": None if attempt is None else attempt.pass_no,
                "arm_print_time_s": None if attempt is None else attempt.arm_time,
                "stream_generation": trace.get("stream_generation"),
                "backend_generation": trace.get("backend_generation"),
                "attempt_reason": None if attempt is None else attempt.reason,
                "detector_stage": trace.get("stage", "entry"),
                "errors": params.get("errors"), "overflows": params.get("overflows")}
            for label, packet in (("original", params), ("filtered", trace.get("filtered"))):
                if packet is None:
                    continue
                try:
                    count = sample_count(packet["data"])
                    first, interval = self._batch_timing(packet, count)
                    fields.update({label + "_sample_count": count,
                        label + "_first_print_time_s": first,
                        label + "_last_print_time_s": first + max(0, count - 1) * interval,
                        label + "_start_clock": packet["start_clock"],
                        label + "_delta_clock": packet["delta_clock"]})
                except Exception:
                    fields[label + "_bounds_available"] = False
            recorder = getattr(self, "troubleshoot", None)
            if recorder is not None:
                recorder.record_batch("beacon_native" if self.backend is None
                                      else "klipper_batch_detector", **fields)
        except Exception:
            pass

    def _inspect_data(self, params, trace=None):
        native_owned = self.backend is None and (self.stream_on or self.homing_active
            or self.noise_session is not None or self.capture_batches is not None
            or self.attempt is not None or self.tail is not None)
        generation = None
        if native_owned:
            with self.lock:
                generation = self.native_stream_generation
                clips = getattr(self.helper, "_clip_values", None)
                clips = native_clip_limits(clips) if clips is not None else None
                frozen = self.native_stream_clip_values
                if frozen is None:
                    self.native_stream_clip_values = frozen = clips
                params = dict(params, _native_decode_previous=tuple(self.native_decode_previous),
                              _native_clip_values=frozen)
            if clips != frozen:
                self._sensor_fault("scale")
                return
        try:
            if trace is None:
                self._inspect_batch(params)
            else:
                self._inspect_batch(params, trace)
            attempt = self.attempt
            if (attempt is not None and attempt.lease is not None and not attempt.done
                    and attempt.last_end_clock is not None
                    and attempt.last_end_clock != attempt.lease_clock):
                # The detector found this batch quiet: the steppers may run on.
                attempt.lease_clock = attempt.last_end_clock
                self.push_limit.renew(attempt, self.clock_to_time(attempt.last_end_clock))
        finally:
            # Optional raw references are retained only after detector/trigger
            # processing.  Conversion for charts is deferred to stop_capture.
            if self.capture_batches is not None:
                self._capture_batch(params)
            if native_owned:
                raw = flat_values(params["data"])
                if raw:
                    try:
                        decoded = (decode_native_values(raw, *self._native_decode_context(params))
                                   if CLIPPED in raw else raw)
                    except ValueError:
                        self._sensor_fault("invalid_data")
                    else:
                        with self.lock:
                            if self.native_stream_generation == generation:
                                self.native_decode_previous = tuple(decoded[-3:])

    def _sensor_fault(self, reason):
        with self.sensor_fault_lock:
            # A later gap cannot make malformed/stale/driver-error data
            # recoverable while a stationary callback is waiting to be polled.
            if self.noise_session is None or self.sensor_fault in (None, "sample_gap"):
                self.sensor_fault = reason
            reason = self.sensor_fault
        attempt = self.attempt
        if attempt is not None and not attempt.done:
            self._fire(attempt, reason, mcu.MCU_trsync.REASON_HOST_REQUEST)
        if getattr(self, "troubleshoot", None) is not None:
            self._troubleshoot_event("sensor_fault", reason=reason,
                host_monotonic_s=self._troubleshoot_now(),
                arm_print_time_s=None if attempt is None else attempt.arm_time,
                axis=None if attempt is None else attempt.axis,
                pass_no=None if attempt is None else attempt.pass_no)
        # Stop dispatch keeps its original priority. Diagnostics are optional
        # and use snapshots because main-thread cleanup may replace the owner.
        state, token = self.beta_capture, self.beta_motion_capture
        try:
            if state is not None:
                quality = state["quality"]
                quality["fault"] = quality["fault"] or reason
            if token is not None:
                quality = token["window"]["beta_quality"]
                quality["fault"] = quality["fault"] or reason
        except Exception:
            logging.exception("accel_homing: beta fault diagnostics could not be retained")

    def _record_sample_timing_fault(self, phase, sensor_now, oldest, newest,
                                    cutoff=None, reason=None, sample_time=None, max_age=None):
        """Retain the first rejected timestamp separately from prior baseline data."""
        if self.sample_timing_fault is not None:
            return
        if max_age is None:
            max_age = self._reference_max_age()
        if reason is None:
            reason = "too_old" if max_age is not None and sensor_now - oldest > max_age else "future"
        if sample_time is None:
            sample_time = oldest if reason == "too_old" else newest
        window = self.noise_window
        context = ("beta_motion_noise" if self.beta_motion_capture is not None else
                   "stationary_noise" if self.noise_session is not None else
                   "baseline" if self.preparation is not None else
                   "homing" if self.attempt is not None else "stream")
        self.sample_timing_fault = {
            "phase": phase, "context": context, "reason": reason,
            "window": None if window is None else window.get("index"),
            "sensor_now_s": sensor_now, "cutoff_time_s": cutoff,
            "oldest_sample_time_s": oldest, "newest_sample_time_s": newest,
            "rejected_sample_time_s": sample_time,
            "sample_age_ms": round((sensor_now - sample_time) * 1000.0, 3),
            "oldest_batch_age_ms": round((sensor_now - oldest) * 1000.0, 3),
            "newest_batch_age_ms": round((sensor_now - newest) * 1000.0, 3),
            "max_sample_age_ms": None if max_age is None else max_age * 1000.0,
            "sample_age_limit_enforced": self.backend is None,
            "max_future_ms": 5.0,
        }
        logging.info("accel_homing: sample timing fault %s",
                     json.dumps(self.sample_timing_fault, sort_keys=True))

    def _inspect_batch(self, params, trace=None):
        if self.noise_session is not None:
            if trace is not None:
                trace["stage"] = "noise_window"
            self._inspect_noise_batch(params)
            return
        data = params["data"]
        count = sample_count(data)
        if count < 2:
            return
        now = params.get("#receive_time") or self.reactor.monotonic()
        attempt = self.attempt
        experimental = attempt is not None and attempt.experimental is not None
        comparison = attempt is not None and attempt.mapped_compare_max_age_s is not None
        current_age_check = experimental or comparison
        if self.backend is None and not current_age_check:
            self.last_batch = now
        if trace is not None:
            trace["stage"] = "unarmed" if attempt is None else "armed"
        if attempt is None:
            if self.tail is not None:
                self._track_impact(self.tail, params, data, count)
            if self.homing_active:
                if self.preparation is not None:
                    reason = self._collect_reference(params, data, count, now)
                    if reason is not None:
                        self._sensor_fault(reason)
                        if self.backend is not None:
                            return
                if self.backend is not None:
                    self.last_batch = now
                if not getattr(self.workflows, "gentle_homing", False):
                    self.recent.append(data)
            return
        if self.backend is None and not current_age_check:
            attempt.last_data = now
        if attempt.done:
            if trace is not None:
                trace["stage"] = "after_stop"
            self._track_impact(attempt, params, data, count)
            return
        helper = self.helper
        if (self.backend is None and self.stream_alone and helper._stream_en
                and helper._scale.get("id") != self.session_scale.get("id")):
            self._fire(attempt, "scale", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return
        start_clock = params["start_clock"]
        interval = params["delta_clock"] / (count - 1.0)
        source_params, source_skip, source_count = params, 0, count
        expanded_native = self.backend is None and attempt.proof_noise is not None
        strict_native = self.backend is None and (expanded_native or attempt.vector_mode)
        # The configured adapter validates full-precision source rows first.
        # Direct detector replays still validate before refreshing liveness.
        direct_generic = self.backend is not None and "_sample_start_time_s" not in params
        strict = strict_native or direct_generic or current_age_check
        width = 3 if isinstance(data, tuple) else 6
        if ((strict and (not math.isfinite(interval) or interval <= 0.0))
                or (direct_generic and len(data) % width)):
            self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return
        if not clock_after(start_clock, attempt.arm_clock):
            # A delivered batch can contain both a pre-enable transient and
            # the first real impact. Preserve every sample at/after arm,
            # including a single remaining sample, instead of dropping it.
            skip = int(math.ceil(((attempt.arm_clock - start_clock) & 0xFFFFFFFF) / interval))
            if skip >= count:
                if trace is not None:
                    trace["stage"] = "before_arm"
                return
            width = 3 if isinstance(data, tuple) else 6
            data = data[skip * width:]
            count -= skip
            source_skip = skip
            start_clock = (start_clock + int(round(skip * interval))) & 0xFFFFFFFF
            params = dict(params, data=data, start_clock=start_clock,
                          delta_clock=int(round((count - 1) * interval)))
            if self.backend is not None and "_sample_start_time_s" in params:
                source_time, source_interval = self._batch_timing(source_params, source_count)
                params["_sample_start_time_s"] = source_time + skip * source_interval
        if trace is not None:
            trace["filtered"] = params
            trace["stage"] = "eligible_after_arm"
        if attempt.experimental_observe:
            # Reference homes record the same envelope without changing their
            # ordinary age policy. Candidate homes enforce the profile below.
            observed_start, observed_interval = self._batch_timing(source_params, source_count)
            observed_start += source_skip * observed_interval
            observed_end = observed_start + (count - 1) * observed_interval
            observed_now = self.main_mcu.estimated_print_time(self.reactor.monotonic())
            envelope = attempt.experimental_envelope
            if envelope["first_eligible_sample"] is None:
                envelope["first_eligible_sample"] = (source_params["start_clock"],
                    source_params["delta_clock"], source_skip, source_count)
                envelope["first_eligible_after_arm_s"] = observed_start - attempt.arm_time
            oldest_age, newest_age = observed_now - observed_start, observed_now - observed_end
            if all(math.isfinite(v) for v in (oldest_age, newest_age)):
                envelope["eligible_batches"] += 1
                for key, age in (("max_oldest_eligible_age_s", oldest_age),
                                 ("max_newest_eligible_age_s", newest_age)):
                    if envelope[key] is None or age > envelope[key]:
                        envelope[key] = age
                envelope["future_sample_seen"] |= newest_age < -.005
        if strict:
            if self.backend is None:
                start_time = self.clock_to_time(start_clock)
                end_time = self.clock_to_time(start_clock + params["delta_clock"])
            else:
                start_time, sample_interval = self._batch_timing(params, count)
                end_time = start_time + (count - 1) * sample_interval
            if current_age_check:
                start_time, end_time = observed_start, observed_end
            # Driver receipt time can predate detector dispatch. Only this
            # opt-in path checks age at the actual current host observation.
            sensor_now = self.main_mcu.estimated_print_time(
                self.reactor.monotonic() if current_age_check else now)
            if not all(math.isfinite(value) for value in (start_time, end_time, sensor_now)):
                self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            if current_age_check:
                attempt.experimental_age_oldest = sensor_now - start_time
                attempt.experimental_age_newest = sensor_now - end_time
            age_limit = (attempt.experimental["max_age_s"] if experimental else
                         attempt.mapped_compare_max_age_s if comparison else
                         self.stream_timeout if self.backend is None else None)
            if ((age_limit is not None and sensor_now - start_time > age_limit)
                    or end_time - sensor_now > 0.005):
                self._fire(attempt, "stale_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            advance = (None if attempt.last_end_clock is None else
                       (start_clock - attempt.last_end_clock) & 0xFFFFFFFF)
            if advance is not None and not 0 < advance < 0x80000000:
                self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
        if attempt.first_clock is None:
            if attempt.bases is None:
                # Standalone detector replay uses no homing lifecycle. The
                # production prepare() path always supplies a validated one.
                attempt.bases = self._baseline()
            attempt.first_clock = start_clock
            attempt.sample_dt = interval / self.beacon_freq
            if strict_native or self.backend is not None:
                attempt.proof_first_sample_time = self.clock_to_time(start_clock)
            if attempt.bases is None:
                self._fire(attempt, "no_baseline", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            attempt.baseline = attempt.bases[attempt.index]
            attempt.last_samples = list(attempt.bases)
            if ((start_clock - attempt.arm_clock) & 0xFFFFFFFF
                    > params["delta_clock"] + GAP_SAMPLES * interval):
                attempt.gap = True
        elif (attempt.last_end_clock is not None
              and (start_clock - attempt.last_end_clock) & 0xFFFFFFFF > GAP_SAMPLES * interval):
            attempt.gap = True
        if clock_after(start_clock, attempt.deadline_clock):
            self._fire(attempt, "travel", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return
        if attempt.cruise_clock is not None and clock_after(start_clock, attempt.cruise_clock):
            if attempt.cruise_limit_raw is not None:
                attempt.limit_raw, attempt.cruise_limit_raw = attempt.cruise_limit_raw, None
                attempt.cruise_active = True
            # Count a batch peak only once it is CRUISE_PEAK_EXCLUSION older than
            # the newest batch, so the build-up of a contact is never included.
            queue = attempt.cruise_queue
            cutoff = start_clock - self.cruise_exclusion
            while queue and (len(queue) > CRUISE_PEAK_QUEUE or clock_after(cutoff, queue[0][0])):
                peak = queue.popleft()[1]
                if attempt.cruise_peak is None or peak > attempt.cruise_peak:
                    attempt.cruise_peak = peak
            attempt.cruise_measuring = True
        data = sample_slice(data, count)
        params = dict(params, data=data)
        raw = (data if isinstance(data, tuple) else memoryview(data).cast("h") if NATIVE_LE
               else [v for sample in SAMPLE.iter_unpack(data) for v in sample])
        if strict and not all(math.isfinite(value) for value in raw):
            self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return
        if self.backend is None and CLIPPED in raw:
            decoded = decode_native_values(flat_values(source_params["data"]),
                                           *self._native_decode_context(source_params))
            raw = decoded[source_skip * 3:source_skip * 3 + count * 3]
            if source_skip:
                params["_native_decode_previous"] = tuple(decoded[source_skip * 3 - 3:source_skip * 3])
        if self.backend is not None or current_age_check:
            attempt.last_data = self.last_batch = now
        if trace is not None:
            trace["stage"] = "validated_detector_input"
        if attempt.vector_mode:
            if attempt.gap:
                self._fire(attempt, "sample_gap", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            if attempt.first_armed_sample is None:
                attempt.first_armed_sample = (source_params["start_clock"], source_params["delta_clock"],
                                              source_skip, source_count)
            if attempt.notch is not None:
                if not self._filter_packet_valid(attempt, source_params, source_count, source_skip):
                    self._fire(attempt, "filter_rate", mcu.MCU_trsync.REASON_HOST_REQUEST)
                    return
                if attempt.filter_first_sample is None:
                    attempt.filter_first_sample = (source_params["start_clock"], source_params["delta_clock"],
                                                   source_skip, source_count)
            if experimental:
                self._inspect_experimental(attempt, params, raw, count, source_params, source_skip)
            else:
                self._inspect_vector(attempt, params, raw, count, source_params, source_skip)
            return
        values = raw[attempt.index::3]
        top, bottom = max(values), min(values)
        if top != bottom:
            attempt.varied = True
        base = attempt.baseline
        above, below = top - base, base - bottom
        pos, neg = (above, below) if attempt.map_sign > 0 else (below, above)
        direction = 0
        level = max(pos, neg)
        if level <= attempt.limit_raw:
            # Quiet batch: keep the cheap statistics only. Noise peaks count one
            # batch late, so the rising edge right before an impact is not noise.
            pending_pos, pending_neg, pending_level = attempt.pending_noise
            if pending_pos > attempt.noise_pos:
                attempt.noise_pos = pending_pos
            if pending_neg > attempt.noise_neg:
                attempt.noise_neg = pending_neg
            if pending_level > attempt.noise_checked:
                attempt.noise_checked = pending_level
            attempt.pending_noise = (pos, neg, level)
            sums, bases = attempt.sums, attempt.bases
            # One new list, so the watchdog never reads a half-updated set.
            sums = attempt.sums = [sums[0] + sum(raw[0::3]) - bases[0] * count,
                                   sums[1] + sum(raw[1::3]) - bases[1] * count,
                                   sums[2] + sum(raw[2::3]) - bases[2] * count]
            end_clock = start_clock + params["delta_clock"]
            if attempt.proof_noise is not None:
                previous = attempt.proof_state
                integrated_count = count + (0 if previous is None else previous[1])
                # Serial-reader and watchdog threads see one coherent sample
                # count and sums. N*dt includes the first integrated sample.
                attempt.proof_state = (tuple(sums), integrated_count, attempt.sample_dt, end_clock)
                attempt.proof_sample_time = self.clock_to_time(end_clock)
                peak_deadline = (attempt.motion_deadline if expanded_native else attempt.proof_deadline)
                if (not attempt.gap and peak_deadline is not None
                        and attempt.proof_sample_time <= peak_deadline):
                    lower, _upper = self._motion_speed_bounds(attempt, attempt.proof_state)
                    if lower > attempt.proof_speed_peak:
                        attempt.proof_speed_peak = lower
                        attempt.proof_speed_peak_time = attempt.proof_sample_time
                if expanded_native and not self._append_motion_history(attempt, raw, count, start_clock, interval):
                    self._fire(attempt, "proof_overflow", mcu.MCU_trsync.REASON_HOST_REQUEST)
                    return
            attempt.last_end_clock = end_clock
            if attempt.cruise_measuring:
                attempt.cruise_queue.append((end_clock, level))
            if self.backend is not None and attempt.proof_noise is None:
                attempt.proof_sample_time = self.clock_to_time(end_clock)
            attempt.last_samples = [raw[-3], raw[-2], raw[-1]]
            if not direction:
                # Retain signed travel diagnostics; impact acceptance uses
                # absolute reference-subtracted values in either direction.
                speed = (sums[attempt.index] * attempt.map_sign * attempt.count_g
                         * MM_PER_S2_PER_G * attempt.sample_dt)
                if attempt.proof_noise is not None:
                    uncertainty = (attempt.proof_noise[attempt.index] * integrated_count
                                   * attempt.count_g * MM_PER_S2_PER_G * attempt.sample_dt)
                    if speed - uncertainty >= AUTO_DIRECTION_SPEED:
                        attempt.auto_direction = -1
                    elif speed + uncertainty <= -AUTO_DIRECTION_SPEED:
                        attempt.auto_direction = 1
                elif abs(speed) >= AUTO_DIRECTION_SPEED:
                    attempt.auto_direction = -1 if speed > 0 else 1
            self._observe_response(attempt, params, flat_values(params["data"]), count)
            return
        self._onset(attempt, params, values, count, source_params, source_skip)

    def _inspect_experimental(self, attempt, params, raw, count, source_params, source_skip):
        """Scalar XYZ loop: no per-sample tuples, slices, generators or sqrt.

        A raw strong impact dispatches on its first sample. The lower weighted
        route needs two consecutive qualifying samples at most 1ms apart; its
        trigger position is the second sample, never the earlier evidence.
        """
        bx, by, bz = attempt.bases
        wx, wy, wz = attempt.experimental_weights
        limit2, raw_limit2 = attempt.experimental_limit2, attempt.experimental_raw_limit2
        start, interval = self._batch_timing(source_params, sample_count(source_params["data"]))
        start += source_skip * interval
        pending = attempt.experimental_pending_time
        window = attempt.experimental["confirmation_s"]
        previous_x, previous_y, previous_z = attempt.last_samples
        peak2 = 0.
        for position in range(count):
            offset = position * 3
            x, y, z = raw[offset], raw[offset + 1], raw[offset + 2]
            when = start + position * interval
            changed = x != previous_x or y != previous_y or z != previous_z
            if changed or attempt.vector_unchanged_since is None:
                attempt.vector_unchanged_since = when
                attempt.varied = attempt.varied or changed
            previous_x, previous_y, previous_z = x, y, z
            dx, dy, dz = x - bx, y - by, z - bz
            x2, y2, z2 = dx * dx, dy * dy, dz * dz
            raw2 = x2 + y2 + z2
            if not math.isfinite(raw2):
                self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            route = None
            if raw2 >= raw_limit2:
                route = "raw_bypass"
            elif wx * x2 + wy * y2 + wz * z2 >= limit2:
                if pending is not None and 0 < when - pending <= window + 1e-12:
                    route = "weighted_confirmed"
                else:
                    pending = when
                    attempt.experimental_evidence_time = when
                    attempt.experimental_evidence_sample = (
                        source_params["start_clock"], source_params["delta_clock"],
                        position + source_skip, sample_count(source_params["data"]))
            else:
                pending = None
                attempt.experimental_evidence_time = None
                attempt.experimental_evidence_sample = None
            if route is not None:
                attempt.onset_batch = (params["start_clock"], params["delta_clock"], position, count)
                attempt.onset_sample = (source_params["start_clock"], source_params["delta_clock"],
                                       position + source_skip, sample_count(source_params["data"]))
                attempt.onset_raw = math.sqrt(raw2)
                attempt.experimental_route = route
                attempt.experimental_decision_time = when
                if route == "raw_bypass":
                    attempt.experimental_evidence_time = when
                    attempt.experimental_evidence_sample = attempt.onset_sample
                onset_clock = params["start_clock"] + int(round(position * params["delta_clock"] / max(count - 1, 1)))
                attempt.impact_until = (onset_clock + self.impact_window) & 0xFFFFFFFF
                self._fire(attempt, "impact", mcu.MCU_trsync.REASON_ENDSTOP_HIT)
                if getattr(self, "troubleshoot", None) is not None:
                    self._troubleshoot_onset(attempt, params, source_params)
                self._track_impact(attempt, params, raw, count)
                return
            if raw2 > peak2:
                peak2 = raw2
        attempt.experimental_pending_time = pending
        peak = math.sqrt(peak2)
        attempt.noise_checked = max(attempt.noise_checked, peak)
        attempt.noise_pos = max(attempt.noise_pos, peak)
        attempt.last_end_clock = params["start_clock"] + params["delta_clock"]
        attempt.proof_sample_time = start + (count - 1) * interval
        attempt.last_samples = [previous_x, previous_y, previous_z]
        self._observe_response(attempt, params, flat_values(params["data"]), count)

    def _inspect_vector(self, attempt, params, raw, count, source_params, source_skip):
        """First mapped-component crossing; explicit legacy modes use XYZ magnitude."""
        if not all(math.isfinite(value) for value in raw):
            self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
            return
        limit2 = attempt.limit_raw * attempt.limit_raw
        peak = 0.0
        previous = tuple(attempt.last_samples)
        mapped = attempt.axis_mapping is not None
        before2 = (attempt.last_level2 if self._follows_last_batch(attempt, params["start_clock"])
                   else None)
        for position in range(count):
            xyz = tuple(raw[3 * position:3 * position + 3])
            changed = (xyz[attempt.index] != previous[attempt.index]
                       if attempt.quality_axis is not None else xyz != previous)
            if changed or attempt.vector_unchanged_since is None:
                attempt.varied = attempt.varied or changed
                interval = params["delta_clock"] / max(1, count - 1)
                attempt.vector_unchanged_since = self.clock_to_time(
                    params["start_clock"] + int(round(position * interval)))
            previous = xyz
            try:
                if mapped:
                    value = xyz[attempt.index] - attempt.baseline
                    if attempt.notch is not None:
                        value = attempt.notch.process_axis(value, attempt.index)
                    level2 = value * value
                elif attempt.notch is None:
                    # Preserve disabled legacy arithmetic at threshold edges.
                    level2 = sum((value - base) ** 2 for value, base in zip(xyz, attempt.bases))
                else:
                    delta = attempt.notch.process(tuple(v - b for v, b in zip(xyz, attempt.bases)))
                    level2 = sum(value * value for value in delta)
            except ValueError:
                self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            if not math.isfinite(level2):
                self._fire(attempt, "invalid_data", mcu.MCU_trsync.REASON_HOST_REQUEST)
                return
            if level2 >= limit2:
                attempt.onset_batch = (params["start_clock"], params["delta_clock"], position, count)
                attempt.onset_sample = (source_params["start_clock"], source_params["delta_clock"],
                                        position + source_skip, sample_count(source_params["data"]))
                attempt.onset_raw = math.sqrt(level2)
                if self.trigger_interpolation and before2 is not None:
                    attempt.onset_fraction = crossing_fraction(
                        math.sqrt(before2), attempt.onset_raw, attempt.limit_raw)
                interval = params["delta_clock"] / max(1, count - 1)
                onset_clock = params["start_clock"] + int(round(position * interval))
                attempt.impact_until = (onset_clock + self.impact_window) & 0xFFFFFFFF
                self._fire(attempt, "impact", mcu.MCU_trsync.REASON_ENDSTOP_HIT)
                if getattr(self, "troubleshoot", None) is not None:
                    self._troubleshoot_onset(attempt, params, source_params)
                if attempt.notch is not None:
                    attempt.impact_peak = attempt.onset_raw
                self._track_impact(attempt, params, raw, count, vector_start=position + 1)
                return
            peak = max(peak, math.sqrt(level2))
            before2 = level2
        attempt.last_level2 = before2
        # Noise peaks count one batch late, as on the scalar path, so the rise
        # right before an impact is not noise. Calibration sizes the saved
        # threshold from this reading.
        pending = attempt.pending_noise[2]
        attempt.noise_checked = max(attempt.noise_checked, pending)
        attempt.noise_pos = max(attempt.noise_pos, pending)
        attempt.pending_noise = (peak, 0.0, peak)
        attempt.last_end_clock = params["start_clock"] + params["delta_clock"]
        if attempt.cruise_measuring:
            attempt.cruise_queue.append((attempt.last_end_clock, peak))
        attempt.proof_sample_time = self.clock_to_time(attempt.last_end_clock)
        attempt.last_samples = list(previous)
        self._observe_response(attempt, params, flat_values(params["data"]), count)

    def _onset(self, attempt, params, values, count, source_params=None, source_skip=0):
        base, map_sign = attempt.baseline, attempt.map_sign
        for position, raw in enumerate(values):
            value = (raw - base) * map_sign
            if abs(value) > attempt.limit_raw:
                break
        else:
            return
        start_clock = params["start_clock"]
        attempt.onset_batch = (start_clock, params["delta_clock"], position, count)
        if self.trigger_interpolation:
            before = (abs(values[position - 1] - base) if position else
                      abs(attempt.last_samples[attempt.index] - base)
                      if self._follows_last_batch(attempt, start_clock) else None)
            attempt.onset_fraction = crossing_fraction(before, abs(value), attempt.limit_raw)
        # Constant-size sample identity only; conversion and capture inspection
        # remain after the trigger. Arm trimming must refer to the original
        # packet retained by _inspect's finally block, including its last row.
        source = params if source_params is None else source_params
        attempt.onset_sample = (source["start_clock"], source["delta_clock"],
                                position + source_skip, sample_count(source["data"]))
        attempt.onset_raw = abs(value)
        attempt.impact_until = (start_clock + self.impact_window) & 0xFFFFFFFF
        self._fire(attempt, "impact", mcu.MCU_trsync.REASON_ENDSTOP_HIT)
        if getattr(self, "troubleshoot", None) is not None:
            self._troubleshoot_onset(attempt, params, source)
        self._track_impact(attempt, params, None, count, values)

    def _track_impact(self, attempt, params, data, count, values=None, vector_start=0):
        """Largest reading shortly after the onset, for status."""
        if attempt.impact_until is None or not clock_after(attempt.impact_until, params["start_clock"]):
            return
        original = params.get("data")
        if original is not None:
            original = flat_values(sample_slice(original, count))
            self._observe_response(attempt, params, original, count)
            if self.backend is None and CLIPPED in original:
                decoded = decode_native_values(original, *self._native_decode_context(params))
                if attempt.vector_mode:
                    data = decoded
                elif values is None:
                    values = decoded[attempt.index::3]
        if attempt.vector_mode:
            raw = (data if isinstance(data, (tuple, list, memoryview)) else
                   [v for row in SAMPLE.iter_unpack(sample_slice(data, count)) for v in row])
            if attempt.notch is not None:
                if vector_start == 0 and not self._filter_packet_valid(attempt, params, count):
                    attempt.filter_tail_error = "filter_rate"
                    return
                peak = attempt.impact_peak
                for n in range(vector_start * 3, count * 3, 3):
                    try:
                        if attempt.axis_mapping is not None:
                            level = abs(attempt.notch.process_axis(
                                raw[n + attempt.index] - attempt.baseline, attempt.index))
                        else:
                            delta = attempt.notch.process(tuple(raw[n + a] - attempt.bases[a] for a in range(3)))
                            level = math.sqrt(sum(value * value for value in delta))
                    except ValueError:
                        attempt.filter_tail_error = "invalid_data"
                        return  # Tail diagnostics cannot undo an already dispatched stop.
                    peak = max(peak, level)
            elif attempt.axis_mapping is not None:
                peak = max(abs(raw[n + attempt.index] - attempt.bases[attempt.index])
                           for n in range(0, count * 3, 3))
            else:
                peak = max(math.sqrt(sum((raw[n + axis] - attempt.bases[axis]) ** 2
                                         for axis in range(3))) for n in range(0, count * 3, 3))
        else:
            if values is None:
                values = axis_values(sample_slice(data, count), attempt.index)
            top, bottom = max(values), min(values)
            peak = max(top - attempt.baseline, attempt.baseline - bottom)
        if peak > attempt.impact_peak:
            attempt.impact_peak = peak
            if attempt.record is not None:
                attempt.record["impact_peak_g"] = round(peak * attempt.count_g, 2)

    def _baseline(self):
        totals, counts = [0, 0, 0], [0, 0, 0]
        for data in list(self.recent):
            for index in range(3):
                values = [v for v in axis_values(sample_slice(data, sample_count(data)), index)
                          if self.backend is not None or v != CLIPPED]
                totals[index] += sum(values)
                counts[index] += len(values)
        if min(counts) < BASELINE_MIN_SAMPLES:
            return None
        return tuple(t / c for t, c in zip(totals, counts))

    def onset_time(self, attempt):
        if getattr(attempt, "experimental", None) is not None and attempt.experimental_decision_time is not None:
            return attempt.experimental_decision_time
        start_clock, delta_clock, position, count = attempt.onset_batch
        start = self.clock_to_time(start_clock)
        end = self.clock_to_time(start_clock + delta_clock)
        return start + (end - start) * position / max(count - 1, 1)

    def onset_lead(self, attempt):
        """Seconds before the onset sample at which the reading crossed the threshold.

        The onset sample is the first one over the threshold, so the crossing
        lies up to one sample period before it. The position of the home is
        taken there; every record and capture keeps the sample itself.
        """
        fraction = getattr(attempt, "onset_fraction", 0.0)
        if not fraction or getattr(attempt, "experimental", None) is not None:
            return 0.0
        start_clock, delta_clock, position, count = attempt.onset_batch
        period = ((self.clock_to_time(start_clock + delta_clock) - self.clock_to_time(start_clock))
                  / (count - 1) if count > 1 else attempt.sample_dt)
        if not math.isfinite(period) or period <= 0.0:
            return 0.0
        return min(max(fraction, 0.0), 1.0) * period

    def _follows_last_batch(self, attempt, start_clock):
        """Whether this batch starts one sample after the newest quiet one ended."""
        if attempt.last_end_clock is None or attempt.sample_dt <= 0.0:
            return False
        step = (start_clock - attempt.last_end_clock) & 0xFFFFFFFF
        return 0 < step <= 1.5 * attempt.sample_dt * self.beacon_freq

    def _velocity(self, attempt):
        """Speed along the homing axis before the impact, integrated from the
        accelerometer (machine frame of Beacon's axes map)."""
        if attempt.vector_mode or attempt.last_end_clock is None:
            return None
        return (attempt.sums[attempt.index] * attempt.map_sign * attempt.count_g
                * MM_PER_S2_PER_G * attempt.sample_dt)

    # Reporting
    def noise_sensor_context(self):
        """Stable, serializable sensor identity for a transient noise seed."""
        if self.helper is None or self.toolhead is None or self.main_mcu is None:
            raise self.printer.command_error("accel_homing: accelerometer is not connected")
        mapping = ([(0, 1), (1, 1), (2, 1)] if self.backend is not None
                   else self.helper.config.axes_map)
        if (not isinstance(mapping, (tuple, list)) or len(mapping) != 3
                or any(not isinstance(pair, (tuple, list)) or len(pair) != 2
                       or pair[0] not in (0, 1, 2) or pair[1] not in (-1, 1)
                       for pair in mapping)
                or len({pair[0] for pair in mapping}) != 3):
            raise self.printer.command_error("accel_homing: invalid accelerometer axes map")
        scale = self.scale
        count_g = scale["scale"] / 1000.0
        full_scale = self._full_scale_g(scale)
        if (not math.isfinite(count_g) or count_g <= 0.0
                or (full_scale is not None and
                    (not math.isfinite(full_scale) or full_scale <= 0.0))):
            raise self.printer.command_error("accel_homing: invalid accelerometer range")
        driver_map = (getattr(self.backend.sensor, "axes_map", None)
                      if self.backend is not None else mapping)
        context = {"sensor": self.sensor_name,
                   "backend": "beacon_raw" if self.backend is None else self.backend.kind,
                   "coordinate_frame": "configured_sensor_stream",
                   "scale_id": scale.get("id"), "scale_name": scale.get("name"),
                   "count_g": count_g, "full_scale_g": full_scale,
                   "capture_axes_map": mapping, "sensor_axes_map": driver_map,
                   "sensor_rate_hz": (getattr(self.backend.sensor, "data_rate", None)
                                      if self.backend is not None else None)}
        try:
            return json.loads(json.dumps(context, allow_nan=False))
        except (TypeError, ValueError):
            raise self.printer.command_error("accel_homing: invalid accelerometer context")

    def _noise_shared_client(self):
        if self.backend is None:
            return bool(self.helper._stream_en)
        for name in ("clients", "client_cbs"):
            clients = getattr(self.helper, name, None)
            if isinstance(clients, dict):
                clients = list(clients)
            if isinstance(clients, (tuple, list, set)) and any(
                    not any(client is own for own in self.owned_sensor_clients)
                    and client is not self.backend.client and not getattr(client, "closed", False)
                    for client in clients):
                return True
        return False

    def start_noise_measurement(self, axis_mapping=None):
        """Own only a stationary sensor subscription; never enable or move motors."""
        context = self.noise_sensor_context()
        if (self.homing_active or self.attempt is not None or self.stream_on
                or self.noise_session is not None or self.capture_batches is not None
                or (self.backend is not None and self.backend.active)):
            raise self.printer.command_error("accel_homing: sensor or homing capture is busy")
        if self._noise_shared_client():
            raise self.printer.command_error("accel_homing: noise measurement requires an exclusive sensor stream")
        session = {"context": context, "sensor": self.sensor, "helper": self.helper,
                   "helper_scale": dict(self.helper._scale) if self.backend is None else None,
                   "generation": self.operation_generation,
                   "windows_started": 0, "retries": 0}
        if axis_mapping is not None:
            mapped = validate_axis_mapping(axis_mapping)
            native_axis, native_sign = context["capture_axes_map"][mapped["source_axis"]]
            session["sample_map"] = ((native_axis, native_sign * mapped["sign"]),)
            session["projection"] = {"sample_layout": "mapped_axis_v1",
                                     "sample_columns": ["time_s", "mapped_axis_g"],
                                     "impact_metric": "mapped_axis", "axis_mapping": mapped}
        self.noise_session = session
        with self.lock:
            # A prior home's peak tail must not be extended by stationary data.
            self.tail = None
            self.recent.clear()
            self.preparation = None
        self.last_batch = None
        try:
            self._start_stream()
            if (self.session_scale != self.scale
                    or self.noise_sensor_context() != context):
                raise self.printer.command_error("accel_homing: sensor context changed while starting noise measurement")
        except Exception:
            self.stop_noise_measurement()
            raise
        return context

    def stop_noise_measurement(self):
        self.noise_session = None
        with self.lock:
            self.noise_window = None
        if self.helper is not None:
            self._stop_stream()

    def _check_noise_session(self, session):
        if (self.noise_session is not session or self.sensor is not session["sensor"]
                or self.helper is not session["helper"]
                or self.operation_generation != session["generation"] or not self.stream_on
                or self.homing_active or self.attempt is not None
                or self.beta_capture is not None or self.beta_motion_capture is not None
                or (self.backend is not None and not self.backend.active)):
            raise self.printer.command_error("accel_homing: noise measurement cancelled or disconnected")
        if (self._noise_shared_client() or self.noise_sensor_context() != session["context"]
                or self.session_scale != self.scale
                or (self.backend is None and self.helper._scale != session["helper_scale"])):
            raise self.printer.command_error("accel_homing: sensor scale, mapping or client changed during noise measurement")

    def collect_noise_window(self, check_running, duration=1.0, recover_transient=False,
                             on_acquisition_fault=None):
        """Collect a complete window; opt-in retries discard all failed-window data.

        The beta stationary reference remains strict by default. Ordinary noise
        workflows explicitly opt in, without changing any moving detector path.
        """
        session = self.noise_session
        if session is None or not math.isfinite(duration) or duration != 1.0:
            raise self.printer.command_error("accel_homing: noise measurement requires a one-second session")
        retries, failures, expected_fault = 0, [], None
        while True:
            check_running()
            with self.lock, self.sensor_fault_lock:
                self._check_noise_session(session)
                # A callback or cancellation may have changed the fault while
                # the main thread reported the retry. Clear only our exact
                # recoverable latch while installing its replacement window.
                if self.sensor_fault != expected_fault:
                    raise self.printer.command_error("accel_homing: noise measurement: %s" %
                                                     FAILURES.get(self.sensor_fault, "acquisition fault changed before retry"))
                started = self.reactor.monotonic()
                session["windows_started"] += 1
                window = {"index": session["windows_started"],
                          "cutoff": self.main_mcu.estimated_print_time(started),
                          "duration": duration, "samples": [], "last": None,
                          "interval": None, "complete": False, "changed": False,
                          "last_receipt_time": None}
                self.sensor_fault = None
                self.noise_window = window
                if self.backend is not None:
                    if self.backend.fault == expected_fault:
                        self.backend.fault = None
                    self.backend.prepare_reference()
            try:
                capture = self._collect_noise_window(session, window, check_running, started)
                if failures:
                    capture["acquisition_faults"] = list(failures)
                    capture["acquisition_attempts"] = retries + 1
                return capture
            except _NoiseAcquisitionFailure as exc:
                check_running()
                self._check_noise_session(session)
                will_retry = (recover_transient and retries < NOISE_WINDOW_RETRIES
                              and session["retries"] < NOISE_SESSION_RETRIES)
                diagnostic = {"reason": exc.reason, "message": str(exc),
                              "window": window["index"], "window_attempt": retries + 1,
                              "cutoff_time_s": window["cutoff"],
                              "discarded_sample_count": len(window["samples"]),
                              "first_sample_time_s": (window["samples"][0][0]
                                                      if window["samples"] else None),
                              "last_sample_time_s": window["last"],
                              "will_retry": will_retry,
                              "window_retry_limit": NOISE_WINDOW_RETRIES,
                              "session_retry_limit": NOISE_SESSION_RETRIES,
                              "window_retries": retries + int(will_retry),
                              "session_retries": session["retries"] + int(will_retry),
                              **window.get("fault_details", {})}
                failures.append(diagnostic)
                logging.info("accel_homing: stationary acquisition fault %s",
                             json.dumps(diagnostic, sort_keys=True))
                if on_acquisition_fault is not None:
                    on_acquisition_fault(dict(diagnostic))
                if not will_retry:
                    suffix = "; stationary noise retry budget exhausted" if recover_transient else ""
                    raise self.printer.command_error(str(exc) + suffix)
                # Reporting can yield or cancel. The next iteration validates
                # ownership/context again before clearing any stream fault.
                check_running()
                self._check_noise_session(session)
                retries += 1
                session["retries"] += 1
                expected_fault = exc.latched_fault

    def _collect_noise_window(self, session, window, check_running, started):
        try:
            while True:
                check_running()
                now = self.reactor.monotonic()
                self._check_noise_session(session)
                if self.noise_window is not window:
                    raise self.printer.command_error("accel_homing: stationary noise window ownership changed")
                if self.sensor_fault is not None:
                    if self.sensor_fault == "sample_gap":
                        raise _NoiseAcquisitionFailure("sample_gap",
                            "accel_homing: noise measurement: %s" % FAILURES["sample_gap"],
                            latched_fault="sample_gap")
                    raise self.printer.command_error("accel_homing: noise measurement: %s" % FAILURES[self.sensor_fault])
                with self.lock:
                    complete, last = window["complete"], window["last"]
                if complete:
                    if not window["changed"]:
                        raise self.printer.command_error("accel_homing: noise readings are identical; a live sensor cannot be established")
                    samples = window["samples"]
                    if len(samples) < BASELINE_MIN_SAMPLES:
                        raise self.printer.command_error("accel_homing: insufficient noise samples")
                    return {"samples": samples, "dropped": 0, "fault": None,
                            **session.get("projection", {}),
                            "cutoff_time_s": window["cutoff"],
                            **window["signal_quality"].summary(),
                            "_noise_context": session["context"]}
                if self.backend is None:
                    sensor_now = self.main_mcu.estimated_print_time(now)
                    if last is not None and sensor_now - last > self.stream_timeout:
                        self._record_sample_timing_fault(
                            "noise_wait", sensor_now, last, last,
                            cutoff=window["cutoff"], reason="too_old", sample_time=last,
                            max_age=self.stream_timeout)
                        raise _NoiseAcquisitionFailure("no_fresh_data",
                            "accel_homing: noise measurement stopped receiving fresh samples")
                else:
                    receipt = window.get("last_receipt_time")
                    if receipt is not None and now - receipt > self.stream_timeout:
                        window["fault_details"] = {"phase": "noise_wait",
                            "last_receipt_time_s": receipt, "receipt_now_s": now,
                            "receipt_timeout_s": self.stream_timeout}
                        raise _NoiseAcquisitionFailure("no_fresh_data",
                            "accel_homing: noise measurement stopped receiving validated samples")
                if now - started > window["duration"] + STREAM_START_TIMEOUT:
                    raise _NoiseAcquisitionFailure("acquisition_timeout",
                        "accel_homing: noise measurement acquisition timeout")
                self.reactor.pause(now + 0.005)
        finally:
            with self.lock:
                if self.noise_window is window:
                    self.noise_window = None

    def _inspect_noise_batch(self, params):
        """Validate native and decoded stationary batches independently of homing."""
        window = self.noise_window
        if window is None or window["complete"] or self.sensor_fault is not None:
            return
        session = self.noise_session
        quality = window.get("beta_quality")
        if quality is not None:
            quality["packet_count"] += 1
        if (self._noise_shared_client() or self.noise_sensor_context() != session["context"]
                or self.session_scale != self.scale
                or self.sensor is not session["sensor"] or self.helper is not session["helper"]
                or (self.backend is None and self.helper._scale != session["helper_scale"])):
            self._sensor_fault("scale")
            return
        if any(params.get(key, 0) for key in ("errors", "overflows")):
            self._sensor_fault("data_error")
            return
        data = params["data"]
        width = 3 if isinstance(data, tuple) else 6
        count = sample_count(data)
        if count < 2 or len(data) % width:
            self._sensor_fault("invalid_data")
            return
        start, interval = self._batch_timing(params, count)
        minimum_rate = 800.0 if self.backend is None else self.backend.min_rate * 0.98
        if (not math.isfinite(start) or not math.isfinite(interval) or interval <= 0.0
                or 1.0 / interval < minimum_rate):
            self._sensor_fault("sample_rate")
            return
        interval_change_limit = self._batch_interval_change_limit(interval)
        now = self.reactor.monotonic()
        sensor_now = self.main_mcu.estimated_print_time(now)
        if quality is not None:
            self._update_beta_quality_times(quality, start, interval, count, sensor_now)
        max_age = self._reference_max_age()
        mapping = session.get("sample_map", session["context"]["capture_axes_map"])
        selected = session.get("projection", {}).get("axis_mapping")
        count_g = session["context"]["count_g"]
        full_scale = session["context"]["full_scale_g"]
        sensor_axes = (selected["source_axis"],) if selected else range(3)
        raw = [axis_values(data, index) for index, _ in mapping]
        decoded = raw
        if self.backend is None:
            previous, clips = self._native_decode_context(params)
            decoded = [decode_clips(channel, (previous[index],), native_clip_limits(clips))
                       if CLIPPED in channel else channel
                       for channel, (index, _) in zip(raw, mapping)]
        with self.lock:
            if self.noise_window is not window:
                return
            if "signal_quality" not in window:
                window["signal_quality"] = self._signal_quality(
                    "beta_motion" if window["duration"] is None else "noise_window", count_g,
                    selected_axis=selected["source_axis"] if selected else None)
            for number in range(count):
                when = start + number * interval
                if when <= window["cutoff"]:
                    continue
                if not self._sample_time_valid(sensor_now, when):
                    self._record_sample_timing_fault(
                        "noise_batch", sensor_now, start, start + (count - 1) * interval,
                        cutoff=window["cutoff"],
                        reason="too_old" if max_age is not None and sensor_now - when > max_age else "future",
                        sample_time=when)
                    self._sensor_fault("stale_data")
                    return
                if window["last"] is not None:
                    gap = when - window["last"]
                    if not self._sample_time_advances(when, window["last"]):
                        self._sensor_fault("invalid_data")
                        return
                    if (gap > 5.0 * interval + 0.000003
                            or (window["interval"] is not None
                                and abs(interval - window["interval"]) > interval_change_limit)):
                        if quality is not None:
                            quality["gap_observations"] += 1
                        window["fault_details"] = {
                            "phase": "noise_batch", "backend": "beacon_raw" if self.backend is None else self.backend.kind,
                            "gap_s": gap, "gap_limit_s": 5.0 * interval + 0.000003,
                            "sample_interval_s": interval,
                            "previous_sample_interval_s": window["interval"],
                            "interval_change_limit_s": interval_change_limit,
                            "rejected_sample_time_s": when, "sensor_now_s": sensor_now,
                            "batch_start_clock": params["start_clock"],
                            "batch_delta_clock": params["delta_clock"],
                            "batch_sample_count": count}
                        self._sensor_fault("sample_gap")
                        return
                raw_components = tuple(channel[number] for channel in raw)
                measured = tuple(channel[number] for channel in decoded)
                if not all(math.isfinite(value) for value in measured):
                    if quality is not None:
                        quality["clipped_axis_values"] += sum(value == CLIPPED for value in measured) if self.backend is None else 0
                        quality["saturation_axis_values"] += sum(
                            abs(value * count_g) >= full_scale for value in measured) if full_scale is not None else 0
                    self._sensor_fault("invalid_data")
                    return
                if len(window["samples"]) >= self.capture_limit:
                    self._sensor_fault("proof_overflow")
                    return
                identity = (params["start_clock"], params["delta_clock"], number, count)
                for sensor_axis, raw_value in zip(sensor_axes, raw_components):
                    window["signal_quality"].observe_axis(sensor_axis, raw_value, identity)
                if quality is not None:
                    quality["clipped_axis_values"] += sum(value == CLIPPED for value in raw_components) if self.backend is None else 0
                    quality["saturation_axis_values"] += sum(
                        (self.backend is not None or value != CLIPPED)
                        and abs(value * count_g) >= full_scale for value in raw_components) if full_scale is not None else 0
                components = tuple(value * sign * count_g for value, (_, sign) in zip(measured, mapping))
                if window["samples"] and components != window["samples"][0][1:]:
                    window["changed"] = True
                window["samples"].append((when,) + components)
                if quality is not None:
                    quality["sample_count"] += 1
                window["last"], window["interval"] = when, interval
                window["last_receipt_time"] = now
                self.last_batch = now
                if (window["duration"] is not None
                        and when - window["samples"][0][0] + 0.000000001 >= window["duration"]):
                    window["complete"] = True
                    return

    @staticmethod
    def _new_beta_quality(context):
        return {"sensor_context": context, "packet_count": 0, "sample_count": 0,
                "min_sample_rate_hz": None, "max_sample_rate_hz": None,
                "maximum_packet_sample_age_s": None, "gap_observations": 0,
                "clipped_axis_values": 0, "saturation_axis_values": 0, "fault": None}

    @staticmethod
    def _update_beta_quality_times(quality, start, interval, count, sensor_now):
        if all(math.isfinite(value) for value in (start, interval, sensor_now)) and interval > 0:
            rate = 1.0 / interval
            quality["min_sample_rate_hz"] = min(quality["min_sample_rate_hz"] or rate, rate)
            quality["max_sample_rate_hz"] = max(quality["max_sample_rate_hz"] or rate, rate)
            quality["maximum_packet_sample_age_s"] = max(
                quality["maximum_packet_sample_age_s"] if quality["maximum_packet_sample_age_s"] is not None else
                sensor_now - start, sensor_now - start)

    def beta_capture_diagnostics(self):
        """Bounded current/last beta metadata for same-command console reports."""
        try:
            state, token = self.beta_capture, self.beta_motion_capture
            if state is not None:
                summary = {**state["quality"], "phase": "beta_home", "cancelled": state["cancelled"],
                           "first_sample_time_s": state["first_sample_time_s"],
                           "last_sample_time_s": state["last_sample_time_s"],
                           "stop_response": state["stop_response"], "capture_dropped": self.capture_dropped}
            elif token is not None:
                window = token["window"]
                summary = {**window["beta_quality"], "phase": "beta_motion",
                           "first_sample_time_s": window["samples"][0][0] if window["samples"] else None,
                           "last_sample_time_s": window["last"], "capture_dropped": 0,
                           "baseline_sample_count": len(token["baseline_samples"]),
                           "baseline_first_sample_time_s": token["baseline_samples"][0][0],
                           "baseline_last_sample_time_s": token["baseline_samples"][-1][0]}
            else:
                summary = self.beta_last_diagnostics
            return json.loads(json.dumps(summary, allow_nan=False))
        except Exception:
            return {"diagnostics_available": False}

    def start_beta_motion_capture(self, check_running, axis_mapping=None):
        """Acquire a fresh offset, then an independent validated moving trace."""
        check_running()
        if self.beta_motion_capture is not None or self.beta_capture is not None:
            raise self.printer.command_error("accel_homing: beta capture is already active")
        self.beta_last_diagnostics = {"phase": "beta_motion_start"}
        context = (self.start_noise_measurement() if axis_mapping is None
                   else self.start_noise_measurement(axis_mapping=axis_mapping))
        session = self.noise_session
        self.beta_last_diagnostics = {"phase": "beta_stationary_reference", "sensor_context": context}
        try:
            baseline = self.collect_noise_window(check_running, 1.0)
            check_running()
            rows = tuple(baseline["samples"])
            reference_signal = json.loads(json.dumps({key: baseline[key] for key in (
                "amplitude_limited", "excess_amplitude_unknown", "peak_semantics", "signal_scope",
                "native_clip_decode", "range_limit_axis_values", "range_limit_axis_counts",
                "clipped_axis_values", "clipped_axis_counts") if key in baseline}))
            reference_signal["signal_scope"] = "stationary_reference"
            if reference_signal.get("native_clip_decode"):
                reference_signal["native_clip_decode"]["scope"] = "stationary_reference"
            if axis_mapping is not None:
                offset = math.fsum(row[1] for row in rows) / len(rows)
            else:
                offset = tuple(math.fsum(row[index] for row in rows) / len(rows) for index in (1, 2, 3))
            cutoff = self.main_mcu.estimated_print_time(self.reactor.monotonic())
            window = {"index": session["windows_started"] + 1, "cutoff": cutoff,
                      "duration": None, "samples": [], "last": None, "interval": None,
                      "complete": False, "changed": False, "last_receipt_time": None,
                      "beta_quality": self._new_beta_quality(context)}
            token = {"session": session, "window": window, "sensor_context": context,
                     "generation": self.operation_generation, "baseline_samples": rows,
                     "reference_signal_quality": reference_signal,
                     "baseline_g": offset, "capture_cutoff_time_s": cutoff,
                     "sample_rate_hz": (len(rows) - 1) / (rows[-1][0] - rows[0][0]),
                     "started": self.reactor.monotonic()}
            with self.lock:
                self.noise_window = window
                self.beta_motion_capture = token
            return token
        except Exception:
            self.beta_last_diagnostics.update(fault=self.sensor_fault,
                                              sample_timing_fault=self.sample_timing_fault)
            if self.noise_session is session:
                try:
                    self.stop_noise_measurement()
                except Exception:
                    logging.exception("accel_homing: beta reference stream cleanup failed")
            raise

    def _check_beta_motion_capture(self, token, check_running):
        check_running()
        session, window = token["session"], token["window"]
        if (self.beta_motion_capture is not token or self.noise_session is not session
                or self.noise_window is not window or self.operation_generation != token["generation"]
                or self._noise_shared_client() or self.noise_sensor_context() != token["sensor_context"]
                or self.session_scale != self.scale or self.sensor is not session["sensor"]
                or self.helper is not session["helper"]
                or (self.backend is None and self.helper._scale != session["helper_scale"])):
            raise self.printer.command_error("accel_homing: beta moving capture was interrupted or changed context")
        if self.sensor_fault is not None:
            raise self.printer.command_error("accel_homing: beta moving capture: %s" % FAILURES[self.sensor_fault])
        now = self.reactor.monotonic()
        last = window["last"]
        if self.backend is None:
            missing = ((last is None and now - token["started"] > STREAM_START_TIMEOUT)
                       or (last is not None and self.main_mcu.estimated_print_time(now) - last > self.stream_timeout))
        else:
            receipt = window.get("last_receipt_time")
            missing = ((receipt is None and now - token["started"] > STREAM_START_TIMEOUT)
                       or (receipt is not None and now - receipt > self.stream_timeout))
        if missing:
            raise self.printer.command_error("accel_homing: beta moving capture stopped receiving fresh samples")

    def stop_beta_motion_capture(self, token, check_running):
        """Close this subscription and return its validated moving samples."""
        try:
            self._check_beta_motion_capture(token, check_running)
            window = token["window"]
            end = token.get("motion_end_time_s")
            if end is not None:
                if type(end) not in (int, float) or not math.isfinite(end):
                    raise self.printer.command_error("accel_homing: beta motion end time must be finite")
                deadline = self.reactor.monotonic() + STREAM_START_TIMEOUT
                while window["last"] is None or window["last"] < end:
                    self._check_beta_motion_capture(token, check_running)
                    now = self.reactor.monotonic()
                    if now >= deadline:
                        raise self.printer.command_error("accel_homing: beta moving capture does not cover motion end")
                    self.reactor.pause(now + 0.005)
            with self.lock:
                rows = tuple(window["samples"])
                signal = window["signal_quality"].summary()
            if token["reference_signal_quality"].get("amplitude_limited"):
                signal.update(amplitude_limited=True, excess_amplitude_unknown=True)
            if len(rows) < BASELINE_MIN_SAMPLES or not window["changed"]:
                raise self.printer.command_error("accel_homing: beta moving capture is insufficient or frozen")
            baseline = token["baseline_samples"]
            return {"samples": rows, "baseline_g": token["baseline_g"], "dropped": 0,
                    **token["session"].get("projection", {}),
                    **signal,
                    "reference_signal_quality": token["reference_signal_quality"],
                    "fault": None, "sensor_context": token["sensor_context"],
                    "_noise_context": token["sensor_context"],
                    "baseline_first_sample_time_s": baseline[0][0],
                    "baseline_last_sample_time_s": baseline[-1][0],
                    "baseline_sample_count": len(baseline), "sample_rate_hz": token["sample_rate_hz"],
                    "capture_cutoff_time_s": token["capture_cutoff_time_s"],
                    "first_sample_time_s": rows[0][0], "last_sample_time_s": rows[-1][0],
                    "raw_samples_validated": True,
                    "beta_capture_diagnostics": self.beta_capture_diagnostics()}
        finally:
            if self.beta_motion_capture is token:
                self.beta_last_diagnostics = self.beta_capture_diagnostics()
                self.beta_motion_capture = None
                if self.noise_session is token["session"]:
                    failed = sys.exc_info()[0] is not None
                    try:
                        self.stop_noise_measurement()
                    except Exception:
                        if not failed:
                            raise
                        logging.exception("accel_homing: beta moving stream cleanup failed")

    def start_capture(self, beta=False):
        """Capture one requested workflow in memory; no streaming or motion."""
        beta_context = None
        projection = None
        if getattr(self.workflows, "gentle_homing", False):
            axis = getattr(self.workflows, "home_axis", None)
            if axis not in AXES:
                raise self.printer.command_error("accel_homing: gentle capture requires a selected homing axis")
            projection = (self._detection_mapping(axis), self._capture_axes_mapping())
        if beta:
            if self._noise_shared_client() or self.beta_motion_capture is not None:
                raise self.printer.command_error("accel_homing: beta home requires an exclusive sensor capture")
            beta_context = self.noise_sensor_context()
        with self.lock:
            if self.capture_batches is not None:
                raise self.printer.command_error("accel_homing: capture already active")
            self.capture_batches = []
            self.capture_decode_contexts = []
            self.capture_decode_previous = tuple(self.native_decode_previous)
            self.capture_samples = self.capture_dropped = 0
            self.capture_baseline = None
            self.capture_projection = projection
            self.capture_attempt = None
            self.capture_attempts = 0
            if beta:
                self.beta_capture = {"context": beta_context, "generation": self.operation_generation,
                                     "sensor": self.sensor, "helper": self.helper,
                                     "helper_scale": dict(self.helper._scale) if self.backend is None else None,
                                     "first_sample_time_s": None, "last_sample_time_s": None,
                                     "interval_s": None, "fault": None, "cancelled": False,
                                     "tail_retained": False, "stop_response": None,
                                     "quality": self._new_beta_quality(beta_context)}

    def _inspect_beta_capture_batch(self, state, params):
        """Validate original raw rows after detection, before clip decoding."""
        reason = None
        quality = state["quality"]
        quality["packet_count"] += 1
        try:
            context = state["context"]
            if (state["cancelled"] or self.operation_generation != state["generation"]
                    or self.sensor is not state["sensor"] or self.helper is not state["helper"]
                    or self._noise_shared_client() or self.noise_sensor_context() != context
                    or self.session_scale != self.scale
                    or (self.backend is None and self.helper._scale != state["helper_scale"])):
                reason = "scale"
            elif any(params.get(key, 0) for key in ("errors", "overflows")):
                reason = "data_error"
            else:
                data = params["data"]
                count = sample_count(data)
                width = 3 if isinstance(data, tuple) else 6
                if count < 2 or len(data) % width:
                    reason = "invalid_data"
                else:
                    start, interval = self._batch_timing(params, count)
                    now = self.main_mcu.estimated_print_time(self.reactor.monotonic())
                    self._update_beta_quality_times(quality, start, interval, count, now)
                    rate = 800.0 if self.backend is None else self.backend.min_rate * 0.98
                    if (not all(math.isfinite(value) for value in (start, interval, now))
                            or interval <= 0 or 1.0 / interval < rate):
                        reason = "sample_rate"
                    elif (not self._sample_time_valid(now, start)
                          or start + (count - 1) * interval - now > 0.005):
                        reason = "stale_data"
                    elif (state["last_sample_time_s"] is not None
                          and (not self._sample_time_advances(start, state["last_sample_time_s"])
                               or start - state["last_sample_time_s"] > 5 * interval + 0.000003
                               or abs(interval - state["interval_s"]) > self._batch_interval_change_limit(interval))):
                        reason = "sample_gap"
                        quality["gap_observations"] += 1
                    else:
                        raw = [axis_values(sample_slice(data, count), index) for index in range(3)]
                        full_scale, count_g = context["full_scale_g"], context["count_g"]
                        quality["clipped_axis_values"] += sum(value == CLIPPED for channel in raw for value in channel) if self.backend is None else 0
                        quality["saturation_axis_values"] += sum(
                            math.isfinite(value) and (self.backend is not None or value != CLIPPED)
                            and abs(value * count_g) >= full_scale for channel in raw for value in channel) if full_scale is not None else 0
                        if any(not math.isfinite(value) for channel in raw for value in channel):
                            reason = "invalid_data"
                        else:
                            if state["first_sample_time_s"] is None:
                                state["first_sample_time_s"] = start
                            state["last_sample_time_s"] = start + (count - 1) * interval
                            state["interval_s"] = interval
                            quality["sample_count"] += count
        except Exception:
            reason = "invalid_data"
        if reason is not None:
            state["fault"] = state["fault"] or reason
            quality["fault"] = quality["fault"] or reason
            # Never invoke _fire while holding the non-reentrant capture lock.
            if (self.beta_capture is state and self.capture_batches is not None
                    and self.operation_generation == state["generation"] and not state["cancelled"]):
                self._sensor_fault(reason)

    def finish_beta_home_capture(self, check_running):
        """Observe queue completion and collect a bounded diagnostic tail only."""
        state = self.beta_capture
        if state is None or self.capture_batches is None or not state["tail_retained"]:
            raise self.printer.command_error("accel_homing: no completed beta home capture for a response tail")
        boundary = self.main_mcu.estimated_print_time(self.reactor.monotonic())
        state["stop_response"] = {"boundary_source": "host_observed_queue_completion",
                                  "boundary_time_s": boundary, "window_s": IMPACT_WINDOW,
                                  "complete": False, "available": False}
        deadline = self.reactor.monotonic() + STREAM_START_TIMEOUT
        try:
            while True:
                check_running()
                if (self.beta_capture is not state or state["cancelled"]
                        or self.operation_generation != state["generation"]):
                    raise self.printer.command_error("accel_homing: beta response capture was interrupted")
                if state["fault"] or self.sensor_fault is not None:
                    raise self.printer.command_error("accel_homing: beta response capture has a sensor fault")
                last = state["last_sample_time_s"]
                if last is not None and last >= boundary + IMPACT_WINDOW:
                    state["stop_response"].update(available=True, complete=True)
                    break
                now = self.reactor.monotonic()
                if now >= deadline:
                    state["stop_response"].update(
                        available=last is not None and last >= boundary,
                        reason="bounded_tail_incomplete")
                    break
                self.reactor.pause(now + 0.005)
        except Exception:
            if self.beta_capture is state:
                try:
                    self._stop_stream()
                except Exception:
                    logging.exception("accel_homing: beta response stream cleanup failed")
            raise

    def _capture_batch(self, params):
        data = params["data"]
        count = sample_count(data)
        state = self.beta_capture
        if count < 2:
            if state is not None:
                state["fault"] = state["fault"] or "invalid_data"
                if (self.beta_capture is state and self.operation_generation == state["generation"]
                        and not state["cancelled"]):
                    self._sensor_fault("invalid_data")
            return
        if state is not None:
            self._inspect_beta_capture_batch(state, params)
        overflow = False
        with self.lock:
            if self.capture_batches is None:
                return
            if self.beta_capture is not state:
                return
            if self.capture_samples + count > self.capture_limit:
                self.capture_dropped += count
                overflow = True
                if state is not None:
                    state["fault"] = state["fault"] or "capture_overflow"
            else:
                selected_index = None
                if self.capture_projection is not None:
                    selected, axes = self.capture_projection
                    selected_index = axes[selected["source_axis"]][0]
                retained = data if selected_index is None else tuple(axis_values(data, selected_index))
                self.capture_batches.append((params["start_clock"], params["delta_clock"],
                                             retained, self.session_scale["scale"] / 1000.0))
                context = None
                if self.backend is None:
                    seed = tuple(params.get("_native_decode_previous", self.capture_decode_previous))
                    clips = params.get("_native_clip_values", getattr(self.helper, "_clip_values", None))
                    clips = native_clip_limits(clips) if clips is not None else None
                    if selected_index is None:
                        context = (seed, clips)
                        raw = flat_values(data)
                        try:
                            self.capture_decode_previous = tuple(decode_native_values(raw, seed, clips)[-3:])
                        except ValueError:
                            pass  # Validation retains the original fault; never invent decoder history.
                    else:
                        context = (seed[selected_index], clips)
                        if "_native_decode_previous" not in params:
                            # Standalone replay lacks the decoder seed supplied by a live native packet.
                            # A trailing run of markers keeps the last measured sign.
                            last = next((v for v in reversed(retained) if v != CLIPPED), seed[selected_index])
                            history = list(self.capture_decode_previous)
                            history[selected_index] = last
                            self.capture_decode_previous = tuple(history)
                elif "_sample_start_time_s" in params:
                    context = (params["_sample_start_time_s"], params["_sample_end_time_s"])
                self.capture_decode_contexts.append(context)
                self.capture_samples += count
        if (overflow and state is not None and self.beta_capture is state
                and self.operation_generation == state["generation"] and not state["cancelled"]):
            self._sensor_fault("proof_overflow")

    def stop_capture(self):
        state = self.beta_capture
        if state is None:
            return self._stop_capture_data()
        try:
            captured = self._stop_capture_data()
            captured["beta_capture"] = {"version": 1, "sensor_context": state["context"],
                                        "raw_samples_validated": not state["fault"] and not state["cancelled"],
                                        "fault": state["fault"], "cancelled": state["cancelled"],
                                        "stop_response": state["stop_response"],
                                        "quality": self.beta_capture_diagnostics()}
            if state["fault"]:
                captured["fault"] = captured.get("fault") or state["fault"]
            return captured
        finally:
            if self.beta_capture is state:
                self.beta_last_diagnostics = self.beta_capture_diagnostics()
                self.beta_capture = None
                failed = sys.exc_info()[0] is not None
                try:
                    self._stop_stream()
                except Exception:
                    if not failed:
                        raise
                    logging.exception("accel_homing: beta home stream cleanup failed")

    def last_captured_sample_time(self, attempt):
        """Latest retained print time for this disarmed seek, without decoding rows."""
        with self.lock:
            if (self.capture_attempt is not attempt or self.attempt is not None
                    or not self.capture_batches or not self.stream_on):
                return None
            start, delta = self.capture_batches[-1][:2]
            if self.backend is not None and self.capture_decode_contexts[-1] is not None:
                return self.capture_decode_contexts[-1][1]
        return self.clock_to_time(start + delta)

    def _stop_capture_data(self):
        """Convert captured batches to configured-sensor-stream g off the trigger path.

        `samples` include gravity and bias; `baseline_g` must be subtracted when
        comparing channels to directional impact thresholds in charts.
        """
        with self.lock:
            batches, self.capture_batches = self.capture_batches or [], None
            contexts, self.capture_decode_contexts = self.capture_decode_contexts or [], None
            dropped, baseline = self.capture_dropped, self.capture_baseline
            projection, self.capture_projection = self.capture_projection, None
            attempt, self.capture_attempt = self.capture_attempt, None
            attempt_count, self.capture_attempts = self.capture_attempts, 0
            fault = self.sensor_fault
        mapping = (attempt.capture_axes_map if attempt is not None
                   and attempt.capture_axes_map is not None else self._capture_axes_mapping())
        selected = projection[0] if projection is not None else None
        selected_axis = None if selected is None else selected["source_axis"]
        if selected is not None:
            mapping = projection[1]
            raw_index, stream_sign = mapping[selected_axis]
            signed = stream_sign * selected["sign"]
        detector = None
        onset_sample = None if attempt is None else attempt.onset_sample
        valid_onset_sample = (isinstance(onset_sample, (tuple, list)) and len(onset_sample) == 4
                              and all(isinstance(value, int) and not isinstance(value, bool)
                                      for value in onset_sample)
                              and 0 <= onset_sample[0] <= 0xFFFFFFFF
                              and 0 < onset_sample[1] <= 0xFFFFFFFF
                              and onset_sample[3] >= 2
                              and 0 <= onset_sample[2] < onset_sample[3])
        if attempt is not None and attempt.bases is not None:
            baseline = (attempt.bases[raw_index] * signed * attempt.count_g if selected is not None else
                        tuple(attempt.bases[index] * sign * attempt.count_g for index, sign in mapping))
            detector = {"axis": attempt.axis, "arm_time_s": attempt.arm_time,
                        "onset_time_s": None,  # Filled only from a retained row below.
                        "trigger_onset_time_s": (attempt.record.get("onset_time_s")
                                                 if isinstance(attempt.record, dict) else None),
                        "onset_sample_version": 1,
                        "onset_sample": onset_sample,
                        "threshold_g": attempt.configured_limit_raw * attempt.count_g,
                        "onset_g": (attempt.onset_raw * attempt.count_g
                                    if attempt.onset_batch is not None else None),
                        "impact_peak_g": (attempt.impact_peak * attempt.count_g
                                          if attempt.onset_batch is not None else None),
                        "direction": 0,
                        "polarity_policy": POLARITY_POLICY,
                        "reference_signal_quality": attempt.reference_signal_quality,
                        "impact_metric": self._impact_metric(attempt),
                        "coordinate_frame": "configured_sensor_stream",
                        "axis_mapping": (None if attempt.axis_mapping is None else
                                         json.loads(json.dumps(attempt.axis_mapping))),
                        "signal_filter": self._filter_metadata(attempt),
                        "homing_speed_mm_s": attempt.effective_speed,
                        "homing_accel_mm_s2": attempt.effective_accel,
                        "attempt_count": attempt_count}
        samples, previous = [], [0, 0, 0]
        quality = self._signal_quality("capture", batches[0][3] if batches else
                                       (self.session_scale or self.scale)["scale"] / 1000.0,
                                       contexts[0][1] if self.backend is None and contexts
                                       and contexts[0] is not None else None, mapping, selected_axis)
        if detector is not None and attempt.experimental is not None:
            detector["experimental"] = self._experimental_status(attempt)
        prefix_quality = None
        prefix_count, prefix_first, prefix_last, prefix_done = 0, None, None, False
        prefix_started = False
        eligibility_sample, eligibility_matches, eligibility_index = None, 0, None
        if detector is not None and attempt.experimental_observe:
            detector["experimental_envelope"] = dict(attempt.experimental_envelope)
            eligibility_sample = attempt.experimental_envelope["first_eligible_sample"]
            prefix_quality = self._signal_quality("armed_prefix_through_reference_decision",
                                                  quality.count_g, quality.clips, mapping, selected_axis)
        onset_matches, onset_index = 0, None
        evidence_matches, evidence_index = 0, None
        evidence_sample = (None if attempt is None or attempt.experimental is None
                           else attempt.experimental_evidence_sample)
        filter_matches, filter_index = 0, None
        first_filtered = None if attempt is None else attempt.filter_first_sample
        armed_matches, armed_index = 0, None
        first_armed = None if attempt is None else attempt.first_armed_sample
        for batch_index, (start_clock, delta_clock, data, count_g) in enumerate(batches):
            count = len(data) if selected is not None else sample_count(data)
            if first_armed is not None and (start_clock, delta_clock, count) == (
                    first_armed[0], first_armed[1], first_armed[3]):
                armed_matches += 1
                armed_index = len(samples) + first_armed[2]
            if first_filtered is not None and (start_clock, delta_clock, count) == (
                    first_filtered[0], first_filtered[1], first_filtered[3]):
                filter_matches += 1
                filter_index = len(samples) + first_filtered[2]
            if valid_onset_sample and (start_clock, delta_clock, count) == (
                    onset_sample[0], onset_sample[1], onset_sample[3]):
                onset_matches += 1
                onset_index = len(samples) + onset_sample[2]
            if evidence_sample is not None and (start_clock, delta_clock, count) == (
                    evidence_sample[0], evidence_sample[1], evidence_sample[3]):
                evidence_matches += 1
                evidence_index = len(samples) + evidence_sample[2]
            if eligibility_sample is not None and (start_clock, delta_clock, count) == (
                    eligibility_sample[0], eligibility_sample[1], eligibility_sample[3]):
                eligibility_matches += 1
                eligibility_index = len(samples) + eligibility_sample[2]
            if self.backend is not None and batch_index < len(contexts) and contexts[batch_index] is not None:
                start, end = contexts[batch_index]
            else:
                start, end = self.clock_to_time(start_clock), self.clock_to_time(start_clock + delta_clock)
            dt = (end - start) / (count - 1)
            quality.count_g = count_g
            raw = (data if isinstance(data, tuple)
                   else [v for row in SAMPLE.iter_unpack(sample_slice(data, count)) for v in row])
            for number in range(count):
                original = raw[number] if selected is not None else raw[number * 3:number * 3 + 3]
                identity = (start_clock, delta_clock, number, count)
                quality.observe(original, identity)
                if prefix_quality is not None and not prefix_done:
                    if identity == eligibility_sample:
                        prefix_started = True
                    if prefix_started:
                        prefix_quality.count_g = count_g
                        prefix_quality.observe(original, identity)
                        prefix_first = len(samples) + number if prefix_first is None else prefix_first
                        prefix_last = len(samples) + number
                        prefix_count += 1
                    if valid_onset_sample and identity == tuple(onset_sample):
                        prefix_done = True
            if selected is not None:
                if self.backend is None:
                    previous_value, limits = contexts[batch_index]
                    if limits != quality.clips:
                        raise self.printer.command_error("accel_homing: native capture decoder context changed")
                for number, value in enumerate(raw):
                    if self.backend is None:
                        if value == CLIPPED:
                            limits = native_clip_limits(limits)
                            value = limits[0] if previous_value >= 0 else limits[1]
                        previous_value = value
                    samples.append((start + number * dt, value * signed * count_g))
                continue
            if self.backend is None:
                context = contexts[batch_index] if batch_index < len(contexts) else (previous, self.clip_values)
                limits = None if context is None or context[1] is None else native_clip_limits(context[1])
                if context is None or limits != quality.clips:
                    raise self.printer.command_error("accel_homing: native capture decoder context changed")
                raw = decode_native_values(raw, *context)
            previous = raw[-3:]
            for number in range(count):
                xyz = raw[number * 3:number * 3 + 3]
                samples.append((start + number * dt,) + tuple(
                    xyz[index] * sign * count_g for index, sign in mapping))
        if detector is not None:
            detector["onset_sample_matches"] = onset_matches
            detector["onset_sample_index"] = onset_index if onset_matches == 1 else None
            if onset_sample is not None and onset_matches == 1:
                # Use the actual exported row, avoiding both later MCU clock
                # adjustments and a different floating-point interpolation order.
                detector["onset_time_s"] = samples[onset_index][0]
            if prefix_quality is not None:
                detector.update(first_eligible_sample=eligibility_sample,
                    first_eligible_sample_matches=eligibility_matches,
                    first_eligible_sample_index=eligibility_index if eligibility_matches == 1 else None,
                    capture_arm_time_s=(samples[eligibility_index][0]
                        - attempt.experimental_envelope["first_eligible_after_arm_s"]
                        if eligibility_matches == 1 else None))
                detector["reference_prefix_quality"] = dict(prefix_quality.summary(),
                    version=1, available=prefix_done and onset_matches == 1 and eligibility_matches == 1,
                    source="original_sensor_values_before_native_clip_decoding",
                    sample_count=prefix_count, first_sample_index=prefix_first,
                    last_sample_index=prefix_last, onset_sample=onset_sample)
            if "experimental" in detector:
                detector["experimental"].update(
                    capture_decision_time_s=detector["onset_time_s"],
                    capture_decision_sample_index=detector["onset_sample_index"],
                    capture_evidence_sample_matches=evidence_matches,
                    capture_evidence_sample_index=evidence_index if evidence_matches == 1 else None,
                    capture_evidence_time_s=samples[evidence_index][0] if evidence_matches == 1 else None)
        if baseline is None and samples:
            resting = samples[:min(50, len(samples))]
            baseline = (sum(row[1] for row in resting) / len(resting) if selected is not None else
                        tuple(sum(row[i] for row in resting) / len(resting) for i in (1, 2, 3)))
        signal = quality.summary()
        reference_signal = None if attempt is None else attempt.reference_signal_quality
        if reference_signal and reference_signal["amplitude_limited"]:
            signal.update(amplitude_limited=True, excess_amplitude_unknown=True)
        if detector is not None:
            detector.update(signal)
        filtered = {}
        auto_replay = None
        if attempt is not None and attempt.vector_mode and attempt.reference_sampling is not None:
            auto_replay = dict(attempt.reference_sampling,
                first_sample_index=armed_index if armed_matches == 1 else None,
                first_sample_matches=armed_matches, first_sample=first_armed,
                first_sample_time_s=(samples[armed_index][0] if armed_matches == 1 else None),
                eligibility_source=("native_sensor_clock" if self.backend is None else "full_precision_source_time"),
                arm_clock=attempt.arm_clock if self.backend is None else None,
                initial_state="zero_at_first_armed_sample", baseline_source="armed_detector_reference",
                complete=bool(armed_matches == 1 and not dropped and not fault))
        if attempt is not None and attempt.notch is not None:
            metadata = self._filter_metadata(attempt)
            metadata.update(first_sample=first_filtered, first_sample_matches=filter_matches,
                            first_sample_index=filter_index if filter_matches == 1 else None)
            filtered = {"signal_filter": metadata, "filtered_samples": [],
                        "filtered_units": ("signed baseline-subtracted mapped-axis g" if selected is not None
                                           else "signed baseline-subtracted configured-stream g")}
            if filter_matches == 1 and baseline is not None:
                try:
                    filtered["filtered_samples"] = replay(samples, baseline, metadata, filter_index)
                except ValueError as exc:
                    fault = str(exc)
            elif not fault:
                fault = "notch capture lacks its exact initial sample"
            if attempt.filter_tail_error:
                fault = attempt.filter_tail_error
        return {"samples": samples, "dropped": dropped, "baseline_g": baseline, "fault": fault,
                "sensor_context": (None if attempt is None else
                                   json.loads(json.dumps(attempt.capture_sensor_context))),
                "coordinate_frame": "configured_sensor_stream",
                "axis_mapping": (selected if selected is not None else
                                 None if attempt is None or attempt.axis_mapping is None else
                                 json.loads(json.dumps(attempt.axis_mapping))),
                **({"sample_layout": "mapped_axis_v1", "sample_columns": ["time_s", "mapped_axis_g"]}
                   if selected is not None else {}),
                "auto_notch_replay": auto_replay,
                **filtered,
                **signal, "reference_signal_quality": reference_signal,
                "detector": detector,
                # Used only for in-process provenance; workflows remove this
                # reference before exporting metadata or publishing status.
                "_record": None if attempt is None else attempt.record}

    def beta_home_telemetry(self, capture, record):
        """Exact beta diagnostics from retained rows; never alter legacy peaks."""
        finite = lambda value: type(value) in (int, float) and math.isfinite(value)
        beta = capture.get("beta_capture")
        detector = capture.get("detector")
        samples, baseline = capture.get("samples"), capture.get("baseline_g")
        if (not isinstance(beta, dict) or beta.get("raw_samples_validated") is not True
                or capture.get("fault") or capture.get("dropped", 0)
                or not isinstance(detector, dict) or detector.get("impact_metric") != "xyz_magnitude"
                or detector.get("axis") != record.get("axis") or detector.get("attempt_count") != 1
                or not isinstance(samples, (tuple, list)) or not 2 <= len(samples) <= self.capture_limit
                or not isinstance(baseline, (tuple, list)) or len(baseline) != 3
                or not all(finite(value) for value in baseline)):
            raise self.printer.command_error("accel_homing: beta event requires its complete raw XYZ capture")
        onset_index = detector.get("onset_sample_index")
        arm, threshold = detector.get("arm_time_s"), detector.get("threshold_g")
        if (type(onset_index) is not int or not 0 <= onset_index < len(samples)
                or detector.get("onset_sample_matches") != 1 or not finite(arm)
                or not finite(threshold) or threshold <= 0):
            raise self.printer.command_error("accel_homing: beta event lacks its exact first-crossing row")
        levels, deltas, previous = [], [], None
        for row in samples:
            if (not isinstance(row, (tuple, list)) or len(row) != 4
                    or not all(finite(value) for value in row)
                    or (previous is not None and row[0] <= previous)):
                raise self.printer.command_error("accel_homing: beta event has invalid raw sample times")
            previous = row[0]
            xyz = tuple(row[index + 1] - baseline[index] for index in range(3))
            level = math.sqrt(sum(value * value for value in xyz))
            if not finite(level):
                raise self.printer.command_error("accel_homing: beta event magnitude is not finite")
            deltas.append(xyz)
            levels.append(level)
        onset = samples[onset_index][0]
        if detector.get("onset_time_s") != onset or onset < arm:
            raise self.printer.command_error("accel_homing: beta first-crossing identity/time changed")
        tolerance = max(1e-12, threshold * 1e-12)
        if levels[onset_index] < threshold - tolerance:
            raise self.printer.command_error("accel_homing: beta first-crossing row is below its trigger")
        prefix = [index for index in range(onset_index) if samples[index][0] >= arm]
        if any(levels[index] > threshold + tolerance for index in prefix):
            raise self.printer.command_error("accel_homing: beta capture crossed its trigger before the selected row")

        def summary(indices):
            if not indices:
                return {"sample_count": 0, "first_sample_time_s": None, "last_sample_time_s": None,
                        "magnitude_peak_g": None, "peak_time_s": None, "axis_absolute_peak_g": None}
            peak = max(indices, key=lambda index: levels[index])
            return {"sample_count": len(indices), "first_sample_time_s": samples[indices[0]][0],
                    "last_sample_time_s": samples[indices[-1]][0],
                    "magnitude_peak_g": levels[peak], "peak_time_s": samples[peak][0],
                    "axis_absolute_peak_g": {axis: max(abs(deltas[index][channel]) for index in indices)
                                              for channel, axis in enumerate("xyz")}}

        noise = summary(prefix)
        noise.update(start_time_s=arm, end_time_s=onset, interval="[arm, first_crossing)")
        end = onset + IMPACT_WINDOW
        impact = summary([index for index in range(onset_index, len(samples)) if samples[index][0] <= end])
        impact.update(start_time_s=onset, end_time_s=end, interval="[first_crossing, window_end]",
                      complete=samples[-1][0] >= end)
        response = beta.get("stop_response")
        if (isinstance(response, dict) and response.get("boundary_source") == "host_observed_queue_completion"
                and finite(response.get("boundary_time_s")) and finite(response.get("window_s"))
                and response["window_s"] > 0):
            boundary, until = response["boundary_time_s"], response["boundary_time_s"] + response["window_s"]
            response = dict(response)
            response.update(summary([index for index, row in enumerate(samples) if boundary <= row[0] <= until]))
            response.update(start_time_s=boundary, end_time_s=until,
                            available=response["sample_count"] > 0,
                            complete=bool(response.get("complete") and samples[-1][0] >= until))
            if not response["available"]:
                response["reason"] = "no_samples_after_host_observed_queue_completion"
        else:
            response = {**summary([]), "available": False, "complete": False,
                        "boundary_source": "host_observed_queue_completion", "boundary_time_s": None,
                        "reason": "no_host_observed_queue_completion_boundary"}
        return {"version": 1, "clock_domain": "sensor_print_time_seconds", "impact_metric": "xyz_magnitude",
                "capture_diagnostics": beta.get("quality", {}),
                "pre_onset_noise": noise,
                "first_crossing": {"sample_index": onset_index, "time_s": onset,
                                   "magnitude_g": levels[onset_index], "xyz_delta_g": deltas[onset_index],
                                   "threshold_g": threshold},
                "onset_window": impact, "post_stop_response": response}

    def _experimental_status(self, attempt):
        result = dict(attempt.experimental)
        # Do not share mutable profile data with a capture/status consumer.
        result["weights_xyz"] = list(result["weights_xyz"])
        result.update(route=attempt.experimental_route,
                      evidence_time_s=attempt.experimental_evidence_time,
                      evidence_sample=attempt.experimental_evidence_sample,
                      decision_time_s=attempt.experimental_decision_time,
                      decision_sample=attempt.onset_sample,
                      decision_time_domain="main_mcu_print_time_at_detection",
                      sample_age_oldest_s=attempt.experimental_age_oldest,
                      sample_age_newest_s=attempt.experimental_age_newest,
                      decision_is_contact_measurement=False,
                      raw_bypass_instantaneous=True)
        return result

    def _record(self, attempt):
        to_g = attempt.count_g
        if attempt.reason != "impact":
            attempt.noise_pos = max(attempt.noise_pos, attempt.pending_noise[0])
            attempt.noise_neg = max(attempt.noise_neg, attempt.pending_noise[1])
            attempt.noise_checked = max(attempt.noise_checked, attempt.pending_noise[2])
        onset = attempt.onset_batch is not None
        recorded_onset = self.onset_time(attempt) if onset else None
        # Both are main-MCU print times. An experiment's decision time is
        # not an onset sample time, so it gets no stop-request latency.
        request_after_onset = (None if not onset or attempt.reason != "impact"
                               or attempt.experimental is not None or attempt.request_time is None
                               else (attempt.request_time - recorded_onset) * 1000.0)
        velocity = self._velocity(attempt)
        result = {
            "axis": attempt.axis,
            "pass": attempt.pass_no,
            "result": attempt.reason or "no_trigger",
            "threshold_g": round(attempt.configured_limit_raw * to_g, 2),
            "cruise_threshold_g": (round(attempt.limit_raw * to_g, 2) if attempt.cruise_active else
                                   None if attempt.cruise_limit_raw is None else
                                   round(attempt.cruise_limit_raw * to_g, 2)),
            "cruise_threshold_active": attempt.cruise_active,
            "cruise_peak_g": (round(attempt.cruise_peak * to_g, 2) if attempt.reason == "impact"
                              and attempt.cruise_peak is not None and attempt.experimental is None
                              else None),
            "impact_metric": self._impact_metric(attempt),
            "coordinate_frame": "configured_sensor_stream",
            "axis_mapping": (None if attempt.axis_mapping is None else
                             json.loads(json.dumps(attempt.axis_mapping))),
            "signal_filter": self._filter_metadata(attempt),
            "physical_position_verified": False,
            "direction": 0,
            "polarity_policy": POLARITY_POLICY,
            "reference_signal_quality": attempt.reference_signal_quality,
            "onset_g": round(attempt.onset_raw * to_g, 2) if onset else None,
            "impact_sign": 0 if onset else None,
            "impact_peak_g": round(attempt.impact_peak * to_g, 2) if onset else None,
            "noise_pos_g": round(attempt.noise_pos * to_g, 2),
            "noise_neg_g": round(attempt.noise_neg * to_g, 2),
            "noise_g": round(attempt.noise_checked * to_g, 2),
            "velocity_mm_s": None if velocity is None else round(velocity, 1),
            "moving": attempt.moving,
            "motion_seen": attempt.motion_seen or attempt.moving,
            "arm_time_s": attempt.arm_time,
            "onset_time_s": recorded_onset,
            "onset_sample": attempt.onset_sample,
            "trigger_lead_ms": round(self.onset_lead(attempt) * 1000.0, 4) if onset else None,
            "start_position_mm": attempt.start_position,
            "expected_travel_mm": attempt.expected_travel,
            "axis_was_homed": self.start_homed,
            "believed_distance_to_stop_mm": attempt.believed_distance,
            "backend": "beacon_raw" if self.backend is None else self.backend.kind,
            "trigger_after_arm_s": round(recorded_onset - attempt.arm_time, 4) if onset else None,
            "stop_request_after_onset_ms": (round(request_after_onset, 3)
                                            if request_after_onset is not None
                                            and math.isfinite(request_after_onset) else None),
        }
        if self.backend is not None:
            result["fast_stop"] = self.backend.raw_stop.conclude(attempt, recorded_onset)
        result["push_limit"] = self.push_limit.conclude(attempt)
        result["mcu_trigger"] = self.mcu_trigger.conclude(attempt, recorded_onset)
        result["result"] = attempt.reason or "no_trigger"   # an MCU stop may have rejected it
        if attempt.signal_quality is not None:
            result.update(attempt.signal_quality.summary())
        if attempt.experimental is not None:
            result["experimental"] = self._experimental_status(attempt)
        if attempt.experimental_observe:
            result["experimental_envelope"] = dict(attempt.experimental_envelope)
        if attempt.reference_signal_quality and attempt.reference_signal_quality["amplitude_limited"]:
            result.update(amplitude_limited=True, excess_amplitude_unknown=True)
        if attempt.motion_deadline is not None or self.backend is not None:
            result["motion_proof"] = self._motion_proof_status(attempt)
        attempt.record = result
        self.last[attempt.axis] = result
        self.history.append(result)

    def _motion_proof_status(self, attempt):
        """Constant-size diagnostics survive disarm, workflow errors and capture cleanup."""
        def number(value):
            return round(value, 6) if value is not None and math.isfinite(value) else None
        def elapsed(value):
            return number(None if value is None else (value - attempt.arm_time) * 1000.0)
        if attempt.vector_mode:
            return {"result": "not_required", "method": "commanded_travel",
                    "backend": "beacon_raw" if self.backend is None else self.backend.kind,
                    "command_eligible": False, "noise_bound_xyz_g": None,
                    "physical_position_verified": False}
        first, sample = attempt.proof_first_sample_time, attempt.proof_sample_time
        interval = attempt.proof_interval
        native = self.backend is None
        deadline = self._motion_proof_deadline(attempt)
        mapping = self.helper.config.axes_map if native else ((0, 1), (1, 1), (2, 1))
        noise = (None if attempt.proof_noise is None else
                 tuple(number(attempt.proof_noise[index] * attempt.count_g) for index, _sign in mapping))
        result = ("proved" if attempt.motion_seen or attempt.moving else
                  "gap" if attempt.gap else "history_overflow" if native and attempt.proof_overflow else
                  "step_history_error" if native and attempt.proof_step_error else
                  "no_first_step" if native and attempt.proof_step_epoch is None else
                  "no_samples" if sample is None else
                  "command_not_eligible" if not attempt.proof_command_eligible else "insufficient_bound")
        return {
            "result": result, "method": attempt.proof_method,
            "backend": "beacon_raw" if native else self.backend.kind,
            "gap": attempt.gap, "overflow": attempt.proof_overflow,
            "effective_speed_mm_s": number(attempt.effective_speed),
            "effective_accel_mm_s2": number(attempt.effective_accel),
            "noise_bound_xyz_g": noise,
            "arm_time_s": number(attempt.arm_time),
            "sample_time_s": number(sample),
            "evaluated_sample_time_s": number(attempt.proof_measured_at),
            "deadline_time_s": number(deadline),
            "request_time_s": number(attempt.request_time),
            "first_sample_after_arm_ms": elapsed(first),
            "first_step_after_arm_ms": elapsed(attempt.proof_step_epoch),
            "step_epoch_precision_ms": STEP_EPOCH_PRECISION * 1000.0 if native else None,
            "sample_after_arm_ms": elapsed(sample),
            "evaluated_sample_after_arm_ms": elapsed(attempt.proof_measured_at),
            "deadline_after_arm_ms": elapsed(deadline),
            "request_after_arm_ms": elapsed(attempt.request_time),
            "sample_age_at_request_ms": number(None if sample is None or attempt.request_time is None
                                                else (attempt.request_time - sample) * 1000.0),
            "raw_speed_mm_s": number(attempt.proof_raw),
            "lower_speed_mm_s": number(attempt.proof_lower),
            "upper_speed_mm_s": number(attempt.proof_upper),
            "full_arm_peak_mm_s": number(attempt.proof_speed_peak),
            "full_arm_peak_after_arm_ms": elapsed(attempt.proof_speed_peak_time),
            "step_epoch_peak_mm_s": number(attempt.proof_interval_peak) if native else None,
            "commanded_speed_mm_s": number(attempt.proof_commanded),
            "command_eligible": attempt.proof_command_eligible,
            "interval_start_after_arm_ms": elapsed(None if interval is None else interval[0]),
            "interval_end_after_arm_ms": elapsed(None if interval is None else interval[1]),
            "history_samples": attempt.proof_history_count if native else None,
            "history_capacity": NATIVE_PROOF_HISTORY_SAMPLES if native else None,
            "scan_comparisons": attempt.proof_scan_comparisons if native else None,
            "scan_budget_per_event": NATIVE_PROOF_SCAN_BUDGET if native else None,
            "step_history_error": attempt.proof_step_error,
        }

    def get_status(self, eventtime):
        return {
            "signal_filter": {axis: self.filter_settings(axis) for axis in AXES},
            "threshold_g": dict(self.threshold_g),
            "impact_sign": dict(self.impact_sign),
            "homing_accel": self.homing_accel,
            "back_off_dist": dict(self.back_off_dist),
            "min_home_dist": dict(self.min_home_dist),
            "confirm_dist": dict(self.confirm_dist),
            "cruise_suspended": sorted(self.cruise_suspended),
            "fast_stop": None if self.backend is None else self.backend.raw_stop.get_status(),
            "stall_guard": self.stall_guard.get_status(),
            "push_limit": self.push_limit.get_status(),
            "mcu_trigger": self.mcu_trigger.get_status(),
            "homing": self.homing_active,
            "baseline": (None if self.baseline_status is None else
                         {key: dict(value) if isinstance(value, dict) else value
                          for key, value in self.baseline_status.items()}),
            "sample_timing_fault": (None if self.sample_timing_fault is None else
                                    dict(self.sample_timing_fault)),
            "last": {axis: {key: dict(value) if isinstance(value, dict) else value
                            for key, value in record.items()} for axis, record in self.last.items()},
            "sensor": self.sensor_name,
            "backend": {"type": "beacon_raw", "sensor": self.sensor_name,
                        "latency_guaranteed": False} if self.backend is None else self.backend.get_status(),
            "workflows": self.workflows.get_status(eventtime),
        }

    def _describe_confirmation(self, axis):
        """Text for one axis of the ACCEL_HOMING_STATUS confirmation line."""
        if not self.confirm_dist[axis]:
            return "off"
        rail = self.rails_by_axis.get(axis)
        if rail is None or self.toolhead is None:
            return "%.12g mm" % self.confirm_dist[axis]
        try:
            text = "%.12g mm" % round(self._confirm_distance(axis, rail), 3)
            if rail.get_homing_info().retract_dist:
                text += " unless Klipper's own second touch ran (homing_retract_dist)"
        except Exception:
            text = "%.12g mm" % self.confirm_dist[axis]
        return text

    def _describe_cruise_threshold(self, axis):
        """Text for one axis of the ACCEL_HOMING_STATUS cruise threshold line."""
        text = self.workflows.describe_cruise_threshold(axis)
        if axis in self.cruise_suspended and not text.startswith("off"):
            return "off until restart, it fired mid-travel (%s)" % text
        return text

    def cmd_STATUS(self, gcmd):
        kind = "beacon_raw" if self.backend is None else self.backend.kind
        gcmd.respond_info("accel_homing: sensor %s, backend %s, X %.12g g, Y %.12g g"
                          % (self.sensor_name, kind, self.threshold_g["x"], self.threshold_g["y"]))
        gcmd.respond_info("accel_homing: signal filters %s; notch preserves the active detector metric;"
                          " mapped calibration uses its selected stream component" %
                          json.dumps({axis: self.filter_settings(axis) for axis in AXES}, sort_keys=True))
        gcmd.respond_info("accel_homing: back-off X %.12g mm, Y %.12g mm"
                          " (final and cross-axis release; 0 disables)"
                          % (self.back_off_dist["x"], self.back_off_dist["y"]))
        gcmd.respond_info("accel_homing: confirmation touch " + ", ".join(
            "%s %s" % (axis.upper(), self._describe_confirmation(axis)) for axis in sorted(AXES))
            + " (a home counts once a touch from this far away stops at the same place again,"
              " within %.12g mm; 0 disables)" % SECOND_TOUCH_TOLERANCE)
        gcmd.respond_info("accel_homing: cruise threshold " + ", ".join(
            "%s %s" % (axis.upper(), self._describe_cruise_threshold(axis)) for axis in sorted(AXES)))
        if self.backend is not None:
            gcmd.respond_info("accel_homing: fast stop " + ", ".join(
                "%s %s" % (axis.upper(), self.backend.raw_stop.describe(axis)) for axis in sorted(AXES))
                + " (the stop request is sent as raw sensor blocks arrive; the batch detector"
                  " still decides the home)")
        gcmd.respond_info("accel_homing: push limit " + ", ".join(
            "%s %s" % (axis.upper(), self.push_limit.describe(axis)) for axis in sorted(AXES))
            + " (max_push: the stepper MCU stops a home by itself after that much travel"
              " without fresh accelerometer data; off keeps Klipper's own timeout)")
        gcmd.respond_info("accel_homing: MCU trigger %s (%s)"
                          % (self.mcu_trigger.describe(), self.mcu_trigger.HOW))
        guard = self.stall_guard.get_status()
        gcmd.respond_info("accel_homing: stall guard %s" % (
            "off" if not guard["enabled"] else
            "on (garbage collection is held from the resting reading until the move is disarmed%s;"
            " threads switch every %.1f ms meanwhile)"
            % ("" if guard["gc_interface"] else ", Python's automatic collection only",
               guard["switch_interval_s"] * 1000.0)))
        gcmd.respond_info("accel_homing: baseline policy: legacy ordinary homing requires quiet XYZ;"
                          " mapped-axis calibration and saved models require a post-settle"
                          " %.2f ms / %d sample reference without a quiet-range limit;"
                          " no acceleration-derived motion proof for mapped-axis or explicit XYZ detection"
                          % (self.baseline_time * 1000.0, BASELINE_MIN_SAMPLES))
        if self.backend is not None:
            gcmd.respond_info("accel_homing: requested report interval %.4f s, past sample-age limit disabled;"
                              " configured max_sample_age %.4f s controls startup timing and nominal travel planning;"
                              " observed rate %s Hz, nominal report-travel speed ceiling %s;"
                              " no-delivery timeout %.4f s; late impact data may request a stop;"
                              " total stop latency is not guaranteed"
                              % (self.backend.interval, self.backend.max_age, self.backend.observed_rate,
                                 "disabled" if self.backend.max_speed is None
                                 else "%.1f mm/s" % self.backend.max_speed, self.stream_timeout))
        if self.backend is not None:
            gcmd.respond_info("accel_homing: max_report_travel %s, max_startup_travel %s;"
                              " optional commanded-travel limits, not physical stopping distances"
                              % ("disabled" if self.backend.report_travel is None else "%.3f mm" % self.backend.report_travel,
                                 "disabled" if self.backend.startup_travel is None else "%.3f mm" % self.backend.startup_travel))
        if self.baseline_status is not None:
            gcmd.respond_info("accel_homing: " + describe_reference(self.baseline_status))
        if self.sample_timing_fault is not None:
            gcmd.respond_info("accel_homing: sample timing fault " +
                              json.dumps(self.sample_timing_fault, sort_keys=True))
        if not self.history:
            gcmd.respond_info("beacon_accel_homing: no homes recorded since restart")
            return
        gcmd.respond_info("\n".join(describe(r) for r in self.history))
        for axis, record in sorted(self.last.items()):
            proof = record.get("motion_proof")
            if proof is not None:
                if proof.get("backend") != "beacon_raw":
                    gcmd.respond_info("accel_homing: %s %s" % (axis.upper(), describe_motion_proof(proof)))
                    continue
                gcmd.respond_info("accel_homing: %s motion proof %s; "
                                  "V/A %s/%s, first step %s ms, gap %s; "
                                  "lower/upper %s/%s, arm/step peak %s/%s mm/s; "
                                  "command %s eligible %s; request/deadline %s/%s ms; "
                                  "history %d/%d overflow %s" % (
                                      axis.upper(), proof["result"], proof["effective_speed_mm_s"],
                                      proof["effective_accel_mm_s2"], proof["first_step_after_arm_ms"],
                                      proof["gap"], proof["lower_speed_mm_s"], proof["upper_speed_mm_s"],
                                      proof["full_arm_peak_mm_s"], proof["step_epoch_peak_mm_s"],
                                      proof["commanded_speed_mm_s"], proof["command_eligible"],
                                      proof["request_after_arm_ms"], proof["deadline_after_arm_ms"],
                                      proof["history_samples"], proof["history_capacity"], proof["overflow"]))

    def cmd_SET(self, gcmd):
        self.workflows.check_settings_change()
        axis = gcmd.get("AXIS").lower()
        if axis not in AXES:
            raise gcmd.error("AXIS must be X or Y")
        threshold = gcmd.get_float("THRESHOLD", None)
        sign = gcmd.get_int("IMPACT_SIGN", None, minval=-1, maxval=1)
        if threshold is not None:
            scale = self.session_scale if self.stream_on else self.scale
            full_scale = self._full_scale_g(scale) if self.helper is not None else None
            validate_threshold(threshold, "THRESHOLD", gcmd.error, full_scale)
            self.threshold_g[axis] = threshold
            self.workflows.note_manual_threshold(axis, threshold)
        if sign is not None:
            self.impact_sign[axis] = sign
        gcmd.respond_info("beacon_accel_homing %s: threshold %.12g g, impact_sign %d (until restart)"
                          % (axis.upper(), self.threshold_g[axis], self.impact_sign[axis]))
        if threshold is not None and self.toolhead is not None:
            msg = threshold_ramp_warning(axis, threshold, self._ramp_accel())
            if msg:
                gcmd.respond_info(msg)


def load_config(config):
    return BeaconAccelHoming(config)
