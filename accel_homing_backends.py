# Configured accelerometer adapters for accel_homing.
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Subscribe to decoded Klipper acceleration, never infer electrical wiring.

The bulk_sensor client contract and fields come from Klipper/Kalico.  Their
normal 100 ms reporting interval is intended for resonance measurements.  An
armed homing session requests a shorter interval and validates sensor time,
sample rate and error counters before passing a batch to the detector.  This
does not provide a real-time guarantee for Python, USB/CAN or MCU stopping.
"""

import importlib
import importlib.util
import math
from pathlib import Path
import sys


def _ah_compat_sibling_module(module_name, package, source_file):
    """Load a new module from the checkout behind an older installed symlink.

    Only an absent requested module permits the exact resolved sibling fallback;
    dependency failures inside an existing module retain their original error.
    """
    name = ((package + ".") if package else "") + module_name
    try:
        return importlib.import_module(name)
    except ModuleNotFoundError as exc:
        missing_parent = bool(package and exc.name == package and package not in sys.modules)
        if exc.name != name and not missing_parent:
            raise
        installed_source = Path(source_file).resolve(strict=True)
        source = installed_source.with_name(module_name + ".py").resolve(strict=True)
        if source.parent != installed_source.parent:
            raise ImportError("accelerometer module must be beside the installed source") from exc
        spec = importlib.util.spec_from_file_location(name, str(source))
        if spec is None or spec.loader is None:
            raise ImportError("cannot load accelerometer source: %s" % source) from exc
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        try:
            spec.loader.exec_module(module)
        except BaseException:
            if sys.modules.get(name) is module:
                del sys.modules[name]
            raise
        return module


def load_companion_module(short_name):
    """Allow Git-only updates with the older extras symlinks, without sys.path edits."""
    return _ah_compat_sibling_module(short_name, __package__, __file__)


def load_filter_module():
    return load_companion_module("accel_homing_filter")


def load_stop_module():
    return load_companion_module("accel_homing_stop")


GRAVITY = 9806.65
CLOCK_FREQ = 1000000.0
GENTLE_MAX_SPEED = 40.0  # mm/s, selected rail's first approach
GENTLE_MAX_ACCEL = 1000.0  # mm/s²
REPORT_TRAVEL_MIN = 0.1
REPORT_TRAVEL_MAX = 2.0
STARTUP_REQUEST_TRAVEL_LIMIT = None  # disabled unless explicitly configured
STARTUP_REQUEST_TRAVEL_MIN = 0.1
STARTUP_REQUEST_TRAVEL_MAX = 5.0


def motion_report_speed_limit(max_age, report_travel):
    # Report freshness limits commanded travel; startup proof independently
    # enforces its configured request budget at the actual speed/acceleration.
    return None if report_travel is None else report_travel / max_age


def motion_proof_window(speed):
    return max(0.004, min(0.050, 0.050 / speed))


def motion_startup_timeout(speed, accel, max_age, interval):
    """Pure policy shared by runtime and offline config installation."""
    return (speed / accel + 0.015 + max_age
            + max(0.010, 2.0 * interval, motion_proof_window(speed)))


def motion_startup_request_travel(speed, accel, max_age, interval):
    # The same trapezoid distance as speed * (timeout + .003) - v**2/(2a),
    # without subtracting two unbounded ramp terms at very small acceleration.
    margin = (0.018 + max_age
              + max(0.010, 2.0 * interval, motion_proof_window(speed)))
    return 0.5 * speed * (speed / accel) + speed * margin


SENSOR_TYPES = ("beacon", "adxl345", "lis2dw", "lis3dh", "mpu9250", "icm20948")
# The configured upstream drivers select these ranges themselves.  An unknown
# compatible fork must declare its real range instead of assuming 16 g.
DRIVER_RANGES = {"adxl345": 16.0, "lis2dw": 16.0, "lis3dh": 16.0,
                 "mpu9250": 8.0, "icm20948": 16.0}


def configured_sensors(config):
    names = set()
    for prefix in SENSOR_TYPES:
        if config.has_section(prefix):
            names.add(prefix)
        get_sections = getattr(config, "get_prefix_sections", None)
        if get_sections is not None:
            for section in get_sections(prefix):
                name = section.get_name()
                if name == prefix or name.startswith(prefix + " "):
                    names.add(name)
    return sorted(names)


def select_sensor(config):
    """Legacy Beacon configurations retain their original default selection."""
    selected = config.get("accel_chip", None)
    legacy_beacon = config.get("beacon", "beacon")
    if selected is None and config.get_name() == "beacon_accel_homing":
        if config.has_section(legacy_beacon):
            selected = legacy_beacon
    if selected is None or selected.strip().lower() == "auto":
        names = configured_sensors(config)
        if len(names) != 1:
            raise config.error(
                "accel_homing: set accel_chip to the full configured accelerometer"
                " section name; found %s" % (", ".join(names) or "none",))
        selected = names[0]
    selected = selected.strip()
    if not config.has_section(selected):
        raise config.error("accel_homing: no [%s] accelerometer section" % selected)
    return selected


class _LegacyClient:
    """Klipper v0.12 motion_report.APIDumpHelper web-request client contract."""
    def __init__(self, callback):
        self.callback = callback
        self.closed = False

    def get_client_connection(self):
        return self

    def get_dict(self, name, default):
        return default

    def is_closed(self):
        return self.closed

    def send(self, message):
        if not self.closed:
            self.closed = not self.callback(message["params"])


def _checked_rows(rows):
    # The subscription callback latches malformed rows as invalid_data.
    for row in rows:
        if len(row) != 4:
            raise ValueError("invalid sample shape")
        sample = tuple(float(value) for value in row)
        if not all(math.isfinite(value) for value in sample):
            raise ValueError("nonfinite sample")
        yield sample


class ConfiguredAccelBackend:
    """Configured-driver XYZ in mm/s², normalized to 0.001 g detector units.

    Drivers already apply their axes_map, including scaling. Learned machine
    orientation is a separate detector mapping of these delivered channels.
    """
    kind = "klipper_batch"
    count_g = 0.001

    def __init__(self, owner, config, sensor):
        self.owner, self.sensor = owner, sensor
        self.name = owner.sensor_name
        self.interval = config.getfloat("stream_interval", 0.005,
                                        minval=0.001, maxval=0.020)
        self.max_age = config.getfloat("max_sample_age", 0.070,
                                       minval=0.005, maxval=0.070)
        self.min_rate = config.getfloat("min_sample_rate", 1000.0,
                                        minval=800.0, maxval=10000.0)
        self.report_travel = config.getfloat("max_report_travel", None,
                                             minval=REPORT_TRAVEL_MIN, maxval=REPORT_TRAVEL_MAX)
        self.startup_travel = config.getfloat("max_startup_travel", STARTUP_REQUEST_TRAVEL_LIMIT,
                                              minval=STARTUP_REQUEST_TRAVEL_MIN,
                                              maxval=STARTUP_REQUEST_TRAVEL_MAX)
        for option, value in (("stream_interval", self.interval), ("max_sample_age", self.max_age),
                              ("min_sample_rate", self.min_rate), ("max_report_travel", self.report_travel),
                              ("max_startup_travel", self.startup_travel)):
            if value is not None and not math.isfinite(value):
                raise config.error("accel_homing: %s must be finite" % option)
        self.max_speed = motion_report_speed_limit(self.max_age, self.report_travel)
        self.full_scale = config.getfloat(
            "sensor_range", DRIVER_RANGES.get(self.name.split()[0], 0.0),
            minval=0.0, maxval=1000.0)
        if not math.isfinite(self.full_scale) or self.full_scale <= 0.0:
            raise config.error("accel_homing: compatible sensor %s needs its actual"
                               " sensor_range in g" % self.name)
        if self.interval >= self.max_age:
            raise config.error("accel_homing: stream_interval must be less than"
                               " max_sample_age")
        rate = getattr(sensor, "data_rate", None)
        if rate is not None and not math.isfinite(rate):
            raise config.error("accel_homing: sensor data_rate must be finite")
        if rate is not None and rate < self.min_rate:
            raise config.error("accel_homing: %s rate %s is below min_sample_rate %.0f"
                               % (self.name, rate, self.min_rate))
        self.rate = float(rate) if rate is not None else None
        self.helper = getattr(sensor, "batch_bulk", None)
        self.legacy = False
        if self.helper is not None and hasattr(self.helper, "add_client"):
            self.interval_attr, self.timer_attr = "batch_interval", "batch_timer"
        else:
            # Verified old Klipper APIDumpHelper; callback-shaped private APIs
            # are deliberately not guessed from the method's name.
            self.helper = getattr(sensor, "api_dump", None)
            if (self.helper is None or not hasattr(self.helper, "add_client")
                    or not isinstance(getattr(self.helper, "clients", None), dict)):
                raise config.error("accel_homing: %s has no supported accelerometer"
                                   " batch_bulk or legacy api_dump API" % self.name)
            self.legacy = True
            self.interval_attr, self.timer_attr = "update_interval", "update_timer"
        if not hasattr(self.helper, self.interval_attr):
            raise config.error("accel_homing: %s cannot request a shorter reporting"
                               " interval; unsupported driver API" % self.name)
        # Absent means on; the option only exists to switch the fast stop off.
        fast_stop = config.get("fast_stop", None) is None or config.getboolean("fast_stop")
        self.raw_stop = load_stop_module().RawStop(owner, self, fast_stop)
        self.active = False
        self.generation = 0
        self.saved_interval = self.applied_interval = None
        self.client = None
        self.last_sample_time = None
        self.start_time = None
        self.last_age = self.observed_rate = None
        self.error_counts = None
        self.pending = []
        self.fault = None
        self.last_xyz = self.unchanged_since = None

    def axes_map_snapshot(self):
        mapping = getattr(self.sensor, "axes_map", None)
        return None if mapping is None else tuple(tuple(pair) for pair in mapping)

    def seconds_to_clock(self, seconds):
        return seconds * CLOCK_FREQ

    def print_time_to_clock(self, print_time):
        return int(round(print_time * CLOCK_FREQ))

    def clock_to_time(self, clock):
        # Reconstruct the 32-bit pseudo clock against the synchronized MCU
        # print time, including printers which have run longer than 71 min.
        now = self.owner.main_mcu.estimated_print_time(self.owner.reactor.monotonic())
        reference = self.print_time_to_clock(now)
        delta = ((clock - reference + 0x80000000) & 0xFFFFFFFF) - 0x80000000
        return (reference + delta) / CLOCK_FREQ

    def start(self):
        if self.active:
            return
        self.generation += 1
        token = self.generation
        self.last_sample_time = self.last_age = self.observed_rate = None
        self.error_counts = None
        self.pending = []
        self.fault = None
        self.last_xyz = self.unchanged_since = None
        self.start_time = self.owner.main_mcu.estimated_print_time(self.owner.reactor.monotonic())
        self.saved_interval = getattr(self.helper, self.interval_attr)
        if not math.isfinite(self.saved_interval) or self.saved_interval <= 0:
            raise self.owner.printer.command_error("accel_homing: driver reporting interval"
                                                   " must be finite and positive")
        self.applied_interval = min(float(self.saved_interval), self.interval)
        setattr(self.helper, self.interval_attr, self.applied_interval)
        self.active = True

        def callback(message):
            if not self.active or token != self.generation:
                return False
            trace = None
            if getattr(self.owner, "troubleshoot", None) is not None:
                entry = self._troubleshoot_now()
                trace = {"pending_before": self.pending, "backend_generation": token,
                         "attempt": self.owner.attempt}
            try:
                if trace is None:
                    self._receive(message)
                else:
                    self._receive(message, trace)
            except Exception:
                self._fail("invalid_data")
                if trace is not None:
                    trace["stage"] = "callback_exception"
            finally:
                if trace is not None:
                    self._troubleshoot_receive(message, trace, entry, self._troubleshoot_now())
            return self.active

        self.client = _LegacyClient(callback) if self.legacy else callback
        try:
            self.helper.add_client(self.client)
            timer = getattr(self.helper, self.timer_attr, None)
            if timer is not None:
                self.owner.reactor.update_timer(
                    timer, self.owner.reactor.monotonic() + self.applied_interval)
            self.raw_stop.start()
        except Exception:
            self.stop()
            raise

    def stop(self):
        self.active = False
        self.generation += 1
        self.raw_stop.stop()
        if self.legacy and self.client is not None:
            self.client.closed = True
        # Returning False unregisters only our client on the next callback.
        # Existing resonance/web clients continue.  Do not overwrite a later
        # interval choice made by another extension.
        if (self.saved_interval is not None
                and getattr(self.helper, self.interval_attr) == self.applied_interval):
            setattr(self.helper, self.interval_attr, self.saved_interval)
        self.saved_interval = self.applied_interval = None
        self.pending = []

    def _fail(self, reason):
        self.fault = reason
        self.owner._sensor_fault(reason)

    def prepare_reference(self):
        # Start a new timestamp sequence after completed queued motion. Old
        # buffered rows are filtered by the owner's sensor-time cutoff.
        self.pending = []
        self.last_sample_time = None
        self.last_xyz = self.unchanged_since = None

    def _troubleshoot_now(self):
        try:
            return self.owner.reactor.monotonic()
        except Exception:
            return None

    def _troubleshoot_receive(self, message, trace, entry, exit_time):
        try:
            attempt = trace.get("attempt")
            fields = {"callback_entry_host_monotonic_s": entry,
                "callback_exit_host_monotonic_s": exit_time,
                "callback_time_domain": "host_monotonic",
                "sample_time_domain": "main_mcu_print_time",
                "hardware_receipt_time_available": False,
                "timestamp_provenance": "configured_driver_decoded_batch_callback",
                "driver_timestamp_fields": {key: message[key] for key in
                    ("#receive_time", "#sent_time") if key in message},
                "errors": message.get("errors"), "overflows": message.get("overflows"),
                "sensor_name": self.name, "legacy_api_dump": self.legacy,
                "backend_generation": trace.get("backend_generation"),
                "arm_print_time_s": None if attempt is None else attempt.arm_time,
                "stage": trace.get("stage", "entry"), "fault": self.fault,
                "observed_rate_hz": self.observed_rate, "last_sample_age_s": self.last_age,
                "callback_entry_estimated_print_time_s": (None if entry is None else
                    self.owner.main_mcu.estimated_print_time(entry))}
            for label, rows in (("original", message.get("data", ())),
                    ("pending_before", trace.get("pending_before", ())),
                    ("filtered", trace.get("filtered", ())),
                    ("merged", trace.get("merged", ())),
                    ("delivered", trace.get("delivered", ())),
                    ("pending_after", self.pending)):
                try:
                    fields[label + "_sample_count"] = len(rows)
                    fields[label + "_first_print_time_s"] = rows[0][0] if rows else None
                    fields[label + "_last_print_time_s"] = rows[-1][0] if rows else None
                except Exception:
                    fields[label + "_bounds_available"] = False
            recorder = getattr(self.owner, "troubleshoot", None)
            if recorder is not None:
                recorder.record_batch(self.kind, **fields)
        except Exception:
            pass

    def _receive(self, message, trace=None):
        # The driver has just refreshed its sample clock for this batch.
        self.raw_stop.note_batch()
        attempt = self.owner.attempt
        if (attempt is not None and attempt.axis_mapping is not None
                and self.axes_map_snapshot() != attempt.driver_axes_map):
            return self._fail("invalid_data")
        rows = message.get("data", ())
        if not rows:
            if trace is not None:
                trace["stage"] = "empty"
            return  # Never refresh the watchdog for an empty message.
        current = tuple(int(message.get(key, 0)) for key in ("errors", "overflows"))
        if min(current) < 0:
            return self._fail("invalid_data")
        # Drivers report cumulative counters; a new session starts from zero.
        if (self.error_counts is None and any(current)) or (
                self.error_counts is not None and current != self.error_counts):
            return self._fail("data_error")
        self.error_counts = current
        values = []
        if trace is not None:
            trace["filtered"] = values
            trace["stage"] = "validating_rows"
        reference = self.owner.preparation
        noise_session = self.owner.noise_session is not None
        noise_window = self.owner.noise_window if noise_session else None
        drain_noise = noise_session and (noise_window is None or noise_window["complete"])
        noise_cutoff = None if not noise_session or drain_noise else noise_window["cutoff"]
        if drain_noise:
            # No samples are being measured between stationary windows. Do not
            # let this unmeasured interval carry pending data or continuity into
            # the next window, but still validate rows and driver error counts.
            self.prepare_reference()
        elif noise_cutoff is not None:
            self.pending = [row for row in self.pending if row[0] > noise_cutoff]
            if self.last_sample_time is not None and self.last_sample_time <= noise_cutoff:
                self.last_sample_time = None
                self.last_xyz = self.unchanged_since = None
        # Unbound pre-home warmup may attach to an already streaming helper.
        # Drain only samples from before this subscription, never by their age.
        # A bound capture/armed move keeps its own full-precision boundaries.
        warmup = (reference is None and self.owner.attempt is None and not noise_session
                  and self.owner.tail is None and self.owner.pending_move is None
                  and self.owner.beta_capture is None and self.owner.beta_motion_capture is None
                  and self.owner.capture_attempt is None)
        for sample in _checked_rows(rows):
            if drain_noise or (noise_cutoff is not None and sample[0] <= noise_cutoff):
                continue
            if reference is not None and sample[0] <= reference.cutoff:
                reference.pre_cutoff += 1
                continue
            if warmup and self.start_time is not None and sample[0] <= self.start_time:
                if values:
                    return self._fail("sample_gap")
                continue
            if self.last_sample_time is not None:
                dt = sample[0] - self.last_sample_time
                if dt <= 0.0:
                    return self._fail("invalid_data")
                if dt > 5.0 / (self.rate or self.min_rate):
                    return self._fail("sample_gap")
            self.last_sample_time = sample[0]
            xyz = sample[1:]
            if xyz != self.last_xyz:
                self.last_xyz, self.unchanged_since = xyz, sample[0]
            values.append(sample)
        values = self.pending + values
        if trace is not None:
            trace["merged"] = values
            trace["stage"] = "merged"
        self.pending = []
        if not values:
            return
        now = self.owner.reactor.monotonic()
        print_time = self.owner.main_mcu.estimated_print_time(now)
        if not all(math.isfinite(value) for value in (now, print_time)):
            return self._fail("invalid_data")
        self.last_age = print_time - values[-1][0]
        if reference is not None:
            reference.oldest_batch_age = print_time - values[0][0]
            reference.newest_batch_age = self.last_age
        attempt = self.owner.attempt
        if self.last_age < -0.005:
            # Stop any armed move before diagnostic formatting or logging.
            self._fail("stale_data")
            record_timing = getattr(self.owner, "_record_sample_timing_fault", None)
            if record_timing is not None:
                relevant = [row for row in values if attempt is None or row[0] >= attempt.arm_time]
                oldest, newest = (relevant or values)[0][0], values[-1][0]
                cutoff = (noise_cutoff if noise_cutoff is not None else
                          reference.cutoff if reference is not None else
                          attempt.arm_time if attempt is not None else None)
                record_timing("backend_batch", print_time, oldest, newest, cutoff=cutoff,
                              reason="future", sample_time=newest)
            return
        if (attempt is not None and not attempt.done
                and values[-1][0] - max(self.unchanged_since, attempt.arm_time) > 0.025
                and self.owner._commanded_speed(attempt, values[-1][0] - 0.015) >= 40.0):
            return self._fail("frozen")
        if len(values) < 2:
            self.pending = values
            if trace is not None:
                trace["stage"] = "pending_single_sample"
            return
        self.pending = []
        duration = values[-1][0] - values[0][0]
        self.observed_rate = (len(values) - 1) / duration
        if self.observed_rate < self.min_rate * 0.98:
            return self._fail("sample_rate")
        # A nonuniform batch would make the existing integrator and onset
        # interpolation inaccurate.  Tiny timestamp rounding is allowed.
        expected_dt = duration / (len(values) - 1)
        if any(abs((b[0] - a[0]) - expected_dt) > max(0.000003, expected_dt * 0.10)
               for a, b in zip(values, values[1:])):
            return self._fail("sample_gap")
        if attempt is not None and not attempt.done:
            before = [row for row in values if row[0] < attempt.arm_time]
            after = [row for row in values if row[0] >= attempt.arm_time]
            if before:
                self.owner.recent.append(tuple(v / GRAVITY / self.count_g
                                               for row in before for v in row[1:]))
            if len(after) < 2:
                self.pending = after
                if trace is not None:
                    trace["stage"] = "pending_after_arm"
                return
            values = after
        data = tuple(value / GRAVITY / self.count_g for row in values for value in row[1:])
        if trace is not None:
            trace["delivered"] = values
            trace["stage"] = "detector_dispatched"
        packet = {
            "start_clock": self.print_time_to_clock(values[0][0]) & 0xFFFFFFFF,
            "delta_clock": self.print_time_to_clock(values[-1][0] - values[0][0]),
            "data": data, "#receive_time": now,
            "_sample_start_time_s": values[0][0], "_sample_end_time_s": values[-1][0],
        }
        self.owner._inspect(packet)
        # The detector has already dispatched any stop. Keep the source-row
        # timestamps from that packet only, even when tail data arrives later.
        if (getattr(self.owner, "contact_timing_observer", None) is not None
                and getattr(attempt, "reason", None) == "impact"):
            onset = attempt.onset_sample
            if (onset is not None and onset[0] == packet["start_clock"]
                    and onset[1] == packet["delta_clock"] and onset[3] == len(values)
                    and 0 <= onset[2] < len(values)):
                attempt.trigger_batch_times = (values[onset[2]][0], values[-1][0], print_time)

    def validate_rail(self, info, error):
        speeds = [info.speed]
        if info.retract_dist or getattr(info, "min_home_dist", 0.0):
            speeds.append(info.second_homing_speed)
        if not all(math.isfinite(speed) and speed > 0 for speed in speeds):
            raise error("accel_homing: homing speeds must be finite and positive")
        velocity, accel = self.owner.toolhead.get_max_velocity()
        if not all(math.isfinite(value) and value > 0 for value in (velocity, accel)):
            raise error("accel_homing: toolhead max_velocity/max_accel must be finite and positive")
        if self.owner.homing_accel:
            accel = min(accel, self.owner.homing_accel)
        speeds = [min(speed, velocity) for speed in speeds]
        for speed in speeds:
            self.validate_motion_plan(speed, accel, error)

    def motion_startup_timeout(self, speed, accel):
        # 15ms is the detector's existing command/sensor lag allowance.  The
        # sample-age and two-report margins ensure the ramp is already visible
        # when a host-time deadline requests a no-motion failure.
        return motion_startup_timeout(speed, accel, self.max_age, self.interval)

    def motion_startup_request_travel(self, speed, accel):
        return motion_startup_request_travel(speed, accel, self.max_age, self.interval)

    def motion_startup_speed_limit(self, accel):
        # Distance is strictly increasing for positive speed, including the
        # speed-dependent proof window. Bound the search by the acceleration
        # term so even very small positive accelerations keep useful precision.
        if self.startup_travel is None:
            return self.max_speed
        low = 0.0
        minimum_margin = 0.018 + self.max_age + max(0.010, 2.0 * self.interval)
        high = min(math.sqrt(2.0 * self.startup_travel) * math.sqrt(accel),
                   self.startup_travel / minimum_margin)
        if self.max_speed is not None:
            high = min(high, self.max_speed)
        for unused in range(64):
            middle = (low + high) * 0.5
            travel = self.motion_startup_request_travel(middle, accel)
            if math.isfinite(travel) and travel <= self.startup_travel - 0.000001:
                low = middle
            else:
                high = middle
        # Round down to six significant digits for an actionable diagnostic.
        unit = 10.0 ** (math.floor(math.log10(low)) - 5)
        return math.floor(low / unit) * unit

    def validate_motion_plan(self, speed, accel, error):
        if not all(math.isfinite(value) and value > 0 for value in (speed, accel)):
            raise error("accel_homing: effective homing speed/acceleration must be finite and positive")
        travel = self.motion_startup_request_travel(speed, accel)
        timeout = self.motion_startup_timeout(speed, accel)
        if not math.isfinite(travel) or not math.isfinite(timeout):
            raise error("accel_homing: derived startup timeout and nominal travel must be finite"
                        " at effective homing speed %.6g mm/s and acceleration %.6g mm/s^2"
                        % (speed, accel))
        report_failed = self.max_speed is not None and speed > self.max_speed
        startup_failed = self.startup_travel is not None and travel > self.startup_travel
        if report_failed or startup_failed:
            maximum = self.motion_startup_speed_limit(accel)
            report_setting = "disabled" if self.report_travel is None else "%.12g mm" % self.report_travel
            startup_setting = "disabled" if self.startup_travel is None else "%.12g mm" % self.startup_travel
            detail = ("effective homing speed %.6g mm/s and acceleration %.6g mm/s^2;"
                      " nominal report travel %.12g mm at configured max_sample_age %.6g s"
                      " (max_report_travel %s); startup needs %.12g mm"
                      " (max_startup_travel %s, stream_interval %.6g s)."
                      " The current-setting homing_speed ceiling is at most %.6g mm/s."
                      " Review compatible settings explicitly; speed and acceleration"
                      " were not changed. This is not a guarantee of physical stopping travel"
                      % (speed, accel, speed * self.max_age, self.max_age, report_setting,
                         travel, startup_setting, self.interval, maximum))
            if report_failed:
                raise error("accel_homing: %s homing speed exceeds %.1f mm/s for the"
                            " nominal report-travel policy; %s"
                            % (self.name, self.max_speed, detail))
            raise error("accel_homing: startup motion proof needs %.2f mm of commanded travel"
                        " before the host stop request, above the %.1f mm policy; %s"
                        % (travel, self.startup_travel, detail))

    def get_status(self):
        status = {"type": self.kind, "sensor": self.name,
                "requested_interval_s": self.interval,
                "max_sample_age_s": None, "sample_age_limit_enforced": False,
                "configured_max_sample_age_s": self.max_age,
                "receipt_timeout_s": self.owner.stream_timeout,
                "stream_start_time_s": self.start_time,
                "last_sample_age_s": self.last_age,
                "observed_rate_hz": self.observed_rate,
                "max_homing_speed": self.max_speed, "fault": self.fault,
                "max_report_travel_mm": self.report_travel,
                "startup_motion_request_limit_mm": self.startup_travel,
                "latency_guaranteed": False}
        if self.owner.toolhead is not None:
            velocity, accel = self.owner.toolhead.get_max_velocity()
            if self.owner.homing_accel:
                accel = min(accel, self.owner.homing_accel)
            attempt = self.owner.attempt
            speed = (attempt.effective_speed if attempt is not None and attempt.effective_speed is not None
                     else velocity if self.max_speed is None else min(velocity, self.max_speed))
            if attempt is not None and attempt.effective_accel is not None:
                accel = attempt.effective_accel
            valid = all(math.isfinite(value) and value > 0 for value in (speed, accel))
            timeout = self.motion_startup_timeout(speed, accel) if valid else None
            travel = self.motion_startup_request_travel(speed, accel) if valid else None
            status["startup_motion_evaluated_speed_mm_s"] = speed if valid else None
            status["startup_motion_timeout_s"] = timeout if timeout is not None and math.isfinite(timeout) else None
            # Nominal request calculation includes one 3ms early watchdog interval.
            # It excludes host scheduling stalls and physical MCU stop delay.
            status["startup_motion_request_travel_mm"] = travel if travel is not None and math.isfinite(travel) else None
        return status
