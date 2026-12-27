# Stop path of an armed homing move: how soon the stop request leaves the host.
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Nothing here decides where a home is.

The validated detector stays the only judge of a home: it finds the onset
sample, gives Klipper the trigger time and raises every data fault. The
helpers here only shorten or bound the time between a contact and the stop
request, and switch themselves off when they disagree with that detector.
"""

import gc
import logging
import math
import sys
import threading

GRAVITY = 9806.65
SWITCH_INTERVAL = 0.0005    # s; CPython's default 5 ms can hold the serial reader back that long
GC_DUE = 700                # gen-0 allocations after which Klipper's reactor collects when idle
RAW_MESSAGE = "sensor_bulk_data"
ARM_MARGIN = 0.001          # s after arm before a raw sample may request a stop
CONFIRM_TIMEOUT = 0.100     # s the validated detector gets to reach a raw stop
LATE_TOLERANCE = 0.010      # s a raw decision may come after the validated onset
SHADOW, LIVE = "shadow", "live"
SET_TIMEOUT_CMD = "trsync_set_timeout oid=%c clock=%u"
NO_EXTENSION = 1 << 62      # ticks no MCU clock reaches; see PushLimit.start
FIRST_LEASE_GRACE = 0.020   # s added to the first lease, for the first armed batch to arrive
LEASE_HEADROOM = 1.25       # the measured delivery need times this, plus LEASE_TRANSIT, must fit a lease
LEASE_TRANSIT = 0.002       # s allowed for a renewal to reach the stepper MCU
LEASE_STEP = 0.001          # s a renewal must move the stop time later to be worth sending
MIN_PUSH, MAX_PUSH = 0.2, 20.0   # mm accepted for max_push
MCU_HOME_CMD = ("adxl345_home oid=%c trsync_oid=%c axis=%c low=%hi high=%hi"
                " trigger_reason=%c clock=%u")
MCU_QUERY_CMD = "adxl345_query_home oid=%c"
MCU_STATE_MSG = "adxl345_home_state oid=%c armed=%c fired=%c clock=%u value=%hi"
MCU_CHIPS = ("adxl345",)    # drivers the firmware patch exists for
MCU_ARM_DELAY = 0.002       # s after arm before the MCU compares: its FIFO then holds later samples only
MCU_DISARM = 255            # axis number that disarms
MCU_EARLY_TOLERANCE = 0.0005    # s an MCU stop may precede the batch onset sample (clock estimates)
# ADXL345 activity interrupt, from its datasheet (Interrupts, Register Definitions).
REG_THRESH_ACT, REG_ACT_INACT_CTL, REG_POWER_CTL = 0x24, 0x27, 0x2D
REG_INT_ENABLE, REG_INT_MAP, REG_INT_SOURCE = 0x2E, 0x2F, 0x30
INT_ACTIVITY = 0x10         # bit D4 of INT_ENABLE, INT_MAP and INT_SOURCE
ACT_X_ENABLE = 0x40         # ACT_INACT_CTL: D6 X, D5 Y, D4 Z; D7 clear compares the reading itself
ACT_ALL_AXES = 0x70
POWER_MEASURE = 0x08        # POWER_CTL bit D3: the chip is measuring
WIRING_LOOKS = 3            # looks at the pin for the chip's output to show on it
ACT_COUNTS = 16             # chip counts per THRESH_ACT step: 62.5 mg at 3.9 mg per count
ACT_STEPS_MAX = 255
INTERRUPT_RATE = 3200       # Hz; only there the chip compares the samples the driver reads
INTERRUPT_OUTPUTS = ("int1", "int2")
PIN_CONFIG_CMD = "config_endstop oid=%d pin=%s pull_up=0"
PIN_RESET_CMD = ("endstop_home oid=%d clock=0 sample_ticks=0 sample_count=0 rest_ticks=0"
                 " pin_value=0 trsync_oid=0 trigger_reason=0")
PIN_HOME_CMD = ("endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u"
                " pin_value=%c trsync_oid=%c trigger_reason=%c")
PIN_QUERY_CMD = "endstop_query_state oid=%c"
PIN_STATE_MSG = "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c"
PIN_SAMPLE_TIME, PIN_SAMPLE_COUNT = 0.000015, 4     # Klipper's own endstop debounce
PIN_REST_TIME = 0.0001      # s between two looks at the pin
PIN_LEAD = 0.050            # s the MCU gets the pin check ahead of its start, at least
PIN_SETUP_TIME = 0.100      # s before the move starts that the chip may still be set up


def flag(config, name, default):
    """A boolean option that is usually absent."""
    return default if config.get(name, None) is None else config.getboolean(name)


def interrupt_option(config):
    """(pin, chip output) of interrupt_pin and interrupt_output, or None when not set."""
    pin, output = config.get("interrupt_pin", None), config.get("interrupt_output", None)
    if pin is None or not pin.strip():
        if output is not None:
            raise config.error("accel_homing: interrupt_output needs interrupt_pin")
        return None
    output = INTERRUPT_OUTPUTS[0] if output is None else output.strip().lower()
    if output not in INTERRUPT_OUTPUTS:
        raise config.error("accel_homing: interrupt_output must be %s, not %s"
                           % (" or ".join(INTERRUPT_OUTPUTS), output))
    return pin.strip(), output


def await_detector(owner, attempt, failure):
    """Reactor thread: let the batch detector reach a stop that was requested before it."""
    reactor = owner.reactor
    deadline = reactor.monotonic() + CONFIRM_TIMEOUT
    while not attempt.done:
        now = reactor.monotonic()
        if now >= deadline:
            owner.fail_unconfirmed_stop(attempt, failure)
            return
        reactor.pause(now + 0.001)


def gc_interface(reactor):
    """How this reactor's idle garbage collection can be suspended, or None."""
    if type(getattr(reactor, "_check_gc", None)) is bool:
        return "check_gc"           # Kalico, and Klipper before its garbage_collection module
    if callable(getattr(reactor, "set_idle_notifier", None)) and hasattr(reactor, "_idle_callback"):
        return "idle_notifier"      # current Klipper collects from its idle notifier
    return None


class GcHold:
    """Suspends Python's automatic and the reactor's idle garbage collection."""

    def __init__(self, reactor):
        self.reactor = reactor
        self.saved = None

    def _idle(self, eventtime, start_busy_time):
        return False

    def hold(self):
        if self.saved is not None:
            return
        reactor, interface = self.reactor, gc_interface(self.reactor)
        saved = {"interface": interface, "python": gc.isenabled(), "reactor": None}
        if interface == "check_gc":
            saved["reactor"], reactor._check_gc = reactor._check_gc, False
        elif interface == "idle_notifier":
            saved["reactor"] = reactor._idle_callback
            reactor.set_idle_notifier(self._idle)
        gc.disable()
        self.saved = saved

    def release(self):
        saved, self.saved = self.saved, None
        if saved is None:
            return
        reactor = self.reactor
        if saved["interface"] == "check_gc":
            reactor._check_gc = saved["reactor"]
        elif saved["interface"] == "idle_notifier" and reactor._idle_callback == self._idle:
            # Leave a notifier alone that someone else set in the meantime.
            reactor.set_idle_notifier(saved["reactor"])
        if saved["python"]:
            gc.enable()


class StallGuard:
    """Keeps Python's own pauses out of a homing reference and its armed move.

    A full garbage collection stops every Python thread while it runs: tens
    of milliseconds on a small host. With CPython's default switch interval
    the serial reader thread can also wait 5 ms for a busy main thread. At
    100 mm/s every millisecond is 0.1 mm of pushing into the stop.
    """

    def __init__(self, reactor, enabled=True):
        self.reactor, self.enabled = reactor, enabled
        self.hold = GcHold(reactor)
        self.switch_interval = None     # the interval to restore while the guard is active

    def enter(self):
        """Reactor thread, toolhead stationary."""
        if not self.enabled or self.switch_interval is not None:
            return
        counts = gc.get_count()
        if counts[0] >= GC_DUE:
            # Run the collection that is due now, while nothing moves.
            gc.collect(0 if counts[1] < 10 else 1 if counts[2] < 10 else 2)
        self.hold.hold()
        self.switch_interval = sys.getswitchinterval()
        if self.switch_interval > SWITCH_INTERVAL:
            sys.setswitchinterval(SWITCH_INTERVAL)

    def exit(self, *args):
        interval, self.switch_interval = self.switch_interval, None
        if interval is None:
            return
        sys.setswitchinterval(interval)
        self.hold.release()

    def get_status(self):
        return {"enabled": self.enabled, "active": self.switch_interval is not None,
                "gc_interface": gc_interface(self.reactor), "switch_interval_s": SWITCH_INTERVAL}


class _ConvertView:
    """Runs a driver's own sample converter without touching its error counter."""

    def __init__(self, sensor):
        self._sensor = sensor
        self.last_error_count = 0

    def __getattr__(self, name):
        return getattr(self._sensor, name)


class RawBlockTap:
    """Raw blocks of a Klipper/Kalico bulk accelerometer, in the serial reader thread.

    The driver queues each sensor_bulk_data block and decodes it later, on a
    reactor timer. This puts a hook in front of that queue. The block always
    reaches the driver unchanged, also when the hook fails.
    """

    def __init__(self, sensor):
        self.sensor = sensor
        self.callback = None
        self.clock = None       # (last_sequence, time_base, chip_base, inv_freq), reactor snapshot
        self.saved = self.serial = self.reader = self.oid = None
        self.installed = False
        self.view = _ConvertView(sensor)
        self.unavailable = self._probe()

    def _probe(self):
        sensor = self.sensor
        reader = getattr(sensor, "ffreader", None)
        serial = getattr(getattr(sensor, "mcu", None), "_serial", None)
        oid = getattr(sensor, "oid", None)
        convert = getattr(type(sensor), "_convert_samples", None)
        if (reader is None or serial is None or oid is None or not callable(convert)
                or not all(hasattr(reader, name) for name in (
                    "unpack_from", "bytes_per_sample", "samples_per_block", "last_sequence",
                    "bulk_queue", "clock_sync"))
                or not callable(getattr(reader.clock_sync, "get_time_translation", None))
                or not isinstance(getattr(serial, "handlers", None), dict)
                or not callable(getattr(serial, "register_response", None))):
            return "this accelerometer driver has no raw block interface"
        self.reader, self.serial, self.oid, self.convert = reader, serial, oid, convert
        return None

    def install(self, callback):
        """Reactor thread. Returns a reason when the hook could not be placed."""
        if self.unavailable is not None:
            return self.unavailable
        if self.installed:
            self.callback = callback
            return None
        current = self.serial.handlers.get((RAW_MESSAGE, self.oid))
        if getattr(current, "__self__", None) is not self.reader.bulk_queue:
            return "the driver's raw block handler is not the expected one"
        self.saved, self.callback, self.clock = current, callback, None
        self.serial.register_response(self._on_block, RAW_MESSAGE, self.oid)
        self.installed = True
        return None

    def remove(self):
        if not self.installed:
            return
        self.installed, self.callback = False, None
        # Leave a handler alone that someone else registered after ours.
        if self.serial.handlers.get((RAW_MESSAGE, self.oid)) == self._on_block:
            self.serial.register_response(self.saved, RAW_MESSAGE, self.oid)

    def snapshot_clock(self):
        """Reactor thread, after the driver updated its sample clock."""
        try:
            translation = self.reader.clock_sync.get_time_translation()
            self.clock = (self.reader.last_sequence,) + tuple(translation)
        except Exception:
            self.clock = None   # no regression yet (a single clock point)

    def _on_block(self, params):
        callback = self.callback
        if callback is not None:
            try:
                callback(params)
            except Exception:
                # A broken hook must never cost the driver a block.
                self.callback = None
                logging.exception("accel_homing: raw block hook failed and was switched off")
        self.saved(params)

    def decode(self, params):
        """Rows (print time, x, y, z) of one block, as the driver will decode them."""
        clock = self.clock
        if clock is None:
            return None
        last_sequence, time_base, chip_base, inv_freq = clock
        reader = self.reader
        size = reader.bytes_per_sample
        data = params["data"]
        difference = (params["sequence"] - last_sequence) & 0xffff
        difference -= (difference & 0x8000) << 1
        first = (last_sequence + difference) * reader.samples_per_block - chip_base
        unpack = reader.unpack_from
        rows = [(time_base + (first + number) * inv_freq,) + unpack(data, number * size)
                for number in range(len(data) // size)]
        self.convert(self.view, rows)
        return rows


class _RawState:
    """Per-move state of the raw stop path; written by the serial reader thread."""

    def __init__(self, mode, column, squared, first_time):
        self.mode, self.column, self.squared, self.first_time = mode, column, squared, first_time
        self.decided = self.requested = False
        self.sample_time = self.host_time = self.request_time = None


def batch_only(owner, attempt):
    """Why only the batch path can stop this move, or None."""
    if attempt.experimental is not None or attempt.experimental_observe \
            or attempt.mapped_compare_max_age_s is not None:
        return "ACCEL_HOMING_EXPERIMENT measures the batch path"
    if getattr(owner, "troubleshoot", None) is not None:
        return "diagnostic capture measures the batch path"
    if owner.beta_capture is not None or owner.beta_motion_capture is not None:
        return "Beta capture measures the batch path"
    if getattr(owner.workflows, "gentle_homing", False):
        return "gentle homing times its contact on the batch path"
    if attempt.notch is not None:
        return "the notch filter runs on the batch path"
    if attempt.vector_mode and attempt.axis_mapping is None:
        return "the XYZ magnitude detector runs on the batch path"
    return None


class RawStop:
    """Requests the stop of a batch-accelerometer home from the serial reader thread.

    The batch path only looks at new data on a reactor timer. This repeats
    the armed detector's own comparison on each raw block as it arrives, so
    the stop request does not wait for that timer.

    Each axis starts in shadow mode: the raw decision is recorded but sends
    nothing. Once it matches the validated onset of an impact, later homes of
    that axis go live. A live stop that the validated detector does not reach
    fails that home, and any disagreement switches the path off until restart.
    """

    def __init__(self, owner, backend, enabled):
        self.owner, self.backend = owner, backend
        self.off = None if enabled else "fast_stop is off"
        self.tap = None
        if enabled:
            if getattr(backend, "legacy", False):
                self.off = "this Klipper version delivers no raw blocks"
            else:
                self.tap = RawBlockTap(backend.sensor)
                self.off = self.tap.unavailable
        self.mode = {}          # axis -> SHADOW or LIVE
        self.stopped = {}       # axis -> reason, until restart
        self.homes = {"shadow": 0, "live": 0, "disagreed": 0}

    # Stream lifetime (reactor thread)
    def start(self):
        if self.off is None:
            self.off = self.tap.install(self._on_block)

    def stop(self):
        if self.tap is not None:
            self.tap.remove()

    def note_batch(self):
        if self.tap is not None and self.tap.installed:
            self.tap.snapshot_clock()

    def _unsupported(self, attempt):
        if self.off is not None:
            return self.off
        if attempt.axis in self.stopped:
            return self.stopped[attempt.axis]
        return batch_only(self.owner, attempt)

    def prepare(self, attempt):
        """Reactor thread, before the attempt becomes visible to the serial thread."""
        attempt.raw_stop = None
        attempt.raw_stop_skipped = self._unsupported(attempt)
        if attempt.raw_stop_skipped is None:
            attempt.raw_stop = _RawState(self.mode.get(attempt.axis, SHADOW), 1 + attempt.index,
                                         attempt.axis_mapping is not None,
                                         attempt.arm_time + ARM_MARGIN)

    def _on_block(self, params):
        """Serial reader thread: the armed detector's comparison, one block early."""
        attempt = self.owner.attempt
        if attempt is None:
            if self.owner.push_limit.probe is not None:
                # Resting reading with max_push: measure how late raw blocks arrive.
                rows = self.tap.decode(params)
                if rows:
                    self.owner.push_limit.note_delivery("raw", rows[-1][0])
            return
        if attempt.done:
            return
        state = getattr(attempt, "raw_stop", None)
        if state is None or state.decided:
            return
        rows = self.tap.decode(params)
        if not rows:
            return
        # Same arithmetic as the batch path, so both see the same number:
        # value / GRAVITY / count_g, minus the resting reading.
        count_g, base, limit = self.backend.count_g, attempt.baseline, attempt.limit_raw
        column, first = state.column, state.first_time
        if state.squared:
            limit2 = limit * limit
            for row in rows:
                value = row[column] / GRAVITY / count_g - base
                if row[0] >= first and value * value >= limit2:
                    break
            else:
                return self._quiet(attempt, state, rows)
        else:
            for row in rows:
                if row[0] >= first and abs(row[column] / GRAVITY / count_g - base) > limit:
                    break
            else:
                return self._quiet(attempt, state, rows)
        state.sample_time, state.host_time = row[0], params.get("#receive_time")
        state.decided = True
        if state.mode == LIVE:
            state.requested = self.owner.request_stop_early(attempt)

    def _quiet(self, attempt, state, rows):
        # A live raw path has checked this block: it may keep a push limit alive.
        if state.mode == LIVE and rows[-1][0] >= state.first_time:
            self.owner.push_limit.renew(attempt, rows[-1][0], validated=False)

    def live_for(self, attempt):
        """Whether the raw path will send the stop of this move (reactor thread)."""
        return self._unsupported(attempt) is None and self.mode.get(attempt.axis) == LIVE

    def checking_for(self, attempt):
        """Whether this move is one the raw path only compares itself on."""
        return self._unsupported(attempt) is None and self.mode.get(attempt.axis) != LIVE

    def await_validation(self, attempt):
        """Reactor thread: let the validated detector reach a live raw stop."""
        state = getattr(attempt, "raw_stop", None)
        if state is not None and state.requested:
            await_detector(self.owner, attempt, "raw_stop_unconfirmed")

    def conclude(self, attempt, onset_time):
        """Reactor thread, after disarm: compare with the validated result."""
        state = getattr(attempt, "raw_stop", None)
        if state is None:
            return {"mode": "off", "reason": getattr(attempt, "raw_stop_skipped", None)}
        axis, impact = attempt.axis, attempt.reason == "impact" and onset_time is not None
        result = {"mode": state.mode, "decided": state.decided, "requested": state.requested,
                  "sample_time_s": state.sample_time, "after_onset_ms": None, "agreed": None}
        problem = None
        if state.decided and impact:
            after = state.sample_time - onset_time
            result["after_onset_ms"] = round(after * 1000.0, 3)
            tolerance = 0.5 / (self.backend.rate or self.backend.min_rate)
            if after < -tolerance:
                problem = "it would have stopped %.2f ms before the validated onset" % (-after * 1000.0)
            elif after > LATE_TOLERANCE:
                problem = "it lagged the validated onset by %.2f ms" % (after * 1000.0)
        elif state.decided:
            if attempt.reason == "raw_stop_unconfirmed" or attempt.reason is None:
                problem = "the validated detector found no impact where it decided"
        elif impact and onset_time >= state.first_time + ARM_MARGIN:
            problem = "it missed an impact the validated detector found"
        if problem is not None:
            result["agreed"] = False
            self.homes["disagreed"] += 1
            self.stopped[axis] = "off until restart: " + problem
            self.mode.pop(axis, None)
            self.owner._notice("accel_homing: %s fast stop switched off until Klipper restarts: %s."
                               " Homing continues on the batch path. Please report this with your"
                               " sensor and Klipper/Kalico version" % (axis.upper(), problem))
        elif state.decided and impact:
            result["agreed"] = True
            self.homes[state.mode] += 1
            if state.mode == SHADOW:
                self.mode[axis] = LIVE
                logging.info("accel_homing: %s fast stop matched the validated onset"
                             " (%.3f ms after it); later homes use it", axis.upper(),
                             result["after_onset_ms"])
        return result

    def describe(self, axis):
        if self.off is not None:
            return "off (%s)" % self.off
        if axis in self.stopped:
            return self.stopped[axis]
        return ("on" if self.mode.get(axis) == LIVE else
                "checking (the next impact is compared with the batch detector first)")

    def get_status(self):
        return {"available": self.off is None, "reason": self.off,
                "mode": {axis: self.mode.get(axis, SHADOW) for axis in ("x", "y")
                         if self.off is None and axis not in self.stopped},
                "stopped": dict(self.stopped), "homes": dict(self.homes)}


class McuTrigger:
    """Stops a batch-accelerometer home from the accelerometer's own MCU.

    Needs MCU firmware with the accel_homing patch. The accelerometer driver
    in the MCU then compares every sample it reads with a range and triggers
    the homing trsync itself. That stops steppers on the same MCU at once and
    steppers on other MCUs through Klipper's C dispatcher; Python is not in
    that path. The homing dispatch is created on the accelerometer's MCU for
    it, like the dispatch of a real endstop there.

    The batch detector still finds the onset and gives Klipper the trigger
    time. The range is never tighter than its threshold, so every sample that
    stops the move here also triggers there. A stop it does not confirm, or
    one that came before its onset sample, fails the home and switches this
    off until restart.
    """

    OPTION = "mcu_trigger"
    HOW = "mcu_trigger: patched accelerometer firmware stops the move itself"
    MISSING = ("mcu_trigger needs accelerometer MCU firmware with the accel_homing patch (%s)."
               " See docs/advanced/mcu-trigger.md, or remove mcu_trigger")

    def __init__(self, owner, enabled):
        self.owner = owner
        self.off = None if enabled else "mcu_trigger is off"
        self.sensor = self.mcu = None
        self.home_cmd = self.query_cmd = None
        self.stopped = None         # reason, until restart
        self.homes = {"mcu_first": 0, "host_first": 0, "host_only": 0, "disagreed": 0}

    def setup(self, sensor, name):
        """Config time. Returns a reason if this sensor cannot be used."""
        if self.off is not None:
            return None
        if name.split()[0] not in MCU_CHIPS:
            return "mcu_trigger supports %s only, not %s" % (", ".join(MCU_CHIPS), name)
        if getattr(sensor, "mcu", None) is None or getattr(sensor, "oid", None) is None \
                or getattr(sensor, "axes_map", None) is None:
            return "the %s driver has no mcu, oid and axes_map" % name
        self.sensor, self.mcu = sensor, sensor.mcu
        return None

    def dispatch_mcu(self, stepper_mcu):
        """The MCU an endstop of this module creates its homing dispatch on."""
        return stepper_mcu if self.mcu is None else self.mcu

    def check_wiring(self):
        """Reactor thread, before a homing reference. Nothing to check with the patch."""

    def connect(self, queue_for):
        """Reactor thread at connect. Returns a reason if the firmware lacks the patch."""
        if self.off is not None:
            return None
        try:
            queue = queue_for(self.mcu)
            self.home_cmd = self.mcu.lookup_command(MCU_HOME_CMD, cq=queue)
            self.query_cmd = self.mcu.lookup_query_command(
                MCU_QUERY_CMD, MCU_STATE_MSG, oid=self.sensor.oid, cq=queue)
        except Exception as exc:
            return str(exc)
        return None

    def _unsupported(self, endstop, attempt):
        if self.off is not None:
            return self.off
        if self.stopped is not None:
            return self.stopped
        trsyncs = getattr(endstop._dispatch, "_trsyncs", None)
        if not trsyncs or trsyncs[0].get_mcu() is not self.mcu:
            return "the homing dispatch is not on the accelerometer MCU"
        return batch_only(self.owner, attempt)

    def arm(self, endstop, attempt, hit_reason):
        """Reactor thread, once the dispatch of this move has started."""
        attempt.mcu_trigger = None
        attempt.mcu_trigger_skipped = self._unsupported(endstop, attempt)
        if attempt.mcu_trigger_skipped is not None:
            return
        try:
            raw_axis, scale = self.sensor.axes_map[attempt.index]
            # Detector units per chip count; the driver's scale carries the sign.
            per_count = scale / GRAVITY / self.owner.backend.count_g
            base, limit = attempt.baseline, attempt.configured_limit_raw
            ends = sorted(((base - limit) / per_count, (base + limit) / per_count))
            # Outside [low, high] is over the batch detector's limit as well.
            low = max(-32768, int(math.floor(ends[0])))
            high = min(32767, int(math.ceil(ends[1])))
            if raw_axis not in (0, 1, 2) or low >= high:
                raise ValueError("axis %r, range %r to %r" % (raw_axis, low, high))
        except Exception as exc:
            attempt.mcu_trigger_skipped = "no usable range for this move (%s)" % exc
            return
        clock = self.mcu.print_time_to_clock(attempt.arm_time + MCU_ARM_DELAY)
        self.home_cmd.send([self.sensor.oid, endstop._dispatch.get_oid(), raw_axis, low, high,
                            hit_reason, clock])
        attempt.mcu_trigger = {"axis": raw_axis, "low": low, "high": high, "fired": None,
                               "fire_time": None, "value": None}

    def _read(self, state):
        try:
            params = self.query_cmd.send([self.sensor.oid])
            state["fired"] = bool(params["fired"])
            if state["fired"]:
                clock = self.mcu.clock32_to_clock64(params["clock"])
                state["fire_time"] = self.mcu.clock_to_print_time(clock)
                state["value"] = params["value"]
        except Exception:
            logging.exception("accel_homing: could not read the MCU trigger state")

    def await_validation(self, attempt):
        """Reactor thread, after the move has ended: let the batch detector reach an MCU stop."""
        state = getattr(attempt, "mcu_trigger", None)
        if state is None:
            return
        self._read(state)
        if state["fired"]:
            await_detector(self.owner, attempt, "mcu_stop_unconfirmed")

    def release(self, attempt):
        """Reactor thread, after disarm."""
        if getattr(attempt, "mcu_trigger", None) is None:
            return
        try:
            self.home_cmd.send([self.sensor.oid, 0, MCU_DISARM, 0, 0, 0, 0])
        except Exception:
            logging.exception("accel_homing: could not disarm the MCU trigger")

    def conclude(self, attempt, onset_time):
        """Reactor thread, at disarm: compare with the validated result.

        May turn an impact into the mcu_stop_early failure.
        """
        state = getattr(attempt, "mcu_trigger", None)
        if state is None:
            return {"armed": False, "reason": getattr(attempt, "mcu_trigger_skipped", None)}
        result = {"armed": True, "fired": state["fired"], "value": state["value"],
                  "after_onset_ms": None, "first": None, "agreed": None}
        impact = attempt.reason == "impact" and onset_time is not None
        problem = None
        if state["fired"] and impact:
            after = state["fire_time"] - onset_time
            result["after_onset_ms"] = round(after * 1000.0, 3)
            if after < -MCU_EARLY_TOLERANCE:
                # The steppers had stopped before that sample: it is not the contact.
                problem = ("it stopped the move %.2f ms before the sample the batch detector"
                           " triggered on" % (-after * 1000.0))
                attempt.reason = "mcu_stop_early"
            else:
                request = attempt.request_time
                first = "mcu" if request is None or state["fire_time"] <= request else "host"
                result["first"], result["agreed"] = first, True
                self.homes[first + "_first"] += 1
        elif state["fired"] and attempt.reason in (None, "mcu_stop_unconfirmed"):
            problem = "the batch detector found no impact where it stopped the move"
        elif impact and state["fired"] is False:
            self.homes["host_only"] += 1
        if problem is not None:
            result["agreed"] = False
            self.homes["disagreed"] += 1
            self.stopped = "off until restart: " + problem
            self.owner._notice("accel_homing: %s MCU trigger switched off until Klipper restarts: %s."
                               " That home was rejected. Please report this with your sensor, board"
                               " and Klipper/Kalico version" % (attempt.axis.upper(), problem))
        return result

    def describe(self):
        if self.off is not None:
            return "off" if self.off == "mcu_trigger is off" else "off (%s)" % self.off
        return self.stopped or "on"

    def get_status(self):
        return {"enabled": self.off is None, "reason": self.off or self.stopped,
                "homes": dict(self.homes)}


class InterruptTrigger(McuTrigger):
    """Stops a home from the ADXL345's own interrupt output, on stock firmware.

    For boards that connect INT1 or INT2 of the chip to an input of the MCU
    that reads it. The chip raises that output when a reading on the homing
    axis exceeds its activity threshold, and the MCU's ordinary endstop code
    watches the input and triggers the homing trsync. Everything else is as
    with the firmware patch: the dispatch is on the accelerometer's MCU, the
    batch detector judges the home, and a stop it does not confirm switches
    this off until restart.

    The chip compares the size of its reading, not the change from the
    resting reading, in steps of 62.5 mg. The threshold is therefore the
    detector's limit plus the resting reading, rounded up: a reading the chip
    fires on is over the detector's limit as well. That holds at 3200 Hz
    only, where the readings the chip compares are the samples the driver
    gets; at lower rates the chip sees peaks the samples do not show.

    Nothing is armed before the pin has been seen to follow the chip: once
    after each start, at rest, the chip is made to raise its output on
    gravity alone. A pin that does not follow it switches this off until
    restart, and homing continues through the host.
    """

    OPTION = "interrupt_pin"
    HOW = "interrupt_pin: the accelerometer's interrupt output stops the move itself"
    MISSING = ("interrupt_pin cannot be used with the firmware of the accelerometer's MCU (%s)."
               " Remove interrupt_pin")

    def __init__(self, owner, pin, output):
        McuTrigger.__init__(self, owner, True)
        self.pin, self.output = pin, output
        self.oid = self.mcu_pin = None
        self.sample_ticks = self.rest_ticks = None
        self.wired = None           # True once the pin was seen to follow the chip, False if not

    def setup(self, sensor, name):
        """Config time. Returns a reason if this sensor or pin cannot be used."""
        if name.split()[0] not in MCU_CHIPS:
            return "interrupt_pin supports %s only, not %s" % (", ".join(MCU_CHIPS), name)
        if getattr(sensor, "mcu", None) is None or getattr(sensor, "axes_map", None) is None \
                or not callable(getattr(sensor, "set_reg", None)) \
                or not callable(getattr(sensor, "read_reg", None)):
            return "the %s driver has no mcu, axes_map, set_reg and read_reg" % name
        if getattr(sensor, "data_rate", None) != INTERRUPT_RATE:
            return ("interrupt_pin needs rate: %d in [%s]; at a lower rate the chip compares"
                    " readings the driver does not get" % (INTERRUPT_RATE, name))
        try:
            params = self.owner.printer.lookup_object("pins").lookup_pin(self.pin)
        except Exception as exc:
            return "interrupt_pin %s cannot be used (%s)" % (self.pin, exc)
        if params["chip"] is not sensor.mcu:
            return "interrupt_pin %s is not on the MCU that reads [%s]" % (self.pin, name)
        self.sensor, self.mcu, self.mcu_pin = sensor, sensor.mcu, params["pin"]
        self.oid = self.mcu.create_oid()
        self.mcu.register_config_callback(self._build_config)
        return None

    def _build_config(self):
        self.mcu.add_config_cmd(PIN_CONFIG_CMD % (self.oid, self.mcu_pin))
        self.mcu.add_config_cmd(PIN_RESET_CMD % (self.oid,), on_restart=True)

    def connect(self, queue_for):
        """Reactor thread at connect. Returns a reason if the endstop commands are missing."""
        try:
            queue = queue_for(self.mcu)
            self.home_cmd = self.mcu.lookup_command(PIN_HOME_CMD, cq=queue)
            self.query_cmd = self.mcu.lookup_query_command(
                PIN_QUERY_CMD, PIN_STATE_MSG, oid=self.oid, cq=queue)
            self.sample_ticks = self.mcu.seconds_to_clock(PIN_SAMPLE_TIME)
            self.rest_ticks = self.mcu.seconds_to_clock(PIN_REST_TIME)
        except Exception as exc:
            return str(exc)
        return None

    def _pin(self):
        return bool(self.query_cmd.send([self.oid])["pin_value"])

    def _raises(self, output):
        """Does the pin go high when the chip raises this output? Leaves it raised."""
        sensor = self.sensor
        sensor.set_reg(REG_INT_ENABLE, 0x00)
        sensor.read_reg(REG_INT_SOURCE)
        sensor.set_reg(REG_INT_MAP, INT_ACTIVITY if output == "int2" else 0x00)
        sensor.set_reg(REG_INT_ENABLE, INT_ACTIVITY)
        return any(self._pin() for _ in range(WIRING_LOOKS))

    def _interrupt_off(self):
        self.sensor.set_reg(REG_INT_ENABLE, 0x00)
        self.sensor.read_reg(REG_INT_SOURCE)        # reading it clears the event

    def _wiring(self):
        """Why the pin is not the chip's interrupt output, or None.

        None also when the chip is not measuring yet; self.wired then stays
        unset and the next move checks again.
        """
        sensor = self.sensor
        if self.query_cmd is None or not sensor.read_reg(REG_POWER_CTL) & POWER_MEASURE:
            return None
        self._interrupt_off()
        if self._pin():
            return "%s reads high while the chip's interrupt is off" % self.pin
        # Gravity is over the lowest threshold on some axis, so the chip
        # raises its output without any motion.
        sensor.set_reg(REG_THRESH_ACT, 1)
        sensor.set_reg(REG_ACT_INACT_CTL, ACT_ALL_AXES)
        if not self._raises(self.output):
            other = INTERRUPT_OUTPUTS[self.output == INTERRUPT_OUTPUTS[0]]
            if self._raises(other):
                return ("%s follows the chip's %s output, not %s; set interrupt_output: %s"
                        % (self.pin, other, self.output, other))
            return "%s does not follow the chip's interrupt output" % self.pin
        self._interrupt_off()
        if self._pin():
            return "%s stays high after the chip's interrupt was cleared" % self.pin
        self.wired = True
        return None

    def check_wiring(self):
        """Reactor thread, toolhead at rest, before a homing reference: once per start."""
        if self.wired is not None or self.stopped is not None:
            return
        try:
            problem = self._wiring()
        except Exception as exc:
            problem = "the wiring check could not run (%s)" % exc
        if problem is None:
            return
        self.wired = False
        try:
            self._interrupt_off()
        except Exception:
            logging.exception("accel_homing: could not switch the accelerometer interrupt off")
        self.stopped = "off until restart: " + problem
        self.owner._notice("accel_homing: MCU trigger switched off until Klipper restarts: %s."
                           " Homing continues through the host. Check interrupt_pin and"
                           " interrupt_output in [accel_homing], or remove them" % problem)

    def _unsupported(self, endstop, attempt):
        reason = McuTrigger._unsupported(self, endstop, attempt)
        if reason is None and self.wired is not True:
            return "the pin has not been checked against the chip yet"
        return reason

    def describe(self):
        if self.stopped is None and self.wired is None:
            return "on (the pin is checked against the chip at the next home)"
        return McuTrigger.describe(self)

    def _steps(self, attempt):
        """Chip axis and THRESH_ACT value that never fire below the detector's limit."""
        raw_axis, scale = self.sensor.axes_map[attempt.index]
        # Detector units per chip count; the chip compares the count's size.
        per_count = abs(scale / GRAVITY / self.owner.backend.count_g)
        reach = attempt.configured_limit_raw + abs(attempt.baseline)
        # A reading the chip fires on is at least `steps` steps from zero,
        # which is more than the limit away from the resting reading.
        steps = int(math.floor(reach / (ACT_COUNTS * per_count))) + 1
        if raw_axis not in (0, 1, 2):
            raise ValueError("axis %r" % (raw_axis,))
        if not 1 <= steps <= ACT_STEPS_MAX:
            raise ValueError("it needs step %d of the chip's %d" % (steps, ACT_STEPS_MAX))
        return raw_axis, steps

    def _program(self, raw_axis, steps):
        """Reactor thread, toolhead at rest. Returns a reason if the chip is not usable."""
        sensor = self.sensor
        sensor.set_reg(REG_INT_ENABLE, 0x00)    # the datasheet asks for this while configuring
        sensor.set_reg(REG_THRESH_ACT, steps)
        sensor.set_reg(REG_ACT_INACT_CTL, ACT_X_ENABLE >> raw_axis)
        sensor.set_reg(REG_INT_MAP, INT_ACTIVITY if self.output == "int2" else 0x00)
        sensor.read_reg(REG_INT_SOURCE)         # reading it clears an earlier event
        sensor.set_reg(REG_INT_ENABLE, INT_ACTIVITY)
        if sensor.read_reg(REG_INT_SOURCE) & INT_ACTIVITY:
            return "the chip reported a reading over the threshold with the toolhead at rest"
        return None

    def _now(self):
        """Print time now, or None."""
        try:
            return self.owner.main_mcu.estimated_print_time(self.owner.reactor.monotonic())
        except Exception:
            return None

    def _quiet(self):
        """Stop watching the pin and take the interrupt off it."""
        try:
            self.home_cmd.send([self.oid, 0, 0, 0, 0, 0, 0, 0])
        except Exception:
            logging.exception("accel_homing: could not stop watching the interrupt pin")
        try:
            self.sensor.set_reg(REG_INT_ENABLE, 0x00)
        except Exception:
            logging.exception("accel_homing: could not switch the accelerometer interrupt off")

    def arm(self, endstop, attempt, hit_reason):
        """Reactor thread, once the dispatch of this move has started."""
        attempt.mcu_trigger = None
        attempt.mcu_trigger_skipped = self._unsupported(endstop, attempt)
        if attempt.mcu_trigger_skipped is not None:
            return
        try:
            raw_axis, steps = self._steps(attempt)
        except Exception as exc:
            attempt.mcu_trigger_skipped = "no usable threshold for this move (%s)" % exc
            return
        now = self._now()
        if now is not None and attempt.arm_time - now < PIN_SETUP_TIME:
            # Setting the chip up waits for its answers. That must not make
            # the host late with the move itself.
            attempt.mcu_trigger_skipped = ("the move starts in %.0f ms, too soon to set the chip up"
                                           % ((attempt.arm_time - now) * 1000.0))
            return
        try:
            problem = self._program(raw_axis, steps)
        except Exception as exc:
            problem = "the chip's interrupt could not be set up (%s)" % exc
        if problem is not None:
            # The host stops this home and the later ones, as without the option.
            self._quiet()
            self.stopped = attempt.mcu_trigger_skipped = "off until restart: " + problem
            self.owner._notice("accel_homing: %s MCU trigger switched off until Klipper restarts: %s."
                               " Homing continues through the host. Please report this with your"
                               " board and Klipper/Kalico version" % (attempt.axis.upper(), problem))
            return
        start, now = attempt.arm_time + MCU_ARM_DELAY, self._now()
        if now is not None:
            start = max(start, now + PIN_LEAD)      # the chip took long to answer
        # Sent at once, not held for its clock: nothing may wait in front of
        # a stop request on this queue.
        self.home_cmd.send([self.oid, self.mcu.print_time_to_clock(start), self.sample_ticks,
                            PIN_SAMPLE_COUNT, self.rest_ticks, 1, endstop._dispatch.get_oid(),
                            hit_reason])
        attempt.mcu_trigger = {"axis": raw_axis, "steps": steps, "start": start, "fired": None,
                               "fire_time": None, "value": None}

    def _read(self, state):
        try:
            params = self.query_cmd.send([self.oid])
            state["fired"] = False
            if params["pin_value"]:
                # The chip holds its output until INT_SOURCE is read. The MCU
                # noted the first look that found it set.
                clock = self.mcu.clock32_to_clock64(params["next_clock"]) - self.rest_ticks
                fire_time = self.mcu.clock_to_print_time(clock)
                if fire_time >= state["start"] - PIN_REST_TIME:     # else a note of an earlier home
                    state["fired"], state["fire_time"] = True, fire_time
        except Exception:
            state["fired"] = None
            logging.exception("accel_homing: could not read the interrupt pin state")

    def release(self, attempt):
        """Reactor thread, after disarm."""
        if getattr(attempt, "mcu_trigger", None) is not None:
            self._quiet()

    def conclude(self, attempt, onset_time):
        result = McuTrigger.conclude(self, attempt, onset_time)
        result["source"] = "interrupt_pin"
        state = getattr(attempt, "mcu_trigger", None)
        if state is not None:
            result["threshold_steps"] = state["steps"]
        return result

    def get_status(self):
        return dict(McuTrigger.get_status(self), source="interrupt_pin", pin=self.pin,
                    output=self.output, wired=self.wired)


class _FirstLease:
    """Stands in for a trsync's own timeout command while its dispatch starts."""

    def __init__(self, command, start, clock):
        self.command, self.start, self.clock, self.sent = command, start, clock, 0

    def send(self, data=(), minclock=0, reqclock=0):
        # Requested for the start of the move, like trsync_start, so that it
        # is on the wire as early as that command whatever Klipper asked for.
        self.sent += 1
        self.command.send([data[0], self.clock], reqclock=self.start)


class _Lease:
    """Stop timer of one armed move, renewed while fresh quiet data keeps arriving."""

    def __init__(self, limit_mm, duration, targets, expiry):
        self.limit_mm, self.duration, self.targets = limit_mm, duration, targets
        self.expiry = expiry        # print time the stepper MCUs stop at unless renewed
        self.validated = None       # newest sample time the validated detector found quiet
        self.lock = threading.Lock()
        self.renewals = 0
        self.headroom = None        # s the lease still had when it was renewed, smallest seen
        self.ended = False          # a renewal came after the stop time: the MCU has stopped
        self.lapsed = False         # the MCU reported that it stopped the move on this timeout
        self.measured = None        # delivery measured during this move's resting reading
        self.speed = None           # mm/s this lease was sized for


class PushLimit:
    """Bounds how far the steppers can be driven without fresh accelerometer data.

    Klipper stops a homing move on the stepper MCU when the trsync timeout
    expires. Stock code keeps extending that timeout while the host answers,
    by 250 ms with all steppers on one MCU, and it knows nothing about the
    accelerometer. With max_push the plugin takes over that timeout for its
    homes: each batch the detector found quiet moves it to that batch's time
    plus max_push / speed. When the sensor, the link, Python or the detector
    falls behind, the stepper MCU stops the move by itself and the home fails
    instead of pushing into the stop.

    A renewal that reaches the MCU after its own time is harmless only while
    every renewal is later than the one before: the earlier timeout has then
    already stopped the move and the firmware ignores the command. A timeout
    that arrives late and is earlier than the one in force shuts the MCU
    down instead. The first lease is therefore sent in place of Klipper's own
    timeout, with the lead time of its trsync_start command, and the host's C
    helper is kept from extending the timeout afterwards.
    """

    def __init__(self, owner, limits):
        self.owner = owner
        self.limits = dict(limits)      # axis -> mm, 0 is off
        self.commands = {}              # mcu -> renewal command on the plugin's stop queue
        self.ffi_lib = None
        self.probe = None
        self.measured = None            # delivery measured for the last checked move
        self.homes = {"bounded": 0, "lapsed": 0}

    def enabled(self, axis):
        return bool(self.limits.get(axis))

    def connect(self, endstops, queue_for):
        """Reactor thread at connect. Returns a reason if the firmware interface is missing."""
        if not any(self.limits.values()):
            return None
        try:
            import chelper
            self.ffi_lib = chelper.get_ffi()[1]
            setup = self.ffi_lib.trdispatch_mcu_setup
        except Exception:
            return "this Klipper version has no trdispatch_mcu_setup"
        if not callable(setup):
            return "this Klipper version has no trdispatch_mcu_setup"
        for axis, endstop in endstops.items():
            if not self.enabled(axis):
                continue
            trsyncs = getattr(getattr(endstop, "_dispatch", None), "_trsyncs", None)
            if not trsyncs:
                return "the %s homing dispatch has no trsync list" % axis.upper()
            for trsync in trsyncs:
                mcu = trsync.get_mcu()
                if (getattr(trsync, "_trdispatch_mcu", None) is None
                        or not hasattr(trsync, "_trsync_set_timeout_cmd")):
                    return "the %s trsync has no dispatch handle or timeout command" % axis.upper()
                try:
                    if mcu not in self.commands:
                        self.commands[mcu] = mcu.lookup_command(SET_TIMEOUT_CMD, cq=queue_for(mcu))
                except Exception as exc:
                    return "the stepper MCU has no trsync_set_timeout command (%s)" % exc
        return None

    # Delivery measured during the resting reading
    def begin_reference(self, axis):
        self.probe = {} if self.enabled(axis) else None

    def note_delivery(self, path, sample_time):
        """Any thread: data up to sample_time has just become usable on this path."""
        probe = self.probe
        if probe is None:
            return
        try:
            now = self.owner.main_mcu.estimated_print_time(self.owner.reactor.monotonic())
        except Exception:
            return
        previous, worst, count = probe.get(path, (None, 0.0, 0))
        if previous is not None and sample_time > previous:
            # A renewal sent now replaces a lease that is based on `previous`.
            worst, count = max(worst, now - previous), count + 1
        probe[path] = (sample_time, worst, count)

    def required(self, path):
        entry = (self.probe or {}).get(path)
        if entry is None or entry[2] < 3:
            return None
        return entry[1] * LEASE_HEADROOM + LEASE_TRANSIT

    def check(self, axis, speed, path, checking=False, longest=0.05):
        """Reactor thread before arming: (lease seconds, error text, notice text).

        `checking` is set while the fast stop of this axis still compares
        itself with the batch detector. Only the batch path can keep the
        limit alive for that home, so the limit is widened to what that path
        needs, never beyond `longest` seconds, and the home says so.
        """
        limit = self.limits.get(axis)
        if not limit:
            return None, None, None
        duration = limit / speed
        required = self.required(path)
        self.measured = {"path": path, "required_ms": None if required is None
                         else round(required * 1000.0, 3),
                         "batches": {name: entry[2] for name, entry in (self.probe or {}).items()},
                         "worst_ms": {name: round(entry[1] * 1000.0, 3)
                                      for name, entry in (self.probe or {}).items()}}
        self.probe = None
        if required is None:
            return None, ("%s max_push: delivery of accelerometer data could not be measured during"
                          " the resting reading" % axis.upper()), None
        if duration >= required:
            return duration, None, None
        if checking and required <= longest:
            return required, None, (
                "accel_homing: %s push limit is %.2f mm for this home instead of %.12g mm. The fast"
                " stop is still being checked against the batch detector after the restart, and"
                " on the batch path data needs %.1f ms to arrive"
                % (axis.upper(), required * speed, limit, required * 1000.0))
        return None, (
            "%s max_push %.3g mm allows %.1f ms without fresh data at %.6g mm/s, but data"
            " needed %.1f ms to arrive during the resting reading. Raise %s_max_push to at"
            " least %.2f mm or lower the homing speed"
            % (axis.upper(), limit, duration * 1000.0, speed, required * 1000.0, axis,
               required * speed + 0.005)), None

    def start(self, endstop, attempt, print_time):
        """Reactor thread: starts the dispatch of this move and returns its completion.

        With a lease, Klipper's own timeout of 25 or 250 ms is never sent:
        the first lease goes out in its place.
        """
        dispatch = endstop._dispatch
        duration = getattr(attempt, "lease_duration", None)
        attempt.lease = None
        if duration is None:
            return dispatch.start(print_time)
        expiry = print_time + duration + FIRST_LEASE_GRACE
        stand_ins = []
        for trsync in dispatch._trsyncs:
            mcu = trsync.get_mcu()
            stand_ins.append((trsync, _FirstLease(
                trsync._trsync_set_timeout_cmd, mcu.print_time_to_clock(print_time),
                mcu.print_time_to_clock(expiry))))
        if any(not callable(getattr(stand_in.command, "send", None)) for _, stand_in in stand_ins):
            raise self._unusable("its trsync has no timeout command")
        try:
            for trsync, stand_in in stand_ins:
                trsync._trsync_set_timeout_cmd = stand_in
            completion = dispatch.start(print_time)
        finally:
            for trsync, stand_in in stand_ins:
                trsync._trsync_set_timeout_cmd = stand_in.command
        if any(stand_in.sent != 1 for _, stand_in in stand_ins):
            # The timeout in force is not the first lease. A renewal could then
            # be earlier than it, so no renewal may ever be sent for this move.
            dispatch.stop()
            raise self._unusable("its homing start did not set the stepper timeout once per MCU")
        targets = []
        for trsync, stand_in in stand_ins:
            mcu = trsync.get_mcu()
            # Klipper's C helper extends the timeout from the MCU's status
            # reports once it would move by min_extend_ticks. Told that the
            # timeout is at clock 0 and never to add anything, it would have to
            # see an MCU clock of NO_EXTENSION ticks to send one. That holds
            # for its comparison before and after Klipper's fix of 2026-11
            # (the older one is unsigned, so no expire clock in the future and
            # no large min_extend_ticks alone keeps it quiet).
            self.ffi_lib.trdispatch_mcu_setup(trsync._trdispatch_mcu, stand_in.start, 0, 0,
                                              NO_EXTENSION)
            targets.append((self.commands[mcu], trsync.get_oid(), mcu))
        attempt.lease = _Lease(self.limits[attempt.axis], duration, targets, expiry)
        attempt.lease.measured = self.measured
        attempt.lease.speed = attempt.effective_speed
        return completion

    def _unusable(self, reason):
        self.owner._end_session()
        return self.owner.printer.command_error(
            "accel_homing: max_push cannot be used with this Klipper version: %s. No motion"
            " requested. Remove max_push (and x_max_push, y_max_push) to home without that"
            " limit" % reason)

    def renew(self, attempt, sample_time, validated=True):
        """Any thread: the detector found the data up to sample_time quiet."""
        lease = getattr(attempt, "lease", None)
        if lease is None or attempt.done:
            return
        if validated:
            if lease.validated is None or sample_time > lease.validated:
                lease.validated = sample_time
        else:
            # Raw blocks may run ahead of the validated detector by no more
            # than the stream timeout, the plugin's own limit for silence.
            checked = attempt.arm_time if lease.validated is None else lease.validated
            sample_time = min(sample_time, checked + self.owner.stream_timeout)
        expiry = sample_time + lease.duration
        with lease.lock:
            if lease.ended or expiry < lease.expiry + LEASE_STEP:
                return
            try:
                now = self.owner.main_mcu.estimated_print_time(self.owner.reactor.monotonic())
                left = lease.expiry - now
            except Exception:
                left = None
            if left is not None:
                if lease.headroom is None or left < lease.headroom:
                    lease.headroom = left
                if left <= 0.0:
                    # The stepper MCU has stopped the move; it would ignore this.
                    lease.ended = True
                    return
            lease.expiry = expiry
            for command, oid, mcu in lease.targets:
                command.send([oid, mcu.print_time_to_clock(expiry)])
            lease.renewals += 1

    def conclude(self, attempt):
        """Record fields of a bounded move, at disarm."""
        lease = getattr(attempt, "lease", None)
        if lease is None:
            return None
        return {"configured_mm": lease.limit_mm,
                "limit_mm": round(lease.duration * lease.speed, 3) if lease.speed else lease.limit_mm,
                "lease_ms": round(lease.duration * 1000.0, 3),
                "renewals": lease.renewals, "lapsed": False,
                "min_headroom_ms": (None if lease.headroom is None
                                    else round(lease.headroom * 1000.0, 3)),
                "delivery": lease.measured}

    def finished(self, attempt, lapsed):
        """Once the stepper MCU has reported why the move ended."""
        lease = getattr(attempt, "lease", None)
        if lease is None:
            return
        lease.lapsed = lapsed
        self.homes["lapsed" if lapsed else "bounded"] += 1
        if lapsed and isinstance(getattr(attempt, "record", None), dict):
            attempt.record["result"] = "push_limit"
            if isinstance(attempt.record.get("push_limit"), dict):
                attempt.record["push_limit"]["lapsed"] = True

    def describe(self, axis):
        limit = self.limits.get(axis)
        return "off" if not limit else "%.12g mm" % limit

    def get_status(self):
        return {"max_push": dict(self.limits), "homes": dict(self.homes),
                "last_delivery": self.measured}
