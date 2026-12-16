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
import sys

GRAVITY = 9806.65
SWITCH_INTERVAL = 0.0005    # s; CPython's default 5 ms can hold the serial reader back that long
GC_DUE = 700                # gen-0 allocations after which Klipper's reactor collects when idle
RAW_MESSAGE = "sensor_bulk_data"
ARM_MARGIN = 0.001          # s after arm before a raw sample may request a stop
CONFIRM_TIMEOUT = 0.100     # s the validated detector gets to reach a raw stop
LATE_TOLERANCE = 0.010      # s a raw decision may come after the validated onset
SHADOW, LIVE = "shadow", "live"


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
        owner = self.owner
        if self.off is not None:
            return self.off
        if attempt.axis in self.stopped:
            return self.stopped[attempt.axis]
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
        if attempt is None or attempt.done:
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
                return
        else:
            for row in rows:
                if row[0] >= first and abs(row[column] / GRAVITY / count_g - base) > limit:
                    break
            else:
                return
        state.sample_time, state.host_time = row[0], params.get("#receive_time")
        state.decided = True
        if state.mode == LIVE:
            state.requested = self.owner.request_stop_early(attempt)

    def await_validation(self, attempt):
        """Reactor thread: let the validated detector reach a live raw stop."""
        state = getattr(attempt, "raw_stop", None)
        if state is None or not state.requested:
            return
        reactor = self.owner.reactor
        deadline = reactor.monotonic() + CONFIRM_TIMEOUT
        while not attempt.done:
            now = reactor.monotonic()
            if now >= deadline:
                self.owner.fail_unconfirmed_stop(attempt)
                return
            reactor.pause(now + 0.001)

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
