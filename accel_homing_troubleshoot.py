# Opt-in accelerometer homing evidence recorder. GPLv3.
"""Bounded, passive observation; file export and plotting only after cleanup.

Positions and travel in this report are commanded/MCU step accounting. They do
not measure carriage position or prove absence of lost steps. Host stop dispatch
is not a measurement of hardware receipt. Missing evidence is never zero.
"""
from array import array
from collections import deque
import csv
import datetime
import gc
import gzip
import hashlib
import importlib.util
import itertools
import json
import math
import os
from pathlib import Path
import platform
import re
import stat as stat_mode
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import uuid
import zipfile

SCHEMA = "accel_homing_troubleshoot_v1"
MAX_RAW_ROWS = 1000000  # 32 MB in four-double arrays, across the whole run.
MAX_HOME_ROWS = 200000  # Matches the core capture ceiling.
MAX_HOME_BATCHES = 512
INITIAL_HOME_BATCHES = 128
MAX_EVENTS = 3000
MAX_HOMES = 102
LOG_LIMIT = 2 * 1024 * 1024
MAX_TIMING_ROWS = 1024  # Per home, independently of packet/raw retention.
MAX_SLOW_TIMING_ROWS = 64
TIMING_INTERVAL = .020
SLOW_TIMING = .020
MAX_QUEUE_BLOCKS = 64  # Scalar provenance only, never sensor payload bytes.
MAX_ENVIRONMENT_OBJECTS = 32


def _compare_mode(session):
    return (session.get("experiment") or {}).get("mode") == "COMPARE"


def _home_environment(workflow, now):
    """Cached thermal/fan state and local OS counters; no hardware queries."""
    thermal, observed = {}, 0
    keys = ("temperature", "target", "power", "speed", "rpm", "measured_min_temp", "measured_max_temp")
    for name, obj in workflow.printer.lookup_objects():
        if (name in ("fan", "heater_bed", "extruder") or name.startswith((
                "fan_generic ", "heater_fan ", "controller_fan ", "temperature_fan ",
                "temperature_sensor ", "heater_generic ", "extruder"))):
            observed += 1
            if len(thermal) >= MAX_ENVIRONMENT_OBJECTS:
                continue
            status = _observe(obj, "get_status", now)
            thermal[name] = {key: status[key] for key in keys if key in status}
            if not thermal[name]:
                thermal[name] = {"unavailable": "cached scalar status unavailable"}
    host = {"process_cpu_s": time.process_time(), "load_average_1_5_15": None,
            "resource_usage": None, "cpu_scope": "whole process, including other threads"}
    try:
        host["load_average_1_5_15"] = list(os.getloadavg())
    except (AttributeError, OSError):
        pass
    try:
        import resource
        usage = resource.getrusage(resource.RUSAGE_SELF)
        host["resource_usage"] = {"user_cpu_s": usage.ru_utime, "system_cpu_s": usage.ru_stime,
            "max_rss_native_units": usage.ru_maxrss, "minor_faults": usage.ru_minflt,
            "major_faults": usage.ru_majflt, "voluntary_context_switches": usage.ru_nvcsw,
            "involuntary_context_switches": usage.ru_nivcsw,
            "max_rss_units": "KiB on Linux; bytes on macOS; OS-native otherwise"}
    except (ImportError, AttributeError, OSError):
        pass
    return {"cached_thermal_fan": thermal, "objects_observed": observed,
            "objects_omitted": observed - len(thermal), "object_limit": MAX_ENVIRONMENT_OBJECTS,
            "host": host, "provenance": "cached get_status accessors and local OS process/load counters"}


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def clean(value, depth=0):
    """Small, finite JSON snapshots; never stringify arbitrary firmware objects."""
    if value is None or type(value) in (str, bool, int):
        return value[:4096] if isinstance(value, str) else value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if depth >= 8:
        return {"omitted": "snapshot depth bound"}
    if isinstance(value, dict):
        result = {str(key)[:128]: clean(item, depth + 1)
                  for key, item in list(value.items())[:128] if str(key) != "_record"}
        if len(value) > 128:
            result["_omitted_keys"] = len(value) - 128
        return result
    if isinstance(value, (tuple, list)):
        result = [clean(item, depth + 1) for item in value[:256]]
        if len(value) > 256:
            result.append({"omitted_items": len(value) - 256})
        return result
    return {"unavailable_type": type(value).__name__}


def exception_context(exc, phase):
    text = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__))
    return {"type": type(exc).__module__ + "." + type(exc).__name__, "message": str(exc),
            "phase": phase, "traceback": text[-4000:], "traceback_characters": len(text),
            "traceback_truncated": len(text) > 4000}


def export_experiment_failure(workflow, gcmd, reason, *, log_cursor=None, partial=None, exception=None):
    """Export rejected command evidence without beginning a motion workflow."""
    starting_result = workflow.last_result
    partial = partial if isinstance(partial, dict) and partial.get("mode") == "experiment" else None
    run_id = partial.get("run_id") if partial else None
    valid_id = isinstance(run_id, str) and len(run_id) == 32 and all(c in "0123456789abcdef" for c in run_id)
    run_id = run_id if valid_id else uuid.uuid4().hex
    root = Path(workflow.charts_directory) / "experiment"
    root.mkdir(parents=True, exist_ok=True)
    folder = root / run_id
    if not (partial and valid_id and folder.is_dir()):
        folder.mkdir()
    supplied = gcmd.get_command_parameters()
    allowed = {"AXIS", "MODE", "SAMPLES", "CENTERED", "SPEED", "GC_GUARD", "MAX_SAMPLE_AGE"}
    arguments = {key: value for key, value in supplied.items() if key in allowed}
    details = {"command": "ACCEL_HOMING_EXPERIMENT", "run_id": run_id,
               "phase": "export_failure" if partial else "preflight", "reason": reason,
               "arguments": arguments, "unsupported_argument_names": sorted(set(supplied) - allowed),
               "log_cursor": log_cursor, "partial_result": partial, "exception": exception}
    result = dict(partial or {}, mode="experiment", run_id=run_id,
                  result=(partial or {}).get("result", "rejected"), reason=reason)
    result.pop("artifacts", None)
    if exception is not None:
        result["exception"] = exception
    report = {"schema": SCHEMA, "command": "ACCEL_HOMING_EXPERIMENT", "run_id": run_id,
              "created_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
              "phase": details["phase"], "arguments": clean(arguments),
              "unsupported_argument_names": details["unsupported_argument_names"],
              "ending": clean(result), "snapshot": snapshot(workflow),
              "debug": write_debug_context(folder, workflow.printer, details=details)}
    if partial is None:
        # Cached detector records may belong to an earlier unrelated command.
        report["snapshot"].get("runtime", {}).pop("last", None)
    # A partially exported run may already have its complete home/capture
    # manifest. Keep it intact and add the command failure as separate evidence.
    manifest = folder / ("command-failure.json" if (folder / "manifest.json").exists() else "manifest.json")
    write_json(manifest, report)
    archive = folder.with_suffix(".zip")
    if archive.exists():
        archive = folder.with_name(folder.name + "-failure-" + uuid.uuid4().hex[:8]).with_suffix(".zip")
    def cooperate():
        if workflow.last_result is not starting_result or not workflow._experiment_export_idle():
            raise ValueError("failure archive interrupted by another workflow or motion")
        workflow.reactor.pause(workflow.reactor.monotonic())
        if workflow.last_result is not starting_result or not workflow._experiment_export_idle():
            raise ValueError("failure archive interrupted by another workflow or motion")
    write_run_archive(folder, archive, cooperate=cooperate, prefix=folder.name)
    result["artifacts"] = {"folder": str(folder), "manifest": str(manifest), "archive": str(archive),
                           "debug": report["debug"], "render": {"result": "not_attempted"}}
    return result


def _observe(obj, method, *args):
    try:
        callback = getattr(obj, method, None)
        return clean(callback(*args)) if callable(callback) else {"unavailable": method}
    except Exception as exc:
        return {"unavailable": method, "error": str(exc)[:512]}


def _snapshot(workflow):
    """Cached status and position accessors only; no MCU register queries."""
    owner, now = workflow.owner, workflow.reactor.monotonic()
    toolhead = owner.toolhead
    kin = toolhead.get_kinematics()
    steppers = []
    for stepper in kin.get_steppers():
        steppers.append({"name": _observe(stepper, "get_name"),
                         "mcu_position_steps": _observe(stepper, "get_mcu_position"),
                         "commanded_position_mm": _observe(stepper, "get_commanded_position"),
                         "step_distance_mm": _observe(stepper, "get_step_dist")})
    objects = {}
    for name, obj in workflow.printer.lookup_objects():
        if name == "mcu" or name.startswith(("mcu ", "tmc")):
            objects[name] = {"status": _observe(obj, "get_status", now)}
            if name == "mcu" or name.startswith("mcu "):
                objects[name]["stats"] = _observe(obj, "stats", now)
    result = {"host_monotonic_s": now, "logical_commanded_position_mm": clean(toolhead.get_position()),
            "kinematic_limits": clean(getattr(kin, "limits", None)),
            "kinematic_status": _observe(kin, "get_status", now),
            "toolhead_status": _observe(toolhead, "get_status", now),
            "max_velocity_and_acceleration": _observe(toolhead, "get_max_velocity"),
            "backend_cached_status": _observe(getattr(owner, "backend", None), "get_status"),
            "steppers": steppers, "cached_mcu_tmc": objects,
            "runtime": clean({name: getattr(owner, name, None) for name in (
                "threshold_g", "impact_sign", "homing_accel", "back_off_dist", "saved_accel",
                "operation_generation", "sensor_fault", "scale", "session_scale", "full_scale_g",
                "sensor_name", "baseline_status", "baseline_time", "baseline_batches",
                "stream_timeout", "stream_on", "native_stream_generation", "last")})}
    if _compare_mode(getattr(workflow, "session", None) or {}):
        result["comparison_environment"] = _home_environment(workflow, now)
    return result


def snapshot(workflow):
    try:
        return _snapshot(workflow)
    except Exception as exc:
        return {"unavailable": "cached state snapshot", "error": str(exc)}


def _diagnostic_settings(settings, sensor_name):
    # Never include macros, network/auth settings or arbitrary complete configs.
    allowed = lambda name: name in ("printer", "accel_homing", "beacon_accel_homing", "beacon", "cartographer", "mcu") or name.startswith((
        "stepper_", "tmc", "mcu ", "accel_homing_model ", "adxl345", "lis2dw", "lis3dh", "icm20948", "mpu9250"))
    sections = {name: clean(values) for name, values in settings.items()
                if allowed(name) or name == sensor_name}
    for name, values in sections.items():
        if isinstance(values, dict):
            for key in list(values):
                if any(word in key.lower() for word in ("password", "secret", "token", "credential")):
                    values[key] = "<redacted>"
    return sections


def environment(workflow):
    owner = workflow.owner
    settings = workflow._status("configfile").get("settings", {})
    sections = _diagnostic_settings(settings, getattr(owner, "sensor_name", None))
    backend = getattr(owner, "backend", None)
    helper = getattr(owner, "helper", None)
    sensor = getattr(backend, "sensor", getattr(owner, "sensor", None))
    return {"python": sys.version, "platform": platform.platform(),
            "effective_config_sections": sections,
            "config_available": bool(sections),
            "host_status": workflow._status("webhooks"),
            "sensor": {"name": getattr(owner, "sensor_name", None),
                       "backend": getattr(backend, "kind", "beacon_native"),
                       "backend_type": type(backend).__name__, "helper_type": type(helper).__name__,
                       "configured_sensor_class": type(sensor).__module__ + "." + type(sensor).__name__,
                       "configured_sensor_cached": clean({key: getattr(sensor, key, None) for key in (
                           "name", "data_rate", "rate", "axes_map", "full_scale", "rest_ticks")}),
                       "cached_backend": clean({key: getattr(backend, key, None) for key in (
                           "name", "sensor_name", "chip", "data_rate", "rate", "scale", "axes_map", "full_scale")})},
            "model": clean({"name": workflow.model_name, "section": workflow.model_section,
                             "metadata": getattr(workflow.model, "metadata", None),
                             "thresholds": getattr(workflow.model, "thresholds", None)}),
            "workflow": {"reposition_speed_mm_s": workflow.reposition_speed,
                         "settle_time_s": workflow.calibration_settle_time,
                         "travel_tolerance": workflow.travel_tolerance}}


class TimingTrace:
    """Opt-in timing of existing calls; never query, reschedule or suppress them.

    The serial hook forwards the original object before recording scalar metadata.
    No payloads, file IO, stack walks or JSON formatting run in these hooks.
    CPU time is process-wide (including other threads), not exclusive stage CPU.
    """
    def __init__(self, recorder):
        self.recorder = recorder
        self.reactor = recorder.workflow.reactor
        self.lock = threading.RLock()  # GC callbacks can re-enter this observer.
        self.groups, self.hooks, self.available = {}, [], {}
        self.closed = False
        self.errors = 0
        self.serial_hook = self.timer = None
        self.gc_started = {}
        self.gc_callback = self._gc
        self.active_calls, self.active_at_close, self.next_call = {}, [], 0
        self.context_calls, self.bookkeeping, self.queue_blocks = {}, {}, {}
        self.context_calls_omitted = 0
        self.batch_timer_hook = None

    def _armed(self):
        try:
            attempt = getattr(self.recorder.workflow.owner, "attempt", None)
            return attempt is not None and not getattr(attempt, "done", True)
        except Exception:
            self.errors += 1
            return False

    def _overhead(self, home_id, armed, started):
        """Post-call bookkeeping only; nested original call durations excluded."""
        duration = time.perf_counter() - started
        with self.lock:
            if self.closed or home_id not in self.groups:
                return
            counters = self.bookkeeping.setdefault(home_id, {})
            for scope in ("all_calls", "armed_entry_calls") if armed else ("all_calls",):
                stat = counters.setdefault(scope, {"count": 0, "total_s": 0., "max_s": 0.})
                stat["count"] += 1
                stat["total_s"] += duration
                stat["max_s"] = max(stat["max_s"], duration)

    def _stamp(self):
        try:
            return self.reactor.monotonic(), time.process_time()
        except Exception:
            self.errors += 1
            return None, None

    def _home(self):
        try:
            home = self.recorder.current_home
            return home["home_id"] if home is not None else 0
        except Exception:
            self.errors += 1
            return 0

    def note(self, stage, start, end, details=None, home_id=None):
        try:
            if self.closed or not finite(start[0]) or not finite(end[0]):
                return
            home_id = self._home() if home_id is None else home_id
            with self.lock:
                if self.closed:
                    return
                if home_id not in self.groups:
                    if len(self.groups) >= MAX_HOMES + 1:
                        self.errors += 1
                        return
                    self.groups[home_id] = {"rows": deque(maxlen=MAX_TIMING_ROWS),
                        "slow": deque(maxlen=MAX_SLOW_TIMING_ROWS), "observed": 0,
                        "slow_observed": 0, "stages": {}, "armed_stages": {}}
                group = self.groups[home_id]
                stages = group["stages"]
                if stage not in stages:
                    stages[stage] = {"count": 0, "last_entry_s": None, "max_duration_s": 0.,
                                     "max_entry_gap_s": 0., "total_duration_s": 0.}
                stat = stages[stage]
                gap = None if stat["last_entry_s"] is None else start[0] - stat["last_entry_s"]
                duration = end[0] - start[0]
                if duration >= stat["max_duration_s"]:
                    stat["max_duration_entry_s"] = start[0]
                if gap is not None and gap >= stat["max_entry_gap_s"]:
                    stat["max_entry_gap_entry_s"] = start[0]
                stat.update(count=stat["count"] + 1, last_entry_s=start[0],
                            max_duration_s=max(stat["max_duration_s"], duration),
                            max_entry_gap_s=max(stat["max_entry_gap_s"], gap or 0.),
                            total_duration_s=stat["total_duration_s"] + duration)
                group["observed"] += 1
                row = {"sequence": group["observed"], "home_id": home_id, "stage": stage,
                       "entry_host_monotonic_s": start[0], "exit_host_monotonic_s": end[0],
                       "duration_s": duration, "entry_gap_s": gap,
                       "process_cpu_s": (end[1] - start[1] if finite(start[1]) and finite(end[1]) else None),
                       "details": details or {}}
                group["rows"].append(row)
                if (details or {}).get("armed_at_entry"):
                    armed_stat = group["armed_stages"].setdefault(stage, {"count": 0,
                        "total_duration_s": 0., "max_duration_s": 0., "max_lateness_s": None,
                        "max_oldest_block_age_s": None})
                    armed_stat["count"] += 1
                    armed_stat["total_duration_s"] += duration
                    armed_stat["max_duration_s"] = max(armed_stat["max_duration_s"], duration)
                    for source, target in (("lateness_s", "max_lateness_s"),
                                           ("oldest_block_age_at_drain_s", "max_oldest_block_age_s")):
                        value = (details or {}).get(source)
                        if finite(value):
                            armed_stat[target] = max(value, armed_stat[target]) if finite(armed_stat[target]) else value
                slow_gap = ((details or {}).get("lateness_s", 0.) if stage == "reactor_heartbeat" else gap)
                if duration >= SLOW_TIMING or (finite(slow_gap) and slow_gap >= SLOW_TIMING):
                    group["slow_observed"] += 1
                    group["slow"].append(row)
        except Exception:
            self.errors += 1

    def _wrap(self, obj, attr, stage, details=None):
        original = getattr(obj, attr, None)
        if not callable(original):
            self.available[stage] = "unavailable: compatible method not exposed"
            return
        own = attr in getattr(obj, "__dict__", {})

        def observed(*args, **kwargs):
            if self.closed:
                return original(*args, **kwargs)
            start, home_id = self._stamp(), self._home()
            armed = self._armed()
            token = self._enter_call(stage, start, home_id)
            result, returned = None, False
            try:
                result = original(*args, **kwargs)
                returned = True
                return result
            finally:
                end = self._stamp()
                bookkeeping_started = time.perf_counter()
                try:
                    context = {}
                    if token is not None:
                        with self.lock:
                            self.active_calls.pop(token, None)
                            context = self.context_calls.pop(token, {})
                    fields = details(args, result) if details is not None and returned else {}
                    fields.update(returned=returned, armed_at_entry=armed, call_id=token,
                                  parent_context_call_id=context.get("parent_context_call_id"),
                                  context_provenance="unique active same-home same-thread driver/pull call; not an exact greenlet stack")
                    if stage == "driver_queue_drain" and returned:
                        received = fields.get("oldest_receive_host_monotonic_s")
                        fields["oldest_block_age_at_drain_s"] = start[0] - received if finite(received) and finite(start[0]) else None
                        counts = self.queue_blocks.setdefault(home_id, {"observed": 0, "omitted_per_call_limit": 0})
                        counts["observed"] += fields.get("messages", 0)
                        counts["omitted_per_call_limit"] += fields.get("blocks_omitted", 0)
                    self.note(stage, start, end, fields, home_id)
                    self._overhead(home_id, armed, bookkeeping_started)
                except Exception:
                    self.errors += 1

        try:
            setattr(obj, attr, observed)
            self.hooks.append((obj, attr, original, observed, own))
            self.available[stage] = "enabled"
        except Exception as exc:
            self.available[stage] = "unavailable: " + type(exc).__name__

    def _enter_call(self, stage, start, home_id):
        # A query can yield while cancellation unwinds the workflow. Retain its
        # start even if its wrapper has not returned when collection closes.
        try:
            with self.lock:
                if self.closed:
                    return None
                if len(self.context_calls) >= 32:
                    self.context_calls_omitted += 1
                    return None
                self.next_call += 1
                thread_id = threading.get_ident()
                parents = [key for key, item in self.context_calls.items()
                    if item["home_id"] == home_id and item["thread_id"] == thread_id
                    and item["stage"] == ("sensor_pull" if stage in ("sensor_status_query", "driver_queue_drain") else "driver_batch")]
                self.context_calls[self.next_call] = {"stage": stage, "home_id": home_id,
                    "thread_id": thread_id, "parent_context_call_id": parents[0] if len(parents) == 1 else None}
                if stage in ("sensor_status_query", "driver_batch"):
                    self.active_calls[self.next_call] = {"stage": stage, "home_id": home_id,
                    "entry_host_monotonic_s": start[0], "entry_process_cpu_s": start[1]}
                return self.next_call
        except Exception:
            self.errors += 1
            return None

    @staticmethod
    def _query_details(args, result):
        # Driver response timestamps are from the host serial queue, not MCU halt.
        return {key: result.get(key) for key in ("#sent_time", "#receive_time", "clock",
                "query_ticks", "next_sequence", "buffered", "possible_overflows")}

    @staticmethod
    def _queue_details(args, result):
        blocks = [{"sequence": row.get("sequence"), "payload_bytes": len(row.get("data", ())),
                   "receive_host_monotonic_s": row.get("#receive_time")}
                  for row in result[:MAX_QUEUE_BLOCKS]]
        return {"messages": len(result),
                "first_sequence": result[0].get("sequence") if result else None,
                "last_sequence": result[-1].get("sequence") if result else None,
                "oldest_receive_host_monotonic_s": result[0].get("#receive_time") if result else None,
                "newest_receive_host_monotonic_s": result[-1].get("#receive_time") if result else None,
                "blocks": blocks, "blocks_omitted": max(0, len(result) - len(blocks)),
                "sample_to_block_mapping": "unavailable; decoded sample membership is not inferred"}

    def _serial(self, reader):
        serial = getattr(getattr(reader, "mcu", None), "_serial", None)
        handlers, lock = getattr(serial, "handlers", None), getattr(serial, "lock", None)
        key = ("sensor_bulk_data", getattr(reader, "oid", None))
        queue = getattr(reader, "bulk_queue", None)
        if not isinstance(handlers, dict) or lock is None or queue is None:
            self.available["mcu_bulk_handler"] = "unavailable: serial/BulkDataQueue contract"
            return
        with lock:
            original = handlers.get(key)
            if not callable(original) or getattr(original, "__self__", None) is not queue:
                self.available["mcu_bulk_handler"] = "unavailable: handler not owned by sensor queue"
                return

            def observed(params):
                if self.closed:
                    return original(params)
                start, home_id = self._stamp(), self._home()
                armed = self._armed()
                try:
                    return original(params)
                finally:
                    end = self._stamp()
                    bookkeeping_started = time.perf_counter()
                    try:
                        self.note("mcu_bulk_handler", start, end,
                            {"serial_receive_host_monotonic_s": params.get("#receive_time"),
                             "serial_sent_host_monotonic_s": params.get("#sent_time"),
                             "mcu_sequence": params.get("sequence"),
                             "payload_bytes": len(params.get("data", ())), "armed_at_entry": armed}, home_id)
                        self._overhead(home_id, armed, bookkeeping_started)
                    except Exception:
                        self.errors += 1
            handlers[key] = observed
            self.serial_hook = (handlers, lock, key, original, observed)
            self.available["mcu_bulk_handler"] = "enabled"

    def _detach_batch_timer(self):
        hook, self.batch_timer_hook = self.batch_timer_hook, None
        if hook is not None:
            timer, original, wrapper, _state = hook
            if getattr(timer, "callback", None) is wrapper:
                timer.callback = original

    def _attach_batch_timer(self, backend):
        """Observe the existing timer, including its returned next deadline.

        Klipper sets waketime=NEVER before calling it, so reading waketime from
        batch_cb would erase the very deadline needed to measure lateness.
        """
        if self.closed:
            return
        helper = getattr(backend, "helper", None)
        timer = getattr(helper, getattr(backend, "timer_attr", "batch_timer"), None)
        if self.batch_timer_hook is not None and self.batch_timer_hook[0] is timer:
            return
        self._detach_batch_timer()
        original = getattr(timer, "callback", None)
        if not callable(original) or not hasattr(timer, "timer_is_running"):
            self.available["driver_timer"] = "unavailable: compatible existing reactor timer not exposed"
            return
        state = {"next_deadline_s": getattr(timer, "waketime", None), "source": "existing timer waketime after backend start"}
        def observed(eventtime):
            if self.closed:
                return original(eventtime)
            start, home_id, armed = self._stamp(), self._home(), self._armed()
            expected, provenance = state["next_deadline_s"], state["source"]
            result, returned = None, False
            try:
                result = original(eventtime)
                returned = True
                return result
            finally:
                end = self._stamp()
                bookkeeping_started = time.perf_counter()
                try:
                    if not self.closed:
                        known = finite(expected) and expected < self.reactor.NEVER
                        state.update(next_deadline_s=result if returned and finite(result) else None,
                                     source="original timer callback return" if returned else "callback raised; next deadline unavailable")
                        self.note("driver_timer", start, end, {
                            "scheduled_host_monotonic_s": expected if known else None,
                            "lateness_s": max(0., start[0] - expected) if known and finite(start[0]) else None,
                            "deadline_provenance": provenance, "reactor_eventtime_s": eventtime,
                            "next_deadline_s": result if returned and finite(result) and result < self.reactor.NEVER else None,
                            "next_deadline_status": "scheduled" if returned and finite(result) and result < self.reactor.NEVER else "unavailable_or_never",
                            "returned": returned, "armed_at_entry": armed}, home_id)
                        self._overhead(home_id, armed, bookkeeping_started)
                except Exception:
                    self.errors += 1
        timer.callback = observed
        self.batch_timer_hook = (timer, original, observed, state)
        self.available["driver_timer"] = "enabled: original existing timer only; no new batch timer"

    def _timer_lifecycle(self, backend):
        original = getattr(backend, "start", None)
        if not callable(original) or not callable(getattr(self.reactor, "update_timer", None)):
            self.available["driver_timer"] = "unavailable: configured backend start not exposed"
            return
        own = "start" in getattr(backend, "__dict__", {})
        def start(*args, **kwargs):
            result = original(*args, **kwargs)
            try:
                self._attach_batch_timer(backend)
            except Exception:
                self.errors += 1
            return result
        backend.start = start
        self.hooks.append((backend, "start", original, start, own))
        update = getattr(self.reactor, "update_timer", None)
        if callable(update):
            update_own = "update_timer" in getattr(self.reactor, "__dict__", {})
            def update_timer(*args, **kwargs):
                result = update(*args, **kwargs)
                try:
                    timer = args[0] if args else kwargs.get("timer_handler")
                    hook = self.batch_timer_hook
                    if not self.closed and hook is not None and timer is hook[0] and not timer.timer_is_running:
                        hook[3].update(next_deadline_s=getattr(timer, "waketime", None),
                                       source="existing reactor.update_timer observed resulting waketime")
                except Exception:
                    self.errors += 1
                return result
            self.reactor.update_timer = update_timer
            self.hooks.append((self.reactor, "update_timer", update, update_timer, update_own))
        else:
            self.available["driver_timer"] = "unavailable: update_timer reschedules cannot be observed"
            return
        self._attach_batch_timer(backend)

    def start(self):
        if self.closed or self.available:
            return
        try:
            owner = self.recorder.workflow.owner
            backend = getattr(owner, "backend", None)
            helper = getattr(backend, "helper", None)
            sensor = getattr(backend, "sensor", None)
            reader = getattr(sensor, "ffreader", None)
            # Captures driver entry, including empty batches, before plugin clients.
            self._wrap(helper, "batch_cb", "driver_batch",
                lambda args, result: {"reactor_eventtime_s": args[0] if args else None,
                                     "sample_count": len(result.get("data", ())) if result else 0})
            self._wrap(reader, "pull_samples", "sensor_pull")
            self._wrap(getattr(reader, "query_status_cmd", None), "send", "sensor_status_query", self._query_details)
            self._wrap(getattr(reader, "bulk_queue", None), "pull_queue", "driver_queue_drain", self._queue_details)
            self._wrap(sensor, "_convert_samples", "driver_decode")
            self._wrap(owner, "_inspect_data" if backend is None else "_inspect", "detector_with_observer")
            self._wrap(backend, "_receive", "adapter_processing")
            self._wrap(backend, "_troubleshoot_receive", "adapter_observer")
            self._wrap(self.recorder, "record_batch", "recorder_batch")
            self._wrap(self.recorder, "record_event", "recorder_event")
            self._serial(reader)
            self._timer_lifecycle(backend)
            gc.callbacks.append(self.gc_callback)
            self.available["gc"] = "enabled"
            if callable(getattr(self.reactor, "unregister_timer", None)):
                self.expected = self.reactor.monotonic() + TIMING_INTERVAL
                self.previous_heartbeat = self._stamp()
                self.timer = self.reactor.register_timer(self._heartbeat, self.expected)
                self.available["reactor_heartbeat"] = "enabled"
            else:
                self.available["reactor_heartbeat"] = "unavailable: unregister_timer not exposed"
        except Exception as exc:
            self.available["startup_error"] = type(exc).__name__
            self.close()  # A partially attached observer must not outlive the run.

    def _heartbeat(self, eventtime):
        if self.closed:
            return self.reactor.NEVER
        start = self._stamp()
        try:
            expected = self.expected
            self.expected = start[0] + TIMING_INTERVAL
            previous = self.previous_heartbeat
            self.previous_heartbeat = start
            self.note("reactor_heartbeat", start, start,
                      {"scheduled_host_monotonic_s": expected,
                       "lateness_s": max(0., start[0] - expected), "eventtime_s": eventtime,
                       "interval_s": start[0] - previous[0],
                       "interval_process_cpu_s": start[1] - previous[1], "armed_at_entry": self._armed()})
            return self.expected
        except Exception:
            self.errors += 1
            return eventtime + TIMING_INTERVAL

    def _gc(self, phase, info):
        if self.closed:
            return
        try:
            generation = info.get("generation")
            if phase == "start":
                self.gc_started[generation] = (self._stamp(), self._home())
            elif phase == "stop":
                before = self.gc_started.pop(generation, None)
                if before is not None:
                    self.note("gc", before[0], self._stamp(),
                              {key: info.get(key) for key in ("generation", "collected", "uncollectable")}, before[1])
        except Exception:
            self.errors += 1

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.active_at_close = list(self.active_calls.values())
        if self.timer is not None:
            try:
                self.reactor.unregister_timer(self.timer)
            except Exception:
                self.errors += 1
        try:
            self._detach_batch_timer()
        except Exception:
            self.errors += 1
        try:
            if self.gc_callback in gc.callbacks:
                gc.callbacks.remove(self.gc_callback)
        except Exception:
            self.errors += 1
        if self.serial_hook is not None:
            handlers, lock, key, original, wrapper = self.serial_hook
            try:
                with lock:
                    if handlers.get(key) is wrapper:
                        handlers[key] = original
            except Exception:
                self.errors += 1
        for obj, attr, original, wrapper, own in reversed(self.hooks):
            try:
                if getattr(obj, attr, None) is wrapper:
                    if own:
                        setattr(obj, attr, original)
                    else:
                        delattr(obj, attr)
            except Exception:
                self.errors += 1

    def export(self, folder, cooperate=None):
        summaries = {}
        with gzip.open(folder / "timing.jsonl.gz", "wt", encoding="utf-8") as stream:
            for home_id, group in sorted(self.groups.items()):
                retained = {row["sequence"]: row for row in list(group["slow"]) + list(group["rows"])}
                for index, (_, row) in enumerate(sorted(retained.items())):
                    if cooperate is not None and index % 128 == 0:
                        cooperate()
                    stream.write(json.dumps(clean(row), allow_nan=False) + "\n")
                summaries[str(home_id)] = {"observed": group["observed"], "retained": len(retained),
                    "omitted": group["observed"] - len(retained),
                    "slow_observed": group["slow_observed"], "slow_retained": len(group["slow"]),
                    "stages": clean(group["stages"]), "armed_entry_stages": clean(group["armed_stages"]),
                    "bookkeeping_overhead": clean(self.bookkeeping.get(home_id, {})),
                    "queue_block_provenance": {**self.queue_blocks.get(home_id, {"observed": 0, "omitted_per_call_limit": 0}),
                        "retained_exported": sum(len(row["details"].get("blocks", ())) for row in retained.values()),
                        "omitted_total": self.queue_blocks.get(home_id, {}).get("observed", 0) - sum(
                            len(row["details"].get("blocks", ())) for row in retained.values()),
                        "per_call_limit": MAX_QUEUE_BLOCKS}}
        return {"schema": "accel_homing_timing_v1", "file": "timing.jsonl.gz", "hooks": self.available,
                "in_flight_at_close": clean(self.active_at_close),
                "errors": self.errors, "max_tail_rows_per_home": MAX_TIMING_ROWS,
                "max_active_context_calls": 32, "context_calls_omitted": self.context_calls_omitted,
                "max_owned_batch_timer_wrappers": 1,
                "max_slow_rows_per_home": MAX_SLOW_TIMING_ROWS, "slow_threshold_s": SLOW_TIMING,
                "heartbeat_interval_s": TIMING_INTERVAL, "homes": summaries,
                "clock_domain": "host_monotonic", "cpu_scope": "process including other threads",
                "armed_scope": "Calls entered while owner.attempt exists and done is false; excludes reference/recenter entries, may include pre-motion arm scheduling. Whole-home stages are separate.",
                "bookkeeping_scope": "Measured post-call metadata/trace recording only; excludes original calls and measurement-counter update itself; nested original durations must not be summed.",
                "interpretation": "Nested durations overlap; do not sum stages. Serial receive is a host transport timestamp, not hardware receipt. Timer deadlines are observed existing schedules, not inferred intervals. Block provenance has no payload or exact decoded-sample mapping. Hooks add overhead and do not locate delays inside firmware or the kernel."}


def adxl_saturation_profile(context):
    """Diagnostic-only endpoints from the configured ADXL345 driver's axes_map.

    Full-resolution +/-16 g uses signed 13-bit counts. At 1600/3200 Hz the
    least significant bit is zero (ADXL345 data sheet, Data Formatting).
    Driver scales are signed mm/s2 per count, already mapped to machine axes.
    """
    sensor = context.get("sensor", {})
    cached = sensor.get("configured_sensor_cached", {})
    cls = sensor.get("configured_sensor_class", "")
    rate, mapping = cached.get("data_rate"), cached.get("axes_map")
    if (not cls.endswith("adxl345.ADXL345") or
            sensor.get("cached_backend", {}).get("full_scale") != 16.0 or
            rate not in (25, 50, 100, 200, 400, 800, 1600, 3200) or
            not isinstance(mapping, (list, tuple)) or len(mapping) != 3):
        return {"available": False, "reason": "verified ADXL345 range/rate/mapping unavailable"}
    try:
        if sorted(pair[0] for pair in mapping) != [0, 1, 2] or not all(
                finite(pair[1]) and pair[1] != 0 for pair in mapping):
            raise ValueError()
        upper = 4094 if rate in (1600, 3200) else 4095
        return {"available": True, "method": "adxl345_mapped_native_endpoints_v1", "rate_hz": rate,
                "range_source": "configured full-resolution ADXL345 driver contract; no register query",
                "native_min_count": -4096, "native_max_count": upper,
                "count_tolerance": .01, "axes_map": mapping,
                "axis_endpoints_g": {axis: sorted([-4096 * pair[1] / 9806.65, upper * pair[1] / 9806.65])
                                     for axis, pair in zip("xyz", mapping)}}
    except (ValueError, TypeError, IndexError):
        return {"available": False, "reason": "invalid ADXL345 mapping"}


def diagnose_saturation(public, raw, profile, stop_time, cooperate=None):
    """Correct exported evidence only, after motion; never mutate detector/model state."""
    if not profile.get("available"):
        public["saturation_diagnostic"] = profile
        return
    record, capture = public.get("record") or {}, public.get("capture") or {}
    arm, onset = record.get("arm_time_s"), record.get("onset_time_s")
    channels = [(axis, pair[1]) for axis, pair in zip("xyz", profile["axes_map"])]
    if capture.get("sample_layout") == "mapped_axis_v1":
        mapping = capture.get("axis_mapping") or {}
        axis, index, sign = (mapping.get(key) for key in ("axis", "source_axis", "sign"))
        if axis not in ("x", "y") or index not in (0, 1, 2) or sign not in (-1, 1):
            public["saturation_diagnostic"] = {"available": False, "reason": "missing captured axis mapping"}
            return
        channels = [(axis, channels[index][1] * sign)]
        endpoints = profile["axis_endpoints_g"]["xyz"[index]]
        profile = dict(profile, axis_endpoints_g={axis: sorted(value * sign for value in endpoints)},
                       axis_mapping=mapping)
    names = [name for name, scale in channels]
    phases = {key: dict.fromkeys(names, 0) for key in
              ("before_arm", "armed_before_onset", "after_onset_before_stop", "after_stop", "unattributed")}
    counts, first, last = dict.fromkeys(names, 0), None, None
    for offset in range(0, len(raw), 1 + len(channels)):
        if cooperate is not None and offset % 1024 == 0:
            cooperate()
        when = raw[offset]
        phase = ("unattributed" if not finite(when) else
                 "before_arm" if finite(arm) and when < arm else
                 "after_stop" if finite(stop_time) and when >= stop_time else
                 "after_onset_before_stop" if finite(onset) and when >= onset else
                 "armed_before_onset" if finite(arm) and when >= arm else "unattributed")
        for index, (axis, scale) in enumerate(channels):
            value = raw[offset + index + 1]
            if not finite(value):
                continue
            native = value * 9806.65 / scale
            if (native <= profile["native_min_count"] + profile["count_tolerance"] or
                    native >= profile["native_max_count"] - profile["count_tolerance"]):
                counts[axis] += 1
                phases[phase][axis] += 1
                if finite(when):
                    first, last = (when if first is None else first), when
    limited = bool(sum(counts.values()))
    public["saturation_diagnostic"] = {**profile, "scope": "retained_raw_capture",
        "range_limit_axis_counts": counts, "range_limit_axis_values": sum(counts.values()),
        "amplitude_limited": limited, "phases": phases, "first_print_time_s": first, "last_print_time_s": last,
        "complete_capture": bool(raw) and not any(capture.get(key) for key in
            ("dropped", "raw_rows_omitted", "invalid_rows", "truncation", "unavailable", "retention_error")),
        "physical_peak_recoverable": False if limited else None}
    # Retain the original runtime report verbatim. Calibration/acceptance has
    # already finished; flags here describe the raw capture, including braking.
    if limited:
        for key in ("capture", "record"):
            if not isinstance(public.get(key), dict):
                continue
            original = public[key]
            public[key] = {**original, "runtime_signal_quality": {name: original.get(name) for name in (
                "amplitude_limited", "excess_amplitude_unknown", "range_limit_axis_values", "range_limit_axis_counts", "peak_semantics", "signal_scope")},
                "amplitude_limited": True, "excess_amplitude_unknown": True,
                "range_limit_axis_values": sum(counts.values()), "range_limit_axis_counts": dict(counts),
                "peak_semantics": "reported_sensor_derived_range_limited",
                "signal_scope": "retained_raw_capture", "signal_quality_source": profile["method"]}


DELIVERY_SEGMENTS = (
    ("onset_to_batch_last", "Onset to source batch end", "main_mcu_print_time"),
    ("batch_last_to_adapter", "Batch end to adapter (delivery / driver)",
     "main_mcu_print_time; adapter entry is a local clocksync estimate"),
    ("adapter_to_detector", "Adapter entry to detector entry", "host_monotonic"),
    ("detector_to_request", "Detector entry to stop request", "host_monotonic"))


def delivery_diagnostic(home, events, packets):
    """Decompose retained timestamps after cleanup; never infer missing stages.

    Match the source batch by its sample bounds AND enclosing callback. A
    pending/merged sample from an earlier source batch cannot be attributed to
    the current callback's source batch just because it contains the stop call.
    """
    segments = {key: {"duration_s": None, "clock_basis": basis,
                      "status": "unavailable", "reason": "matching retained evidence unavailable"}
                for key, _label, basis in DELIVERY_SEGMENTS}
    timing = home.get("stop_timing") or {}
    result = {"version": 1, "status": "unavailable", "segments": segments,
              "onset_to_host_dispatch_estimate_s": timing.get("onset_to_host_dispatch_estimate_s"),
              "decomposition_residual_s": None,
              "stop_call_duration_s": None, "stop_call_clock_basis": "host_monotonic",
              "hardware_receipt_time_s": None, "mcu_halt_time_s": None,
              "physical_contact_time_s": None,
              "packet_retention_omitted": home.get("batches_omitted"),
              "evidence": {},
              "interpretation": "Delivery / driver is an aggregate sample-age estimate, not pure transport latency. "
                  "Mixed-clock component sum is approximate; the residual records clocksync differences. "
                  "No MCU receipt, physical contact or physical halt timestamp is available."}
    hid = home["home_id"]
    stops = [event.get("fields", {}) for event in events
             if event.get("home_id") == hid and event.get("kind") == "stop_request"]
    onset, dispatch = timing.get("onset_print_time_s"), timing.get("host_dispatch_estimated_print_time_s")
    stop = next((item for item in reversed(stops)
                 if finite(dispatch) and item.get("request_estimated_print_time_s") == dispatch), None)
    if stop is None or not finite(onset):
        result["reason"] = "matching onset and clocksync-qualified stop request unavailable"
        return result
    request = stop.get("request_before_host_monotonic_s")
    if not finite(request):
        result["reason"] = "stop request host monotonic timestamp unavailable"
        return result
    result["evidence"].update(onset_print_time_s=onset,
        request_before_host_monotonic_s=request,
        request_estimated_print_time_s=dispatch,
        onset_sample=stop.get("onset_sample"))
    after = stop.get("request_after_host_monotonic_s")
    if finite(after) and after >= request:
        result["stop_call_duration_s"] = after - request

    def contains(fields, value, prefix):
        first, last = fields.get(prefix + "_first_print_time_s"), fields.get(prefix + "_last_print_time_s")
        return all(finite(v) for v in (first, last, value)) and first - 1e-9 <= value <= last + 1e-9

    def encloses(fields, first, last):
        entry, exit_time = fields.get("callback_entry_host_monotonic_s"), fields.get("callback_exit_host_monotonic_s")
        return all(finite(v) for v in (entry, exit_time, first, last)) and entry <= first <= last <= exit_time

    def same_attempt(fields):
        arm = stop.get("arm_print_time_s")
        return finite(arm) and fields.get("arm_print_time_s") == arm

    retained = [row for row in packets if row.get("home_id") == hid]
    detectors = [row for row in retained if row.get("source") in ("klipper_batch_detector", "beacon_native")
                 and same_attempt(row.get("fields", {}))
                 and row["fields"].get("sample_time_domain") == "main_mcu_print_time"
                 and contains(row["fields"], onset, "original")
                 and encloses(row["fields"], request, request)]
    identity = stop.get("onset_sample")
    if isinstance(identity, (tuple, list)) and len(identity) == 4:
        detectors = [row for row in detectors if
                     (row["fields"].get("original_start_clock"), row["fields"].get("original_delta_clock"),
                      row["fields"].get("original_sample_count")) == (identity[0], identity[1], identity[3])]
    if len(detectors) != 1:
        result["reason"] = ("ambiguous detector callback attribution" if detectors else
                            "matching detector callback unavailable; packet omissions or source gaps are possible")
        return result
    detector = detectors[0]
    df = detector["fields"]

    def duration(key, first, last):
        item = segments[key]
        if not all(finite(v) for v in (first, last)):
            item["reason"] = "required timestamp unavailable"
        elif last < first:
            item.update(status="inconsistent", reason="reversed timestamps; clock estimate or attribution unresolved",
                        observed_delta_s=last - first)
        else:
            item.update(duration_s=last - first, status="available", reason=None)

    detector_entry = df.get("callback_entry_host_monotonic_s")
    duration("detector_to_request", detector_entry, request)
    result["evidence"].update(detector_packet_sequence=detector.get("home_packet_sequence"),
        detector_source=detector.get("source"), detector_entry_host_monotonic_s=detector_entry)
    adapters = [row for row in retained
                if row.get("fields", {}).get("timestamp_provenance") == "configured_driver_decoded_batch_callback"
                and same_attempt(row["fields"])
                and row["fields"].get("sample_time_domain") == "main_mcu_print_time"
                and contains(row["fields"], onset, "original")
                and encloses(row["fields"], detector_entry, df.get("callback_exit_host_monotonic_s"))]
    if len(adapters) == 1:
        adapter = adapters[0]
        af = adapter["fields"]
        last, entry = af.get("original_last_print_time_s"), af.get("callback_entry_host_monotonic_s")
        estimate = af.get("callback_entry_estimated_print_time_s")
        duration("onset_to_batch_last", onset, last)
        duration("batch_last_to_adapter", last, estimate)
        duration("adapter_to_detector", entry, detector_entry)
        result["evidence"].update(adapter_packet_sequence=adapter.get("home_packet_sequence"),
            adapter_source=adapter.get("source"), source_batch_last_print_time_s=last,
            source_batch_first_print_time_s=af.get("original_first_print_time_s"),
            source_batch_sample_count=af.get("original_sample_count"),
            adapter_entry_host_monotonic_s=entry, adapter_entry_estimated_print_time_s=estimate)
    else:
        reason = ("ambiguous source batch attribution" if adapters else
                  "source adapter callback unavailable or onset outside current original batch; pending/source gap not inferred")
        for key in ("onset_to_batch_last", "batch_last_to_adapter", "adapter_to_detector"):
            segments[key]["reason"] = reason
    available = sum(item["status"] == "available" for item in segments.values())
    result["status"] = "complete" if available == len(segments) else "partial" if available else "unavailable"
    if result["status"] == "complete" and finite(result["onset_to_host_dispatch_estimate_s"]):
        result["decomposition_residual_s"] = (result["onset_to_host_dispatch_estimate_s"]
            - sum(item["duration_s"] for item in segments.values()))
    result["reason"] = None if result["status"] == "complete" else "see unavailable or inconsistent segments"
    return result


def export_delivery(folder, homes):
    """Portable per-home summary; CSV blanks retain unknown timing values."""
    write_json(folder / "delivery.json", {"version": 1, "homes": [
        {"home_id": home["home_id"], "axis": home["axis"], "phase": home["phase"],
         **home["delivery_diagnostic"]} for home in homes]})
    keys = [key for key, _label, _basis in DELIVERY_SEGMENTS]
    fields = ["home_id", "axis", "phase", "status", "onset_to_host_dispatch_estimate_ms"]
    fields += [key + "_ms" for key in keys]
    fields += ["decomposition_residual_ms", "stop_call_duration_ms", "packet_retention_omitted"]
    fields += [key + suffix for key in keys for suffix in ("_status", "_clock_basis", "_reason")]
    fields += ["mcu_halt_time_s", "physical_contact_time_s"]
    with (folder / "delivery.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for home in homes:
            item = home["delivery_diagnostic"]
            row = {key: home[key] for key in ("home_id", "axis", "phase")}
            row.update(status=item["status"], packet_retention_omitted=item["packet_retention_omitted"])
            for key in ("onset_to_host_dispatch_estimate", "decomposition_residual", "stop_call_duration"):
                value = item.get(key + "_s")
                row[key + "_ms"] = value * 1000 if finite(value) else None
            for key in keys:
                segment = item["segments"][key]
                value = segment["duration_s"]
                row[key + "_ms"] = value * 1000 if finite(value) else None
                row.update({key + suffix: segment[suffix[1:]] for suffix in ("_status", "_clock_basis", "_reason")})
            writer.writerow(row)


COMPARISON_METRICS = (
    "onset_to_host_dispatch_estimate_ms", "batch_last_to_adapter_ms",
    "detector_to_request_ms", "commanded_halt_minus_trigger_mm",
    "armed_query_max_ms", "armed_timer_lateness_max_ms", "armed_queue_age_max_ms",
    "armed_bookkeeping_total_ms")


def _distribution(values, total):
    ordered = sorted(value for value in values if finite(value))
    def quantile(fraction):
        if not ordered:
            return None
        position = (len(ordered) - 1) * fraction
        low, high = int(math.floor(position)), int(math.ceil(position))
        return ordered[low] + (ordered[high] - ordered[low]) * (position - low)
    return {"count": len(ordered), "missing": total - len(ordered),
            "mean": sum(ordered) / len(ordered) if ordered else None,
            "median": quantile(.5), "p95": quantile(.95),
            "minimum": ordered[0] if ordered else None, "maximum": ordered[-1] if ordered else None}


def comparison_report(report):
    experiment = report.get("experiment") or {}
    mapped_compare = experiment.get("impact_metric") == "mapped_axis"
    timing_homes = report.get("timing", {}).get("homes", {})
    rows = []
    for home in report["homes"]:
        delivery, record = home.get("delivery_diagnostic") or {}, home.get("record") or {}
        timing = timing_homes.get(str(home["home_id"]), {})
        stages = timing.get("armed_entry_stages", {})
        millis = lambda value: value * 1000 if finite(value) else None
        row = {key: home.get(key) for key in ("home_id", "axis", "phase", "quality", "error",
            "comparison_pair", "comparison_order", "delivery_variant", "delivery_planned_variant",
            "delivery_control_interval_s", "delivery_requested_interval_s", "delivery_effective_interval_s",
            "delivery_supported", "delivery_intervention_applied")}
        row["delivery_observation"] = home.get("delivery_observation")
        row.update(impact_metric=record.get("impact_metric"), threshold_g=record.get("threshold_g"),
                   axis_mapping=record.get("axis_mapping"),
                   mapped_comparison_verified=(home.get("mapped_comparison_receipt") or {}).get("verified"))
        row["onset_to_host_dispatch_estimate_ms"] = millis(home.get("stop_timing", {}).get("onset_to_host_dispatch_estimate_s"))
        for key in ("batch_last_to_adapter", "detector_to_request"):
            row[key + "_ms"] = millis(delivery.get("segments", {}).get(key, {}).get("duration_s"))
        halt, trigger = record.get("halt_travel_mm_signed"), record.get("trigger_travel_mm_signed")
        row["commanded_halt_minus_trigger_mm"] = abs(halt) - abs(trigger) if finite(halt) and finite(trigger) else None
        row["armed_query_max_ms"] = millis(stages.get("sensor_status_query", {}).get("max_duration_s"))
        row["armed_timer_lateness_max_ms"] = millis(stages.get("driver_timer", {}).get("max_lateness_s"))
        row["armed_queue_age_max_ms"] = millis(stages.get("driver_queue_drain", {}).get("max_oldest_block_age_s"))
        row["armed_bookkeeping_total_ms"] = millis(timing.get("bookkeeping_overhead", {}).get("armed_entry_calls", {}).get("total_s"))
        rows.append(row)
    measured = [row for row in rows if row.get("comparison_pair") is not None]
    groups = {}
    for variant in ("control", "fast", "unavailable"):
        group = [row for row in measured if row.get("delivery_variant") == variant]
        groups[variant] = {"homes": len(group), "home_ids": [row["home_id"] for row in group],
            "metrics": {key: _distribution([row.get(key) for row in group], len(group)) for key in COMPARISON_METRICS}}
    pairs = []
    for axis, pair in sorted({(row["axis"], row["comparison_pair"]) for row in measured}):
        group = [row for row in measured if (row["axis"], row["comparison_pair"]) == (axis, pair)]
        control = [row for row in group if row["delivery_variant"] == "control"]
        fast = [row for row in group if row["delivery_variant"] == "fast"]
        reason = None
        if len(control) != 1 or len(fast) != 1:
            reason = "one observed control and one observed fast home required; unsupported or incomplete pair"
        else:
            for row in control + fast:
                observed = row.get("delivery_observation") or {}
                if (row.get("error") or not row.get("delivery_supported") or not observed.get("count")
                        or observed.get("consistent") is not True or not finite(row.get("delivery_effective_interval_s"))):
                    reason = "home error or active delivery intervention evidence unavailable/inconsistent"
                if mapped_compare and row.get("mapped_comparison_verified") is not True:
                    reason = "mapped detector crossing/freshness receipt unavailable or rejected"
            if not fast[0].get("delivery_intervention_applied"):
                reason = "fast intervention not observed"
        matched = reason is None
        deltas = {key: (fast[0][key] - control[0][key] if matched and all(
            finite(row.get(key)) for row in control + fast) else None) for key in COMPARISON_METRICS}
        pairs.append({"axis": axis, "pair": pair, "matched": matched, "reason": reason,
            "home_ids": [row["home_id"] for row in group],
            "order": [row.get("delivery_planned_variant") for row in sorted(group, key=lambda row: row.get("comparison_order") or 0)],
            "delta_fast_minus_control": deltas})
    return {"schema": "accel_homing_delivery_comparison_v1", "mode": "COMPARE",
        "design": clean(experiment.get("delivery_comparison") or {}),
        "impact_metric": "mapped_axis" if mapped_compare else "xyz_magnitude",
        "frozen_detector": clean(experiment.get("frozen_detector")),
        "shadow_validation": clean(experiment.get("shadow_validation") or {}),
        "noise_margin_policy": clean(experiment.get("noise_margin_policy") or {}),
        "restoration": clean(experiment.get("runtime_restored") or {}),
        "groups": groups, "pairs": pairs, "homes": rows,
        "paired_deltas": {key: _distribution([pair["delta_fast_minus_control"][key] for pair in pairs], len(pairs))
                          for key in COMPARISON_METRICS},
        "bounds": {"max_homes": MAX_HOMES, "home_rows": len(rows),
                   "reference_homes_excluded_from_pairs": len(rows) - len(measured),
                   "timing_rows_omitted": sum(item.get("omitted", 0) for item in timing_homes.values())},
        "interpretation": [("All physical homes use the frozen calibrated mapped-axis detector, threshold and any fixed notch; no XYZ fitting or replay."
                             if mapped_compare else "All physical homes use fixed raw XYZ detection. Shadow validation never authorizes live use."),
            "Pair deltas are fast minus control: negative latency values mean earlier host observations, not earlier physical stops.",
            "Commanded halt minus trigger is step accounting, not physical carriage travel or measured physical overshoot.",
            "Missing numbers remain null/blank; group distributions retain partial homes and expose per-metric missing counts.",
            ("Every home belongs to a comparison pair; no discovery or reference fitting homes are added."
             if mapped_compare else "Discovery and references are retained but excluded from delivery groups and pairs."),
            "Armed metrics cover calls entered with an active unfinished attempt; whole-home recenter/reference timing is excluded.",
            "Interleaved pairs reduce order effects; small samples and changing host/thermal state do not establish causality.",
            "MCU receipt, physical contact/halt and exact decoded-sample-to-message mapping remain unavailable."]}


def export_comparison(folder, report):
    comparison = comparison_report(report)
    write_json(folder / "comparison.json", comparison)
    fields = ["row_type", "home_id", "axis", "phase", "quality", "comparison_pair", "comparison_order",
              "impact_metric", "threshold_g", "mapped_comparison_verified",
              "delivery_variant", "delivery_planned_variant", "delivery_supported", "delivery_intervention_applied",
              "delivery_control_interval_s", "delivery_requested_interval_s", "delivery_effective_interval_s",
              "matched", "reason"] + list(COMPARISON_METRICS)
    with (folder / "comparison.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for home in comparison["homes"]:
            writer.writerow({**home, "row_type": "home"})
        for pair in comparison["pairs"]:
            writer.writerow({"row_type": "paired_delta_fast_minus_control", "axis": pair["axis"],
                "comparison_pair": pair["pair"], "matched": pair["matched"], "reason": pair["reason"],
                **pair["delta_fast_minus_control"]})
    design = comparison["design"]
    lines = ["ACCEL_HOMING_EXPERIMENT MODE=COMPARE", comparison["interpretation"][0],
        "Frozen detector: " + json.dumps(comparison["frozen_detector"], ensure_ascii=True),
        "Delivery support: %s; reason: %s" % (design.get("supported", "unknown"), design.get("reason")),
        "Observed intervention: %s" % design.get("intervention_observed", "unknown"),
        "Matched pairs: %d / %d" % (sum(pair["matched"] for pair in comparison["pairs"]), len(comparison["pairs"])),
        "Shadow validation: " + json.dumps(comparison["shadow_validation"], ensure_ascii=True),
        "Noise margins: " + json.dumps(comparison["noise_margin_policy"], ensure_ascii=True),
        "Delivery restoration: " + json.dumps(design.get("restoration"), ensure_ascii=True),
        "Runtime restoration: " + json.dumps(comparison["restoration"], ensure_ascii=True),
        "", "Paired deltas are fast minus control; negative latency means lower host-observed delay."]
    for key in COMPARISON_METRICS:
        value = comparison["paired_deltas"][key]
        lines.append("%s: n=%d, missing=%d, median=%s, range=[%s, %s]" % (
            key, value["count"], value["missing"], value["median"], value["minimum"], value["maximum"]))
    lines += ["", *comparison["interpretation"], "", "Read comparison.json/.csv, noise-margin.json and per-home cached environment before drawing conclusions."]
    (folder / "tester-summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return comparison


def export_noise_margins(folder, experiment, homes):
    """Shallow standalone assessment rows prevent manifest depth truncation."""
    assessments = []
    def collect(value, source, home_id=None):
        if not isinstance(value, dict):
            return
        for key in ("noise_margin", "noise_margins"):
            if key in value:
                assessments.append({"source": source, "home_id": home_id, "assessment": clean(value[key])})
    fit = experiment.get("fit") or {}
    collect(fit, "fit")
    shadow = fit.get("shadow") or {}
    collect(shadow, "fit.shadow")
    for phase in ("training", "holdout"):
        for index, result in enumerate(shadow.get(phase) or []):
            collect(result, "fit.shadow.%s[%d]" % (phase, index))
    for home in homes:
        collect(home.get("shadow"), "home.shadow", home["home_id"])
    # Bounds apply to assessments, not their already bounded numeric structure.
    write_json(folder / "noise-margin.json", {"schema": "accel_homing_noise_margin_evidence_v1",
        "policy": clean(experiment.get("noise_margin_policy") or {}), "assessments": assessments[:MAX_HOMES + 12],
        "assessments_observed": len(assessments), "assessments_omitted": max(0, len(assessments) - MAX_HOMES - 12),
        "fit_reason": fit.get("reason"), "shadow_reason": shadow.get("reason"),
        "live_use_authorized": False})


class Recorder:
    def __init__(self, workflow, session):
        self.workflow, self.session = workflow, session
        self.events, self.batches, self.homes = [], [], []
        self.current_home = None
        self.raw_rows = self.events_omitted = self.batches_omitted = 0
        self.observer_errors = 0
        self.observer_lock = threading.Lock()
        self.home_by_arm = {}
        self.closed = False
        self.closed_at = None
        self.started_utc = datetime.datetime.now(datetime.timezone.utc).isoformat()
        self.context = environment(workflow)
        self.before = snapshot(workflow)
        self.log_start = self._log_position()
        self.log_start["host_transport"] = host_transport_snapshot(self.workflow.printer)
        self.host_transport_end = None
        self.folder = None
        self.timing = TimingTrace(self)

    def start(self):
        self.timing.start()

    def _log_position(self):
        args = self.workflow.chart_start_args
        path = args.get("log_file")
        try:
            stat = Path(path).stat()
            return {"path": str(path), "offset": stat.st_size, "inode": stat.st_ino, "device": stat.st_dev}
        except (TypeError, OSError) as exc:
            return {"unavailable": str(exc)}

    def _home_for(self, kind, fields):
        arm, axis = fields.get("arm_print_time_s"), fields.get("axis")
        if finite(arm):
            key = (axis, arm)
            if kind == "arm" and self.current_home is not None:
                self.home_by_arm[key] = self.current_home
            home = self.home_by_arm.get(key)
            # Configured outer batch telemetry need not carry axis, but arm time
            # is unique within the current sequential run.
            if home is None and axis is None:
                matches = [home for (_axis, stamp), home in self.home_by_arm.items() if stamp == arm]
                home = matches[0] if len(matches) == 1 else None
            return home, "arm_print_time" if home is not None else "unresolved_arm_print_time"
        stamp = next((fields[key] for key in ("callback_entry_host_monotonic_s", "callback_host_monotonic_s",
                                             "request_before_host_monotonic_s", "host_monotonic_s")
                      if finite(fields.get(key))), None)
        if stamp is not None:
            matches = [home for home in self.homes if home["begin_host_monotonic_s"] <= stamp]
            return (matches[-1], "home_interval_at_callback_entry") if matches else (None, "before_first_home")
        workflow_kinds = ("workflow_", "home_begin", "home_observed_end", "return_", "terminal_release_")
        if kind.startswith(workflow_kinds):
            return self.current_home, "synchronous_workflow_observation"
        return None, "unresolved_missing_arm_and_entry_time"

    def record_event(self, kind, **fields):
        try:
            row = {"kind": str(kind)[:128], "host_observed_monotonic_s": self.workflow.reactor.monotonic(),
                   "fields": clean(fields)}
            with self.observer_lock:
                if self.closed:
                    return
                if len(self.events) >= MAX_EVENTS:
                    self.events_omitted += 1
                    return
                home, attribution = self._home_for(kind, fields)
                row.update(home_id=home["home_id"] if home else None, attribution=attribution)
                self.events.append(row)
        except Exception:
            self.observer_errors += 1

    def record_batch(self, source, **fields):
        try:
            entry, exit_time = (fields.get("callback_entry_host_monotonic_s"),
                                fields.get("callback_exit_host_monotonic_s"))
            if finite(entry) and finite(exit_time):
                fields["callback_duration_s"] = exit_time - entry
            estimate, last = fields.get("callback_entry_estimated_print_time_s"), fields.get("original_last_print_time_s")
            if finite(estimate) and finite(last):
                fields["original_last_sample_age_at_callback_s"] = estimate - last
            row = {"source": str(source)[:128], "fields": clean(fields)}
            with self.observer_lock:
                if self.closed:
                    return
                home, attribution = self._home_for("packet", fields)
                row.update(home_id=home["home_id"] if home else None, attribution=attribution)
                if home is not None and _compare_mode(self.session):
                    self._delivery_observation(home)
                if home is None:
                    if len(self.batches) >= MAX_HOME_BATCHES:
                        self.batches_omitted += 1
                    else:
                        self.batches.append(row)
                    return
                home["batches_observed"] += 1
                row["home_packet_sequence"] = home["batches_observed"]
                if len(home["packet_prefix"]) < INITIAL_HOME_BATCHES:
                    home["packet_prefix"].append(row)
                else:
                    tail = home["packet_tail"]
                    if len(tail) == tail.maxlen:
                        self.batches_omitted += 1
                        home["batches_omitted"] += 1
                    tail.append(row)
                home["batches_retained"] = len(home["packet_prefix"]) + len(home["packet_tail"])
        except Exception:
            self.observer_errors += 1

    def _delivery_observation(self, home):
        backend = getattr(self.workflow.owner, "backend", None)
        helper = getattr(backend, "helper", None)
        observation = home.setdefault("delivery_observation", {"count": 0, "inactive_count": 0,
            "backend_interval_s": None, "applied_interval_s": None,
            "helper_interval_s": None, "consistent": True,
            "provenance": "cached active backend and helper interval attributes at attributed batch callback"})
        if not getattr(backend, "active", False):
            observation["inactive_count"] += 1
            return
        requested, applied, actual = (getattr(backend, "interval", None), getattr(backend, "applied_interval", None),
            getattr(helper, getattr(backend, "interval_attr", "batch_interval"), None))
        same = all(finite(value) and value > 0 for value in (requested, applied, actual)) and applied == actual
        if observation["count"]:
            same = same and (observation["backend_interval_s"], observation["applied_interval_s"],
                             observation["helper_interval_s"]) == (requested, applied, actual)
        observation["consistent"] = observation["consistent"] and same
        observation.update(count=observation["count"] + 1, backend_interval_s=requested,
                           applied_interval_s=applied, helper_interval_s=actual)
        effective = actual if observation["consistent"] else None
        home["delivery_effective_interval_s"] = effective
        control = home.get("delivery_control_interval_s")
        home["delivery_intervention_applied"] = bool(home.get("delivery_variant") == "fast"
            and finite(effective) and finite(control) and effective < control)

    def close(self):
        """Freeze evidence after stream/command unwind, before any file writes."""
        self.timing.close()
        with self.observer_lock:
            if self.closed:
                return
            self.closed = True
            self.closed_at = self.workflow.reactor.monotonic()
        self.host_transport_end = host_transport_snapshot(self.workflow.printer)

    def begin_home(self, axis, sample):
        previous = self.current_home
        if len(self.homes) >= MAX_HOMES:
            raise ValueError("troubleshoot home evidence limit reached")
        home = {"home_id": len(self.homes) + 1, "axis": axis, "sample": sample,
                "begin_host_monotonic_s": self.workflow.reactor.monotonic(),
                "phase": "discovery" if sample == 0 else "measurement",
                "previous_home_id": previous["home_id"] if previous else None,
                "previous_return_completed": previous.get("return_completed", False) if previous else None,
                "before": snapshot(self.workflow), "raw": array("d"), "filtered": array("d"),
                "capture": {"unavailable": "capture did not complete"},
                "packet_prefix": [], "packet_tail": deque(maxlen=MAX_HOME_BATCHES - INITIAL_HOME_BATCHES),
                "batches_observed": 0, "batches_retained": 0, "batches_omitted": 0}
        self.current_home = home
        self.homes.append(home)
        self.record_event("home_begin", axis=axis, sample=sample)

    def retain_capture(self, capture):
        """Called after sensor stop, before validation or any chart decimation."""
        home = self.current_home
        if home is None:
            return
        try:
            samples = capture.get("samples", ())
            compact = capture.get("sample_layout") == "mapped_axis_v1"
            width = 2 if compact else 4
            expected_homes = self.session["attempt_limit"]
            share, remainder = divmod(MAX_RAW_ROWS, expected_homes)
            budget = min(MAX_HOME_ROWS, share + int(home["home_id"] <= remainder))
            maximum = min(len(samples), budget)
            prefix = min(1024, maximum // 4) if len(samples) > maximum else maximum
            ranges = [(0, prefix)] if prefix else []
            if maximum > prefix:
                ranges.append((len(samples) - (maximum - prefix), len(samples)))
            home["raw_ranges"] = ranges
            raw, invalid = home["raw"], 0
            for first, end in ranges:
                for row in samples[first:end]:
                    if not isinstance(row, (tuple, list)) or len(row) != width:
                        invalid += 1
                        raw.extend((float("nan"),) * width)
                    else:
                        invalid += int(not all(finite(value) for value in row))
                        raw.extend(value if finite(value) else float("nan") for value in row)
            retained = len(raw) // width
            metadata = capture.get("signal_filter", {})
            filtered = capture.get("filtered_samples", ())
            start = metadata.get("first_sample_index")
            if type(start) is int and filtered:
                for first, end in ranges:
                    for index in range(first, end):
                        row = filtered[index - start] if start <= index < start + len(filtered) else None
                        home["filtered"].extend(row[1:] if row is not None and len(row) == width
                                                else (float("nan"),) * (width - 1))
            self.raw_rows += retained
            home["capture"] = clean({key: value for key, value in capture.items()
                                     if key not in ("samples", "filtered_samples", "_record")})
            home["capture"].update(raw_rows_received=len(samples), raw_rows_retained=retained,
                                   raw_rows_omitted=len(samples) - retained,
                                   invalid_rows=invalid, retention="first reference prefix and last impact tail; original sample indices; no averaging",
                                   reserved_home_row_budget=budget,
                                   retained_sample_ranges=clean(ranges),
                                   omitted_sample_ranges=([[prefix, len(samples) - maximum + prefix]] if len(samples) > maximum else []),
                                   raw_units=("print_time seconds, signed mapped machine-axis g including gravity/bias"
                                              if compact else "print_time seconds, configured sensor-stream XYZ g including gravity/bias"),
                                   coordinate_frame="configured_sensor_stream",
                                   source="owner.stop_capture before workflow validation",
                                   truncation=bool(len(samples) > retained or capture.get("dropped")))
            if filtered:
                home["capture"].update(filtered_rows_retained=len(home["filtered"]) // (width - 1),
                                       filtered_retention="same original indices as raw; blank before first armed sample",
                                       filtered_replay_complete=not bool(len(samples) > retained or capture.get("dropped")))
        except Exception as exc:
            home["capture"]["retention_error"] = str(exc)
            self.observer_errors += 1

    def finish_home(self, record=None, error=None):
        if self.current_home is not None:
            self.current_home.update(record=clean(record), error=str(error) if error else None,
                                     after=snapshot(self.workflow))
            self.record_event("home_observed_end", record=record, error=str(error) if error else None)

    def _source_identity(self):
        paths = set(Path(__file__).resolve().parent.glob("accel_homing*.py"))
        paths.add(Path(__file__).resolve().parent / "beacon_accel_homing.py")
        owner = self.workflow.owner
        backend = getattr(owner, "backend", None)
        sensor = getattr(backend, "sensor", getattr(owner, "sensor", None))
        objects = [owner, owner.toolhead, owner.toolhead.get_kinematics(), backend, sensor,
                   getattr(owner, "helper", None), getattr(backend, "helper", None)]
        objects += list(owner.toolhead.get_kinematics().get_steppers())
        objects += [obj for name, obj in self.workflow.printer.lookup_objects()
                    if name == "mcu" or name.startswith("mcu ") or name == getattr(owner, "sensor_name", None)]
        loaded = {type(obj).__module__ for obj in objects if obj is not None}
        dependencies = {"klippy", "homing", "bulk_sensor", "mcu", "stepper", "toolhead", "clocksync", "serialhdl", "reactor"}
        loaded.update(name for name in list(sys.modules) if name.rsplit(".", 1)[-1] in dependencies)
        module_files = {}
        for name in sorted(loaded):
            module = sys.modules.get(name)
            filename = getattr(module, "__file__", None)
            if filename:
                source = Path(filename).resolve()
                paths.add(source)
                module_files[name] = str(source)
            else:
                module_files[name] = {"unavailable": "loaded module has no source file"}
        fingerprints = []
        for path in sorted(paths):
            try:
                data = path.read_bytes()
                fingerprints.append({"path": str(path), "size": len(data),
                                     "sha256": hashlib.sha256(data).hexdigest()})
            except OSError as exc:
                fingerprints.append({"path": str(path), "unavailable": str(exc)})
        # Fingerprints describe installed bytes even for copies/symlinks or dirty trees.
        args = self.workflow.chart_start_args
        return {"source_files": fingerprints, "loaded_modules": module_files,
                "host_version": clean({key: args.get(key) for key in ("software_version", "git_version", "cpu_info")}),
                "git_commit_dirty": "not queried; installed source SHA256 fingerprints supplied"}

    def _export_log(self, folder):
        start = self.log_start
        if "path" not in start:
            return start
        try:
            source = Path(start["path"])
            stat = source.stat()
            rotated = stat.st_ino != start["inode"] or stat.st_size < start["offset"]
            offset = 0 if rotated else start["offset"]
            with source.open("rb") as stream:
                # Startup lines are selected, not a full potentially secret config dump.
                head = stream.read(min(stat.st_size, 262144)).decode("utf-8", "replace")
                startup = [line for line in head.splitlines() if line.startswith((
                    "Git version:", "CPU:", "Python:", "Start printer at", "Starting Klippy", "Loaded MCU", "MCU "))]
                stream.seek(offset)
                data = stream.read(LOG_LIMIT)
            (folder / "klippy-run.log").write_bytes(data)
            (folder / "klippy-startup.txt").write_text("\n".join(startup), encoding="utf-8")
            return {"source": str(source), "offset": offset, "bytes": len(data),
                    "truncated": stat.st_size - offset > len(data), "rotated": rotated,
                    "startup_metadata_lines": len(startup), "startup_scan_bytes": min(stat.st_size, 262144)}
        except OSError as exc:
            return {"unavailable": str(exc)}

    def export(self, ending):
        """After motion/cleanup only. Raw JSON/CSV survive any plotting failure."""
        self.close()
        experimental = self.session.get("experiment")
        command = "ACCEL_HOMING_EXPERIMENT" if experimental else "ACCEL_HOMING_TROUBLESHOOT"
        root = Path(self.workflow.charts_directory) / ("experiment" if experimental else "troubleshoot")
        root.mkdir(parents=True, exist_ok=True)
        folder = root / self.session["run_id"]
        folder.mkdir()  # Unique UUID; deliberately never overwrite another report.
        self.folder = str(folder)
        export_deadline = time.monotonic()
        def cooperate_export():
            nonlocal export_deadline
            if time.monotonic() < export_deadline:
                return
            if self.workflow.session is not None and self.workflow.session is not self.session:
                raise ValueError("evidence export interrupted by another workflow")
            self.workflow.reactor.pause(self.workflow.reactor.monotonic())
            if self.workflow.session is not None and self.workflow.session is not self.session:
                raise ValueError("evidence export interrupted by another workflow")
            export_deadline = time.monotonic() + .020
        homes = []
        profile = adxl_saturation_profile(self.context)
        for home in self.homes:
            public = {key: value for key, value in home.items()
                      if key not in ("raw", "filtered", "packet_prefix", "packet_tail")}
            public["stop_timing"] = self._stop_timing(home["home_id"])
            public["delivery_diagnostic"] = delivery_diagnostic(public, self.events,
                list(home["packet_prefix"]) + list(home["packet_tail"]))
            stop = next((event["fields"].get("request_estimated_print_time_s") for event in self.events
                         if event["home_id"] == home["home_id"] and event["kind"] == "stop_request"), None)
            diagnose_saturation(public, home["raw"], profile, stop, cooperate=cooperate_export)
            public["packet_retention"] = {"policy": "first prefix and rolling last tail; omitted middle",
                "prefix_limit": INITIAL_HOME_BATCHES, "tail_limit": MAX_HOME_BATCHES - INITIAL_HOME_BATCHES,
                "retained_sequence_ranges": [[rows[0]["home_packet_sequence"], rows[-1]["home_packet_sequence"]]
                                             for rows in (home["packet_prefix"], home["packet_tail"]) if rows]}
            name = "home-%03d-%s.csv.gz" % (home["home_id"], home["axis"])
            public["raw_file"] = name
            with gzip.open(folder / name, "wt", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                filtered = home.get("filtered", ())
                compact = home["capture"].get("sample_layout") == "mapped_axis_v1"
                width = 2 if compact else 4
                columns = ("sample_index", "print_time_s") + (("mapped_axis_g",) if compact else ("x_g", "y_g", "z_g"))
                if filtered:
                    columns += (("filtered_mapped_axis_g",) if compact else
                                ("filtered_x_g", "filtered_y_g", "filtered_z_g", "filtered_magnitude_g"))
                writer.writerow(columns)
                raw = home["raw"]
                offset = 0
                for first, end in home.get("raw_ranges", ()):
                    for original_index in range(first, end):
                        if original_index % 256 == 0:
                            cooperate_export()
                        row = [original_index] + [value if finite(value) else "" for value in raw[offset:offset + width]]
                        if filtered:
                            index = (offset // width) * (width - 1)
                            values = filtered[index:index + width - 1]
                            row += [value if finite(value) else "" for value in values]
                            if not compact:
                                row.append(math.sqrt(sum(value * value for value in values))
                                           if all(finite(value) for value in values) else "")
                        writer.writerow(row)
                        offset += width
            homes.append(public)
        export_delivery(folder, homes)
        with gzip.open(folder / "packets.jsonl.gz", "wt", encoding="utf-8") as stream:
            for group in [self.batches] + [rows for home in self.homes for rows in (home["packet_prefix"], home["packet_tail"])]:
                for index, row in enumerate(group):
                    if index % 128 == 0:
                        cooperate_export()
                    stream.write(json.dumps(row, allow_nan=False) + "\n")
        if self.session.get("troubleshoot_late_ending"):
            ending.update(self.session["troubleshoot_late_ending"])
        report = {"schema": SCHEMA, "command": command,
                  "run_id": self.session["run_id"], "created_utc": self.started_utc,
                  "ending": clean(ending), "axes": self.session["axes"],
                  "samples_requested": self.session["samples_requested"],
                  "fixed_thresholds_g": clean(self.session["saved_thresholds"]),
                  "configured_speeds_mm_s": clean(self.session["configured_speeds"]),
                  "environment": self.context, "installed_identity": self._source_identity(),
                  "before": self.before, "after": snapshot(self.workflow), "homes": homes,
                  "events": self.events, "log": self._export_log(folder),
                  "timing": self.timing.export(folder, cooperate=cooperate_export),
                  "collector_closed_host_monotonic_s": self.closed_at,
                  "bounds": {"max_raw_rows": MAX_RAW_ROWS, "max_home_rows": MAX_HOME_ROWS,
                             "raw_rows_retained": self.raw_rows, "max_events": MAX_EVENTS,
                             "events_omitted": self.events_omitted, "max_batches": (MAX_HOMES + 1) * MAX_HOME_BATCHES,
                             "max_batches_per_home": MAX_HOME_BATCHES,
                             "batches_retained": len(self.batches) + sum(home["batches_retained"] for home in self.homes),
                             "batches_omitted": self.batches_omitted, "observer_errors": self.observer_errors},
                  "interpretation": ["Commanded positions and step counts are not measured physical carriage positions.",
                      "Saturation corrections apply to homes[].record/capture only. runtime_signal_quality, events and ending preserve the runtime report; detector and calibration decisions are unchanged.",
                      "Host stop dispatch does not establish MCU receipt time.",
                      "Clock domains are named in fields; do not subtract host monotonic from print_time.",
                      "callback_duration_s ends before recorder formatting/append and excludes that observer overhead; it is not full callback occupancy or transport latency.",
                      "Late callbacks holding an old recorder reference after collector_closed_host_monotonic_s are ignored; exported evidence is frozen.",
                      "Discovery is retained and excluded from measured-trial statistics.",
                      "Rejected/partial homes are retained; no automatic recalibration or threshold change.",
                      "Empty CSV cells represent invalid/missing numbers; see capture invalid_rows.",
                      "Optional filtered columns are signed baseline-subtracted XYZ, with causal zero state at the exact first armed sample. Raw columns are unchanged. Replay requires every intervening raw sample; omitted middle ranges prevent full replay.",
                      "Charts use impact windows; raw retained CSV rows are not decimated."]}
        if experimental:
            report["experiment"] = clean(experimental)
            compare_mode = experimental.get("mode") == "COMPARE"
            mapped_compare = compare_mode and experimental.get("impact_metric") == "mapped_axis"
            if mapped_compare:
                report["interpretation"] = [text for text in report["interpretation"]
                                            if text != "Discovery is retained and excluded from measured-trial statistics."]
            shadow_mode = experimental.get("mode") in ("SHADOW", "COMPARE")
            report["interpretation"] += [
                ("Every physical home uses the calibrated mapped axis, threshold and any fixed notch; no XYZ fitting or replay."
                 if mapped_compare else "OFFLINE SHADOW: every physical home uses raw XYZ magnitude; frozen profile replay never controls the stop."
                 if shadow_mode else "Training and heldout reference homes use raw XYZ magnitude; candidates use a frozen fitted profile with raw bypass."),
                ("SAMPLES counts interleaved control/fast pairs, with exactly two homes per pair and no added discovery or references."
                 if mapped_compare else "SAMPLES counts interleaved control/fast pairs; discovery plus ten reference homes are additional."
                 if compare_mode else "SAMPLES counts additional raw shadow homes only; discovery plus ten reference homes are additional."
                 if shadow_mode else "SAMPLES counts candidate homes only; discovery plus ten reference homes are additional."),
                "The same requested GC policy applies to every phase; this comparison does not isolate GC causality.",
                "Profile fit and commanded repeatability do not prove physical contact or absence of lost steps.",
                "No automatic model, threshold, speed or configuration persistence. Normal G28 is unchanged.",
                "Freshness limits and no-data timeouts run on the host reactor and provide no MCU-independent stop deadline."]
            write_json(folder / "experiment.json", report["experiment"])
            if compare_mode:
                export_noise_margins(folder, experimental, self.homes)
                export_comparison(folder, report)
                report["comparison"] = {"summary": "comparison.json", "csv": "comparison.csv",
                    "tester_summary": "tester-summary.txt", "noise_margins": "noise-margin.json",
                    "chart": "comparison.png"}
        report["debug"] = write_debug_context(folder, self.workflow.printer, details={
            "command": command, "run_id": self.session["run_id"], "phase": "after_cleanup",
            "ending": clean(ending), "experiment": clean(experimental),
            "log_cursor": self.log_start, "retained_homes": len(homes), "bounds": report["bounds"]},
            host_transport_end=self.host_transport_end)
        write_json(folder / "manifest.json", report)
        (folder / "README.txt").write_text(
            command + " evidence\n\n"
            "Share the entire folder or ZIP. Read manifest.json first.\n"
            "home-*.csv.gz: retained raw decoded samples before graph reduction, in g including gravity/bias. "
            "Mapped gentle homes store the signed machine-axis component; XYZ captures store three channels.\n"
            "Optional filtered_* columns: causal notch after resting-offset subtraction; blank before arm. Coefficients/rate/start identity are in manifest.json.\n"
            "packets.jsonl.gz: bounded callback timing, pending/filtered packet context.\n"
            "timing.jsonl.gz: MCU host receive, driver/query/decode, detector/observer, reactor and GC timing. See manifest timing hook availability and omissions.\n"
            "delivery.json / delivery.csv: per-home source-batch tail, aggregate delivery/driver, adapter/detector and host request timing; clock bases and missing evidence are explicit.\n"
            "MODE=COMPARE also provides comparison.json/.csv, tester-summary.txt, noise-margin.json and comparison.png: observed intervention, paired deltas, margins, omissions and restoration.\n"
            "manifest.json: home/return/next-home linkage, detector/reference/quality metadata, errors, config, installed source SHA256, bounds.\n"
            "debug/: bounded host logs and runtime/configuration context, with missing/truncated-source details in debug/context.json.\n"
            "Each home records capture/core drops and recorder omissions. Missing is not zero.\n"
            "No physical-position sensor is present; travel is commanded step accounting.\n"
            "Stop markers distinguish sensor print_time from host dispatch. Hardware receipt is unknown.\n"
            "PNG failures do not remove raw evidence. Discovery/rejections/outliers remain.\n",
            encoding="utf-8")
        try:
            def check_render():
                if self.session.get("finish_interrupted"):
                    raise ValueError("PNG export interrupted after motion cleanup: " + self.session["finish_interrupted"])
            render_bundle(folder, self.workflow.renderer, self.workflow.reactor, check_render)
            report["render"] = {"result": "complete", "files": sorted(path.name for path in folder.glob("*.png"))}
        except Exception as exc:
            report["render"] = {"result": "failed", "error": str(exc),
                                "exception": exception_context(exc, "render")}
        if self.session.get("troubleshoot_late_ending"):
            ending.update(self.session["troubleshoot_late_ending"])
            report["ending"] = clean(ending)
        write_json(folder / "manifest.json", report)
        archive = folder.with_suffix(".zip")
        try:
            # A cancellation already handled during homing/rendering is part of
            # the evidence to package. Only a new interruption cancels packaging.
            archive_interruption = self.session.get("finish_interrupted")
            archive_ending = self.session.get("troubleshoot_late_ending")
            def check_archive():
                if (self.session.get("finish_interrupted") != archive_interruption
                        or self.session.get("troubleshoot_late_ending") is not archive_ending):
                    raise ValueError("archive export interrupted after motion cleanup")
                if self.workflow.session is not None and self.workflow.session is not self.session:
                    raise ValueError("archive export interrupted by another workflow")
            def cooperate_archive():
                check_archive()
                self.workflow.reactor.pause(self.workflow.reactor.monotonic())
                check_archive()
            write_run_archive(folder, archive, cooperate=cooperate_archive, prefix=folder.name)
        except Exception as exc:
            report["zip_error"] = str(exc)
            report["zip_exception"] = exception_context(exc, "archive")
            if self.session.get("troubleshoot_late_ending"):
                ending.update(self.session["troubleshoot_late_ending"])
                report["ending"] = clean(ending)
            write_json(folder / "manifest.json", report)
            archive = None
        return {"folder": str(folder), "manifest": str(folder / "manifest.json"),
                "archive": str(archive) if archive else None, "render": report["render"],
                "debug": report["debug"],
                "zip_error": report.get("zip_error"),
                "retained_homes": len(homes), "bounds": report["bounds"]}

    def _stop_timing(self, home_id):
        result = {"onset_to_host_dispatch_estimate_s": None,
                  "domain": "main_mcu_print_time",
                  "hardware_receipt_or_halt_time_available": False,
                  "reason": "matching onset/host dispatch evidence unavailable"}
        stops = [event["fields"] for event in self.events if event["home_id"] == home_id and event["kind"] == "stop_request"]
        crossings = [event["fields"] for event in self.events if event["home_id"] == home_id and event["kind"] == "threshold_crossing"]
        for stop in reversed(stops):
            dispatch = stop.get("request_estimated_print_time_s")
            onset, provenance = stop.get("onset_print_time_s"), "stop event detector onset"
            for crossing in crossings:
                if crossing.get("onset_sample") == stop.get("onset_sample") and finite(crossing.get("onset_print_time_s")):
                    onset, provenance = crossing["onset_print_time_s"], crossing.get("sample_time_provenance")
                    break
            if "local_main_mcu_clocksync_estimate" not in stop.get("timestamp_provenance", ""):
                result["reason"] = "stop dispatch clock mapping not established"
                continue
            if not all(finite(value) for value in (dispatch, onset)) or dispatch < onset:
                result["reason"] = "missing/nonfinite or reversed onset/dispatch clock estimate"
                continue
            result.update(onset_to_host_dispatch_estimate_s=dispatch - onset,
                          onset_print_time_s=onset, host_dispatch_estimated_print_time_s=dispatch,
                          onset_provenance=provenance, dispatch_returned=stop.get("dispatch_returned"),
                          reason=None)
            break
        return result


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def write_run_archive(folder, archive, cooperate=None, prefix=None, append=None):
    """Package a finished run incrementally; publish a new ZIP only on success."""
    folder, archive = Path(folder), Path(archive)
    # The temporary file is outside the run directory and on the target filesystem.
    with tempfile.NamedTemporaryFile(dir=str(archive.parent), prefix="." + archive.name + ".",
                                     suffix=".tmp", delete=False) as stream:
        temporary = Path(stream.name)
    try:
        deadline = time.monotonic()
        with zipfile.ZipFile(temporary, "w") as bundle:
            for path in sorted(folder.rglob("*")):
                relative = path.relative_to(folder)
                if (any(part.startswith(".") for part in relative.parts)
                        or path.is_symlink() or not path.is_file()):
                    continue
                name = (Path(prefix) / relative if prefix else relative).as_posix()
                member = zipfile.ZipInfo.from_file(path, name)
                member.compress_type = (zipfile.ZIP_STORED if path.suffix in (".gz", ".zip", ".png")
                                        else zipfile.ZIP_DEFLATED)
                with path.open("rb") as src, bundle.open(member, "w", force_zip64=True) as dst:
                    while True:
                        if cooperate is not None and time.monotonic() >= deadline:
                            cooperate()
                            deadline = time.monotonic() + .020
                        data = src.read(64 * 1024)
                        if not data:
                            break
                        dst.write(data)
            if append is not None:
                append(bundle)
        if cooperate is not None:
            cooperate()
        os.replace(temporary, archive)
    finally:
        if temporary.exists():
            temporary.unlink()


_GENTLE_MEMBER = re.compile(
    r"(?:run\.json|report\.json|contact-summary\.json|contact(?:-\d+)?-timing"
    r"(?:-historical-200Hz-Q5)?\.(?:svg|json)|debug/(?:context\.json|klippy\.log)"
    r"|raw/(?:home|motion|stationary|mapping)(?:-partial)?-\d+\.json\.gz"
    r"|motion-\d+\.json\.gz|worker-[\w-]+/worker\.(?:json|log))")


def append_gentle_history(bundle, root, axis, current_id, cooperate=None):
    """Copy original evidence from the newest same-axis runs, including misses."""
    index = {"schema": "accel_homing_gentle_history/v1", "axis": axis,
             "current_run_at_archive_root": current_id, "runs": [], "omissions": []}
    budget = 256 * 1024 * 1024  # Original member sizes, before ZIP compression.
    sources = []
    for path in root.glob("*.zip"):
        if (path.stem != current_id and re.fullmatch(r"[0-9a-f]{32}", path.stem)
                and not path.is_symlink() and path.is_file()):
            try:
                sources.append((path.stat().st_mtime_ns, path))
            except FileNotFoundError:
                continue
    for _, path in sorted(sources, reverse=True):
        if cooperate:
            cooperate()
        if len(index["runs"]) >= (4 if current_id else 5):
            break
        run_id = path.stem
        yielding = False
        try:
            with zipfile.ZipFile(path) as source:
                try:
                    summary_info = source.getinfo("contact-summary.json")
                except KeyError:
                    continue
                if summary_info.file_size > 2 * 1024 * 1024:
                    raise ValueError("oversized contact summary")
                summary = json.loads(source.read(summary_info))
                if not isinstance(summary, dict) or summary.get("run_id") != run_id:
                    raise ValueError("invalid run identity")
                if summary.get("axis") != axis:
                    continue
                last = summary.get("last_attempt") or {}
                if not isinstance(last, dict):
                    raise ValueError("invalid contact attempt")
                outcome = {}
                if "run.json" in source.namelist() and source.getinfo("run.json").file_size <= 2 * 1024 * 1024:
                    receipt = json.loads(source.read("run.json"))
                    if isinstance(receipt, dict) and isinstance(receipt.get("outcome"), dict):
                        outcome = receipt["outcome"]
                members = [entry for entry in source.infolist() if _GENTLE_MEMBER.fullmatch(entry.filename)]
                size = sum(entry.file_size for entry in members)
                if size > budget:
                    raise ValueError("history size limit")
                if len({entry.filename for entry in members}) != len(members):
                    raise ValueError("duplicate source member")
                budget -= size
                prefix = "history/%s/" % run_id
                for entry in members:
                    target = zipfile.ZipInfo(prefix + entry.filename)
                    target.compress_type = (zipfile.ZIP_STORED if entry.filename.endswith(".gz")
                                            else zipfile.ZIP_DEFLATED)
                    with source.open(entry) as src, bundle.open(target, "w", force_zip64=True) as dst:
                        while True:
                            block = src.read(256 * 1024)
                            if not block:
                                break
                            dst.write(block)
                            if cooperate:
                                yielding = True
                                cooperate()
                                yielding = False
                index["runs"].append({"run_id": run_id, "directory": prefix,
                                      "outcome": outcome.get("result"), "reason": outcome.get("reason"),
                                      "contact_result": last.get("contact_result"),
                                      "qualification": last.get("qualification"),
                                      "members": len(members)})
        except (OSError, zipfile.BadZipFile, ValueError, RuntimeError, EOFError) as exc:
            if yielding:
                raise
            index["omissions"].append({"run_id": run_id, "reason": str(exc)})
    if current_id is None and not index["runs"]:
        raise ValueError("no readable gentle %s contact archives in %s (%d omissions)" %
                         (axis.upper(), root, len(index["omissions"])))
    bundle.writestr("history/index.json", json.dumps(index, indent=2))
    return index


def host_transport_snapshot(printer):
    """Read Klipper's published host and CAN status outside contact moves."""
    result = {"system_stats": None, "canbus_stats": {}}
    try:
        now = printer.get_reactor().monotonic()
        result["host_monotonic_s"] = now
        for name, obj in printer.lookup_objects():
            if name == "system_stats":
                result["system_stats"] = _observe(obj, "get_status", now)
            elif name == "canbus_stats" or name.startswith("canbus_stats "):
                result["canbus_stats"][name] = _observe(obj, "get_status", now)
    except Exception as exc:
        result["unavailable"] = str(exc)[:512]
    return result


def _host_board_model():
    for path in ("/proc/device-tree/model", "/sys/firmware/devicetree/base/model"):
        try:
            with Path(path).open("rb") as source:
                model = source.read(256).rstrip(b"\x00\r\n ").decode("utf-8", "replace")
            if model:
                return model
        except OSError:
            continue
    return None


def debug_log_cursor(printer):
    cursor = {"started_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
              "host_monotonic_s": time.monotonic(), "host_transport": host_transport_snapshot(printer)}
    try:
        path = Path(printer.get_start_args()["log_file"])
        info = path.stat()
        if not stat_mode.S_ISREG(info.st_mode):
            raise ValueError("Klippy log is not a regular file")
        cursor.update(path=str(path), offset=info.st_size, inode=info.st_ino, device=info.st_dev)
    except Exception as exc:
        cursor["unavailable"] = str(exc)
    return cursor


def _debug_run_log(folder, args, cursor):
    """Read only the command's log interval. Keep the error tail even on overflow."""
    path = Path(args["log_file"])
    if cursor.get("path") != str(path) or type(cursor.get("offset")) is not int:
        return {"unavailable": "no starting offset for this log", "cursor": cursor}
    files, gaps = [], []
    info = path.stat()
    if not stat_mode.S_ISREG(info.st_mode):
        raise ValueError("Klippy log is not a regular file")
    offset = cursor["offset"]
    identity = cursor.get("device", info.st_dev), cursor.get("inode")
    if (info.st_dev, info.st_ino) != identity:
        # Klippy normally uses a dated suffix; logrotate can use a numeric one.
        # Match the original file identity, not the name of the newest backup.
        try:
            with os.scandir(path.parent) as siblings:
                previous = _find_log_by_identity(siblings, path.name, identity)
        except OSError as exc:
            gaps.append("cannot locate rotated log: %s" % exc)
        else:
            if previous is None:
                gaps.append("rotated log inode unavailable in bounded directory scan")
            elif previous[1] < offset:
                gaps.append("rotated log truncated during command")
            else:
                files.append((previous[0], offset, previous[1]))
        offset = 0
    if info.st_size < offset:
        gaps.append("log truncated during command")
        offset = 0
    files.append((path, offset, info.st_size))
    total = sum(max(0, end - start) for _, start, end in files)
    # Retain a prefix and the final failure context if a busy host exceeds the cap.
    regions = [(0, total)] if total <= LOG_LIMIT else [
        (0, LOG_LIMIT // 2), (total - LOG_LIMIT // 2, total)]
    if total > LOG_LIMIT:
        gaps.append("middle omitted at capture byte limit")
    result = {"file": "debug/klippy.log", "run_bytes_available": total,
              "byte_limit": LOG_LIMIT, "gaps": gaps, "segments": []}
    prior = folder.parent / "klippy-run.log"
    if len(files) == 1 and not gaps and prior.is_file() and prior.stat().st_size == total:
        result.update(file="klippy-run.log", segments=[{"source": path.name, "offset": offset,
                                                       "bytes": total}])
        return result
    with (folder / "klippy.log").open("wb") as out:
        for index, (begin, finish) in enumerate(regions):
            if index:
                out.write(b"\n--- middle of run omitted (byte limit) ---\n")
            position = 0
            for source, start, end in files:
                length = max(0, end - start)
                left = max(0, begin - position)
                right = min(length, finish - position)
                position += length
                if right <= left:
                    continue
                try:
                    with source.open("rb") as stream:
                        stream.seek(start + left)
                        data = stream.read(right - left)
                except OSError as exc:
                    gaps.append("cannot read %s: %s" % (source.name, exc))
                    continue
                out.write(data)
                result["segments"].append({"source": source.name, "offset": start + left,
                                           "bytes": len(data)})
                if len(data) != right - left:
                    gaps.append("log changed during export")
    return result


def _find_log_by_identity(siblings, basename, identity):
    for entry in itertools.islice(siblings, 512):
        if not entry.name.startswith(basename + "."):
            continue
        try:
            info = os.stat(entry.path, follow_symlinks=False)
        except OSError:
            continue
        if stat_mode.S_ISREG(info.st_mode) and (info.st_dev, info.st_ino) == identity:
            return Path(entry.path), info.st_size
    return None


def write_debug_context(directory, printer, details=None, *, host_transport_end=None):
    """Write passive diagnostic evidence after cleanup, including on partial runs."""
    folder = Path(directory) / "debug"
    result = {"files": [], "errors": {}}
    try:
        folder.mkdir(exist_ok=True)
        info = dict(details or {})
        cursor = dict(info.pop("log_cursor", {}) or {})
        host_transport = {"start": cursor.pop("host_transport", None), "end": host_transport_end,
                          "end_scope": "before_archive_export" if host_transport_end is not None else "context_export"}
        if host_transport_end is None:
            host_transport["end"] = host_transport_snapshot(printer)
        payload = {"schema": "accel_homing_run_debug_v1", "run": clean(info),
                   "started": clean(cursor), "finished_host_monotonic_s": time.monotonic(),
                   "exported_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                   "python": sys.version, "platform": sys.platform, "host_transport": host_transport,
                   "host": {"board_model": _host_board_model(), "logical_cpu_count": os.cpu_count()},
                   "printer_state": _observe(printer, "get_state_message"), "errors": result["errors"]}
        try:
            args = printer.get_start_args()
            payload["host"].update(clean({k: args.get(k) for k in ("software_version", "git_version", "cpu_info")}))
            log = _debug_run_log(folder, args, cursor)
            if log.get("file"):
                result["files"].append(log["file"])
            payload["log"] = log
        except Exception as exc:
            result["errors"]["klippy_log"] = str(exc)
        try:
            now = printer.get_reactor().monotonic()
            config = printer.lookup_object("configfile").get_status(now)
            payload["effective_config_sections"] = _diagnostic_settings(config.get("settings", {}), info.get("sensor"))
        except Exception as exc:
            result["errors"]["config"] = str(exc)
        try:
            mcus = {}
            now = printer.get_reactor().monotonic()
            for name, obj in printer.lookup_objects():
                if name != "mcu" and not name.startswith("mcu "):
                    continue
                status = obj.get_status(now)
                mcus[name] = clean({k: status.get(k) for k in ("mcu_version", "mcu_build_versions", "last_stats")})
            payload["mcus"] = mcus
        except Exception as exc:
            result["errors"]["mcus"] = str(exc)
        source = Path(__file__).resolve().parent
        fingerprints = {}
        for filename in ("accel_homing_workflows.py", "beacon_accel_homing.py", "accel_homing_backends.py",
                         "accel_homing_auto.py", "accel_homing_auto_notch.py", "accel_homing_filter.py",
                         "accel_homing_troubleshoot.py", "accel_homing_experiment.py", "accel_homing_axes.py",
                         "accel_homing_config.py", "accel_homing_model.py", "accel_homing_charts.py",
                         "accel_homing_stop.py", "accel_homing_find_size.py"):
            try:
                fingerprints[filename] = hashlib.sha256((source / filename).read_bytes()).hexdigest()
            except OSError as exc:
                result["errors"][filename] = str(exc)
        payload["installed_sha256"] = fingerprints
        write_json(folder / "context.json", payload)
        result["files"].append("debug/context.json")
    except Exception as exc:
        result["errors"]["debug_export"] = str(exc)
    return result


def render_bundle(folder, renderer, reactor=None, check_running=None):
    """One isolated worker, using the existing selected Python/dependency setup."""
    python = getattr(renderer, "python_executable", sys.executable)
    dependencies = getattr(renderer, "dependency_directory", "")
    if check_running:
        check_running()
    with (Path(folder) / "renderer.log").open("wb") as log:
        process = subprocess.Popen([python, "-B", "-I", str(Path(__file__).resolve()),
                                    "--render-worker", str(folder), dependencies],
                                   stdin=subprocess.DEVNULL, stdout=log, stderr=log)
        deadline = time.monotonic() + 300.0
        try:
            while process.poll() is None:
                if check_running:
                    check_running()
                if time.monotonic() >= deadline or os.fstat(log.fileno()).st_size > 1024 * 1024:
                    raise ValueError("troubleshoot PNG worker exceeded time/log bound")
                if reactor is None:
                    time.sleep(0.02)
                else:
                    reactor.pause(reactor.monotonic() + 0.02)
            if process.returncode:
                raise ValueError("troubleshoot PNG worker failed; see renderer.log")
            if check_running:
                check_running()
        finally:
            if process.poll() is None:
                process.kill()
            process.wait(timeout=2)


def _plot_timing(folder, home, report, rows, Figure, FigureCanvasAgg):
    """Host-clock view of the stop window; never mix in sensor print_time."""
    stops = [event["fields"].get("request_before_host_monotonic_s") for event in report["events"]
             if event["home_id"] == home["home_id"] and event["kind"] == "stop_request"]
    origin = next((stamp for stamp in stops if finite(stamp)), None)
    has_stop = origin is not None
    if origin is None:
        origin = max((row["exit_host_monotonic_s"] for row in rows), default=home["begin_host_monotonic_s"])
    # The full bounded trace is in timing.jsonl.gz; the picture focuses on the
    # dispatch window, so the 5 ms normal batches do not conceal an 87 ms pause.
    selected = [row for row in rows if row["exit_host_monotonic_s"] >= origin - .250
                and row["entry_host_monotonic_s"] <= origin + .100]
    figure = Figure(figsize=(12, 13), dpi=110)
    FigureCanvasAgg(figure)
    plots = figure.subplots(4, 1)
    def series(stage, value, plot, label):
        pairs = [((row["entry_host_monotonic_s"] - origin) * 1000, value(row))
                 for row in selected if row["stage"] == stage]
        pairs = [(x, y * 1000) for x, y in pairs if finite(y)]
        if pairs:
            plot.plot([x for x, _ in pairs], [y for _, y in pairs], ".-", markersize=3, linewidth=.7, label=label)
    for stage, label in (("mcu_bulk_handler", "Bulk handler entry gap"),
                         ("driver_batch", "Driver batch entry gap"),
                         ("adapter_processing", "Plugin entry gap")):
        series(stage, lambda row: row["entry_gap_s"], plots[0], label)
    def serial_lag(row):
        received = row["details"].get("serial_receive_host_monotonic_s")
        return row["entry_host_monotonic_s"] - received if finite(received) else None
    series("mcu_bulk_handler", serial_lag, plots[0], "Host serial receive to handler")
    series("reactor_heartbeat", lambda row: row["details"].get("lateness_s"), plots[0], "Reactor timer lateness")
    series("driver_timer", lambda row: row["details"].get("lateness_s"), plots[0], "Existing driver timer lateness")
    plots[0].set(title="Delivery gaps and host scheduling (missing stages are unavailable)", ylabel="ms")
    stages = ("sensor_status_query", "driver_queue_drain", "sensor_pull", "driver_decode",
              "driver_batch", "adapter_processing", "detector_with_observer", "gc")
    for index, stage in enumerate(stages):
        intervals = [((row["entry_host_monotonic_s"] - origin) * 1000,
                      max(row["duration_s"] * 1000, .05)) for row in selected if row["stage"] == stage]
        plots[1].broken_barh(intervals, (index - .35, .7), facecolors="C%d" % index)
    plots[1].set_yticks(range(len(stages)))
    plots[1].set_yticklabels(stages, fontsize=8)
    plots[1].invert_yaxis()
    plots[1].set_title("Existing call occupancy; nested intervals overlap (minimum drawn width 0.05 ms)")
    for stage in ("recorder_batch", "recorder_event", "adapter_observer"):
        series(stage, lambda row: row["duration_s"], plots[2], stage + " duration")
    series("sensor_status_query", lambda row: row["process_cpu_s"], plots[2], "Process CPU during status query")
    series("reactor_heartbeat", lambda row: row["details"].get("interval_process_cpu_s"), plots[2], "Process CPU since previous timer")
    plots[2].set(title="Observer cost and process-wide CPU (includes other threads)", ylabel="ms",
                 xlabel="Host monotonic ms from stop dispatch" if has_stop else "Host monotonic ms from last observation; stop unavailable")
    for plot in plots[:3]:
        plot.set_xlim(-250, 100)
        plot.grid(True, alpha=.25)
        if has_stop:
            plot.axvline(0, color="purple", linestyle="--", label="Host stop dispatch")
        if plot.lines:
            plot.legend(fontsize=7, loc="upper left")
    delivery = home.get("delivery_diagnostic") or {}
    for index, (key, label, _basis) in enumerate(DELIVERY_SEGMENTS):
        item = delivery.get("segments", {}).get(key, {})
        duration = item.get("duration_s")
        if finite(duration):
            plots[3].barh(index, duration * 1000, color="C%d" % index)
            plots[3].annotate(" %.3f ms" % (duration * 1000), (duration * 1000, index),
                              va="center", fontsize=8)
        else:
            plots[3].text(.01, index, "unavailable: " + str(item.get("reason") or "no retained evidence"),
                          transform=plots[3].get_yaxis_transform(), va="center", fontsize=7)
    plots[3].set_yticks(range(len(DELIVERY_SEGMENTS)))
    plots[3].set_yticklabels([label for _key, label, _basis in DELIVERY_SEGMENTS], fontsize=8)
    plots[3].invert_yaxis()
    plots[3].margins(x=.25)
    residual = delivery.get("decomposition_residual_s")
    plots[3].set(title="Per-home decomposition (%s); clock-mapping residual %s\n"
                      "First two: main-MCU print time / clocksync estimate; last two: host monotonic" % (
                          delivery.get("status", "unavailable"),
                          "%.6f ms" % (residual * 1000) if finite(residual) else "unavailable"),
                 xlabel="Duration (ms); delivery / driver includes sample age, not pure transport latency")
    plots[3].grid(True, axis="x", alpha=.25)
    retention = report.get("timing", {}).get("homes", {}).get(str(home["home_id"]), {})
    figure.suptitle("Home %03d %s: host timing; retained %s, omitted %s\n"
                   "No MCU halt timestamp; post-call timing bookkeeping is reported separately in manifest" % (
                       home["home_id"], home["axis"].upper(), retention.get("retained", 0), retention.get("omitted", 0)))
    figure.tight_layout(rect=(0, 0, 1, .94))
    figure.savefig(folder / ("home-%03d-%s-timing.png" % (home["home_id"], home["axis"])))
    figure.clear()


def _plot_experiment(folder, report, Figure, FigureCanvasAgg):
    """Separate sequential phases; never label commanded travel as accuracy."""
    has_shadow = any(home.get("shadow") for home in report["homes"])
    figure = Figure(figsize=(12, 15 if has_shadow else 12), dpi=110)
    FigureCanvasAgg(figure)
    plots = figure.subplots(4 if has_shadow else 3, 1)
    for phase, marker in (("discovery", "x"), ("training", "o"),
                          ("holdout", "s"), ("candidate", "^"), ("shadow", "D")):
        group = [home for home in report["homes"] if home["phase"] == phase]
        ids = [home["home_id"] for home in group]
        records = [home.get("record") or {} for home in group]
        numeric = lambda values: [value if finite(value) else math.nan for value in values]
        travel = [record.get("travel_mm_exact", record.get("travel_mm")) for record in records]
        overshoot = [abs(record["halt_travel_mm_signed"]) - abs(record["trigger_travel_mm_signed"])
                     if all(finite(record.get(key)) for key in ("halt_travel_mm_signed", "trigger_travel_mm_signed"))
                     else None for record in records]
        delay = [home.get("stop_timing", {}).get("onset_to_host_dispatch_estimate_s") for home in group]
        for plot, values in zip(plots, (travel, overshoot,
                [value * 1000 if finite(value) else None for value in delay])):
            plot.plot(ids, numeric(values), marker + "-", label=phase)
        if has_shadow:
            plots[3].plot(ids, numeric([(home.get("shadow") or {}).get("reference_delta_ms") for home in group]),
                          marker + "-", label=phase)
    plots[0].set(title="Commanded travel by sequential phase (not measured physical position)", ylabel="mm")
    plots[1].set(title="Commanded halt minus trigger distance", ylabel="mm")
    plots[2].set(title="Sensor onset to host dispatch estimate (MCU receipt unknown)", ylabel="ms", xlabel="Home ID")
    if has_shadow:
        plots[3].axhline(0, color="black", linewidth=.8)
        plots[3].set(title="OFFLINE SHADOW decision relative to original raw software reference\n"
                          "Negative values are earlier software signals; physical contact is unverified",
                    ylabel="Decision - reference, ms", xlabel="Home ID")
    home_ids = [home["home_id"] for home in report["homes"]]
    for plot in plots:
        plot.grid(True, alpha=.25)
        plot.legend(fontsize=8)
        if home_ids:
            plot.set_xlim(min(home_ids) - .5, max(home_ids) + .5)
    if not any(finite(home.get("stop_timing", {}).get("onset_to_host_dispatch_estimate_s"))
               for home in report["homes"]):
        plots[2].text(.5, .5, "Timing unavailable: stop dispatch clock mapping not established",
                      transform=plots[2].transAxes, ha="center", va="center", fontsize=10)
    experiment = report["experiment"]
    fit = experiment.get("fit") or {}
    profile = ((fit.get("shadow") or {}).get("profile") if has_shadow else fit.get("profile")) or {}
    weights = profile.get("weights_xyz")
    weight_text = (", ".join("%.3g" % value for value in weights)
                   if isinstance(weights, (tuple, list)) and all(finite(value) for value in weights)
                   else "unavailable")
    threshold_text = "%.3g" % profile["threshold_g"] if finite(profile.get("threshold_g")) else "unavailable"
    figure.suptitle("ACCEL_HOMING_EXPERIMENT: %sfrozen profile comparison\n"
                   "Weights XYZ: %s; weighted threshold: %s g; GC guard all phases: %s\n"
                   "Sequential comparison; no independent GC or physical-contact inference" % (
                       "OFFLINE SHADOW / " if has_shadow else "", weight_text, threshold_text,
                       experiment.get("gc_guard_requested", "unknown")), fontsize=11)
    figure.tight_layout(rect=(0, 0, 1, .92))
    figure.savefig(folder / "experiment-phases.png")
    figure.clear()


def _plot_comparison(folder, report, Figure, FigureCanvasAgg):
    comparison = comparison_report(report)
    figure = Figure(figsize=(13, 16), dpi=110)
    FigureCanvasAgg(figure)
    plots = figure.subplots(4, 2)
    metrics = (("onset_to_host_dispatch_estimate_ms", "Onset to host dispatch estimate (ms)"),
               ("batch_last_to_adapter_ms", "Source batch end to adapter estimate (ms)"),
               ("commanded_halt_minus_trigger_mm", "Commanded halt minus trigger (mm; not physical travel)"),
               ("armed_timer_lateness_max_ms", "Armed-entry maximum existing-timer lateness (ms)"))
    for index, (key, label) in enumerate(metrics):
        group_plot, pair_plot = plots[index]
        observed = 0
        for position, variant in enumerate(("control", "fast", "unavailable"), 1):
            values = [home.get(key) for home in comparison["homes"]
                      if home.get("comparison_pair") is not None and home.get("delivery_variant") == variant]
            values = [value for value in values if finite(value)]
            if values:
                observed += len(values)
                group_plot.boxplot([values], positions=[position], widths=.45, manage_ticks=False)
                group_plot.scatter([position + ((i % 7) - 3) * .018 for i in range(len(values))], values,
                                   s=16, alpha=.7, color="C%d" % (position - 1))
            stats = comparison["groups"][variant]["metrics"][key]
            group_plot.text(position, .98, "n=%d\nmissing=%d" % (stats["count"], stats["missing"]),
                            transform=group_plot.get_xaxis_transform(), ha="center", va="top", fontsize=8)
        group_plot.set_xticks([1, 2, 3])
        group_plot.set_xticklabels(["control", "fast", "unavailable"])
        group_plot.set_xlim(.5, 3.5)
        group_plot.margins(y=.25)
        group_plot.set(title=label + "\nPer-home distributions", ylabel="mm" if key.endswith("_mm") else "ms")
        if not observed:
            group_plot.text(.5, .45, "No retained numeric evidence", transform=group_plot.transAxes, ha="center")
        pairs = [(pair["pair"], pair["delta_fast_minus_control"][key]) for pair in comparison["pairs"]
                 if finite(pair["delta_fast_minus_control"][key])]
        pair_plot.axhline(0, color="black", linewidth=.8)
        if pairs:
            pair_plot.plot([pair for pair, value in pairs], [value for pair, value in pairs], "o-", linewidth=.8)
        else:
            pair_plot.text(.5, .5, "No verified matched-pair values", transform=pair_plot.transAxes, ha="center")
        stat = comparison["paired_deltas"][key]
        pair_plot.set(title="Fast minus control by matched pair; n=%d, missing=%d\nNegative = lower observed value" % (stat["count"], stat["missing"]),
                      xlabel="Pair", ylabel="Delta mm" if key.endswith("_mm") else "Delta ms")
        for plot in (group_plot, pair_plot):
            plot.grid(True, alpha=.25)
    design = comparison["design"]
    figure.suptitle(("Mapped-axis" if comparison["impact_metric"] == "mapped_axis" else "RAW XYZ") +
        " delivery comparison: interleaved control/fast and fast/control\n"
        "Supported: %s; observed intervention: %s; shadow: %s; delivery restored: %s\n"
        "Missing is not zero. Host dispatch and commanded step counts do not measure physical contact or halt." % (
            design.get("supported", "unknown"), design.get("intervention_observed", "unknown"),
            comparison["shadow_validation"].get("status", "unknown"),
            (design.get("restoration") or {}).get("complete", "unknown")), fontsize=11)
    figure.tight_layout(rect=(0, 0, 1, .93))
    figure.savefig(folder / "comparison.png")
    figure.clear()


def _worker(folder, dependencies):
    # The isolated -I worker resolves display semantics from this checkout.
    charts_path = Path(__file__).resolve().with_name("accel_homing_charts.py")
    charts_spec = importlib.util.spec_from_file_location("_accel_homing_diagnostic_charts", charts_path)
    charts = importlib.util.module_from_spec(charts_spec)
    charts_spec.loader.exec_module(charts)
    folder = Path(folder)
    if Path(dependencies).is_dir():
        sys.path.insert(0, str(Path(dependencies)))
    with tempfile.TemporaryDirectory(prefix="accel_troubleshoot_plot_") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["MPLBACKEND"] = "Agg"
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib import rcParams
        rcParams["text.usetex"] = False
        if "text.parse_math" in rcParams:
            rcParams["text.parse_math"] = False
        manifest = folder / "manifest.json"
        if manifest.stat().st_size > 32 * 1024 * 1024:
            raise ValueError("troubleshoot plotting manifest exceeds byte bound")
        report = json.loads(manifest.read_text(encoding="utf-8"))
        homes = report["homes"]
        if len(homes) > MAX_HOMES:
            raise ValueError("troubleshoot plotting home limit exceeded")
        timing = {}
        if report.get("timing"):
            with gzip.open(folder / "timing.jsonl.gz", "rt", encoding="utf-8") as stream:
                for number, line in enumerate(stream):
                    if number >= (MAX_HOMES + 1) * (MAX_TIMING_ROWS + MAX_SLOW_TIMING_ROWS):
                        raise ValueError("timing plot input exceeds bound")
                    row = json.loads(line)
                    timing.setdefault(row["home_id"], []).append(row)
        figure = Figure(figsize=(12, 14), dpi=110)
        FigureCanvasAgg(figure)
        plots = figure.subplots(4, 1)
        for axis in report["axes"]:
            group = [home for home in homes if home["axis"] == axis]
            ids = [home["home_id"] for home in group]
            number = lambda home, key: (home.get("record") or {}).get(key)
            plots[0].plot(ids, [abs(number(h, "trigger_travel_mm_signed")) if finite(number(h, "trigger_travel_mm_signed")) else math.nan for h in group], "o-", label=axis.upper() + " trigger")
            plots[0].plot(ids, [abs(number(h, "halt_travel_mm_signed")) if finite(number(h, "halt_travel_mm_signed")) else math.nan for h in group], "x--", label=axis.upper() + " halt")
            for left, right in zip(group, group[1:]):
                a, b = number(left, "trigger_travel_mm_signed"), number(left, "halt_travel_mm_signed")
                travel = number(right, "travel_mm_exact")
                if not finite(travel):
                    travel = number(right, "travel_mm")
                expected = right.get("expected_travel_mm")
                if (all(finite(v) for v in (a, b, travel, expected)) and left.get("return_completed")
                        and right.get("quality") == "good" and right["previous_home_id"] == left["home_id"]):
                    plots[1].scatter(abs(b) - abs(a), travel - expected, label=axis.upper() if left is group[0] else None)
                    plots[1].annotate(str(right["home_id"]), (abs(b) - abs(a), travel - expected), fontsize=7)
                    delay = left["stop_timing"].get("onset_to_host_dispatch_estimate_s")
                    if finite(delay):
                        plots[2].scatter(delay * 1000, travel - expected)
                        plots[2].annotate(str(right["home_id"]), (delay * 1000, travel - expected), fontsize=7)
        plots[0].set(title="Commanded trigger and halt travel (discovery and rejected homes retained)", xlabel="Home ID", ylabel="Travel mm")
        plots[0].legend()
        plots[1].set(title="Previous commanded overshoot vs next-home travel error", xlabel="abs(halt) - abs(trigger), mm", ylabel="Next trigger travel - expected, mm")
        plots[2].set(title="Previous onset to host stop dispatch estimate vs next-home travel error", xlabel="Host dispatch estimate minus onset, ms (hardware receipt unknown)", ylabel="Next trigger travel - expected, mm")
        with gzip.open(folder / "packets.jsonl.gz", "rt", encoding="utf-8") as stream:
            packets = [json.loads(line) for line in stream]
        # Exact numeric field names are retained in the legend; host and sensor
        # timestamps are never subtracted across clock domains.
        age = plots[3].twinx()
        for key in sorted({key for row in packets for key in row["fields"]}):
            if key.endswith("_count") or "age" in key or "duration" in key:
                pairs = [(index, row["fields"].get(key)) for index, row in enumerate(packets)
                         if finite(row["fields"].get(key))]
                if pairs:
                    target = plots[3] if key.endswith("_count") else age
                    target.plot([p[0] for p in pairs], [p[1] for p in pairs], ".", markersize=2, label=key)
        plots[3].set(title="Packet counts and observed age/processing time (excludes recorder overhead)", xlabel="Retained packet row; see manifest for omitted middle ranges", ylabel="Count")
        age.set_ylabel("Seconds (field names identify timing semantics)")
        for plot in (plots[3], age):
            if plot.lines:
                plot.legend(fontsize=6, loc="upper left" if plot is plots[3] else "upper right")
        for plot in plots:
            plot.grid(True, alpha=.25)
        figure.suptitle(report.get("command", "ACCEL_HOMING_TROUBLESHOOT") + ": " + report["ending"].get("result", "unknown"))
        figure.tight_layout(rect=(0, 0, 1, .97))
        figure.savefig(folder / "summary.png")
        figure.clear()
        if report.get("experiment"):
            if report["experiment"].get("mode") == "COMPARE":
                _plot_comparison(folder, report, Figure, FigureCanvasAgg)
            else:
                _plot_experiment(folder, report, Figure, FigureCanvasAgg)
        for home in homes:
            record, capture = home.get("record") or {}, home["capture"]
            metric, mapping = charts._detector_context(record, capture, home["axis"])
            compact = charts._sample_axes(capture, record) != "xyz"
            raw_columns = ("mapped_axis_g",) if compact else ("x_g", "y_g", "z_g")
            filter_columns = tuple("filtered_" + name for name in raw_columns)
            shadow = home.get("shadow") or {}
            onset = record.get("onset_time_s")
            if not finite(onset):
                onset = (capture.get("detector") or {}).get("onset_time_s")
            dispatch = next((event["fields"].get("request_estimated_print_time_s")
                for event in report["events"] if event["home_id"] == home["home_id"]
                and event["kind"] == "stop_request"), None)
            anchor = onset if finite(onset) else dispatch
            baseline = capture.get("baseline_g")
            if compact:
                baseline = [baseline]
            has_baseline = (isinstance(baseline, list) and len(baseline) == len(raw_columns)
                            and all(finite(v) for v in baseline))
            baseline = baseline if has_baseline else [0] * len(raw_columns)
            rows = []
            with gzip.open(folder / home["raw_file"], "rt", encoding="utf-8") as stream:
                for row_index, row in enumerate(csv.DictReader(stream)):
                    if row_index >= MAX_HOME_ROWS:
                        raise ValueError("raw capture plot input exceeds per-home bound")
                    try:
                        sample = [float(row[key]) for key in ("print_time_s", *raw_columns)]
                    except ValueError:
                        continue
                    before = .025 if finite(onset) else .125
                    first = anchor - before if finite(anchor) else None
                    evidence = shadow.get("evidence_time_s")
                    if finite(first) and finite(evidence):
                        first = min(first, evidence - .005)
                    if not finite(anchor) or first <= sample[0] <= anchor + .100:
                        try:
                            sample += [float(row[key]) for key in filter_columns]
                        except (KeyError, ValueError):
                            sample += [float("nan")] * len(filter_columns)
                        rows.append(sample)
            # Window retains all samples/outliers. Bound unknown-onset plots by
            # displaying a prefix explicitly; raw files remain unchanged.
            omitted = max(0, len(rows) - 20000)
            # Preserve both the early shadow evidence and the original onset
            # when a wide replay span exceeds the plot-only bound.
            rows = rows[:10000] + [[math.nan] * (1 + 2 * len(raw_columns))] + rows[-10000:] if omitted else rows
            wide_shadow = not compact and finite(onset) and finite(shadow.get("evidence_time_s")) and shadow["evidence_time_s"] < onset - .025
            figure = Figure(figsize=(11, 9 if wide_shadow else 5), dpi=110)
            FigureCanvasAgg(figure)
            if wide_shadow:
                plot, overview = figure.subplots(2, 1)
            else:
                plot, overview = figure.subplots(), None
            origin = anchor if finite(anchor) else rows[0][0] if rows else 0
            times = [(row[0] - origin) * 1000 for row in rows]
            filter_offset = 1 + len(raw_columns)
            has_filtered = any(all(finite(value) for value in row[filter_offset:]) for row in rows)
            if not compact:
                for index, label in enumerate("XYZ"):
                    plot.plot(times, [row[index + 1] - baseline[index] for row in rows],
                              label="Stream " + label if mapping is not None else label, linewidth=.8)
            if mapping is not None:
                channel, sign = (0, 1) if compact else (mapping["source_axis"], mapping["sign"])
                mapped = [sign * (row[channel + 1] - baseline[channel]) for row in rows]
                plot.plot(times, mapped, label=charts._mapped_label(mapping) + " signed", linewidth=1)
                plot.plot(times, [abs(value) for value in mapped],
                          label=("Raw mapped-axis magnitude" if has_filtered else
                                 "Physical %s detector magnitude" % mapping["axis"].upper()), color="black", linewidth=1.2)
            else:
                plot.plot(times, [math.sqrt(sum((row[index + 1] - baseline[index]) ** 2 for index in range(3))) for row in rows], label="Original per-home XYZ reference" if shadow else "XYZ norm", color="black", linewidth=1)
            experimental = (capture.get("detector") or {}).get("experimental") or {}
            profile = home.get("shadow_profile") or ((report.get("experiment") or {}).get("fit") or {}).get("profile") or {}
            weights = profile.get("weights_xyz")
            if not compact and (home["phase"] == "candidate" or shadow) and has_baseline and isinstance(weights, list) and len(weights) == 3 \
                    and all(finite(value) and value >= 0 for value in weights):
                plot.plot(times, [math.sqrt(sum(weights[index] * (row[index + 1] - baseline[index]) ** 2
                                                 for index in range(3))) for row in rows],
                          label="Frozen weighted XYZ score (offline shadow)" if shadow else "Frozen weighted XYZ score", color="#007b83", linewidth=1)
                if finite(profile.get("threshold_g")):
                    plot.axhline(profile["threshold_g"], color="#007b83", linestyle="--",
                                 label="Frozen weighted threshold")
                for key, label in (("capture_evidence_time_s", "weighted first evidence, retained row"),
                                   ("capture_decision_time_s", "experimental decision, retained row")):
                    if finite(experimental.get(key)):
                        plot.axvline((experimental[key] - origin) * 1000, linestyle=":", label=label)
                for key, label in (("evidence_time_s", "Shadow first evidence (offline)"),
                                   ("decision_time_s", "Shadow decision (offline)")):
                    if finite(shadow.get(key)):
                        plot.axvline((shadow[key] - origin) * 1000, linestyle=":", label=label)
            threshold = record.get("threshold_g")
            if finite(threshold):
                plot.axhline(threshold, color="#d17b00", linestyle="--",
                             label=("Physical %s filtered trigger" % mapping["axis"].upper() if has_filtered else
                                    "Physical %s trigger" % mapping["axis"].upper()) if mapping is not None else
                                   "Raw bypass threshold" if home["phase"] == "candidate" else "Active detector threshold")
            quality = home.get("saturation_diagnostic", {})
            if quality.get("available"):
                for index, axis in enumerate(mapping["axis"] if compact else "xyz"):
                    lower, upper = quality["axis_endpoints_g"][axis]
                    source = mapping["source_axis"] if compact else index
                    tolerance = abs(quality["axes_map"][source][1]) / 9806.65 * quality["count_tolerance"]
                    limited = [(t, row[index + 1] - baseline[index]) for t, row in zip(times, rows)
                               if row[index + 1] <= lower + tolerance or row[index + 1] >= upper - tolerance]
                    if limited:
                        plot.scatter([t for t, _ in limited], [v for _, v in limited], marker="x", s=20,
                                     label=axis.upper() + " native range limit", zorder=5)
            if has_filtered:
                plot.plot(times, [abs(row[filter_offset + channel]) if mapping is not None else
                           math.sqrt(sum(value * value for value in row[filter_offset:])) for row in rows],
                          label="Filtered mapped-axis magnitude" if mapping is not None else "Filtered XYZ magnitude", color="#d17b00", linewidth=1.2)
                threshold = record.get("threshold_g")
                if finite(threshold) and mapping is None:
                    plot.axhline(threshold, color="#d17b00", linestyle="--", label="Filtered trigger")
            if finite(onset):
                plot.axvline(0, color="red", label="retained sensor onset")
            for event in report["events"]:
                if event["home_id"] == home["home_id"] and event["kind"] == "stop_request":
                    fields = event["fields"]
                    # Use only a documented estimate in sensor/main-MCU print time.
                    for key in ("request_estimated_print_time_s",):
                        stamp = fields.get(key)
                        if finite(stamp):
                            plot.axvline((stamp - origin) * 1000, color="purple", linestyle="--", label="host dispatch, estimated print_time")
                            break
            plot.set(title="Home %03d %s %s; %s\nRaw omitted %s; plot omitted %d; capture range-limited axis values %s%s" % (
                home["home_id"], home["axis"].upper(), home["phase"], record.get("result", "partial; see manifest error"),
                capture.get("raw_rows_omitted", "unknown"), omitted, quality.get("range_limit_axis_values", "unknown"),
                "\nOFFLINE SHADOW: actual stop uses raw XYZ; physical contact unverified" if shadow else ""),
                xlabel=("ms from retained onset" if finite(onset) else
                        "ms from host dispatch estimate (onset unavailable)" if finite(dispatch) else
                        "ms from first retained sample (onset/stop unavailable)"),
                ylabel="g after reference subtraction" if has_baseline else "raw g; reference unavailable (gravity/bias retained)")
            plot.legend(fontsize=7)
            plot.grid(True, alpha=.25)
            if overview is not None:
                plot.set_xlim(-25, 100)
                overview.plot(times, [math.sqrt(sum((row[index + 1] - baseline[index]) ** 2 for index in range(3)))
                                     for row in rows], label="Original per-home XYZ reference", color="black", linewidth=.8)
                if has_baseline and isinstance(weights, list) and len(weights) == 3 \
                        and all(finite(value) and value >= 0 for value in weights):
                    overview.plot(times, [math.sqrt(sum(weights[index] * (row[index + 1] - baseline[index]) ** 2
                                                       for index in range(3))) for row in rows],
                                  label="Frozen weighted XYZ score (offline shadow)", color="#007b83", linewidth=.8)
                if finite(profile.get("threshold_g")):
                    overview.axhline(profile["threshold_g"], color="#007b83", linestyle="--", label="Frozen weighted threshold")
                if finite(threshold):
                    overview.axhline(threshold, color="#d17b00", linestyle="--", label="Active raw threshold")
                for key, label in (("evidence_time_s", "Shadow first evidence (offline)"),
                                   ("decision_time_s", "Shadow decision (offline)"),
                                   ("reference_time_s", "Original software reference")):
                    if finite(shadow.get(key)):
                        overview.axvline((shadow[key] - origin) * 1000, linestyle=":", label=label)
                overview.set(title="Earlier OFFLINE SHADOW evidence overview; phase: %s; compatibility: %s\n"
                                   "Upper panel keeps original-onset detail; software signals do not establish physical contact" % (
                                       shadow.get("phase", "unknown"), shadow.get("compatible", "unknown")),
                             xlabel="ms from original retained onset", ylabel=plot.get_ylabel())
                overview.grid(True, alpha=.25)
                overview.legend(fontsize=7)
            figure.tight_layout()
            figure.savefig(folder / ("home-%03d-%s.png" % (home["home_id"], home["axis"])))
            figure.clear()
            if report.get("timing"):
                _plot_timing(folder, home, report, timing.get(home["home_id"], []), Figure, FigureCanvasAgg)


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "--render-worker":
        _worker(sys.argv[2], sys.argv[3])
    else:
        raise SystemExit("Internal troubleshoot plotting worker")
