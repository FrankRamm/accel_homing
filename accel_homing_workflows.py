# Supervised calibration and measured charts for accelerometer homing. GPLv3.
"""Supervised X/Y workflows. No workflow command ever requests a Z move.

An accelerometer and motor step count cannot establish physical position.
The operator confirms the initial center. Premature calibration triggers reverse
the recorded signed start-to-halt commanded travel, assuming no skipped steps
or slip. Qualified homes return to the configured midpoint.
"""
import datetime
import configparser
import contextlib
import copy
from decimal import Decimal
import gc
import html
import importlib
import importlib.util
import inspect
import json
import logging
import math
import os
from pathlib import Path
import re
import statistics
import types
import sys
import tempfile
import urllib.parse
import uuid

if __package__:
    from .accel_homing_backends import (_ah_compat_sibling_module, GENTLE_MAX_SPEED, GENTLE_MAX_ACCEL,
                                        load_stop_module)
    from .accel_homing_charts import (_accuracy_statistics as accuracy_statistics,
                                      PNGRenderer, default_dependency_directory, preflight_renderer,
                                      validate_accuracy, write_accuracy, write_capture, write_noise,
                                      write_noise_capture, beta_motion_statistics,
                                      compact_beta_home, write_beta_motion, prepare_capture,
                                      publish_captures, prepare_noise, publish_noise,
                                      write_axis_mapping_failure)
else:  # Standalone offline analysis; do not mask package dependency errors.
    from accel_homing_backends import (_ah_compat_sibling_module, GENTLE_MAX_SPEED, GENTLE_MAX_ACCEL,
                                       load_stop_module)
    from accel_homing_charts import (_accuracy_statistics as accuracy_statistics,
                                     PNGRenderer, default_dependency_directory, preflight_renderer,
                                     validate_accuracy, write_accuracy, write_capture, write_noise,
                                     write_noise_capture, beta_motion_statistics,
                                     compact_beta_home, write_beta_motion, prepare_capture,
                                     publish_captures, prepare_noise, publish_noise,
                                     write_axis_mapping_failure)

_axes_module = _ah_compat_sibling_module("accel_homing_axes", __package__, __file__)
infer_axis_mapping = _axes_module.infer_axis_mapping
validate_axis_mapping = _axes_module.validate_axis_mapping
CONFIGURED_MAPPING_METHOD = _axes_module.CONFIGURED_METHOD
CalibrationConfigSave = _ah_compat_sibling_module(
    "accel_homing_config", __package__, __file__).CalibrationConfigSave

try:
    from .homing import PrinterHoming as _PrinterHoming
except ImportError:
    # Standalone analysis can import this module without Klipper. Workflows
    # require the installed native homing API before any motion.
    _PrinterHoming = None

# Keep the native entry point independently of subsequent G28 registration,
# renaming or instance-level wrappers. Its globals also supply Beta's native
# homing-current helper on firmware versions that provide one.
_PRINTER_G28 = getattr(_PrinterHoming, "cmd_G28", None)

try:
    from .tmc import TMCCommandHelper as _TMCCommandHelper
except ImportError:
    _TMCCommandHelper = None  # Standalone analysis has no firmware TMC API.

AXES = {"x": 0, "y": 1}
POLARITY_POLICY = "absolute_after_reference_subtraction_v1"
SIGNAL_QUALITY_FIELDS = ("amplitude_limited", "excess_amplitude_unknown", "peak_semantics",
                        "signal_scope", "native_clip_decode", "range_limit_axis_values",
                        "range_limit_axis_counts", "clipped_axis_values", "clipped_axis_counts",
                        "reference_signal_quality")
CALIBRATION_MIN_TRAVEL_MM = 20.0
CALIBRATION_REPEATABILITY_MM = 2.0
# The operator confirms the midpoint, with this much allowance on either side.
GENTLE_CENTER_TOLERANCE_MM = 2.0
GENTLE_MAX_POST_TRIGGER_MM = 0.5
CALIBRATION_THRESHOLD_MARGIN_G = 0.5
# The saved threshold stays at or below this share of the weakest qualifying impact.
CALIBRATION_IMPACT_FRACTION = 0.8
# Under that cap, the saved threshold is raised to this multiple of the largest reading
# before contact on the qualifying homes. The cruise threshold uses the same number
# (CRUISE_PEAK_MARGIN_FACTOR); they are separate rules and can be tuned separately.
CALIBRATION_PRE_CONTACT_FACTOR = 1.5
# Float slack when the applied margin is compared with CALIBRATION_THRESHOLD_MARGIN_G.
CALIBRATION_MARGIN_TOLERANCE_G = 1e-9
CALIBRATION_REPEATED_EARLY_HITS = 3
CALIBRATION_MAX_SPREAD_REJECTIONS = 3
TRAVEL_EXCESS_NOTICE_MM = 0.5
UNKNOWN_RANGE_MAX_CANDIDATE_G = 16.0
# Cruise threshold: steady-travel peak of the qualified homes plus this margin,
# offered only below this share of the saved threshold, then tested by more homes.
# A saved value without this margin over the peaks of its calibration is not used.
CRUISE_PEAK_MARGIN_FACTOR = 1.5
CRUISE_PEAK_MARGIN_G = 0.1
CRUISE_MIN_THRESHOLD_G = 1.0
CRUISE_MAX_THRESHOLD_FRACTION = 0.75
CRUISE_VERIFICATION_HOMES = 5
# Float slack, so a saved cruise threshold exactly at the required level still counts.
CRUISE_MARGIN_TOLERANCE_G = 1e-9
# Calibration warns when a pre-contact reading reaches this share of the saved threshold.
PRE_CONTACT_WARNING_FRACTION = 0.8
SIMPLE_CALIBRATION = "impact20_mapped_axis_v1"
REQUIRED_SUCCESSES = 10
# Diagnostic captures only: retain the final discovery + ten checks and context.
# Each of its two display envelopes is <=4096 points; 16 homes leave ample
# room for the three motion traces under the renderer's existing 32 MiB limit.
BETA_HOME_HISTORY_LIMIT = 16
REPEATABILITY_LIMIT_MM = 1.5
MIN_TRAVEL = 10.0
NOISE_ITERATIONS = 3
NOISE_DURATION = 1.0


_TROUBLESHOOT_MODULE = None
_EXPERIMENT_MODULE = None
_STOP_MODULE = None


def cruise_threshold_floor(peak):
    """Lowest cruise threshold with the required margin over a steady-travel peak; exact decimal."""
    peak = Decimal(str(peak))
    return max(Decimal(str(CRUISE_MIN_THRESHOLD_G)), Decimal(str(CRUISE_PEAK_MARGIN_FACTOR)) * peak,
               peak + Decimal(str(CRUISE_PEAK_MARGIN_G)))


class _HomingCurrentAxis(str):
    """A native axis letter that also implements Python's index protocol.

    Kalico variants either forward letters to is_active_axis(axis.encode())
    or select a letter with "xyz"[axis] in the homing helper or toolhead.
    Both contracts work without probing or retrying a current-setting call.
    """
    def __index__(self):
        return AXES[self]


def _stop_module():
    """The stop-path helpers, loaded once (also behind older extras symlinks)."""
    global _STOP_MODULE
    if _STOP_MODULE is None:
        _STOP_MODULE = load_stop_module()
    return _STOP_MODULE


def _load_experiment_module():
    """Load the opt-in experiment without adding a boot-time dependency."""
    global _EXPERIMENT_MODULE
    if _EXPERIMENT_MODULE is not None:
        return _EXPERIMENT_MODULE
    name = ((__package__ + ".") if __package__ else "") + "accel_homing_experiment"
    inserted = False
    try:
        module = importlib.import_module(name)
    except ModuleNotFoundError as exc:
        missing_parent = bool(__package__ and exc.name == __package__ and __package__ not in sys.modules)
        if exc.name != name and not missing_parent:
            raise
        workflow_source = Path(__file__).resolve(strict=True)
        source = workflow_source.with_name("accel_homing_experiment.py").resolve(strict=True)
        if source.parent != workflow_source.parent:
            raise ImportError("experiment source must be beside the installed workflow source") from exc
        spec = importlib.util.spec_from_file_location(name, str(source))
        if spec is None or spec.loader is None:
            raise ImportError("cannot load experiment source: %s" % source)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        inserted = True
        try:
            spec.loader.exec_module(module)
        except BaseException:
            if sys.modules.get(name) is module:
                del sys.modules[name]
            raise
    if not callable(getattr(module, "fit_experimental_profile", None)):
        if inserted and sys.modules.get(name) is module:
            del sys.modules[name]
        raise ImportError("accel_homing_experiment must provide fit_experimental_profile")
    _EXPERIMENT_MODULE = module
    return module


def _load_troubleshoot_module():
    """Load optional diagnostics only when requested, including git-only upgrades.

    Existing installs link six files into extras. A git update provides the new
    diagnostic source beside the symlink target without adding its extras link.
    That exact source sibling is the only fallback; sys.path is never changed.
    """
    global _TROUBLESHOOT_MODULE
    if _TROUBLESHOOT_MODULE is not None:
        return _TROUBLESHOOT_MODULE
    name = ((__package__ + ".") if __package__ else "") + "accel_homing_troubleshoot"
    inserted_from_source = False
    try:
        module = importlib.import_module(name)
    except ModuleNotFoundError as exc:
        # Synthetic offline packages may have been removed from sys.modules
        # after loading workflows. Missing dependencies inside a found module
        # must retain their original exception, never trigger another import.
        missing_parent = bool(__package__ and exc.name == __package__ and __package__ not in sys.modules)
        if exc.name != name and not missing_parent:
            raise
        workflow_source = Path(__file__).resolve(strict=True)
        source = workflow_source.with_name("accel_homing_troubleshoot.py").resolve(strict=True)
        if source.parent != workflow_source.parent:
            raise ImportError("diagnostic source must be beside the installed workflow source") from exc
        spec = importlib.util.spec_from_file_location(name, str(source))
        if spec is None or spec.loader is None:
            raise ImportError("cannot load diagnostic source: %s" % source) from exc
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        inserted_from_source = True
        try:
            spec.loader.exec_module(module)
        except BaseException:
            if sys.modules.get(name) is module:
                del sys.modules[name]
            raise
    if not callable(getattr(module, "Recorder", None)) or not callable(getattr(module, "snapshot", None)):
        if inserted_from_source and sys.modules.get(name) is module:
            del sys.modules[name]
        raise ImportError("accel_homing_troubleshoot must provide Recorder and snapshot")
    _TROUBLESHOOT_MODULE = module
    return module


def TroubleshootRecorder(*args, **kwargs):
    return _load_troubleshoot_module().Recorder(*args, **kwargs)


def troubleshoot_snapshot(workflow):
    return _load_troubleshoot_module().snapshot(workflow)


def _moonraker_read_bytes(path, limit):
    with path.open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("Moonraker discovery input exceeds its byte bound")
    return data


def _moonraker_path_environment(process):
    allowed = {b"HOME", b"MOONRAKER_DATA_PATH", b"MOONRAKER_CONFIG_PATH"}
    environment = {}
    for field in _moonraker_read_bytes(process / "environ", 65536).split(b"\0"):
        key, separator, value = field.partition(b"=")
        if separator and key in allowed:
            name = key.decode("ascii")
            if name in environment:
                raise ValueError("ambiguous Moonraker path environment")
            environment[name] = value.decode("utf-8")
    return environment


def _moonraker_expand_path(value, environment, uid):
    if value.startswith("~"):
        home = environment.get("HOME")
        if home is None:
            try:
                import pwd
                home = pwd.getpwuid(uid).pw_dir
            except (ImportError, KeyError):
                home = None
        if (not home or not Path(home).is_absolute()
                or (value != "~" and not value.startswith("~/"))):
            raise ValueError("cannot establish Moonraker user-home expansion")
        value = home.rstrip("/") + value[1:] or "/"
    return Path(value)


def verified_moonraker_config_root(start_args, proc_root="/proc"):
    """Correlate one same-user Moonraker data path to this Klippy Unix socket.

    Main-config containment alone does not identify Moonraker's config root.
    Unresolved includes, wrappers or paths deliberately return no web mapping.
    """
    socket = start_args.get("apiserver")
    if not socket or not hasattr(os, "getuid"):
        return None
    expected, roots = Path(socket).expanduser().resolve(), []
    try:
        processes = list(Path(proc_root).iterdir())
    except OSError:
        return None
    for process in processes:
        if not process.name.isdigit():
            continue
        try:
            uid = process.stat().st_uid
            if uid != os.getuid():
                continue
            data = _moonraker_read_bytes(process / "cmdline", 65536)
            argv = [part.decode("utf-8") for part in data.split(b"\0") if part]
            indexes = [index for index, value in enumerate(argv) if Path(value).name == "moonraker.py"]
            indexes += [index + 1 for index, value in enumerate(argv[:-1])
                        if value == "-m" and argv[index + 1] == "moonraker"]
            if len(indexes) != 1:
                continue
            environment = _moonraker_path_environment(process)
            options = {}
            iterator = iter(argv[indexes[0] + 1:])
            for value in iterator:
                key, separator, inline = value.partition("=")
                if key in ("-d", "--datapath", "-c", "--configfile"):
                    name = "data" if key in ("-d", "--datapath") else "config"
                    options[name] = inline if separator else next(iterator, "")
                elif (key.startswith(("-d", "-c")) or
                      (key.startswith("--") and any(option.startswith(key)
                                                     for option in ("--datapath", "--configfile")))):
                    raise ValueError("unsupported Moonraker path argument form")
            raw_data = options.get("data", environment.get("MOONRAKER_DATA_PATH"))
            cwd = (process / "cwd").resolve()
            if not cwd.is_dir():
                continue
            data_path = _moonraker_expand_path(raw_data or "~/printer_data", environment, uid)
            data_path = (data_path if data_path.is_absolute() else cwd / data_path).resolve()
            raw_config = options.get("config", environment.get("MOONRAKER_CONFIG_PATH"))
            config_path = (_moonraker_expand_path(raw_config, environment, uid)
                           if raw_config is not None else data_path / "config/moonraker.conf")
            config_path = config_path if config_path.is_absolute() else cwd / config_path
            encoded = _moonraker_read_bytes(config_path, 262144)
            parser = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#", ";"))
            parser.read_string(encoded.decode("utf-8"))
            if not parser.has_section("server") or any(
                    re.match(r"include\s", section, re.I) for section in parser.sections()):
                continue
            raw_socket = parser.get("server", "klippy_uds_address", fallback="/tmp/klippy_uds")
            if any(character in raw_socket for character in ("{", "}", "$", "%", "\n")):
                continue
            actual_socket = _moonraker_expand_path(raw_socket, environment, uid)
            if (not (actual_socket.is_absolute() or raw_socket.startswith("/"))
                    or actual_socket.resolve() != expected):
                continue
            root = (data_path / "config").resolve()
            if root.is_dir():
                roots.append(str(root))
        except (OSError, UnicodeError, ValueError, configparser.Error):
            continue
    return next(iter(roots)) if len(roots) == 1 else None


class AccelHomingWorkflows:
    def __init__(self, owner, config):
        self.owner, self.config = owner, config
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.gentle_homing = (config.get("gentle_homing", None) is not None
                              and config.getboolean("gentle_homing"))
        self.model_name = config.get("model", "default")
        if not re.fullmatch(r"[A-Za-z0-9_-]+", self.model_name):
            raise config.error("model must contain only letters, numbers, _ or -")
        self.model_section = "accel_homing_model " + self.model_name
        self.manual_axes = {a for a in AXES
                            if config.get(a + "_threshold", None) is not None}
        if config.get("threshold", None) is not None:
            self.manual_axes.update(AXES)
        self.stale_model_axes = {}
        self.temporary_manual_thresholds = {}
        self.calibration_config_save = None
        self.model = None
        self.pending_model_metadata = {}
        if config.has_section(self.model_section):
            self.model = self.printer.load_object(config, self.model_section)
            for axis, threshold in self.model.thresholds.items():
                if self._is_generated_threshold_pair(axis):
                    self.manual_axes.discard(axis)
                if axis not in self.manual_axes:
                    owner.threshold_g[axis] = threshold
        self.start_threshold = config.getfloat("calibration_start_threshold", 1.0,
                                               minval=0.5)
        self.threshold_step = config.getfloat("calibration_step", 0.25,
                                              minval=0.1, maxval=3.0)
        # Consume the retired option so an existing printer.cfg remains valid.
        # Its value never limits calibration or affects the noise context.
        if config.get("calibration_max_threshold", None) is not None:
            logging.warning("accel_homing: calibration_max_threshold is deprecated and ignored; "
                            "calibration retains the sensor-range headroom policy")
        if config.get("calibration_max_attempts", None) is not None:
            logging.warning("accel_homing: calibration_max_attempts is deprecated and ignored; "
                            "calibration has no total homing-attempt limit")
        self.confirm_timeout = config.getfloat("calibration_confirm_timeout", 300.0,
                                               minval=30.0, maxval=1800.0)
        self.travel_tolerance = config.getfloat("calibration_travel_tolerance", 0.20,
                                                minval=0.05, maxval=0.40)
        self.reposition_speed = config.getfloat("workflow_reposition_speed", 50.0,
                                                minval=1.0, maxval=150.0)
        self.calibration_settle_time = config.getfloat("calibration_settle_time", 0.25,
                                                        minval=0.0, maxval=2.0)
        if not all(math.isfinite(value) for value in (
                self.start_threshold, self.threshold_step,
                self.confirm_timeout, self.travel_tolerance, self.reposition_speed,
                self.calibration_settle_time)):
            raise config.error("Accelerometer homing workflow settings must be finite")
        start_args = self.printer.get_start_args() if hasattr(self.printer, "get_start_args") else {}
        main_config = start_args.get("config_file")
        default_charts = (os.path.join(os.path.dirname(os.path.abspath(os.path.expanduser(main_config))),
                                      "accel_homing_charts") if main_config else
                          "~/printer_data/config/accel_homing_charts")
        self.charts_directory = os.path.abspath(os.path.expanduser(config.get(
            "charts_directory", default_charts)))
        self.renderer = PNGRenderer(sys.executable, default_dependency_directory(), self.reactor)
        self.chart_start_args = dict(start_args)
        self.chart_config_root = None
        self.preflight_generation = 0
        self.chart_preflight_check = None
        self.kinematics_name = None
        if hasattr(config, "getsection"):
            self.kinematics_name = config.getsection("printer").get("kinematics")
        self.session = None
        self.last_result = None
        self.noise_recommendation = self.noise_seed_context = None
        self.noise_seeds = {}
        self.in_home = False
        self.home_axis = None
        self.find_size = None  # loaded by its command, never a boot-time dependency
        self.timer = self.reactor.register_timer(self._timeout)
        self.printer.register_event_handler("klippy:shutdown", self._shutdown)
        self.printer.register_event_handler("klippy:disconnect", self._disconnect)
        self.printer.register_event_handler("klippy:connect", self._validate_model_connection)
        self.printer.register_event_handler("klippy:connect", self._find_chart_root)
        for name, callback, description in (
                ("ACCEL_HOMING_CALIBRATE", self.cmd_CALIBRATE,
                 "Calibrate one X or Y homing threshold with ten qualified homes"),
                ("ACCEL_HOMING_REPORT", self.cmd_REPORT,
                 "Bundle recent gentle calibration captures for one axis without moving"),
                ("ACCEL_HOMING_BETA_CALIBRATE", self.cmd_BETA_CALIBRATE,
                 "Beta motion-noise experiment: PNG and threshold proposal only"),
                ("ACCEL_HOMING_CALIBRATE_NOISE", self.cmd_NOISE,
                 "Measure three stationary one-second noise windows and suggest calibration starts"),
                ("ACCEL_HOMING_CANCEL", self.cmd_CANCEL,
                 "Cancel the current accelerometer homing workflow"),
                ("ACCEL_HOMING_TEST", self.cmd_TEST,
                 "Test X then Y from an explicitly confirmed center"),
                ("ACCEL_HOMING_EXPERIMENT", self.cmd_EXPERIMENT,
                 "Opt-in single-axis frozen detector experiment with full diagnostic evidence"),
                ("ACCEL_HOMING_CHARTS_GENERATE", self.cmd_CHARTS,
                 "Export acceleration PNG charts; optional AXIS=X or AXIS=Y, default both"),
                ("ACCEL_HOMING_ACCURACY", self.cmd_ACCURACY,
                 "Measure repeated X/Y commanded homing travel and accelerometer captures"),
                ("ACCEL_HOMING_TROUBLESHOOT", self.cmd_TROUBLESHOOT,
                 "Collect fixed-setting repeated-home diagnostic evidence without recalibration"),
                ("ACCEL_HOMING_FIND_SIZE", self.cmd_FIND_SIZE,
                 "Travel between both stops of X or Y and suggest position_endstop and position_max"),
                ("ACCEL_HOMING_STATUS", self.cmd_STATUS,
                 "Show calibration progress, model and chart output paths")):
            self.gcode.register_command(name, callback, desc=description)

    def _error(self, message):
        return self.printer.command_error("accel_homing: " + message)

    def _info(self, message):
        self.gcode.respond_info("accel_homing: " + message)

    def _find_chart_root(self):
        self.chart_config_root = verified_moonraker_config_root(self.chart_start_args)

    def _chart_check(self, session):
        if session.get("finish_interrupted"):
            raise self._error(session["finish_interrupted"])
        if session.get("finishing") and session.get("finish_result") != "complete":
            raise self._error("unsuccessful workflows do not publish PNG charts")
        preflight_check = session.get("chart_preflight_check")
        if preflight_check is not None:
            preflight_check()
        if session["mode"] == "noise" and not session.get("sensor_stopped"):
            self._check_noise_running(session)
        else:
            self._check_running(session)
            if session["mode"] == "noise":
                self._check_stopped_noise_context(session)

    def _chart_options(self, session):
        return {"renderer": self.renderer, "check_running": lambda: self._chart_check(session)}

    def _chart_preflight(self):
        generation, operation = self.preflight_generation, self.owner.operation_generation
        def check():
            if (self.preflight_generation != generation or self.owner.operation_generation != operation):
                raise self._error("PNG renderer preflight was cancelled or disconnected")
            if hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown():
                raise self._error("printer is shut down")
            if self._printing():
                raise self._error("cannot prepare PNG charts while printing or paused")
        try:
            preflight_renderer(renderer=self.renderer, check_running=check)
            check()
            self.chart_preflight_check = check
        except Exception as exc:
            raise self._error("PNG renderer is unavailable before motion/acquisition: %s. "
                              "Run the package installer for this Klipper Python environment" % exc)

    def _show_pngs(self, paths, description):
        root = Path(self.chart_config_root).resolve() if self.chart_config_root else None
        for label, filename in paths.items():
            path = Path(filename).resolve()
            if path.suffix.lower() != ".png":
                raise self._error("chart writer returned a non-PNG output")
            self._info(html.escape("%s %s: %s" % (description, label.upper(), path), quote=False))
            try:
                relative = path.relative_to(root) if root is not None else None
            except ValueError:
                relative = None
            if relative is None:
                self._info("PNG saved locally; the Moonraker config root is unverified for this path. "
                           "Open it through this printer's file browser when available")
                continue
            url = "/server/files/config/" + urllib.parse.quote(relative.as_posix(), safe="/")
            def attribute(value):
                # Fluidd linkifies known uppercase G-code tokens before its
                # HTML sanitizer, including tokens inside attributes. Numeric
                # references keep the owned URL/alt intact through that pass.
                return re.sub(r"[A-Z_]", lambda match: "&#%d;" % ord(match.group()),
                              html.escape(value, quote=True))
            escaped = attribute(url)
            alt = attribute("%s: %s" % (description, path.name))
            self.gcode.respond_info('<a href="%s">View PNG: %s<br><img src="%s" alt="%s" '
                                    'style="max-width:100%%;height:auto"></a>' % (
                                        escaped, alt, escaped, alt))

    def _announce_pngs(self, paths, description, result):
        """Display failure cannot invalidate an already committed measurement."""
        try:
            self._show_pngs(paths, description)
        except Exception as exc:
            result["display_error"] = str(exc)
            logging.exception("accel_homing: unable to announce completed PNG charts")

    def _status(self, name):
        obj = self.printer.lookup_object(name, None)
        if obj is not None and hasattr(obj, "get_status"):
            return obj.get_status(self.reactor.monotonic())
        return {}

    def _printing(self):
        if self._status("print_stats").get("state") in ("printing", "paused"):
            return True
        if self._status("pause_resume").get("is_paused", False):
            return True
        virtual_sd = self.printer.lookup_object("virtual_sdcard", None)
        return (virtual_sd is not None and hasattr(virtual_sd, "is_active")
                and virtual_sd.is_active())

    def _axis_g28_command(self, axis):
        letter = axis.upper()
        return self.gcode.create_gcode_command("G28", "G28 " + letter, {letter: ""})

    def _native_g28(self):
        """Bind native homing without inspecting or replacing public G28."""
        homing = self.printer.lookup_object("homing", None)
        if (not callable(_PRINTER_G28) or homing is None
                or getattr(homing, "printer", None) is not self.printer):
            raise self._error("native homing API is unavailable for this printer")
        override = self.printer.lookup_object("homing_override", None)
        if getattr(override, "in_script", False):
            raise self._error("workflows cannot run from an active homing_override G28 script")
        # Macro section names preserve case/spacing; the registered alias does
        # not. Inspect configured G28 macros only for active-script re-entry.
        for name, macro in self.printer.lookup_objects():
            parts = name.split()
            if (len(parts) == 2 and parts[0] == "gcode_macro" and parts[1].upper() == "G28"
                    and getattr(macro, "in_script", False)):
                raise self._error("workflows cannot run from an active G28 macro script")
        if not callable(getattr(self.gcode, "create_gcode_command", None)):
            raise self._error("cannot create a selected-axis native homing command")
        # Calling the saved native implementation on the loaded homing object
        # retains firmware homing events, endstops and fatal-error cleanup. Do
        # not fall back to instance methods or arbitrary registered aliases.
        return types.MethodType(_PRINTER_G28, homing)

    def _preflight(self, axes, continuation=False):
        if hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown():
            raise self._error("printer is shut down")
        if self._printing():
            raise self._error("cannot run while printing or paused")
        if not continuation and self._status("idle_timeout").get("state") == "Printing":
            raise self._error("printer is busy; wait until it is idle")
        if self.owner.homing_active or self.owner.attempt is not None:
            raise self._error("another homing operation is active")
        self._native_g28()
        toolhead = self.owner.toolhead
        if toolhead is None:
            raise self._error("printer is not connected")
        self.owner.preflight_motion_policy(axes, error=self.printer.command_error)
        kin = toolhead.get_kinematics()
        name = self.kinematics_name
        if name is None:
            name = kin.__class__.__module__.rsplit(".", 1)[-1]
        if name not in ("cartesian", "corexy"):
            raise self._error("supervised workflows currently require cartesian or corexy "
                              "kinematics with Z independent of XY")
        if getattr(kin, "dual_carriage_axis", None) is not None:
            raise self._error("dual-carriage workflows are not supported")
        if not (isinstance(getattr(kin, "limits", None), list) and len(kin.limits) == 3):
            raise self._error("this kinematics cannot invalidate XY while retaining Z")
        self._xy_enable_lines()
        for axis in axes:
            rail = self.owner.rails_by_axis.get(axis)
            if rail is None or axis not in self.owner.endstops:
                raise self._error("axis %s must use this module's accelerometer endstop" % axis.upper())
            if self.gentle_homing:
                self._check_gentle_limits(axis, self.printer.command_error)
            info = rail.get_homing_info()
            if info.retract_dist or getattr(info, "min_home_dist", 0.0):
                raise self._error("workflow axes require homing_retract_dist: 0 and min_home_dist: 0")
            low, high = rail.get_range()
            center = (low + high) * 0.5
            distance = (info.position_endstop - center) * (1.0 if info.positive_dir else -1.0)
            if not all(math.isfinite(v) for v in (low, high, info.position_endstop)) \
                    or high <= low or distance <= MIN_TRAVEL \
                    or not low <= info.position_endstop <= high:
                raise self._error("axis %s has invalid endstop, direction or insufficient center travel"
                                  % axis.upper())
            if not math.isfinite(info.speed) or info.speed <= 0.0:
                raise self._error("axis homing speed must be positive and finite")
        if hasattr(toolhead, "check_busy"):
            queued, estimated, empty = toolhead.check_busy(self.reactor.monotonic())
            if not empty or queued > estimated + 0.1:
                raise self._error("queued motion is still active")

    @staticmethod
    def _has_tmc_virtual_enable(line, stepper_name):
        # Check the live, connected helper, not a config section or an old log.
        # Fail closed when firmware no longer exposes this callback contract.
        if _TMCCommandHelper is None or not callable(
                getattr(line, "has_dedicated_enable", None)) or line.has_dedicated_enable():
            return False
        for callback in getattr(line, "callbacks", ()):
            helper = getattr(callback, "__self__", None)
            if not isinstance(helper, _TMCCommandHelper):
                continue
            if getattr(callback, "__func__", None) is not getattr(
                    _TMCCommandHelper, "_handle_stepper_enable", None):
                continue
            toff = getattr(helper, "toff", None)
            manager = getattr(helper, "stepper_enable", None)
            if (getattr(helper, "stepper_name", None) == stepper_name
                    and type(toff) is int and 0 < toff <= 15
                    and callable(getattr(manager, "lookup_enable", None))
                    and manager.lookup_enable(stepper_name) is line):
                return True
        return False

    def _xy_enable_lines(self):
        toolhead = self.owner.toolhead
        manager = self.printer.lookup_object("stepper_enable", None)
        if toolhead is None or manager is None:
            raise self._error("stepper enable controls are unavailable")
        lines, z_lines, xy_names = [], [], []
        for stepper in toolhead.get_kinematics().get_steppers():
            if not hasattr(stepper, "is_active_axis"):
                raise self._error("cannot establish which steppers affect Z")
            xy = any(stepper.is_active_axis(a) for a in "xy")
            z = stepper.is_active_axis("z")
            line = manager.lookup_enable(stepper.get_name())
            if xy and z:
                raise self._error("an XY stepper also drives Z; selective release is unsafe")
            if xy:
                lines.append(line)
                xy_names.append(stepper.get_name())
            if z:
                z_lines.append(line)
        if not lines:
            raise self._error("no XY stepper enable lines were found")
        for line, name in zip(lines, xy_names):
            # Sharing the tracking object itself would disable Z logically too.
            if any(line is other for other in z_lines):
                raise self._error("XY and Z share an enable tracker; cannot release XY independently")
            shared_with_z = any(getattr(line, "enable", object())
                                is getattr(other, "enable", None) for other in z_lines)
            no_pin = getattr(getattr(line, "enable", None), "mcu_enable", True) is None
            if (shared_with_z or no_pin) and not self._has_tmc_virtual_enable(line, name):
                if shared_with_z:
                    raise self._error("XY and Z share an enable line; cannot release XY independently "
                                      "without verified TMC virtual enable for %s" % name)
                raise self._error("an XY motor has no controllable enable pin or verified "
                                  "TMC virtual enable: %s" % name)
        return list(dict.fromkeys(lines))

    def _disable_xy(self):
        toolhead = self.owner.toolhead
        kin = toolhead.get_kinematics()
        limits = getattr(kin, "limits", None)
        if not isinstance(limits, list) or len(limits) != 3:
            raise self._error("this kinematics cannot invalidate XY while retaining Z")
        lines = self._xy_enable_lines()
        z_limit = limits[2]
        z_homed = "z" in kin.get_status(self.reactor.monotonic()).get("homed_axes", "")
        toolhead.wait_moves()
        toolhead.flush_step_generation()
        toolhead.dwell(0.1)
        print_time = toolhead.get_last_move_time()
        for line in lines:
            line.motor_disable(print_time)
        toolhead.dwell(0.1)
        # Stock cartesian/corexy use these ranges for homed state. The public
        # clear_homing_state API differs between Klipper (letters) and Kalico
        # (integer indices), so invalidate only the two verified XY ranges.
        limits[0] = limits[1] = (1.0, -1.0)
        homed = kin.get_status(self.reactor.monotonic()).get("homed_axes", "")
        if any(axis in homed for axis in AXES) or ("z" in homed) != z_homed \
                or kin.limits[2] != z_limit:
            raise self._error("could not invalidate XY while retaining Z state")
        toolhead.wait_moves()

        if hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown():
            raise self._error("printer shut down while releasing XY")

    def _geometry(self, axis):
        rail = self.owner.rails_by_axis[axis]
        low, high = rail.get_range()
        center = (low + high) * 0.5
        return center, abs(center - rail.get_homing_info().position_endstop)

    def _effective_homing_motion(self, axis):
        """Speed and acceleration a home actually runs at with the live limits."""
        info = self.owner.rails_by_axis[axis].get_homing_info()
        velocity, accel = self.owner.toolhead.get_max_velocity()
        if self.owner.homing_accel:
            accel = min(accel, self.owner.homing_accel)
        if getattr(info, "accel", None) is not None:
            accel = info.accel
        return min(info.speed, velocity), accel

    @staticmethod
    def _calibration_recovery_status(session):
        return {"count": session["recovery"]["count"],
                "last_return_mm_signed": session["recovery"]["last_return_mm_signed"],
                "accounting": "completed_commanded_returns", "physical_position_verified": False}

    def _calibration_attempt_status(self, session):
        # Retain the public fields with JSON null meaning no attempt limit/countdown.
        return {"attempt_limit": None, "attempts_remaining": None,
                # Describes a complete candidate, not a retry admission requirement.
                "candidate_attempts_required": REQUIRED_SUCCESSES + 1}

    @staticmethod
    def _append_beta_home(session, item):
        homes = session["beta_homes"]
        homes.append(item)
        omitted = max(0, len(homes) - BETA_HOME_HISTORY_LIMIT)
        if omitted:
            session["beta_homes_omitted"] += omitted
            del homes[:omitted]

    @staticmethod
    def _beta_home_history(session):
        homes, omitted = session["beta_homes"], session["beta_homes_omitted"]
        first = homes[0]["record"]["workflow_attempt"] if homes else None
        last = homes[-1]["record"]["workflow_attempt"] if homes else None
        return {"scope": "diagnostic_captures_only", "retention_limit": BETA_HOME_HISTORY_LIMIT,
                "total_homes": omitted + len(homes), "retained_homes": len(homes),
                "omitted_homes": omitted, "retained_attempt_range": [first, last] if homes else None,
                "omitted_attempt_range": [1, first - 1] if omitted else None}

    def _model_context(self, axis):
        rail = self.owner.rails_by_axis[axis]
        low, high = rail.get_range()
        info = rail.get_homing_info()
        backend = getattr(self.owner, "backend", None)
        sensor = getattr(backend, "sensor", None)
        helper_config = getattr(getattr(self.owner, "helper", None), "config", None)
        mapping = getattr(sensor, "axes_map", None) if backend is not None else \
            getattr(helper_config, "axes_map", None)
        # JSON normalizes tuples from drivers so saved and live mapping compare.
        mapping = json.loads(json.dumps(mapping, allow_nan=False))
        return {"sensor": getattr(self.owner, "sensor_name", None),
                "backend": "beacon_raw" if backend is None else backend.kind,
                "sensor_axes_map": mapping,
                "geometry": {"minimum": low, "maximum": high,
                             "endstop": info.position_endstop,
                             "positive_dir": bool(info.positive_dir), "center": (low + high) * 0.5},
                "homing_speed_mm_s": info.speed,
                "homing_accel_mm_s2": self.owner.homing_accel,
                "impact_sign": self.owner.impact_sign[axis]}

    def _is_generated_threshold_pair(self, axis):
        """Recognize a surviving native SAVE_CONFIG threshold/model pair."""
        metadata = self.model.metadata[axis]
        binding = metadata.get("runtime_threshold_setting")
        threshold = self.model.thresholds[axis]
        section, option = self.config.get_name(), axis + "_threshold"
        if (not isinstance(binding, dict) or type(binding.get("version")) is not int
                or binding["version"] != 1 or binding.get("section") != section
                or binding.get("option") != option
                or type(binding.get("threshold_g")) not in (int, float)
                or not math.isfinite(binding["threshold_g"]) or binding["threshold_g"] != threshold
                or not isinstance(binding.get("run_id"), str) or not binding["run_id"]
                or binding["run_id"] != metadata.get("run_id")
                or metadata.get("saved_threshold_g") != threshold
                or metadata.get("calibration_algorithm") != SIMPLE_CALIBRATION
                or metadata.get("impact_metric") != "mapped_axis"):
            return False
        configfile = self.printer.lookup_object("configfile", None)
        parser = getattr(getattr(configfile, "autosave", None), "fileconfig", None)
        if not isinstance(parser, configparser.RawConfigParser):
            return False
        try:
            # Native loading removes generated options shadowed by a regular
            # or included declaration, even when its number is unchanged.
            # Require both surviving origins, not merely equal numeric values.
            return (float(self.config.get(option, None)) == threshold
                    and parser.getfloat(section, option) == threshold
                    and parser.getfloat(self.model_section, option) == threshold
                    and parser.getint(self.model_section, axis + "_successes") == REQUIRED_SUCCESSES
                    and json.loads(parser.get(self.model_section, axis + "_metadata", raw=True)) == metadata)
        except (TypeError, ValueError, configparser.Error):
            return False

    def _filter_settings(self, axis):
        getter = getattr(self.owner, "filter_settings", None)
        return {"type": "disabled"} if getter is None else getter(axis)

    def _check_filter_model(self, axis):
        if (self.model is None or axis not in self.model.thresholds or axis in self.manual_axes
                or self._temporary_manual_threshold(axis)):
            return
        saved = self.model.metadata[axis].get("signal_filter", {"type": "disabled"})
        if saved != self._filter_settings(axis):
            raise self._error("Saved %s threshold uses a different signal filter; recalibrate with "
                              "ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1 or set an explicit "
                              "%s_threshold for the configured metric" % (axis.upper(), axis.upper(), axis))

    def check_filter_rate(self, axis, rate):
        if self.session and self.session.get("mode") == "calibration":
            if self.session.get("gentle_frozen_candidate"):
                expected = self.session["gentle_motion_noise"].get("detector_sample_rate_hz")
                if not expected or abs(rate / expected - 1) > 0.02:
                    raise self._error("gentle contact sample rate differs from the frozen motion controls")
            return
        self._check_filter_model(axis)
        if (self.model is None or axis not in self.model.thresholds
                or not self.gentle_homing and (axis in self.manual_axes or self._temporary_manual_threshold(axis))):
            return
        from_filter = self.model.metadata[axis].get("filter_sample_rate_hz")
        if from_filter is None or abs(rate / from_filter - 1) > 0.02:
            raise self._error("Saved %s notch threshold uses a different sensor sample rate; recalibrate"
                              % axis.upper())

    def _validate_model_connection(self):
        if self.gentle_homing:
            for axis in self.owner.rails_by_axis:
                self._check_gentle_limits(axis, self.printer.config_error)
        self.stale_model_axes = {}
        if self.model is None:
            return
        for axis in self.model.thresholds:
            if axis in self.manual_axes:
                continue
            if axis not in self.owner.rails_by_axis:
                raise self.printer.config_error("Saved %s model has no configured accelerometer endstop"
                                                % axis.upper())
            saved = self.model.metadata[axis]
            current = self._model_context(axis)
            for key, value in current.items():
                if key not in saved or saved[key] != value:
                    if self.gentle_homing and key in ("homing_speed_mm_s", "homing_accel_mm_s2"):
                        # Let the host connect to recalibrate this axis. G28 checks the model before motion.
                        continue
                    # Never block Klipper startup: calibration must stay reachable. Homing is refused instead.
                    self.stale_model_axes[axis] = {"key": key, "saved": saved.get(key), "current": value}
                    logging.warning("accel_homing: saved %s homing model does not match current %s "
                                    "(saved %r, current %r); recalibrate before homing this axis",
                                    axis.upper(), key, saved.get(key), value)
                    break
        self._cruise_margin_notice()
        self._manual_threshold_notice()

    def _snapshot(self):
        return (tuple(self.owner.toolhead.get_position()),
                self._status("toolhead").get("homed_axes", ""),
                tuple(sorted(self.owner.threshold_g.items())),
                tuple(sorted(self.owner.impact_sign.items())),
                self.owner.homing_accel, tuple(sorted(self.owner.back_off_dist.items())))

    def _restore(self):
        session = self.session
        if session is None:
            return
        if session["mode"] == "noise":
            try:
                if session.get("sensor_started"):
                    self.owner.stop_noise_measurement()
                session["sensor_stopped"] = True
            finally:
                if session.get("auto_notch") and (session.get("finishing") or session.get("auto_notch_restore_requested")):
                    session["auto_notch_controller"].restore(session)
            return
        try:
            self.owner._end_session()
        finally:
            self.owner.threshold_g.update(session["saved_thresholds"])
            self.owner.back_off_dist = dict(session["saved_back_off"])
            if "saved_experimental_profile" in session:
                self.owner.experimental_profile = session["saved_experimental_profile"]
            if session.get("auto_notch") and (session.get("finishing") or session.get("auto_notch_restore_requested")):
                session["auto_notch_controller"].restore(session)
            self.in_home, self.home_axis = False, None

    def _finish(self, result, release=False):
        session = self.session
        if session is not None and session.get("finishing"):
            session["finish_interrupted"] = result.get("reason", "workflow interrupted during PNG export")
            if session.get("mode") == "troubleshoot":
                session["troubleshoot_late_ending"] = dict(result)
            return
        if session is not None:
            if session.get("troubleshoot_recorder") is not None:
                session["troubleshoot_recorder"].record_event("workflow_ending", **result)
            if session.get("accuracy_recovery") is not None:
                result = dict(result, accuracy_recovery=dict(session["accuracy_recovery"]),
                              source_accuracy=session["source_accuracy"])
            if session["mode"] == "calibration":
                result = dict(result, **{key: session[key] for key in (
                    "start_threshold_g", "threshold_step_g", "quiet_range_enforced",
                    "calibration_settle_time_s")})
                result.update(candidate_g=session["candidate"], restarts=session["restarts"],
                              attempts=session["attempts"], **self._calibration_attempt_status(session),
                              recovery=self._calibration_recovery_status(session))
                if session.get("beta"):
                    result.update(beta=True, beta_phase=session.get("beta_phase"),
                                  beta_home_history=self._beta_home_history(session),
                                  motion_noise=session.get("beta_motion_summary"),
                                  motion_plan=session.get("beta_motion_plan"),
                                  repeatability_spread_mm=session.get("repeatability_spread_mm"))
                if session.get("stationary_noise") is not None:
                    result["stationary_noise"] = dict(session["stationary_noise"])
                if session.get("state") == "mapping" and result.get("result") != "calibrated":
                    self._axis_mapping_note_failure(session, result.get("reason", result.get("result")))
                if session.get("axis_mapping_diagnostics") is not None:
                    result["axis_mapping_diagnostics"] = copy.deepcopy(session["axis_mapping_diagnostics"])
                if session.get("auto_notch"):
                    result["auto_notch"] = session["auto_notch_controller"].summary(session)
            session["finishing"] = True
            session["finish_result"] = result.get("result")
        try:
            if (session is not None and session["mode"] == "calibration"
                    and result.get("result") != "calibrated"):
                self._invalidate_calibration_axis(session)
            self._restore()
            if session is not None and session.get("finish_interrupted"):
                raise self._error(session["finish_interrupted"])
            if release:
                try:
                    self._disable_xy()
                except Exception:
                    logging.exception("accel_homing: unable to release/invalidate XY during cleanup")
            if session is not None and session.get("mode") == "troubleshoot":
                session["troubleshoot_cleanup_complete"] = True
        except Exception as exc:
            if session is not None and session.get("beta"):
                session["beta_cleanup_error"] = str(exc)
                result = dict(result, result="aborted", proposed_threshold_g=None,
                              operation_reason=result.get("reason"),
                              reason="%sBeta cleanup failed: %s" % (
                                  (str(result["reason"]) + "; ") if result.get("reason") else "", exc))
            elif session is not None and session.get("accuracy_recovery") is not None:
                result = dict(result, result="aborted", save_config=False,
                              operation_reason=result.get("reason"),
                              reason="recovery calibration cleanup failed: %s" % exc)
            elif session is not None and session["mode"] == "calibration":
                result = dict(result, result="aborted", save_config=False,
                              reason="calibration cleanup failed: %s" % exc)
            elif session is not None and session["mode"] in ("accuracy", "troubleshoot", "noise", "charts"):
                result = {"result": "aborted", "reason": "workflow cleanup failed: %s" % exc}
            raise
        finally:
            try:
                if session is not None:
                    session["finish_result"] = result.get("result")
                if session is not None and session["mode"] == "accuracy":
                    result = self._accuracy_result(session, result)
                elif session is not None and session["mode"] == "noise":
                    result = self._noise_result(session, result)
                if session is not None and session.get("beta"):
                    # The command finalizes after central-frame/current cleanup
                    # unwinds too, including cancellation inside a yielding call.
                    session["beta_pending_result"] = result
            finally:
                self.last_result = result
                if session is None or not (session.get("beta")
                                           or session.get("troubleshoot_recorder")
                                           or session.get("accuracy_recovery_pending")
                                           or session.get("axis_mapping_export_pending")
                                           or (session.get("chart_pending")
                                               and result.get("result") == "complete")):
                    self.session = None
                self.reactor.update_timer(self.timer, self.reactor.NEVER)

    def _shutdown(self, *args):
        self.preflight_generation += 1
        self._clear_noise_seeds()
        if self.session is not None:
            self._finish({"result": "aborted", "reason": "printer shutdown"})

    def _disconnect(self, *args):
        self.preflight_generation += 1
        self._clear_noise_seeds()
        if self.session is not None:
            self._finish({"result": "aborted", "reason": "printer disconnected"})

    def _timeout(self, eventtime):
        if self.session is None or self.session.get("state") != "waiting":
            return self.reactor.NEVER
        if eventtime >= self.session["expires"]:
            self._finish({"result": "cancelled", "reason": "manual-centering wait expired"})
            self._info("manual-centering wait expired; workflow cancelled")
            return self.reactor.NEVER
        return self.session["expires"]

    def _check_gentle_limits(self, axis, error):
        info = self.owner.rails_by_axis[axis].get_homing_info()
        accel = self.owner.homing_accel
        if (not 0 < info.speed <= GENTLE_MAX_SPEED or not 0 < accel <= GENTLE_MAX_ACCEL
                or info.retract_dist or getattr(info, "min_home_dist", 0.)
                or getattr(info, "accel", None) is not None):
            raise error("accel_homing: gentle homing requires a single pass at up to 40 mm/s "
                        "and a plugin homing_accel up to 1000 mm/s² with no rail acceleration override")
        window = GENTLE_CENTER_TOLERANCE_MM - 0.5
        # Reported when a home is requested, so an existing configuration still starts.
        if error is not self.printer.config_error and info.speed ** 2 / (2.0 * accel) > window:
            raise error("accel_homing: gentle homing at %.6g mm/s with homing_accel %.6g mm/s² brakes over "
                        "%.3f mm, which leaves less than 0.5 mm of the %.1f mm centring tolerance before "
                        "braking, and a contact during braking is rejected. Use a homing_accel of at least "
                        "%d mm/s² at this speed, or a lower homing_speed" % (
                            info.speed, accel, info.speed ** 2 / (2.0 * accel), GENTLE_CENTER_TOLERANCE_MM,
                            math.ceil(info.speed ** 2 / (2.0 * window))))
        velocity_limit, accel_limit = self.owner.toolhead.get_max_velocity()
        if not (velocity_limit >= info.speed and accel_limit >= accel):
            raise error("accel_homing: current toolhead limits are below the gentle homing plan; "
                        "restore the limits or lower the homing settings and recalibrate")

    def _check_gentle_model(self, axis):
        saved = self.model.metadata.get(axis, {}) if self.model else {}
        threshold = self.owner.threshold_g[axis]
        if (saved.get("gentle_homing") is not True or saved.get("impact_metric") != "mapped_axis"
                or saved.get("saved_threshold_tested") is not True
                or saved.get("tested_threshold_g") != threshold
                or saved.get("saved_threshold_g") != threshold
                or self.model.thresholds.get(axis) != threshold
                or any(saved.get(key) != value for key, value in self._model_context(axis).items())
                or saved.get("signal_filter") != self._filter_settings(axis)):
            raise self._error("Gentle homing on %s requires its saved threshold qualified at these "
                              "motion settings. Manually center XY and run ACCEL_HOMING_CALIBRATE "
                              "AXIS=%s CENTERED=1" % (axis.upper(), axis.upper()))
        if self._uses_saved_gentle_phase_check(axis):
            self._beta_extractor()

    def _uses_saved_gentle_phase_check(self, axis):
        return bool(self.gentle_homing and self.model and not (
            self.session and self.session.get("mode") == "calibration")
            and self.model.metadata.get(axis, {}).get("gentle_contact_phase_policy") == "prebrake_v1")

    def observe_saved_gentle_seek(self, attempt, home_end):
        """Read the native schedule before Klipper discards unexecuted motion."""
        if not self._uses_saved_gentle_phase_check(attempt.axis) or attempt.reason != "impact":
            return
        record = attempt.record
        try:
            auto = _ah_compat_sibling_module("accel_homing_auto", __package__, __file__)
            info = self.owner.rails_by_axis[attempt.axis].get_homing_info()
            direction = 1. if info.positive_dir else -1.
            segments = auto._contact_seek_segments(self._beta_extractor(), attempt.arm_time, home_end,
                                                   attempt.axis, direction, self.reactor.NEVER)
            planner = dict(verified_native_seek=True, axis=attempt.axis, pass_number=attempt.pass_no,
                           arm_time_s=attempt.arm_time, native_home_end_time_s=home_end,
                           clock_domain="main_mcu_print_time",
                           segments=segments, brake_start_time_s=next((p["start_time_s"] for p in segments
                                                                if p["phase"] == "braking"), None))
            record["gentle_contact_phase"] = auto._contact_phase_receipt(planner, axis=attempt.axis,
                pass_number=attempt.pass_no, arm_time=attempt.arm_time,
                onset_time=record.get("onset_time_s"))
        except Exception as exc:
            record["gentle_contact_phase"] = {"accepted": False, "reason": str(exc)}

    def centered_gentle_home(self, homing):
        """Use the native single-rail homing routine with a bounded commanded seek.

        Gentle homes seek the midpoint distance plus the centring tolerance.
        Other workflow homes seek the upper edge of the travel band that
        qualification accepts, plus the braking distance, so commanded braking
        never starts inside that band.
        """
        axis = self.home_axis
        index = AXES[axis]
        if list(homing.get_axes()) != [index]:
            if not self.gentle_homing:
                # A homing override may home another axis inside the workflow's G28.
                return self.owner.kinematics_home(homing)
            raise self._error("Centered workflow homing requires exactly the selected axis")
        rail = self.owner.rails_by_axis[axis]
        info = rail.get_homing_info()
        center, expected = self._geometry(axis)
        if self.gentle_homing:
            bound = GENTLE_CENTER_TOLERANCE_MM
        else:
            speed, accel = self._effective_homing_motion(axis)
            if not all(math.isfinite(value) and value > 0.0 for value in (speed, accel, expected)):
                raise self._error("workflow homing requires finite positive speed and acceleration")
            bound = expected * self.travel_tolerance + speed * speed / (2.0 * accel)
        forcepos, target = [None] * 4, [None] * 4
        forcepos[index] = center - bound if info.positive_dir else center + bound
        target[index] = info.position_endstop
        try:
            return homing.home_rails([rail], forcepos, target)
        except self.printer.command_error as exc:
            if not self.gentle_homing and "no trigger" in str(exc).lower():
                self._info("%s workflow home moved its full %.1f mm seek without a detected impact. The seek "
                           "is limited to the accepted travel band (%.1f mm + %.0f%%) plus braking, so after "
                           "a missed contact the motor pushes into the stop only for the remaining distance. "
                           "Klipper switches the motors off after this error. Check that the toolhead was "
                           "centred, the threshold and the homing speed" % (
                               axis.upper(), expected + bound, expected, self.travel_tolerance * 100.0))
            raise

    def _motion_context_notice(self, axis, metadata):
        """Warn when live limits change the motion a saved threshold was qualified with."""
        speed, accel = self._effective_homing_motion(axis)
        calibrated_speed = metadata.get("effective_homing_speed_mm_s", metadata.get("homing_speed_mm_s"))
        calibrated_accel = metadata.get("effective_homing_accel_mm_s2")
        effects = []
        if type(calibrated_speed) in (int, float) and speed < calibrated_speed:
            effects.append("%s homes at %.6g mm/s, below the %.6g mm/s used for calibration: the softer "
                           "impact may not reach the saved threshold, so the motor can push into the stop "
                           "without triggering." % (axis.upper(), speed, calibrated_speed))
        if type(calibrated_accel) in (int, float) and accel != calibrated_accel:
            effects.append("%s homes with %.6g mm/s² acceleration instead of the %.6g mm/s² used for "
                           "calibration: this changes the start-up ramp, and a higher value can trigger "
                           "early." % (axis.upper(), accel, calibrated_accel))
        if effects:
            self._info(" ".join(effects) + " Restore the toolhead limits or recalibrate this axis")

    def check_home_axes(self, axes):
        """Called by core before an accelerometer homing session can move."""
        if self.session is not None and (not self.in_home or set(axes) != {self.home_axis}):
            raise self._error("a supervised workflow is active; resume calibration with its "
                              "command or use CANCEL")
        calibrating = bool(self.session and self.session.get("mode") == "calibration")
        for axis in axes:
            if self.gentle_homing:
                self._check_gentle_limits(axis, self.printer.command_error)
                if not calibrating:
                    self._check_gentle_model(axis)
            if calibrating or (self._experimental_home(axis) and
                    self.session["experiment"].get("impact_metric") != "mapped_axis"):
                continue
            self._check_filter_model(axis)
            self._check_pending_mapping(axis)
            if self.model is None or axis not in self.model.thresholds:
                continue
            metadata = self.model.metadata[axis]
            if metadata.get("axis_mapping_invalidated"):
                raise self._error("Saved %s axis mapping was invalidated; recalibrate this axis" % axis.upper())
            stale = self.stale_model_axes.get(axis)
            if stale is not None and not self._temporary_manual_threshold(axis):
                if (metadata.get("impact_metric") == "mapped_axis"
                        and stale["key"] in ("sensor", "backend", "sensor_axes_map")):
                    remedy = ("manually center XY and run ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1 (the saved "
                              "axis mapping belongs to the previous sensor configuration, so a manual "
                              "threshold cannot replace it)" % axis.upper())
                else:
                    remedy = ("manually center XY and run ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1, or set "
                              "%s_threshold in the regular [accel_homing] section (a threshold that "
                              "calibration wrote to the SAVE_CONFIG block does not count)"
                              % (axis.upper(), axis))
                raise self._error("Saved %s homing model does not match current %s (saved %s, current %s); %s"
                                  % (axis.upper(), stale["key"], stale["saved"], stale["current"], remedy))
            if metadata.get("impact_metric") == "xyz_magnitude":
                raise self._error("Saved XYZ-magnitude homing model requires automatic axis mapping; "
                                  "recalibrate with ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1 "
                                  "before ordinary homing" % axis.upper())
            # Once per G28: a confirmation touch or re-home of the same home says nothing new.
            context = getattr(self.owner, "ordinary_home", None)
            rehome = isinstance(context, dict) and context.get("verifying")
            if (not rehome and not self.gentle_homing and axis in self.owner.rails_by_axis
                    and not (axis in self.manual_axes or self._temporary_manual_threshold(axis))):
                self._motion_context_notice(axis, metadata)
            if metadata.get("impact_metric") == "mapped_axis":
                self.detection_axis_mapping(axis)
                continue
            if axis in self.manual_axes or self._temporary_manual_threshold(axis):
                continue
            if (metadata.get("impact_metric") != "xyz_magnitude"
                    and metadata.get("polarity_policy") != POLARITY_POLICY
                    and not (getattr(self.owner, "backend", None) is None
                             and metadata.get("native_polarity_policy") == POLARITY_POLICY)):
                raise self._error("Saved selected-axis homing model has legacy/unknown sign-gated "
                                  "qualification; recalibrate with ACCEL_HOMING_CALIBRATE AXIS=%s "
                                  "CENTERED=1 or set an explicit manual threshold" % axis.upper())

    def _temporary_manual_threshold(self, axis):
        return (axis in self.temporary_manual_thresholds
                and self.temporary_manual_thresholds[axis] == self.owner.threshold_g[axis])

    def note_manual_threshold(self, axis, threshold):
        self.temporary_manual_thresholds[axis] = threshold

    @staticmethod
    def _cruise_evidence_peak(metadata):
        """Largest steady-travel peak a saved cruise threshold was calibrated against; None if unusable."""
        evidence = metadata.get("cruise_threshold_calibration")
        if not isinstance(evidence, dict):
            return None
        peaks = [evidence.get("worst_cruise_peak_g")]
        if "verification_cruise_peak_g" in evidence:
            checks = evidence["verification_cruise_peak_g"]
            if not isinstance(checks, list):
                return None
            peaks.extend(checks)
        try:
            if any(type(peak) not in (int, float) or not math.isfinite(peak) for peak in peaks):
                return None
        except OverflowError:
            # The model loader lets an integer too large for a float through; it is no reading.
            return None
        return max(peaks)

    def ordinary_cruise_threshold(self, axis):
        """Cruise threshold of an ordinary home and its source: "config", "model", "margin" or None.

        "margin" is a saved value that is not used (0): its saved evidence does
        not prove the margin over steady travel that calibration requires now.
        """
        if self.gentle_homing:
            return 0.0, None
        if axis in self.owner.cruise_threshold_set:
            return self.owner.cruise_threshold_g[axis], "config"
        model = self.model
        # Only the saved model whose calibrated threshold is in force supplies one.
        if (model is None or axis not in model.thresholds or axis in self.manual_axes
                or self._temporary_manual_threshold(axis) or axis in self.stale_model_axes
                or model.metadata[axis].get("axis_mapping_invalidated")
                or self.owner.threshold_g[axis] != model.thresholds[axis]
                or model.metadata[axis].get("cruise_threshold_g") is None):
            return 0.0, None
        value, peak = model.metadata[axis]["cruise_threshold_g"], self._cruise_evidence_peak(model.metadata[axis])
        # A value saved under an earlier, thinner rule, or without its evidence, is not used.
        if peak is None or not value >= float(cruise_threshold_floor(peak)) - CRUISE_MARGIN_TOLERANCE_G:
            return 0.0, "margin"
        return value, "model"

    def _cruise_margin_reason(self, axis):
        """Why the saved cruise threshold of this axis is not used; only for source "margin"."""
        metadata = self.model.metadata[axis]
        value, peak = metadata["cruise_threshold_g"], self._cruise_evidence_peak(metadata)
        if peak is None:
            return "saved %.12g g has no usable record of the steady travel of its calibration" % value
        return ("saved %.12g g is below the %.6g g now required for the %.6g g steady travel of its "
                "calibration" % (value, float(cruise_threshold_floor(peak)), peak))

    def describe_cruise_threshold(self, axis):
        """Text for one axis of the ACCEL_HOMING_STATUS cruise threshold line."""
        value, source = self.ordinary_cruise_threshold(axis)
        if value:
            return "%.12g g (%s)" % (value, source)
        if source == "config":
            return "off (config)"
        if source != "margin":
            return "off"
        return "off (%s; calibrate %s again)" % (self._cruise_margin_reason(axis), axis.upper())

    def _cruise_margin_notice(self):
        """Start-up advice, never an error: a saved cruise threshold without margin is not used."""
        try:
            warn = getattr(self.printer.lookup_object("configfile", None), "runtime_warning", None)
            for axis in sorted(self.model.thresholds):
                if (self.model.metadata[axis].get("cruise_threshold_g") is None
                        or self.ordinary_cruise_threshold(axis)[1] != "margin"):
                    continue
                msg = ("accel_homing: %s cruise threshold is off: %s. %s homes with its %.12g g threshold "
                       "only. Calibrate %s again to look for a new cruise threshold."
                       % (axis.upper(), self._cruise_margin_reason(axis), axis.upper(),
                          self.owner.threshold_g[axis], axis.upper()))
                if callable(warn):
                    warn(msg)
                else:
                    logging.warning(msg)
        except Exception:
            logging.exception("accel_homing: cruise threshold margin notice failed")

    def _manual_threshold_notice(self):
        """Start-up advice, never an error: a manual threshold above the weakest calibrated impact."""
        try:
            if self.gentle_homing:
                return
            warn = getattr(self.printer.lookup_object("configfile", None), "runtime_warning", None)
            for axis in sorted(self.manual_axes & set(self.model.thresholds) & set(self.owner.rails_by_axis)):
                metadata, threshold = self.model.metadata[axis], self.owner.threshold_g[axis]
                # Gentle and NOTCH=AUTO models record no weakest impact.
                peak, speed = metadata.get("weakest_impact_peak_g"), metadata.get("effective_homing_speed_mm_s")
                if any(type(value) not in (int, float) or not value > 0 for value in (peak, speed)):
                    continue
                context = self._model_context(axis)
                # The recorded peak says nothing about another sensor, stop, metric or filter.
                if (metadata.get("impact_metric") != "mapped_axis" or metadata.get("axis_mapping_invalidated")
                        or any(key not in metadata or metadata[key] != context[key]
                               for key in ("sensor", "backend", "sensor_axes_map", "geometry"))
                        or metadata.get("signal_filter", {"type": "disabled"}) != self._filter_settings(axis)):
                    continue
                # A faster home can hit harder than the calibration did; a slower one only softer.
                if self._effective_homing_motion(axis)[0] > speed or not threshold > peak:
                    continue
                msg = ("accel_homing: %s threshold %.6g g, set by hand, is above the weakest impact (%.6g g) its "
                       "calibration measured at the stop. A contact that weak does not trigger, so the motor can "
                       "push on and lose steps before a stronger reading does. Calibrate %s again instead, and "
                       "follow any margin warning it prints." % (axis.upper(), threshold, peak, axis.upper()))
                if callable(warn):
                    warn(msg)
                else:
                    logging.warning(msg)
        except Exception:
            logging.exception("accel_homing: manual threshold notice failed")

    def cruise_threshold(self, axis):
        """Cruise threshold for the next first-pass home of this axis; 0 when none applies."""
        session = self.session
        if session is not None and session.get("mode") == "calibration":
            # Calibration homes ignore every cruise threshold except its own candidate.
            verification = session.get("cruise_verification")
            return (verification["threshold_g"] if verification is not None and verification["active"]
                    and self.calibration_reference(axis) else 0.0)
        if session is not None and session.get("mode") == "find_size":
            # Its evidence is steady travel from the centre to the homing stop,
            # not full traverses in both directions.
            return 0.0
        return self.ordinary_cruise_threshold(axis)[0]

    @staticmethod
    def _signal_metadata(capture):
        # Freeze small summaries without retaining mutable acquisition objects.
        return json.loads(json.dumps({key: capture[key] for key in SIGNAL_QUALITY_FIELDS
                                      if key in capture}, allow_nan=False))

    def check_home_result(self, record):
        # Single-touch geometry is enforced before any workflow motion. Record
        # qualification therefore happens immediately after stock G28 returns;
        # it does not force stock G28's all-motor fault cleanup for an early hit.
        if self.in_home and record.get("axis", "").lower() != self.home_axis:
            raise self._error("unexpected homing result axis")
        if record.get("result") == "impact" and self._uses_saved_gentle_phase_check(record["axis"]):
            receipt = record.get("gentle_contact_phase") or {}
            if receipt.get("accepted") is not True:
                raise self._error("gentle home could not verify a trigger before commanded braking: %s" %
                                  receipt.get("reason", "missing native seek timing"))
        if self.gentle_homing and not self.in_home and record.get("result") == "impact":
            reason = self._gentle_halt_error(record["axis"], record)
            if reason:
                raise self._error(reason)

    def _invalidate_calibration_axis(self, session):
        if session.get("axis_touched"):
            # Cartesian/CoreXY limits were verified by workflow preflight.
            # Do not certify a rejected trigger, or release the other motors.
            self.owner.toolhead.get_kinematics().limits[AXES[session["axis"]]] = (1.0, -1.0)

    def _mark_implausible_calibration(self, axis, source_record, reason):
        session = self.session
        if (not isinstance(session, dict) or session.get("mode") != "calibration"
                or session.get("state") != "running" or session.get("axis") != axis
                or not session.get("axis_touched") or self.owner.last.get(axis) is not source_record
                or source_record is session.get("home_old_record")
                or session.get("home_generation") != self.owner.operation_generation):
            raise self._error("implausible travel has no current calibration home evidence")
        message = (reason + "; calibration aborted without an automatic return or threshold "
                   "increase; selected-axis home is invalid. Manually recenter XY and "
                   "start a new ACCEL_HOMING_CALIBRATE command with CENTERED=1")
        announce = not session.get("axis_only_cleanup", False)
        session["axis_only_cleanup"] = {"source": source_record, "attempt": session["attempts"],
                                        "generation": session["home_generation"], "reason": reason}
        if announce:
            # Retain this instruction even if later capture/stream cleanup fails.
            self._info(message)
        return message

    def note_calibration_halt(self, record, _positions):
        """Retain the current recorded displacement before stock G28 cleanup."""
        axis = record.get("axis")
        session = self.session
        if (session is not None and session.get("mode") in ("accuracy", "troubleshoot")
                and self.in_home and self.home_axis == axis):
            session["accuracy_halt"] = {
                "source": record, "generation": self.owner.operation_generation,
                "attempt": session["attempts"],
                "trigger": record.get("trigger_travel_mm_signed"),
                "halt": record.get("halt_travel_mm_signed"),
                "positions": tuple((sp.stepper, sp.start_pos, sp.trig_pos, sp.halt_pos)
                                   for sp in _positions)}
            return
        if not self.calibration_reference(axis):
            return
        quality, reason = self._quality(axis, record)
        if quality == "implausible":
            self._mark_implausible_calibration(axis, record, reason)
            return
        if quality != "early":
            return
        session = self.session
        session["early_return_cleanup"] = True
        session["early_halt"] = {
            "source": record, "generation": self.owner.operation_generation,
            "attempt": session["attempts"],
            "halt_travel_mm_signed": record.get("halt_travel_mm_signed")}

    def check_settings_change(self):
        if self.session is not None:
            raise self._error("cancel the active workflow before changing homing settings")
        self._clear_noise_seeds()

    def _require_centered(self, gcmd):
        if str(gcmd.get("CENTERED", "")).strip() != "1":
            raise gcmd.error("Manually center XY first, then run this command with CENTERED=1")

    def _require_unhomed_xy(self):
        homed = self.owner.toolhead.get_kinematics().get_status(
            self.reactor.monotonic()).get("homed_axes", "")
        if any(axis in homed for axis in AXES):
            raise self._error("workflow requires both X and Y unhomed; release XY and "
                              "manually center the toolhead before running with CENTERED=1")

    def calibration_reference(self, axis):
        """Permit amplitude-independent reference acquisition only inside this trial."""
        session = self.session
        return bool(axis in AXES and isinstance(session, dict)
                    and session.get("mode") == "calibration" and session.get("state") == "running"
                    and session.get("axis") == axis and self.in_home is True and self.home_axis == axis)

    def simple_detection(self, axis):
        if self._experimental_home(axis):
            return True
        if (self.calibration_reference(axis)
                and self.session.get("algorithm") == SIMPLE_CALIBRATION):
            return True
        model = self.model
        return bool(model is not None and axis in model.thresholds
                    and model.metadata[axis].get("impact_metric") == "mapped_axis")

    def detection_axis_mapping(self, axis):
        """Return the qualified channel in the configured sensor stream frame."""
        session = self.session
        if ((self._experimental_home(axis)
             and session["experiment"].get("impact_metric") != "mapped_axis")
                or (session and session.get("beta"))):
            return None
        if session and session.get("axis") == axis and session.get("mode") == "calibration":
            if not self.calibration_reference(axis):
                raise self._error("automatic mapping is available only to the current calibration home")
            mapping = session.get("axis_mapping")
            context = session.get("axis_mapping_context")
            if mapping is None:
                raise self._error("automatic axis mapping must qualify before calibration homing")
        elif self.model is not None and axis in self.model.thresholds:
            self._check_pending_mapping(axis)
            metadata = self.model.metadata[axis]
            if metadata.get("axis_mapping_invalidated"):
                raise self._error("Saved %s axis mapping was invalidated; recalibrate this axis" % axis.upper())
            if metadata.get("impact_metric") != "mapped_axis":
                return None
            mapping, context = metadata.get("axis_mapping"), metadata.get("axis_mapping_context")
        else:
            self._check_pending_mapping(axis)
            return None
        try:
            mapping = self._validate_current_axis_mapping(mapping, axis)
        except (TypeError, ValueError) as exc:
            raise self._error("invalid saved axis mapping: %s; recalibrate %s" % (exc, axis.upper()))
        if context != self.owner.noise_sensor_context():
            raise self._error("axis mapping sensor context changed; manually center XY and run "
                              "ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1 (a manual threshold does not "
                              "replace a saved axis mapping)" % axis.upper())
        return mapping

    def _validate_current_axis_mapping(self, mapping, axis):
        mapping = validate_axis_mapping(mapping, axis)
        if mapping["method"] == CONFIGURED_MAPPING_METHOD:
            configured = getattr(self.owner, "configured_axis_mapping", None)
            current = configured(axis) if callable(configured) else None
            if current is None or validate_axis_mapping(current, axis) != mapping:
                raise ValueError("configured sensor axis map changed or was removed; recalibrate %s" % axis.upper())
        return mapping

    def _staged_or_saved_metadata(self, axis):
        if axis in self.pending_model_metadata:
            return self.pending_model_metadata[axis]
        if self.model is not None and axis in self.model.thresholds:
            return self.model.metadata[axis]
        return None

    def _check_pending_mapping(self, axis):
        pending = self.pending_model_metadata.get(axis)
        if pending is None:
            return
        if pending.get("axis_mapping_invalidated"):
            raise self._error("%s axis mapping was invalidated by another calibration; recalibrate this axis" % axis.upper())
        loaded = (self.model.metadata.get(axis, {}) if self.model is not None else {})
        if pending.get("axis_mapping") != loaded.get("axis_mapping"):
            raise self._error("%s automatic axis mapping is staged; run SAVE_CONFIG and restart before ordinary homing"
                              % axis.upper())

    @staticmethod
    def _calibration_metric(session):
        return "xyz_magnitude" if session.get("beta") else "mapped_axis"

    def _experimental_home(self, axis):
        session = self.session
        return bool(session and session.get("experiment") and self.in_home
                    and self.home_axis == axis and session.get("axis") == axis)

    def _experimental_gc_preflight(self):
        # The reactor's explicit idle collection is independent of
        # gc.isenabled(). Accept only the known ways to suspend it: the
        # boolean gate of Kalico and older Klipper, or the idle notifier
        # current Klipper collects from.
        interface = _stop_module().gc_interface(self.reactor)
        if interface is None or (interface == "check_gc" and (
                not callable(getattr(self.reactor, "_check_timers", None))
                or not callable(getattr(self.reactor, "get_gc_stats", None)))):
            raise self._error("GC_GUARD=1 requires a reactor whose idle collection can be suspended"
                              " (a _check_gc boolean or an idle notifier); no motion requested."
                              " GC_GUARD=0 runs without suppression")
        return interface

    @contextlib.contextmanager
    def _experimental_gc_scope(self, session):
        experiment = session.get("experiment")
        if not experiment or not experiment["gc_guard_requested"]:
            yield
            return
        interface = self._experimental_gc_preflight()
        # Collect before native homing, while stationary; never collect during
        # a failed home or on scope exit when motion state may be uncertain.
        self.owner.toolhead.wait_moves()
        self._check_running(session)
        queued, estimated, empty = self.owner.toolhead.check_busy(self.reactor.monotonic())
        if not empty or queued > estimated + .1:
            raise self._error("GC preparation requires a stationary toolhead")
        reactor = self.reactor
        enabled, check_gc = gc.isenabled(), getattr(reactor, "_check_gc", None)
        notifier = getattr(reactor, "_idle_callback", None)
        hold = _stop_module().GcHold(reactor)
        recorder = session.get("troubleshoot_recorder")
        evidence = {"requested": True, "scope": "native selected-axis home and wait_moves",
                    "reactor_gc_interface": interface,
                    "python_enabled_before": enabled, "reactor_check_gc_before": check_gc,
                    "stationary_collection": False, "restored": False,
                    "guarantee": "Python automatic and known reactor GC only; other explicit collection is not intercepted"}
        if recorder is not None and recorder.current_home is not None:
            recorder.current_home["gc_guard"] = evidence
        try:
            gc.collect()
            evidence["stationary_collection"] = True
            self._check_running(session)
            hold.hold()
            evidence.update(python_enabled_during=gc.isenabled(),
                            reactor_check_gc_during=getattr(reactor, "_check_gc", None))
            yield
        finally:
            hold.release()
            evidence.update(python_enabled_after=gc.isenabled(),
                            reactor_check_gc_after=getattr(reactor, "_check_gc", None),
                            restored=(gc.isenabled() == enabled
                                      and getattr(reactor, "_check_gc", None) == check_gc
                                      and getattr(reactor, "_idle_callback", None) == notifier))

    def _calibration_grid(self, gcmd, session=None):
        defaults = session or {"start_threshold_g": self.start_threshold,
                               "threshold_step_g": self.threshold_step}
        grid = {}
        for parameter, key, minimum, maximum in (
                ("START_THRESHOLD", "start_threshold_g", 0.5, None),
                ("STEP", "threshold_step_g", 0.1, 3.0)):
            value = gcmd.get_float(parameter, defaults[key], minval=minimum, maxval=maximum)
            if not math.isfinite(value):
                raise gcmd.error("%s must be finite" % parameter)
            if session is not None and value != session[key]:
                raise gcmd.error("%s cannot change while resuming calibration" % parameter)
            grid[key] = value
        self._validate_calibration_threshold(grid["start_threshold_g"], "START_THRESHOLD", gcmd.error)
        grid["explicit_calibration_grid"] = any(gcmd.get(key, None) is not None
                                                for key in ("START_THRESHOLD", "STEP"))
        grid["explicit_start_threshold"] = gcmd.get("START_THRESHOLD", None) is not None
        return grid

    def _begin(self, gcmd, mode, axis=None, axes=None, calibration_grid=None, save_config_default=1,
               previous_accuracy=None):
        if self.session is not None and self.session is not previous_accuracy:
            raise gcmd.error("A workflow is already active; use ACCEL_HOMING_CANCEL first")
        if previous_accuracy is not None:
            self._check_accuracy_recovery(previous_accuracy)
        if mode == "calibration" and calibration_grid is None:
            calibration_grid = self._calibration_grid(gcmd)
        axes = axes if axes is not None else [axis] if axis else ["x", "y"]
        self._preflight(axes, continuation=previous_accuracy is not None)
        if mode != "calibration":
            for selected_axis in axes:
                if self.gentle_homing:
                    self._check_gentle_model(selected_axis)
                self._check_filter_model(selected_axis)
        if mode == "calibration" and self._geometry(axis)[1] <= CALIBRATION_MIN_TRAVEL_MM:
            raise gcmd.error("center-to-endstop travel must exceed 20 mm for impact discovery")
        self._require_unhomed_xy()
        if mode in ("charts", "accuracy") and self.chart_preflight_check is not None:
            self.chart_preflight_check()
        if previous_accuracy is not None:
            self._check_accuracy_recovery(previous_accuracy)
        self.session = {"mode": mode, "axis": axis, "state": "starting",
                        "run_id": uuid.uuid4().hex, "successes": 0, "attempts": 0,
                        "candidate_qualified": False, "candidate_attempt": None,
                        "validation_records": [], "repeatability_spread_mm": None,
                        "records": [], "paths": [], "candidate": self.start_threshold,
                        "saved_thresholds": dict(self.owner.threshold_g),
                        "saved_back_off": dict(self.owner.back_off_dist),
                        "chart_preflight_check": (self.chart_preflight_check
                                                   if mode in ("charts", "accuracy") else None),
                        "save_config": (mode == "calibration" and bool(gcmd.get_int(
                            "SAVE_CONFIG", save_config_default, minval=0, maxval=1)))}
        if mode == "calibration":
            self.session.update(calibration_grid, candidate=calibration_grid["start_threshold_g"],
                                algorithm=SIMPLE_CALIBRATION, restarts=0,
                                early_contact_streak=[], spread_rejections=0,
                                quiet_range_enforced=False,
                                calibration_settle_time_s=self.calibration_settle_time,
                                recovery={"count": 0, "last_return_mm_signed": None})
            self._clear_noise_seeds()

    def _announce_calibration(self, session):
        if self.gentle_homing:
            center, expected = self._geometry(session["axis"])
            self._info("Gentle %s: mapped threshold %.6g g, midpoint %.3f mm, expected travel "
                       "%.3f +/- %.1f mm. A rejected contact ends this run. Commanded travel "
                       "after trigger must be <= %.2f mm." % (
                           session["axis"].upper(), session["candidate"], center, expected,
                           GENTLE_CENTER_TOLERANCE_MM, GENTLE_MAX_POST_TRIGGER_MM))
            return
        self._info("%s signal filter: %s; stationary noise seed remains a raw mapped-axis starting heuristic, "
                   "not a bound on filtered transients" %
                   (session["axis"].upper(), json.dumps(self._filter_settings(session["axis"]), sort_keys=True)))
        self._info("%s calibration starts at %.6g g with %.6g g steps; mapped-axis absolute acceleration; "
                   "impact after >20 mm then ten centered endstop checks with spread <= 2 mm; "
                   "no quietness or acceleration-derived motion proof; returns settle for %.3f s; "
                   "early triggers reverse their recorded signed start-to-halt travel; "
                   "no total homing-attempt limit" % (
                       session["axis"].upper(), session["candidate"], session["threshold_step_g"],
                        session["calibration_settle_time_s"]))

    def _wait_center(self, reason):
        self._restore()
        self._disable_xy()
        session = self.session
        session["state"] = "waiting"
        session["expires"] = self.reactor.monotonic() + self.confirm_timeout
        session["snapshot"] = self._snapshot()
        self.reactor.update_timer(self.timer, session["expires"])
        centers = {session["axis"]: self._geometry(session["axis"])[0]}
        instruction = "Move XY manually to the center of their travel, then repeat the command. "
        instruction += "Expected centers: " + ", ".join("%s=%.2f mm" % (a.upper(), v)
                                                       for a, v in centers.items())
        command = "ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1" % session["axis"].upper()
        self._info("%s. %s Command: %s (expires in %.0f s)" % (
            reason, instruction, command, self.confirm_timeout))

    def _threshold_limit(self):
        scale = getattr(self.owner, "full_scale_g", None)
        if scale is None and getattr(self.owner, "helper", None) is not None:
            scale = self.owner._full_scale_g(self.owner.scale)
        if scale is None:
            return None
        if not math.isfinite(scale) or scale <= 0.0:
            raise self._error("known accelerometer range must be finite and positive")
        # Match the core threshold validator's existing conservative headroom
        # policy. This is separate from actual clipped/saturated-sample checks.
        return 0.8 * scale

    def _validate_calibration_threshold(self, value, name, error=None):
        error = error or self._error
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0.5:
            raise error("%s must be finite and at least 0.5 g" % name)
        limit = self._threshold_limit()
        if limit is not None and value > limit:
            raise error("%s exceeds the calibration sensor-range headroom ceiling %.6g g "
                        "(80%% of the known accelerometer range)" % (name, limit))

    def _clear_noise_seeds(self):
        self.noise_recommendation = self.noise_seed_context = None
        self.noise_seeds = {}

    def _noise_context(self):
        return {"sensor": self.owner.noise_sensor_context(),
                "signal_filter": {axis: self._filter_settings(axis) for axis in AXES},
                "calibration_start_threshold": self.start_threshold,
                "calibration_step": self.threshold_step,
                "calibration_settle_time_s": self.calibration_settle_time,
                "axes": {axis: self._model_context(axis)
                         for axis in AXES if axis in self.owner.rails_by_axis}}

    def _consume_noise_seed(self, axis):
        if self.noise_seed_context is None:
            return None
        if self._noise_context() != self.noise_seed_context:
            self._clear_noise_seeds()
            self._info("Stationary noise context changed; using the configured calibration start")
            return None
        seed = self.noise_seeds.pop(axis, None)
        if seed is not None:
            self._info("%s calibration starts at %.6g g from stationary noise run %s. "
                       "This is an initial candidate; current-window sample checks and ten-home "
                       "qualification remain required" % (
                           axis.upper(), seed, self.noise_recommendation["run_id"]))
        return seed

    def _noise_snapshot(self):
        manager = self.printer.lookup_object("stepper_enable", None)
        kin = self.owner.toolhead.get_kinematics()
        if manager is None or not callable(getattr(kin, "get_steppers", None)):
            raise self._error("cannot establish stationary motor enable state")
        motors = []
        for stepper in kin.get_steppers():
            name = stepper.get_name()
            line = manager.lookup_enable(name)
            if not callable(getattr(line, "is_motor_enabled", None)):
                raise self._error("cannot read motor enable state for %s" % name)
            motors.append((name, bool(line.is_motor_enabled())))
        return (tuple(self.owner.toolhead.get_position()),
                self._status("toolhead").get("homed_axes", ""),
                tuple(sorted(self.owner.threshold_g.items())),
                tuple(sorted(self.owner.impact_sign.items())),
                self.owner.homing_accel, tuple(sorted(self.owner.back_off_dist.items())), tuple(sorted(motors)))

    def _preflight_noise(self, session=None):
        if self.session is not None and self.session is not session:
            raise self._error("a workflow is already active; use ACCEL_HOMING_CANCEL first")
        if session is not None:
            self._check_running(session)
        if hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown():
            raise self._error("printer is shut down")
        continuation = session is not None and bool(session.get("accuracy_recovery") or session.get("axis_mapping") or session.get("auto_notch"))
        if self._printing() or (not continuation
                               and self._status("idle_timeout").get("state") == "Printing"):
            raise self._error("noise measurement requires an idle printer, not printing or paused")
        if self.owner.toolhead is None:
            raise self._error("printer is not connected")
        if self.owner.homing_active or self.owner.attempt is not None:
            raise self._error("another homing operation is active")
        self._noise_idle_queue()

    def _noise_idle_queue(self):
        toolhead = self.owner.toolhead
        if not callable(getattr(toolhead, "check_busy", None)):
            raise self._error("cannot establish that the stationary motion queue is empty")
        queued, estimated, empty = toolhead.check_busy(self.reactor.monotonic())
        if (not all(math.isfinite(value) for value in (queued, estimated))
                or not empty or queued > estimated + 0.000001):
            raise self._error("queued motion is active during stationary noise measurement")

    def _check_noise_running(self, session):
        self._check_running(session)
        if self.owner.operation_generation != session["noise_generation"]:
            raise self._error("stationary noise was interrupted")
        if (session.get("sensor_token") is None
                or self.owner.noise_session is not session["sensor_token"]):
            raise self._error("stationary sensor session was cancelled or disconnected")
        self._noise_idle_queue()
        if (self._noise_snapshot() != session["snapshot"]
                or self._noise_context() != session["context"]):
            raise self._error("printer or sensor context changed during stationary noise measurement")

    def _check_stopped_noise_context(self, session):
        self._noise_idle_queue()
        if (self.owner.operation_generation != session["noise_generation"]
                or self._noise_snapshot() != session["snapshot"]
                or self._noise_context() != session["context"]):
            raise self._error("stationary context was interrupted or changed during PNG export")

    def _mapped_noise_capture(self, capture, mapping, check_running=None):
        try:
            return _axes_module.mapped_axis_capture(capture, mapping, check_running)
        except _axes_module.MappedCaptureError as exc:
            raise self._error("invalid mapped noise capture: %s" % exc) from exc

    def _noise_record(self, session, iteration, capture):
        samples = capture.get("samples", ())
        context = session["context"]["sensor"]
        cutoff = capture.get("cutoff_time_s")
        mapped = capture.get("sample_layout") == "mapped_axis_v1"
        axes = session["axis"] if mapped else "xyz"
        if (capture.get("dropped", 0) or capture.get("fault") or capture.get("error")
                or capture.pop("_noise_context", None) != context
                or not isinstance(cutoff, (int, float)) or not math.isfinite(cutoff)
                or len(samples) < 50):
            raise self._error("stationary noise capture is incomplete or lacks current sensor provenance")
        previous = None
        for sample in samples:
            if (not isinstance(sample, (tuple, list)) or len(sample) != len(axes) + 1
                    or not all(isinstance(value, (int, float)) and not isinstance(value, bool)
                               and math.isfinite(value) for value in sample)
                    or sample[0] <= cutoff or (previous is not None and sample[0] <= previous)):
                raise self._error("invalid or stale stationary noise samples")
            previous = sample[0]
        if (samples[-1][0] - samples[0][0] + 0.000000001 < NOISE_DURATION
                or (session["iterations"] and
                    samples[0][0] <= session["iterations"][-1]["record"]["last_sample_time_s"])):
            raise self._error("stationary noise windows must be disjoint and span one second each")
        baseline = {axis: math.fsum(row[index + 1] for row in samples) / len(samples)
                    for index, axis in enumerate(axes)}
        peaks, rms, spread = {}, {}, {}
        for index, axis in enumerate(axes, 1):
            values = [row[index] for row in samples]
            deltas = [value - baseline[axis] for value in values]
            peaks[axis] = max(abs(value) for value in deltas)
            rms[axis] = math.sqrt(math.fsum(value * value for value in deltas) / len(deltas))
            spread[axis] = max(values) - min(values)
        if mapped:
            capture["baseline_g"] = baseline[axes]
            capture["sensor_context"] = context
            measurement = {"sample_layout": "mapped_axis_v1", "axis": axes,
                           "axis_mapping": dict(capture["axis_mapping"]), "impact_metric": "mapped_axis",
                           "noise_axis_peak_g": peaks[axes], "noise_metric": "raw_mapped_axis_starting_heuristic",
                           "axis_context": "signed mapped machine axis"}
        else:
            capture["baseline_g"] = tuple(baseline[axis] for axis in "xyz")
            magnitude_peak = max(math.sqrt(math.fsum((row[index] - baseline[axis]) ** 2
                                     for index, axis in enumerate("xyz", 1))) for row in samples)
            measurement = {"noise_magnitude_peak_g": magnitude_peak,
                           "noise_metric": "raw_xyz_magnitude_starting_heuristic",
                           "axis_context": "configured sensor-stream XYZ; learned machine-axis mapping is separate"}
        return {"run_id": session["run_id"], "noise_iteration": iteration, **measurement,
                "signal_filter": {axis: self._filter_settings(axis) for axis in (axes if mapped else AXES)},
                **self._signal_metadata(capture),
                "duration_s": samples[-1][0] - samples[0][0], "sample_count": len(samples),
                "first_sample_time_s": samples[0][0], "last_sample_time_s": samples[-1][0],
                "baseline_g": baseline, "noise_peak_g": peaks,
                "noise_peak_to_peak_g": spread, "noise_rms_g": rms,
                "sensor": context["sensor"], "backend": context["backend"],
                "full_scale_g": context["full_scale_g"],
                "sensor_context": context,
                "acquisition_attempts": capture.get("acquisition_attempts", 1),
                "acquisition_faults": list(capture.get("acquisition_faults", ()))}

    def _noise_candidate(self, peak):
        required = max(self.start_threshold, peak * 1.2, peak + 0.1)
        # Keep the existing start+n*step candidate grid; never round a measured
        # peak downward or clamp an unsafe candidate back under the ceiling.
        steps = math.ceil((required - self.start_threshold) / self.threshold_step)
        return self.start_threshold + steps * self.threshold_step

    def _noise_recommend(self, session):
        mapped = session["iterations"][0]["record"].get("sample_layout") == "mapped_axis_v1"
        peaks = {axis: max(item["record"]["noise_peak_g"][axis]
                           for item in session["iterations"]) for axis in (session["axis"] if mapped else "xyz")}
        full_scale = session["context"]["sensor"]["full_scale_g"]
        limit = 0.8 * full_scale if full_scale else None
        starts = {axis: self._noise_candidate(peaks[axis]) for axis in (session["axis"] if mapped else AXES)}
        unavailable = [axis for axis, value in starts.items()
                       if limit is None or not math.isfinite(value) or value > limit or value <= peaks[axis]]
        for axis in unavailable:
            starts[axis] = None
        measurement = ({"noise_metric": "raw_mapped_axis_starting_heuristic", "impact_metric": "mapped_axis",
                        "calibration_axis": session["axis"], "axis_mapping": dict(session["axis_mapping"])}
                       if mapped else {})
        return {"source": "stationary_noise", "method": "initial_candidate_heuristic", **measurement,
                "noise_peak_g": peaks, "start_threshold_g": starts,
                "margin_factor": 1.2, "margin_g": 0.1,
                "candidate_step_g": self.threshold_step,
                "configured_start_g": self.start_threshold,
                "threshold_limit_g": limit, "unavailable_axes": unavailable, "clamped": False}

    def _noise_result(self, session, ending, export=True):
        complete = ending.get("result") == "complete" and len(session["iterations"]) == NOISE_ITERATIONS
        recommendation = session.get("recommendation") if complete else None
        result = {"mode": "noise", "run_id": session["run_id"],
                  "iterations_requested": NOISE_ITERATIONS,
                  "iterations": list(session["iterations"]),
                  "acquisition_faults": list(session["noise_acquisition_faults"]),
                  "recommendation": recommendation, **ending}
        if session.get("calibration_preflight"):
            result.update(purpose="calibration_preflight", calibration_axis=session["axis"])
        timing_fault = getattr(self.owner, "sample_timing_fault", None)
        if (not complete and timing_fault is not None
                and timing_fault is not session.get("timing_fault_before")):
            result["timing_fault"] = dict(timing_fault)
        if not complete or not export:
            return result
        try:
            result["summary_paths"] = write_noise(
                self.charts_directory, session["run_id"], session["iterations"],
                recommendation, result["result"], result.get("reason"), **self._chart_options(session))
        except Exception as exc:
            logging.exception("accel_homing: unable to export stationary noise summary")
            result.update(chart_error=str(exc), recommendation=None)
            if result["result"] == "complete":
                result.update(result="aborted", reason="noise summary export failed: %s" % exc)
        return result

    def _begin_noise(self, session=None):
        context = self._noise_context()
        if session is None:
            session = {"run_id": uuid.uuid4().hex}
        else:
            self._check_running(session)
        session.update(mode="noise", state="running", iterations=[], context=context,
                       snapshot=self._noise_snapshot(), noise_generation=self.owner.operation_generation,
                       timing_fault_before=getattr(self.owner, "sample_timing_fault", None),
                       iteration=0, recommendation=None, sensor_started=False, sensor_stopped=True,
                       noise_acquisition_faults=[])
        self.session = session
        return session

    def _measure_noise(self, session):
        self._check_running(session)
        self._check_stopped_noise_context(session)
        mapping = None
        if session.get("calibration_preflight") and self.gentle_homing:
            mapping = self._validate_current_axis_mapping(session["axis_mapping"], session["axis"])
        session["sensor_stopped"] = False
        session["sensor_started"] = True
        options = {"axis_mapping": mapping} if mapping is not None else {}
        if self.owner.start_noise_measurement(**options) != session["context"]["sensor"]:
            raise self._error("sensor context changed before stationary noise measurement")
        session["sensor_token"] = self.owner.noise_session
        self._info("Recording three stationary one-second windows with the current motor/fan state. "
                   "Keep the toolhead still; no homing or motor-state changes are requested")

        def acquisition_fault(diagnostic):
            self._check_noise_running(session)
            diagnostic["noise_iteration"] = session["iteration"]
            session["noise_acquisition_faults"].append(diagnostic)
            if diagnostic["will_retry"]:
                self._info("Stationary noise window %d/3 discarded (%s); acquiring a fresh complete "
                           "window: retry %d/%d for this window, %d/%d for this session" % (
                               session["iteration"], diagnostic["reason"],
                               diagnostic["window_retries"], diagnostic["window_retry_limit"],
                               diagnostic["session_retries"], diagnostic["session_retry_limit"]))
            else:
                self._info("Stationary noise window %d/3 could not be reacquired: %s" % (
                    session["iteration"], diagnostic["message"]))
            self._info("Stationary noise acquisition diagnostic " +
                       json.dumps(diagnostic, sort_keys=True, allow_nan=False))

        for iteration in range(1, NOISE_ITERATIONS + 1):
            session["iteration"] = iteration
            capture = self.owner.collect_noise_window(lambda: self._check_noise_running(session),
                                                      NOISE_DURATION, recover_transient=True,
                                                      on_acquisition_fault=acquisition_fault)
            if mapping is not None:
                capture = self._mapped_noise_capture(capture, mapping, lambda: self._check_noise_running(session))
            try:
                self._check_noise_running(session)
                record = self._noise_record(session, iteration, capture)
            finally:
                if session.get("auto_notch"):
                    session["auto_notch_controller"].retain_debug_capture(session, "stationary", iteration, capture)
            if mapping is not None and session.get("auto_notch"):
                # Replay the mapped stationary data after the moving controls select a profile.
                session.setdefault("_gentle_stationary_windows", []).append(
                    (capture["samples"], capture["baseline_g"]))
            elif mapping is None and session.get("axis_mapping") is not None:
                axis_mapping = session["axis_mapping"]
                record.update(impact_metric="mapped_axis", axis_mapping=dict(axis_mapping),
                              noise_axis_peak_g=record["noise_peak_g"]["xyz"[axis_mapping["source_axis"]]])
            try:
                paths = write_noise_capture(self.charts_directory, session["run_id"],
                                            iteration, capture, record, **self._chart_options(session))
            finally:
                del capture
            session["iterations"].append({"record": record, "capture_paths": paths})
            self._check_noise_running(session)
            if mapping is not None:
                self._info("Stationary noise window %d/3 complete: mapped %s peak %.6g g "
                           "after subtracting this window's mean" % (
                               iteration, session["axis"].upper(), record["noise_axis_peak_g"]))
            else:
                self._info("Stationary noise window %d/3 complete: X %.6g g, Y %.6g g, Z %.6g g; "
                           "XYZ magnitude %.6g g after subtracting this window's mean" % (
                               iteration, *(record["noise_peak_g"][axis] for axis in "xyz"),
                               record["noise_magnitude_peak_g"]))
        session["recommendation"] = self._noise_recommend(session)
        self._check_noise_running(session)

    def _gentle_collect_motion_noise(self, session):
        """Acquire bounded free strokes before any gentle calibration contact."""
        if not getattr(self, "gentle_homing", False):
            return
        if self._filter_settings(session["axis"]) != {"type": "disabled"}:
            raise self._error("gentle calibration requires unfiltered moving-noise evidence; "
                              "use NOTCH=AUTO or disable the fixed notch before calibration")
        if session.get("auto_notch"):
            # AUTO owns its existing three captures. Never duplicate motion or
            # silently replace a partial AUTO acquisition with another set.
            return
        session.update(beta_generation=self.owner.operation_generation,
                       beta_motion_iterations=[])
        plan = self._beta_motion_plan(session)
        session["beta_motion_plan"] = {key: value for key, value in plan.items()
                                       if key not in ("extractor", "current_helper")}
        self._beta_motion_noise(session, plan)
        session["beta_phase"] = "gentle_motion_complete"
        self._require_unhomed_xy()

    def _gentle_motion_seed_peak(self, session):
        """Measure the mapped component, not XYZ magnitude or a braking tail."""
        mapping = self._validate_current_axis_mapping(session["axis_mapping"], session["axis"])
        settings = self._filter_settings(session["axis"])
        if settings != {"type": "disabled"}:
            raise self._error("gentle calibration cannot qualify a fixed-notch startup response; "
                              "use NOTCH=AUTO or disable the fixed notch")
        items = session.get("beta_motion_iterations", ())
        plan = session.get("beta_motion_plan")
        evidence = {"complete": False, "run_id": session["run_id"],
                    "source": "independent_mapped_forward_motion_noise",
                    "impact_metric": "mapped_axis", "axis_mapping": copy.deepcopy(mapping),
                    "signal_filter": copy.deepcopy(settings),
                    "sensor_context": copy.deepcopy(session.get("axis_mapping_context")),
                    "kinematic_context": copy.deepcopy(self._model_context(session["axis"])),
                    "seed_phases": ["startup", "acceleration", "cruise"],
                    "excluded_seed_phases": ["braking", "return"], "iterations": []}
        session["gentle_motion_noise"] = evidence
        if (len(items) != NOISE_ITERATIONS or not isinstance(plan, dict)
                or evidence["sensor_context"] != self.owner.noise_sensor_context()):
            raise self._error("gentle calibration requires three complete current moving-noise captures")
        finite = lambda value: type(value) in (int, float) and math.isfinite(value)
        info = self.owner.rails_by_axis[session["axis"]].get_homing_info()
        velocity, accel = self.owner.toolhead.get_max_velocity()
        expected_accel = min(accel, self.owner.homing_accel) if self.owner.homing_accel else accel
        if getattr(info, "accel", None) is not None:
            expected_accel = info.accel
        if (plan.get("axis") != session["axis"]
                or plan.get("effective_speed_mm_s") != min(info.speed, velocity)
                or plan.get("effective_accel_mm_s2") != expected_accel):
            raise self._error("gentle moving-noise plan no longer matches effective homing kinematics")
        previous_end = None
        for iteration, item in enumerate(items, 1):
            self._check_running(session)
            record, capture = item.get("record", {}), item.get("capture", {})
            rows, baseline = capture.get("samples", ()), capture.get("baseline_g", ())
            rate = capture.get("sample_rate_hz")
            segments = record.get("segments", ())
            if (capture.get("raw_samples_validated") is not True
                    or any(capture.get(key) for key in ("fault", "dropped", "raw_rows_omitted",
                        "invalid_rows", "truncation", "unavailable", "retention_error",
                        "amplitude_limited", "excess_amplitude_unknown", "clipped_axis_values",
                        "range_limit_axis_values", "saturation_axis_values"))
                    or record.get("run_id") != session["run_id"]
                    or record.get("iteration") != iteration
                    or record.get("phase_time_source") != "actual_commanded_trapq"
                    or capture.get("sensor_context") != evidence["sensor_context"]
                    or capture.get("sample_layout") != "mapped_axis_v1"
                    or capture.get("axis_mapping") != mapping or not finite(baseline)
                    or not finite(rate) or rate <= 0 or len(rows) < 2
                    or not segments):
                raise self._error("gentle moving-noise capture %d is incomplete or invalid" % iteration)
            for key in ("axis", "effective_speed_mm_s", "effective_accel_mm_s2"):
                if record.get(key) != plan.get(key):
                    raise self._error("gentle moving-noise capture does not match target homing kinematics")
            phase_names = set()
            previous_segment_end = None
            for segment in segments:
                left, right = segment.get("start_time_s"), segment.get("end_time_s")
                phase = segment.get("phase")
                if (phase not in ("startup", "acceleration", "cruise", "braking")
                        or segment.get("axis") != session["axis"]
                        or not finite(left) or not finite(right) or right <= left
                        or previous_segment_end is not None
                        and not math.isclose(left, previous_segment_end, abs_tol=1e-6)):
                    raise self._error("gentle moving-noise actual motion phases are invalid")
                phase_names.add(phase)
                previous_segment_end = right
            if not {"acceleration", "cruise", "braking"}.issubset(phase_names):
                raise self._error("gentle moving-noise capture lacks actual acceleration/cruise/braking")
            phase_peaks = dict.fromkeys(evidence["seed_phases"], 0.0)
            phase_counts = dict.fromkeys(evidence["seed_phases"], 0)
            last_time = None
            for index, row in enumerate(rows):
                if index % 2048 == 0:
                    self._check_running(session)
                if len(row) != 2 or not all(finite(value) for value in row):
                    raise self._error("gentle moving-noise capture contains invalid samples")
                when = row[0]
                if last_time is not None and not 0 < when - last_time <= 5.0 / rate + .000003:
                    raise self._error("gentle moving-noise capture contains a sample gap")
                last_time = when
                for segment in segments:
                    phase = segment["phase"]
                    if phase in phase_peaks and segment["start_time_s"] <= when < segment["end_time_s"]:
                        level = abs(row[1] - baseline)
                        phase_peaks[phase] = max(phase_peaks[phase], level)
                        phase_counts[phase] += 1
            if (rows[0][0] > segments[0]["start_time_s"] + 2.0 / rate
                    or rows[-1][0] < segments[-1]["end_time_s"] - 1.0 / rate
                    or any(phase_counts[phase] < 2 for phase in phase_names if phase in phase_counts)
                    or previous_end is not None and rows[0][0] <= previous_end):
                raise self._error("gentle moving-noise capture is incomplete or not independent")
            previous_end = rows[-1][0]
            evidence["iterations"].append({"iteration": iteration,
                "sample_count": len(rows), "first_sample_time_s": rows[0][0],
                "last_sample_time_s": rows[-1][0], "sample_rate_hz": rate,
                "phase_peak_g": phase_peaks, "phase_sample_count": phase_counts,
                "mapped_peak_g": max(phase_peaks.values()), "segments": copy.deepcopy(segments)})
        evidence.update(motion_peak_g=max(item["mapped_peak_g"] for item in evidence["iterations"]),
                        effective_speed_mm_s=plan["effective_speed_mm_s"],
                        effective_accel_mm_s2=plan["effective_accel_mm_s2"])
        return evidence["motion_peak_g"]

    def _gentle_validate_motion_seed(self, session):
        """Resuming must not bypass the measured startup bound or its context."""
        if not getattr(self, "gentle_homing", False):
            return
        evidence = session.get("gentle_motion_noise") or {}
        if (evidence.get("complete") is not True or evidence.get("run_id") != session["run_id"]
                or evidence.get("axis_mapping") != session.get("axis_mapping")
                or evidence.get("sensor_context") != self.owner.noise_sensor_context()
                or evidence.get("signal_filter") != self._filter_settings(session["axis"])
                or evidence.get("kinematic_context") != self._model_context(session["axis"])):
            raise self._error("gentle calibration moving-noise evidence is missing or changed; restart calibration")
        required = evidence.get("required_threshold_g")
        if (type(required) not in (int, float) or not math.isfinite(required)
                or any(type(session.get(key)) not in (int, float)
                       or not math.isfinite(session[key]) or session[key] < required
                       for key in ("start_threshold_g", "candidate"))):
            raise self._error("gentle calibration threshold is below its measured moving-noise requirement")

    def _gentle_freeze_candidate(self, session, result):
        """Bind the held-out moving control and three stationary windows to the live detector."""
        if __package__:
            from .accel_homing_backends import load_companion_module
        else:
            from accel_homing_backends import load_companion_module
        filters = load_companion_module("accel_homing_filter")
        settings, threshold = result["profile"], result["threshold_g"]
        evidence = session["gentle_motion_noise"]
        selected = result["evidence"]["frozen_candidate"]
        holdout = result["evidence"]["holdout"]
        metrics = selected["training_metrics"] + holdout["metrics"]
        captures = result["evidence"]["captures"]
        windows = session.pop("_gentle_stationary_windows", [])
        if (holdout.get("accepted") is not True or len(metrics) != NOISE_ITERATIONS
                or len(captures) != NOISE_ITERATIONS or len(windows) != NOISE_ITERATIONS
                or settings != self._filter_settings(session["axis"])
                or result["axis_mapping"] != evidence["axis_mapping"]
                or result["axis_mapping_context"] != evidence["sensor_context"]
                or selected["profile"] != settings or selected["threshold_g"] != threshold):
            raise self._error("gentle candidate lacks matching independent motion and stationary evidence")
        stationary_peaks, moving_peaks = [], []
        for i, (metric, capture, window, raw) in enumerate(zip(
                metrics, captures, windows, evidence["iterations"]), 1):
            self._check_running(session)
            identity = "%s:%s:motion:%d" % (session["run_id"], session["axis"], i)
            if (metric["capture_id"] != identity or capture["capture_id"] != identity
                    or not filters.same_rate(capture["sample_rate_hz"], raw["sample_rate_hz"])):
                raise self._error("gentle candidate motion provenance changed")
            samples, baseline = window
            rate = (len(samples) - 1) / (samples[-1][0] - samples[0][0])
            if not filters.same_rate(rate, capture["sample_rate_hz"]):
                raise self._error("gentle stationary sample rate differs from moving controls")
            notch = (None if settings == filters.DISABLED else filters.CausalNotch(settings, rate))
            peak = 0.
            for j, row in enumerate(samples):
                if j % 2048 == 0:
                    self._check_running(session)
                if j and row[0] - samples[j - 1][0] > 5.0 / rate + .000003:
                    raise self._error("gentle stationary control contains a sample gap")
                signed = row[1] - baseline
                level = abs(notch.process_axis(signed, 0) if notch else signed)
                peak = max(peak, level)
            stationary_peaks.append(peak)
            moving_peaks.append(metric["noise_peak_g"])
            raw.update(raw_mapped_peak_g=raw["mapped_peak_g"], raw_phase_peak_g=raw["phase_peak_g"],
                       mapped_peak_g=metric["noise_peak_g"],
                       phase_peak_g={p["phase"]: p["filtered_peak_g"] for p in metric["phases"] if p["scored"]},
                       role=capture["role"])
        peak = max(stationary_peaks + moving_peaks)
        required = max(peak * 1.2, peak + 0.1)
        if (not all(type(p) in (int, float) and math.isfinite(p) and p >= 0
                    for p in stationary_peaks + moving_peaks) or threshold < required - 1e-12):
            raise self._error("frozen gentle threshold %.6g g lacks margin over the measured "
                              "filtered controls (required %.6g g); no contact attempted" % (threshold, required))
        evidence.update(complete=True, signal_filter=dict(settings), motion_peak_g=max(moving_peaks),
                        detector_sample_rate_hz=captures[0]["sample_rate_hz"],
                        stationary_peak_g=max(stationary_peaks), stationary_window_peaks_g=stationary_peaks,
                        seed_peak_g=peak, selected_threshold_g=threshold, required_threshold_g=min(threshold, required),
                        source="precontact_mapped_controls", margin_factor=1.2, margin_g=0.1)
        session["stationary_noise"].update(detector_window_peaks_g=stationary_peaks,
                        detector_filter=dict(settings), start_threshold_g=threshold,
                        initial_threshold_source="precontact_mapped_controls")
        self._gentle_validate_motion_seed(session)
        self._announce_calibration(session)

    def _calibration_noise_preflight(self, session):
        # _begin has validated CENTERED, the command parameters and the motion
        # policy without moving or changing motor state. Keep this exact active
        # dictionary through stationary acquisition, PNG yields and transition.
        self._begin_noise(session)
        session["calibration_preflight"] = True
        self._chart_preflight()
        continuation = bool(session.get("accuracy_recovery") or session.get("axis_mapping") or session.get("auto_notch"))
        self._preflight([session["axis"]], continuation=continuation)
        self._require_unhomed_xy()
        self._preflight_noise(session)
        self._check_stopped_noise_context(session)
        self._measure_noise(session)
        self._restore()
        session.update(finishing=True, finish_result="complete")
        try:
            noise_result = self._noise_result(session, {"result": "complete"}, export=False)
            if noise_result["result"] != "complete":
                raise self._error(noise_result.get("reason", "noise export failed"))
            self._chart_check(session)
        finally:
            session.pop("finishing", None)
            session.pop("finish_result", None)
        # Renderer and sensor setup can yield. The initial manual-centering
        # acknowledgement only remains valid while the full context is intact.
        self._check_running(session)
        self._preflight([session["axis"]], continuation=continuation)
        self._require_unhomed_xy()
        self._check_stopped_noise_context(session)
        try:
            mapping = self._validate_current_axis_mapping(session["axis_mapping"], session["axis"])
        except (TypeError, ValueError) as exc:
            raise self._error("axis mapping changed during stationary noise measurement: %s" % exc) from exc
        gentle = getattr(self, "gentle_homing", False)
        source_axis = session["axis"] if gentle else "xyz"[mapping["source_axis"]]
        peaks = [item["record"]["noise_peak_g"].get(source_axis) for item in session["iterations"]]
        if (len(peaks) != NOISE_ITERATIONS or any(
                not isinstance(peak, (int, float)) or isinstance(peak, bool)
                or not math.isfinite(peak) or peak < 0.0 for peak in peaks)):
            raise self._error("calibration requires three measured mapped-axis noise peaks")
        peak = stationary_peak = max(peaks)
        if gentle:
            peak = max(peak, self._gentle_motion_seed_peak(session))
        start, step = session["start_threshold_g"], session["threshold_step_g"]
        # Decimal avoids an extra grid step from binary roundoff at an exact
        # boundary. A noisy candidate must never be rounded or clamped downward.
        start_decimal, step_decimal = Decimal(str(start)), Decimal(str(step))
        peak_decimal = Decimal(str(peak))
        required_decimal = max(start_decimal, Decimal("1.2") * peak_decimal,
                               peak_decimal + Decimal("0.1"))
        required = float(required_decimal)
        steps = math.ceil((required_decimal - start_decimal) / step_decimal)
        candidate = float(start_decimal + steps * step_decimal)
        full_scale = session["context"]["sensor"]["full_scale_g"]
        limit = 0.8 * full_scale if full_scale else None
        explicit = session["explicit_start_threshold"]
        session["stationary_noise"] = {
            "run_id": session["run_id"], "iterations": NOISE_ITERATIONS,
            "noise_metric": "raw_mapped_axis_starting_heuristic",
            "signal_filter": self._filter_settings(session["axis"]),
            "impact_metric": "mapped_axis", "axis_mapping": dict(mapping),
            "noise_axis_peak_g": stationary_peak,
            "initial_threshold_source": "explicit_start_threshold" if explicit else "stationary_noise",
            "start_threshold_g": start if explicit else candidate,
            "acquisition_faults": list(noise_result["acquisition_faults"]),
            "summary_paths": {}}
        if not gentle:
            session["stationary_noise"]["noise_magnitude_peak_g"] = max(
                item["record"]["noise_magnitude_peak_g"] for item in session["iterations"])
        session["deferred_noise_result"] = noise_result
        if gentle and session.get("auto_notch"):
            # The raw moving maximum belongs to the unfiltered stream. A candidate
            # must be tested against the moving controls in its own signal domain.
            session["gentle_candidate_min_g"] = max(start, stationary_peak * 1.2, stationary_peak + 0.1)
            session["recommendation"].update(calibration_axis=session["axis"], impact_metric="mapped_axis",
                                             axis_mapping=dict(mapping), noise_axis_peak_g=stationary_peak)
            self._check_running(session)
            self._check_stopped_noise_context(session)
            session.update(mode="calibration", state="running")
            session.pop("sensor_token", None)
            return
        if gentle:
            evidence = session["gentle_motion_noise"]
            if not explicit:
                session["stationary_noise"]["initial_threshold_source"] = "gentle_motion_and_stationary_noise"
            evidence.update(stationary_peak_g=stationary_peak, seed_peak_g=peak,
                            required_threshold_g=required, minimum_grid_threshold_g=candidate,
                            configured_start_g=start, candidate_step_g=step,
                            margin_factor=1.2, margin_g=0.1, threshold_limit_g=limit)
            if explicit and (start < required or start <= peak):
                raise self._error("explicit START_THRESHOLD %.6g g is below the gentle moving-noise "
                                  "requirement %.6g g; no contact was attempted" % (start, required))
        if not explicit:
            if limit is None:
                raise self._error("stationary mapped-axis noise cannot select a calibration start "
                                  "without a known sensor range; specify START_THRESHOLD explicitly")
            if not math.isfinite(candidate) or candidate > limit or candidate <= peak:
                raise self._error("stationary mapped-axis noise requires %.6g g, outside the "
                                  "calibration sensor-range headroom ceiling %.6g g "
                                  "(80%% of the known range); calibration aborted" % (
                                      candidate, limit))
            session["noise_seed"] = {
                "run_id": session["run_id"], "source": "stationary_noise",
                "noise_metric": "raw_mapped_axis_starting_heuristic",
                "signal_filter": self._filter_settings(session["axis"]),
                "impact_metric": "mapped_axis", "axis_mapping": dict(mapping),
                "noise_axis_peak_g": peak,
                "required_threshold_g": required, "start_threshold_g": candidate,
                "configured_start_g": start, "candidate_step_g": step, "threshold_limit_g": limit,
                "margin_factor": 1.2, "margin_g": 0.1}
            session.update(start_threshold_g=candidate, candidate=candidate)
            if not gentle:
                session["noise_seed"]["noise_magnitude_peak_g"] = session["stationary_noise"]["noise_magnitude_peak_g"]
                self._info("Fresh stationary mapped-axis peak %.6g g selects initial candidate %.6g g; "
                           "ten-home qualification remains required" % (peak, candidate))
        elif not gentle:
            self._info("Fresh stationary mapped-axis peak %.6g g measured; explicit START_THRESHOLD "
                       "%.6g g remains the initial candidate" % (peak, start))
        if gentle:
            evidence.update(complete=True, selected_threshold_g=session["start_threshold_g"])
            if "noise_seed" in session:
                session["noise_seed"].update(source="gentle_motion_and_stationary_noise",
                    noise_metric="raw_mapped_forward_motion_and_stationary_peak",
                    motion_peak_g=evidence["motion_peak_g"], stationary_peak_g=stationary_peak)
            self._gentle_validate_motion_seed(session)
            self._info("Gentle mapped moving-noise peak %.6g g and stationary peak %.6g g "
                       "select %.6g g before contact" % (
                           evidence["motion_peak_g"], stationary_peak, session["start_threshold_g"]))
        session["recommendation"].update(calibration_axis=session["axis"], impact_metric="mapped_axis",
                                         axis_mapping=dict(mapping), noise_axis_peak_g=stationary_peak)
        self._announce_calibration(session)
        self._check_running(session)
        self._check_stopped_noise_context(session)
        session.update(mode="calibration", state="running")
        session.pop("sensor_token", None)

    def cmd_NOISE(self, gcmd):
        self._clear_noise_seeds()
        self._preflight_noise()
        self._chart_preflight()
        self._preflight_noise()
        if gcmd.get("SAVE_CONFIG", None) is not None:
            raise gcmd.error("SAVE_CONFIG is not supported by ACCEL_HOMING_CALIBRATE_NOISE")
        session = self._begin_noise()
        try:
            self._measure_noise(session)
            self._finish({"result": "complete"})
            if self.last_result["result"] != "complete":
                raise self._error(self.last_result.get("reason", "noise export failed"))
            self._check_stopped_noise_context(session)
            self.noise_recommendation = {"run_id": session["run_id"], **session["recommendation"]}
            self.noise_seed_context = session["context"]
            self.noise_seeds = {axis: value for axis, value in
                                session["recommendation"]["start_threshold_g"].items()
                                if value is not None}
            self._info("Noise measurement complete. Per-axis stationary threshold hints: %s. Ordinary "
                       "homing thresholds are unchanged. Each fresh calibration measures its own "
                       "XYZ-magnitude noise; these component hints are not reused" %
                       ", ".join("%s=%s" % (axis.upper(), "unavailable above the safe ceiling" if value is None
                                             else "%.6g g" % value)
                                 for axis, value in session["recommendation"]["start_threshold_g"].items()))
            # The measurement, cleanup, PNG publication and final seed-context
            # check have succeeded. Announce the committed report last; a later
            # cancellation can clear its hints without invalidating its data.
            self._announce_pngs(self.last_result["summary_paths"], "Stationary noise", self.last_result)
            try:
                self._check_stopped_noise_context(session)
            except Exception:
                # Announcing a committed report can observe a later external
                # change. Its measured data stay valid; its cached hints do not.
                self._clear_noise_seeds()
        except Exception as exc:
            self._clear_noise_seeds()
            if self.session is session:
                self._finish({"result": "aborted", "reason": str(exc)})
            raise

    def _home(self, axis, threshold=None):
        if axis not in AXES:
            raise self._error("workflow homing requires exactly one X or Y axis")
        session = self.session
        attempt_limit = session.get("attempt_limit")
        if attempt_limit is not None and session["attempts"] >= attempt_limit:
            raise self._error("maximum homing attempts reached")
        self._check_running(session)
        if session.get("gentle_frozen_candidate"):
            self._gentle_validate_motion_seed(session)
            session["auto_notch_controller"].check(session)
            if threshold != session["gentle_frozen_candidate"]["threshold_g"]:
                raise self._error("gentle contact requested with a different threshold")
        if threshold is not None:
            self._validate_calibration_threshold(threshold, "candidate")
        session["attempts"] += 1
        if threshold is not None:
            self.owner.threshold_g[axis] = threshold
        self.owner.back_off_dist = dict.fromkeys(self.owner.back_off_dist, 0.0)
        old_record = self.owner.last.get(axis)
        if session["mode"] in ("accuracy", "troubleshoot"):
            reference = self._accuracy_position_reference()
            session.update(home_old_record=old_record,
                           home_generation=self.owner.operation_generation,
                           accuracy_home_start=reference,
                           accuracy_started_centered=(reference == session.get("accuracy_center_reference")))
            session.pop("accuracy_halt", None)
        if session["mode"] == "calibration":
            session.update(axis_touched=True, early_return_cleanup=False,
                           axis_only_cleanup=False,
                           home_old_record=old_record,
                           home_generation=self.owner.operation_generation)
            session.pop("early_halt", None)
        self.in_home, self.home_axis = True, axis
        capture_started = False
        capture = None
        auto_controller = session.get("auto_notch_controller")
        recorder = session.get("troubleshoot_recorder")
        try:
            try:
                if session.get("beta"):
                    self.owner.start_capture(beta=True)
                else:
                    self.owner.start_capture()
                capture_started = True
                gcmd = self._axis_g28_command(axis)
                # Public wrappers may hop Z, force coordinates, run SYNC_MOTORS
                # or execute arbitrary homing G-code. Invoke native homing for
                # X/Y here, retaining public handlers and normal homing events.
                # Recheck after capture setup and command creation can yield.
                self._check_running(session)
                if session.get("gentle_frozen_candidate"):
                    session["auto_notch_controller"].check(session)
                    self._gentle_validate_motion_seed(session)
                with self._experimental_gc_scope(session):
                    self._native_g28()(gcmd)
                    self.owner.toolhead.wait_moves()
                if session.get("beta"):
                    self.owner.finish_beta_home_capture(lambda: self._check_running(session))
            finally:
                self.in_home, self.home_axis = False, None
                try:
                    self.owner._end_session()
                finally:
                    try:
                        capture = self.owner.stop_capture() if capture_started else {"samples": [], "dropped": 0}
                        if recorder is not None:
                            recorder.retain_capture(capture)
                    finally:
                        if session["mode"] == "calibration" and self.session is not session:
                            self._invalidate_calibration_axis(session)
        except Exception as exc:
            if auto_controller is not None:
                # Native G28 can raise before wait_moves(). Keep the stopped
                # acquisition in memory until AUTO finalizes after cleanup.
                record = self.owner.last.get(axis)
                session["auto_notch_failed_home"] = dict(
                    number=session["attempts"], capture=capture if capture_started else None,
                    record=record if record is not old_record else None,
                    error=auto_controller._exception(exc, auto_controller.debug_phase))
            if session["mode"] in ("accuracy", "troubleshoot") and self.session is session:
                self._remember_accuracy_record(session, axis, old_record)
            raise
        if auto_controller is not None:
            auto_controller.retain_debug_capture(session, "home", session["attempts"], capture,
                                                record=self.owner.last.get(axis))
        self._check_running(session)
        record = self.owner.last.get(axis)
        if record is None or record is old_record:
            raise self._error("G28 returned without a new accelerometer homing result")
        if not isinstance(record, dict) or record.get("axis") != axis:
            raise self._error("G28 returned an unexpected homing result axis")
        source_record = record
        detector_record = capture.pop("_record", None)
        record = dict(record)
        record.update(self._signal_metadata(capture))
        record["run_id"] = session["run_id"]
        record["workflow_attempt"] = session["attempts"]
        record["workflow_threshold_g"] = (threshold if threshold is not None
                                          else self.owner.threshold_g[axis])
        record["workflow_phase"] = ("cruise_verification" if session.get("cruise_verification") else
                                    "validation" if session["candidate_qualified"] else "discovery") \
            if session["mode"] == "calibration" else session["mode"]
        calibration_quality, calibration_reason = (self._quality(axis, record)
                                                   if session["mode"] == "calibration" else (None, None))
        early_calibration = calibration_quality == "early"
        if early_calibration:
            session["early_return_cleanup"] = True
        elif calibration_quality == "implausible":
            # Stock G28 assigned an endstop coordinate to an implausible hit.
            # Preserve other-axis/Z state even if capture validation now fails.
            self._mark_implausible_calibration(axis, source_record, calibration_reason)
        if session["mode"] in ("accuracy", "troubleshoot"):
            record = self._remember_accuracy_record(session, axis, old_record, record)
        if session["mode"] == "calibration" and capture.get("fault"):
            raise self._error("sensor fault during calibration capture: %s" % capture["fault"])
        if len(capture.get("samples", ())) < 2 or capture.get("dropped", 0):
            raise self._error("homing capture is empty or incomplete; sensor data is not usable")
        sample_width = 2 if capture.get("sample_layout") == "mapped_axis_v1" else 4
        previous = None
        for sample in capture["samples"]:
            if len(sample) != sample_width or not all(type(v) in (int, float) and math.isfinite(v)
                                           for v in sample) \
                    or (previous is not None and sample[0] <= previous):
                raise self._error("homing capture has invalid or stale sensor samples")
            previous = sample[0]
        if session.get("auto_notch"):
            self._validate_accuracy_capture(session, axis, source_record, detector_record,
                                            record, capture, record["workflow_threshold_g"])
            record.update(capture_valid=True, physical_position_verified=False,
                          auto_notch_reference=("qualified_raw_trigger_reference"
                              if session["auto_notch_phase"] == "raw_reference" else "fresh_fixed_profile_qualification"))
            if early_calibration:
                record["early_capture_valid"] = True
        elif session["mode"] in ("accuracy", "troubleshoot", "charts"):
            self._validate_accuracy_capture(session, axis, source_record, detector_record,
                                            record, capture)
            record["capture_valid"] = True
        elif early_calibration:
            if (not isinstance(capture.get("detector"), dict)
                    or capture["detector"].get("impact_metric") != self._calibration_metric(session)):
                raise self._error("early return requires the current calibrated detector capture")
            self._validate_accuracy_capture(session, axis, source_record, detector_record,
                                            record, capture, record["workflow_threshold_g"])
            record["early_capture_valid"] = True
        elif session["mode"] == "calibration" and not session.get("beta"):
            self._validate_accuracy_capture(session, axis, source_record, detector_record,
                                            record, capture, record["workflow_threshold_g"])
            record["capture_valid"] = True
        if session.get("beta"):
            if not early_calibration:
                self._validate_accuracy_capture(session, axis, source_record, detector_record,
                                                record, capture, record["workflow_threshold_g"])
            record["beta_telemetry"] = self.owner.beta_home_telemetry(capture, record)
            self._append_beta_home(session, compact_beta_home(capture, record))
        if session["mode"] not in ("accuracy", "troubleshoot"):
            session["records"].append(record)
            if session.get("auto_notch"):
                session["auto_notch_controller"].bound_records(session)
        self._info("%s home: result %s; onset %s g; peak %s g; threshold %s g; "
                   "commanded travel %s mm" % (
            axis.upper(), record.get("result"), record.get("onset_g"),
            record.get("impact_peak_g"), record.get("threshold_g"), record.get("travel_mm")))
        session["terminal_home"] = (axis, record, source_record)
        return record, capture

    def _release_terminal_home(self, axis, record):
        session = self.session
        self._check_running(session)
        current = session.get("terminal_home")
        if (current is None or current[0] != axis or current[1] is not record
                or self._quality(axis, record)[0] != "good"
                or self.owner.last.get(axis) is not current[2]):
            raise self._error("terminal home is not the current qualified result")
        generation = self.owner.operation_generation
        self.owner.release_workflow_home(axis, current[2], session["saved_back_off"][axis], session)
        self.owner.toolhead.wait_moves()
        self._check_running(session)
        if (self.owner.last.get(axis) is not current[2] or self.owner._homed(axis) is not True
                or self.owner.operation_generation != generation):
            raise self._error("terminal home changed or motors were released during final release")

    def _check_running(self, session):
        if session is None or self.session is not session:
            raise self._error("workflow cancelled or interrupted")
        if session.get("beta") and session.get("finishing"):
            raise self._error(session.get("finish_interrupted", "Beta is finishing or was cancelled"))
        if session.get("mode") == "troubleshoot" and session.get("finishing"):
            raise self._error(session.get("finish_interrupted", "Troubleshoot is finishing or was cancelled"))
        if hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown():
            raise self._error("printer is shut down")
        if self._printing():
            raise self._error("printing or pause detected during workflow")

    def _remember_accuracy_record(self, session, axis, old_record, record=None):
        if record is None:
            source = self.owner.last.get(axis)
            if not isinstance(source, dict) or source is old_record:
                return None
            record = dict(source)
        record.update(run_id=session["run_id"], workflow_attempt=session["attempts"],
                      workflow_threshold_g=session["saved_thresholds"][axis],
                      workflow_phase=(session.get("experiment_phase") or
                                      ("discovery" if session["sample_index"] == 0 else "measurement")),
                      accuracy_sample=session["sample_index"], capture_valid=False)
        invalid = [key for key, value in record.items()
                   if isinstance(value, float) and not math.isfinite(value)]
        if invalid:
            # An invalid observed value must never prevent an honest partial
            # failure report from retaining earlier measurements as strict JSON.
            record.update((key, None) for key in invalid)
            record["invalid_numeric_fields"] = invalid
        session["records"].append(record)
        session["pending_record"] = record
        return record

    def _validate_accuracy_capture(self, session, axis, source_record, detector_record,
                                   record, capture, expected_threshold=None):
        detector = capture.get("detector")
        baseline = capture.get("baseline_g")
        arm, onset = record.get("arm_time_s"), record.get("onset_time_s")
        finite = lambda value: (isinstance(value, (int, float)) and not isinstance(value, bool)
                                and math.isfinite(value))
        if expected_threshold is None:
            expected_threshold = session["saved_thresholds"][axis]
        if capture.get("sample_layout") == "mapped_axis_v1":
            baseline_valid = self.gentle_homing and record.get("impact_metric") == "mapped_axis" and finite(baseline)
        else:
            baseline_valid = (isinstance(baseline, (tuple, list)) and len(baseline) == 3
                              and all(finite(value) for value in baseline))
        if (detector_record is not source_record or not isinstance(detector, dict)
                or capture.get("fault") or capture.get("error")
                or detector.get("axis") != axis or detector.get("attempt_count") != 1
                or not baseline_valid
                or not finite(arm) or detector.get("arm_time_s") != arm
                or not finite(detector.get("threshold_g")) or detector["threshold_g"] <= 0
                or detector.get("direction") not in (-1, 0, 1)
                or not finite(detector.get("homing_speed_mm_s"))
                or detector["homing_speed_mm_s"] <= 0
                or not finite(detector.get("homing_accel_mm_s2"))
                or detector["homing_accel_mm_s2"] <= 0
                or not math.isclose(detector["threshold_g"], expected_threshold,
                                    rel_tol=1e-12, abs_tol=1e-12)
                or (session.get("last_arm_time") is not None
                    and arm <= session["last_arm_time"])):
            raise self._error("homing capture does not belong to the current detector/reference")
        if record.get("impact_metric") == "mapped_axis":
            try:
                expected_mapping = (self._validate_current_axis_mapping(session.get("axis_mapping"), axis)
                    if session.get("mode") == "calibration" else self.detection_axis_mapping(axis))
                if (expected_mapping is None
                        or any(validate_axis_mapping(item.get("axis_mapping"), axis) != expected_mapping
                               for item in (record, source_record, detector, capture))
                        or detector.get("impact_metric") != "mapped_axis"
                        or capture.get("coordinate_frame") != "configured_sensor_stream"):
                    raise ValueError("mapped-axis receipts differ")
            except (TypeError, ValueError) as exc:
                raise self._error("homing capture axis mapping does not belong to the current detector: %s" % exc)
        expected_filter = self._filter_settings(axis)
        observed_filter = detector.get("signal_filter", {"type": "disabled"})
        if any(observed_filter.get(key) != value for key, value in expected_filter.items()):
            raise self._error("homing capture does not belong to the current signal filter")
        if expected_filter.get("type") != "disabled":
            metadata = capture.get("signal_filter", {})
            if (metadata.get("first_sample_matches") != 1 or not capture.get("filtered_samples")
                    or any(metadata.get(key) != value for key, value in observed_filter.items())):
                raise self._error("homing capture lacks reproducible filtered samples")
        samples = capture["samples"]
        if not samples[0][0] < arm <= samples[-1][0]:
            raise self._error("homing capture lacks the current pre-arm reference or armed samples")
        if record.get("result") == "impact":
            captured_onset = detector.get("onset_time_s")
            def stamp(value):
                if (not isinstance(value, (tuple, list)) or len(value) != 4
                        or not all(isinstance(item, int) and not isinstance(item, bool) for item in value)
                        or not 0 <= value[0] <= 0xFFFFFFFF or not 0 < value[1] <= 0xFFFFFFFF
                        or value[3] < 2 or not 0 <= value[2] < value[3]):
                    return None
                return tuple(value)
            def missing_impact(reason):
                number = lambda value: value if finite(value) else None
                diagnostics = {"reason": reason, "axis": axis, "sample_count": len(samples),
                               "first_sample_time_s": samples[0][0], "last_sample_time_s": samples[-1][0],
                               "arm_time_s": arm, "recorded_onset_time_s": number(onset),
                               "capture_onset_time_s": number(captured_onset),
                               "onset_sample": stamp(source_record.get("onset_sample")),
                               "capture_onset_sample": stamp(detector.get("onset_sample")),
                               "onset_sample_matches": number(detector.get("onset_sample_matches")),
                               "onset_sample_index": number(detector.get("onset_sample_index")),
                               "onset_g": number(detector.get("onset_g")),
                               "impact_peak_g": number(detector.get("impact_peak_g"))}
                record["capture_diagnostics"] = diagnostics
                detail = lambda value: "unknown" if value is None else "%.17g" % value
                raise self._error("homing capture lacks the current measured impact "
                                  "(%s; recorded onset=%s, capture onset=%s, last sample=%s; "
                                  "matches=%s, index=%s, samples=%d)" % (
                                      reason, detail(diagnostics["recorded_onset_time_s"]),
                                      detail(diagnostics["capture_onset_time_s"]),
                                      detail(diagnostics["last_sample_time_s"]),
                                      detail(diagnostics["onset_sample_matches"]),
                                      detail(diagnostics["onset_sample_index"]), len(samples)))
            if (not finite(onset) or not finite(detector.get("onset_g"))
                    or not finite(detector.get("impact_peak_g")) or detector["impact_peak_g"] < 0):
                missing_impact("invalid measured impact values")
            source_stamp = stamp(source_record.get("onset_sample"))
            capture_stamp = stamp(detector.get("onset_sample"))
            if (type(detector.get("onset_sample_version")) is not int
                    or detector["onset_sample_version"] != 1
                    or source_stamp is None or capture_stamp != source_stamp):
                missing_impact("missing or changed raw onset sample identity")
            index = detector.get("onset_sample_index")
            if (type(detector.get("onset_sample_matches")) is not int
                    or detector["onset_sample_matches"] != 1
                    or type(index) is not int or not 0 <= index < len(samples)):
                missing_impact("onset packet/sample was not retained exactly once")
            if (not finite(captured_onset) or detector.get("trigger_onset_time_s") != onset
                    or samples[index][0] != captured_onset):
                missing_impact("retained onset does not match the current detector/sample")
            if not arm <= onset or not arm <= captured_onset <= samples[-1][0]:
                missing_impact("onset lies outside the armed capture")
            # A later MCU clock adjustment may change chart timestamps.
            # Keep the original homing timestamp and align only this copied
            # report to its proven retained row; the detector is untouched.
            record["trigger_onset_time_s"] = onset
            record["onset_time_s"] = captured_onset
            record["capture_onset_sample_index"] = index
            record["capture_clock_shift_s"] = captured_onset - onset
            if session.get("experiment_phase") == "candidate":
                self._validate_experimental_receipt(session, source_record, detector, capture)
                record["experimental_capture_verified"] = True
        record["threshold_g"] = detector["threshold_g"]
        record["onset_g"] = detector.get("onset_g")
        record["impact_peak_g"] = detector.get("impact_peak_g")
        record["direction"] = detector.get("direction")
        record["configured_homing_speed_mm_s"] = self.owner.rails_by_axis[axis].get_homing_info().speed
        record["homing_speed_mm_s"] = detector.get("homing_speed_mm_s")
        record["homing_accel_mm_s2"] = detector.get("homing_accel_mm_s2")
        if self.gentle_homing and (
                record["homing_speed_mm_s"] != record["configured_homing_speed_mm_s"]
                or record["homing_accel_mm_s2"] != self.owner.homing_accel):
            raise self._error("gentle contact capture does not match the planned speed and acceleration")
        session["last_arm_time"] = arm

    def _validate_experimental_receipt(self, session, source_record, detector, capture):
        """Bind a candidate's frozen profile and support to this exact capture."""
        expected = (session["experiment"].get("fit") or {}).get("profile")
        meta, original = detector.get("experimental"), source_record.get("experimental")
        def reject(reason):
            raise self._error("experimental capture receipt invalid: " + reason)
        if not all(isinstance(value, dict) for value in (expected, meta, original)):
            reject("missing frozen profile or detector metadata")
        for key in ("version", "axis", "weights_xyz", "threshold_g", "raw_threshold_g", "confirmation_s", "max_age_s"):
            if meta.get(key) != expected.get(key) or original.get(key) != expected.get(key):
                reject("frozen profile changed (%s)" % key)
        route = meta.get("route")
        if route not in ("raw_bypass", "weighted_confirmed") or original.get("route") != route:
            reject("unknown or changed decision route")
        samples, decision = capture["samples"], detector["onset_sample_index"]
        evidence = meta.get("capture_evidence_sample_index")
        finite = lambda value: type(value) in (int, float) and math.isfinite(value)
        if (type(evidence) is not int or not 0 <= evidence <= decision
                or type(meta.get("capture_evidence_sample_matches")) is not int
                or meta["capture_evidence_sample_matches"] != 1
                or meta.get("capture_decision_sample_index") != decision
                or meta.get("capture_decision_time_s") != samples[decision][0]
                or meta.get("capture_evidence_time_s") != samples[evidence][0]):
            reject("support or decision was not retained exactly once at the stated row")
        for key in ("evidence_sample", "decision_sample"):
            value, source = meta.get(key), original.get(key)
            if (not isinstance(value, (tuple, list)) or len(value) != 4
                    or not isinstance(source, (tuple, list)) or tuple(value) != tuple(source)):
                reject("changed original sample identity (%s)" % key)
        if tuple(meta["decision_sample"]) != tuple(source_record["onset_sample"]):
            reject("decision differs from the bound onset sample")
        for key in ("evidence_time_s", "decision_time_s"):
            if not finite(meta.get(key)) or meta[key] != original.get(key):
                reject("changed original sample time (%s)" % key)
        if meta["decision_time_s"] != source_record["onset_time_s"]:
            reject("original decision time differs from onset")
        baseline = capture["baseline_g"]
        energy = lambda index, weights: sum(weights[n] * (samples[index][n + 1] - baseline[n]) ** 2
                                             for n in range(3))
        # Conversion from raw counts to exported g can round at a boundary.
        at_least = lambda value, threshold: value + max(1e-10, abs(threshold) * 1e-9) >= threshold
        if route == "raw_bypass":
            if (evidence != decision or tuple(meta["evidence_sample"]) != tuple(meta["decision_sample"])
                    or meta["evidence_time_s"] != meta["decision_time_s"]
                    or not at_least(energy(decision, (1., 1., 1.)), expected["raw_threshold_g"] ** 2)):
                reject("raw bypass lacks its instantaneous raw crossing")
        else:
            interval = meta["decision_time_s"] - meta["evidence_time_s"]
            if (evidence + 1 != decision or not 0 < interval <= expected["confirmation_s"] + 1e-9
                    or not samples[evidence][0] < samples[decision][0]
                    or any(not at_least(energy(index, expected["weights_xyz"]), expected["threshold_g"] ** 2)
                           for index in (evidence, decision))):
                reject("weighted support is not adjacent, within its original-time window, or above threshold")

    def _quality(self, axis, record):
        result = record.get("result")
        travel = record.get("travel_mm")
        session = self.session
        if session is not None and session.get("mode") in ("accuracy", "troubleshoot") and "travel_mm_exact" in record:
            exact = record["travel_mm_exact"]
            zero_hit = exact == 0 and travel == 0 and result in ("impact", "pressed")
            if (type(exact) not in (int, float) or not math.isfinite(exact) or exact < 0
                    or (exact == 0 and not zero_hit)):
                return "fatal", "invalid exact commanded travel measurement"
        if session is not None and session.get("mode") == "calibration":
            travel = record.get("travel_mm_exact", travel)
            if (not isinstance(travel, (int, float)) or isinstance(travel, bool)
                    or not math.isfinite(travel) or travel < 0):
                return "fatal", "missing commanded travel measurement"
            if record.get("impact_metric") != self._calibration_metric(session):
                return "fatal", "calibration requires the current %s detector" % self._calibration_metric(session)
            if not session.get("beta"):
                try:
                    mapping = self._validate_current_axis_mapping(session.get("axis_mapping"), axis)
                    if (validate_axis_mapping(record.get("axis_mapping"), axis) != mapping
                            or session.get("axis_mapping_context") != self.owner.noise_sensor_context()):
                        raise ValueError("mapping or sensor context changed")
                except (TypeError, ValueError):
                    return "fatal", "calibration homing result has different automatic axis mapping"
            if result != "impact":
                return "fatal", "sensor/homing failure (%s)" % result
            if self.gentle_homing:
                reason = self._gentle_contact_error(axis, record, travel)
                if reason:
                    return "implausible", reason
            if travel <= CALIBRATION_MIN_TRAVEL_MM:
                return "early", "early trigger at %.3f mm (impact must occur after 20 mm)" % travel
            _center, expected = self._geometry(axis)
            minimum = expected * (1.0 - self.travel_tolerance)
            maximum = expected * (1.0 + self.travel_tolerance)
            if math.isfinite(expected) and travel < minimum:
                return "early", ("premature trigger at %.6f mm is below plausible midpoint-to-stop "
                                 "minimum %.6f mm (expected %.6f mm, tolerance %.1f%%)" % (
                                     travel, minimum, expected, self.travel_tolerance * 100.0))
            if not math.isfinite(expected) or travel > maximum:
                return "implausible", ("commanded travel %.6f mm is outside the plausible "
                                       "midpoint-to-stop range %.6f..%.6f mm "
                                       "(expected %.6f mm, tolerance %.1f%%)" % (
                                           travel, minimum, maximum, expected,
                                           self.travel_tolerance * 100.0))
            # Step travel and nominal geometry do not prove physical contact.
            return "good", "impact after 20 mm with plausible midpoint-to-stop commanded travel"
        if result not in ("impact", "pressed"):
            return "fatal", "sensor/homing failure (%s)" % result
        if not isinstance(travel, (int, float)) or not math.isfinite(travel):
            return "fatal", "missing commanded travel measurement"
        if self.gentle_homing and session:
            reason = self._gentle_contact_error(axis, record, record.get("travel_mm_exact", travel))
            if reason:
                return "fatal", reason
        if result == "pressed" or travel <= MIN_TRAVEL:
            return "early", "pressed start or early trigger at %.2f mm (must exceed 10 mm)" % travel
        if not (record.get("moving") or record.get("motion_seen")
                or record.get("impact_metric") in ("xyz_magnitude", "mapped_axis")):
            return "fatal", "accelerometer did not establish motion before impact"
        _center, expected = self._geometry(axis)
        if travel < expected * (1.0 - self.travel_tolerance):
            return "early", "trigger at %.2f mm is materially short of expected center travel %.2f mm" % (
                travel, expected)
        if travel > expected * (1.0 + self.travel_tolerance):
            return "fatal", "travel %.2f mm exceeds expected center travel %.2f mm" % (travel, expected)
        return "good", "qualified center-to-stop home"

    def _gentle_contact_error(self, axis, record, travel):
        expected = self._geometry(axis)[1]
        if abs(travel - expected) > GENTLE_CENTER_TOLERANCE_MM:
            return ("gentle %s detector trigger at %.4f mm is outside %.4f +/- %.1f mm of commanded "
                    "center travel" % (axis.upper(), travel, expected, GENTLE_CENTER_TOLERANCE_MM))
        return self._gentle_halt_error(axis, record)

    @staticmethod
    def _gentle_halt_error(axis, record):
        trigger = record.get("trigger_travel_mm_signed")
        halt = record.get("halt_travel_mm_signed")
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in (trigger, halt)):
            return "gentle contact lacks finite trigger and halt step positions"
        after = abs(halt - trigger)
        if after > GENTLE_MAX_POST_TRIGGER_MM:
            return ("gentle %s commanded %.4f mm between trigger and halt, above %.2f mm; "
                    "inspect the stop before another home" % (axis.upper(), after, GENTLE_MAX_POST_TRIGGER_MM))
        return None

    @staticmethod
    def _repeatability_spread(records):
        # Remove binary multiplication noise at sub-picometer precision, not
        # the 0.001 mm rounding used for console display. Thus a true 2 mm
        # step difference passes without admitting a 2.0001 mm spread.
        travels = [round(record["travel_mm_exact"], 12) if "travel_mm_exact" in record
                   else record["travel_mm"] for record in records]
        return float(Decimal(str(max(travels))) - Decimal(str(min(travels))))

    def _travel_excess(self, axis, record):
        """Travel beyond the midpoint-to-stop distance: roughly the steps the previous home lost."""
        return record.get("travel_mm_exact", record.get("travel_mm")) - self._geometry(axis)[1]

    def _travel_excess_summary(self, axis, records):
        values = [self._travel_excess(axis, record) for record in records]
        if not values:
            return None
        return {"min_mm": min(values), "median_mm": statistics.median(values), "max_mm": max(values)}

    def _travel_excess_notice(self, axis, summary, homes):
        if summary is not None and summary["median_mm"] > TRAVEL_EXCESS_NOTICE_MM:
            self._info("%s %s travelled about %.2f mm further than the configured midpoint-to-stop "
                       "distance. That is approximately what the motor loses against the stop on every "
                       "home; a lower homing_speed reduces it" % (axis.upper(), homes, summary["median_mm"]))

    def _repeated_early_contact(self, axis, record):
        """Describe three consecutive early hits beyond 20 mm at about the same travel."""
        session = self.session
        streak = session["early_contact_streak"]
        travel = record.get("travel_mm_exact", record.get("travel_mm"))
        if travel <= CALIBRATION_MIN_TRAVEL_MM or (streak and session["candidate"] <= streak[-1][1]):
            streak[:] = []
        if travel <= CALIBRATION_MIN_TRAVEL_MM:
            return None
        streak.append((travel, session["candidate"]))
        while max(item[0] for item in streak) - min(item[0] for item in streak) > CALIBRATION_REPEATABILITY_MM:
            del streak[0]
        if len(streak) < CALIBRATION_REPEATED_EARLY_HITS:
            return None
        travels = [item[0] for item in streak]
        return ("%s is hitting something repeatably at about %.1f mm from the start (%d premature triggers "
                "within %.0f mm at %s g); calibration stopped instead of raising the threshold again. "
                "Check that the toolhead was centred and that nothing obstructs the axis. If this is a "
                "known harmless vibration spot, restart with a higher START_THRESHOLD" % (
                    axis.upper(), statistics.median(travels), len(streak), CALIBRATION_REPEATABILITY_MM,
                    ", ".join("%.6g" % item[1] for item in streak)))

    def _recenter(self, axis):
        # Called only after _quality accepted this exact axis's current home.
        session = self.session
        self._check_running(session)
        if (self.owner.homing_active or self.owner.attempt is not None
                or self.owner.saved_accel is not None):
            raise self._error("return to center requires completed homing with restored normal acceleration")
        if axis not in self.owner.toolhead.get_kinematics().get_status(
                self.reactor.monotonic()).get("homed_axes", ""):
            raise self._error("axis lost homing before return to center")
        center, _expected = self._geometry(axis)
        coordinates = [None, None, None]
        if session["mode"] == "calibration":
            terminal = session.get("terminal_home")
            if (terminal is None or terminal[0] != axis
                    or self.owner.last.get(axis) is not terminal[2]):
                raise self._error("calibration return has no current measured move")
            if self._quality(axis, terminal[1])[0] != "good":
                raise self._error("calibration return requires a current impact after 20 mm "
                                  "with plausible midpoint-to-stop travel")
            # Stock homing has assigned the selected axis's endstop coordinate.
            # Use its configured midpoint, not the distance from the manually
            # estimated discovery start. The other coordinates remain unchanged.
        coordinates[AXES[axis]] = center
        info = self.owner.rails_by_axis[axis].get_homing_info()
        toolhead = self.owner.toolhead
        try:
            if self.gentle_homing:
                self.owner._limit_accel()
                self._check_running(session)
            toolhead.manual_move(coordinates, min(self.reposition_speed, info.speed))
            self._check_running(session)
            toolhead.wait_moves()
        finally:
            if self.gentle_homing:
                self.owner._restore_accel()
        self._check_running(session)
        settle = (self.calibration_settle_time
                  if session["mode"] in ("calibration", "accuracy", "troubleshoot") else 0.0)
        if settle:
            toolhead.dwell(settle)
            self._check_running(session)
            toolhead.wait_moves()
            self._check_running(session)
        if session["mode"] in ("accuracy", "troubleshoot"):
            start = session["accuracy_home_start"][0]
            position = toolhead.get_position()
            trusted = (session["accuracy_started_centered"]
                       and self.owner.operation_generation == session["accuracy_generation"]
                       and self.preflight_generation == session["accuracy_preflight_generation"]
                       and all(position[index] == value for index, value in enumerate(start)
                               if index != AXES[axis]))
            session["accuracy_center_reference"] = self._accuracy_position_reference() if trusted else None

    def _next_calibration_candidate(self, reason, apply=True):
        session = self.session
        self._check_running(session)
        if session.get("auto_notch") and session.get("auto_notch_phase") == "qualification":
            raise self._error(reason + "; AUTO fixed-profile qualification failed; threshold was not changed")
        candidate = float(Decimal(str(session["candidate"])) + Decimal(str(session["threshold_step_g"])))
        if not math.isfinite(candidate) or candidate <= session["candidate"]:
            raise self._error(reason + "; next calibration candidate must be finite and increase the threshold")
        if self._threshold_limit() is None and candidate > UNKNOWN_RANGE_MAX_CANDIDATE_G:
            raise self._error(reason + "; the next calibration candidate %.6g g would exceed %.0f g and the "
                              "accelerometer range is unknown, so calibration stops instead of raising the "
                              "threshold further. Check that the toolhead is centred and the axis moves freely"
                              % (candidate, UNKNOWN_RANGE_MAX_CANDIDATE_G))
        self._validate_calibration_threshold(candidate, "next calibration candidate")
        if apply:
            session.update(candidate=candidate, successes=0, candidate_qualified=False,
                           candidate_attempt=None, validation_records=[], repeatability_spread_mm=None,
                           restarts=session["restarts"] + 1)
            if session.get("auto_notch"):
                session["auto_notch_omitted"] += len(session["auto_notch_homes"])
                session["auto_notch_homes"] = []
        return candidate

    def _return_early_calibration(self, axis, record):
        """Reverse the current recorded commanded displacement; no arrival proof."""
        session = self.session
        self._check_running(session)
        terminal, evidence = session.get("terminal_home"), session.get("early_halt")
        toolhead = self.owner.toolhead
        index = AXES[axis]
        finite = lambda value: (type(value) in (int, float) and math.isfinite(value))
        if (terminal is None or terminal[0] != axis or terminal[1] is not record
                or not isinstance(evidence, dict)
                or evidence.get("source") is not terminal[2]
                or evidence.get("attempt") != session["attempts"]
                or record.get("run_id") != session["run_id"]
                or record.get("workflow_attempt") != session["attempts"]
                or record.get("early_capture_valid") is not True
                or record.get("pass") != 1
                or self._quality(axis, record)[0] != "early"):
            raise self._error("early return lacks current complete halt/capture evidence")
        signed_halt = record.get("halt_travel_mm_signed")
        if not finite(signed_halt) or signed_halt != evidence.get("halt_travel_mm_signed"):
            raise self._error("early return has missing, nonfinite or changed recorded halt displacement")
        generation = session["home_generation"]

        def current():
            self._check_running(session)
            if (self.owner.operation_generation != generation or evidence["generation"] != generation
                    or self.owner.last.get(axis) is not terminal[2]
                    or self.owner.homing_active or self.owner.attempt is not None
                    or getattr(self.owner, "sensor_fault", None) is not None):
                raise self._error("early return was interrupted or its current result changed")

        current()
        info = self.owner.rails_by_axis[axis].get_homing_info()
        try:
            self.owner._limit_accel()
            current()
            position = toolhead.get_position()[index]
            if not finite(position) or not finite(position - signed_halt):
                raise self._error("early return requires a finite commanded coordinate and target")
            coordinates = [None, None, None]
            coordinates[index] = position - signed_halt
            # A zero-step early hit is a no-op. The normal firmware move checks
            # govern every nonzero return; no extra recovery envelope is applied.
            if signed_halt:
                toolhead.manual_move(coordinates, min(self.reposition_speed, info.speed))
                current()
                toolhead.wait_moves()
                current()
            if session["calibration_settle_time_s"]:
                toolhead.dwell(session["calibration_settle_time_s"])
                current()
                toolhead.wait_moves()
                current()
        finally:
            self.owner._restore_accel()
        current()
        record["early_return_mm_signed"] = -signed_halt
        record["early_return_physical_position_verified"] = False
        session["recovery"].update(count=session["recovery"]["count"] + 1,
                                   last_return_mm_signed=-signed_halt)

    def _calibrate_trials(self):
        session = self.session
        axis = session["axis"]
        while True:
            discovery = not session["candidate_qualified"]
            record, _capture = self._home(axis, session["candidate"])
            quality, reason = self._quality(axis, record)
            if quality == "implausible":
                raise self._error(self._mark_implausible_calibration(
                    axis, session["terminal_home"][2], reason))
            if quality == "fatal":
                raise self._error(reason + "; calibration aborted without raising the threshold")
            if quality == "early":
                session["early_return_cleanup"] = True
                repeated = self._repeated_early_contact(axis, record)
                try:
                    # Threshold checks must not change the candidate
                    # if the recorded displacement or ordinary firmware move fails.
                    self._next_calibration_candidate(reason, apply=False)
                    self._return_early_calibration(axis, record)
                    if repeated:
                        # Raising the threshold again would only push harder
                        # against a repeatable contact; stop after the return.
                        raise self._error(reason + "; " + repeated)
                    candidate = self._next_calibration_candidate(reason)
                finally:
                    self._invalidate_calibration_axis(session)
                self._info(reason + "; reversed commanded start-to-halt travel to the estimated "
                           "starting point; restart impact discovery at %.2f g; completed "
                           "%d returns, last signed return %.6f mm; %d total homing attempts" % (
                                candidate, session["recovery"]["count"], session["recovery"]["last_return_mm_signed"],
                                session["attempts"]))
                continue
            if session.get("auto_notch"):
                session["auto_notch_controller"].retain_home(session, record, _capture, discovery)
            if discovery:
                session["early_contact_streak"] = []
                session["candidate_qualified"] = True
                session["candidate_attempt"] = record["workflow_attempt"]
                self._info("%s %.2f g candidate selected by impact after %.3f mm (>20 mm); "
                           "ten centered endstop checks required; discovery hit is excluded" % (
                               axis.upper(), session["candidate"],
                               record.get("travel_mm_exact", record["travel_mm"])))
                self._recenter(axis)
                continue
            record["travel_excess_mm"] = self._travel_excess(axis, record)
            session["validation_records"].append(record)
            session["successes"] = len(session["validation_records"])
            spread = session["repeatability_spread_mm"] = self._repeatability_spread(session["validation_records"])
            speed = self._effective_homing_motion(axis)[0]
            self._info("%s calibration %.2f g: %d/10 endstop checks; commanded travel spread %s mm "
                       "(%.1f ms at %.6g mm/s); travel %+.3f mm beyond the midpoint-to-stop distance" % (
                           axis.upper(), session["candidate"], session["successes"], spread,
                           1000.0 * spread / speed, speed, record["travel_excess_mm"]))
            if spread > CALIBRATION_REPEATABILITY_MM:
                # No later trial can reduce this running max-min spread.
                # Reject immediately, then require fresh discovery and ten checks.
                reason = "%s validation spread %s mm exceeds 2 mm after %d checks" % (
                    axis.upper(), spread, session["successes"])
                if self.gentle_homing:
                    raise self._error(self._mark_implausible_calibration(
                        axis, session["terminal_home"][2], reason))
                session["spread_rejections"] += 1
                if session["spread_rejections"] >= CALIBRATION_MAX_SPREAD_REJECTIONS:
                    raise self._error(
                        "%s; this is spread rejection %d in this run. %s mm is %.1f ms of travel at "
                        "%.6g mm/s, which is usually detection timing jitter that a higher threshold "
                        "cannot reduce. Lower homing_speed and calibrate again" % (
                            reason, session["spread_rejections"], spread, 1000.0 * spread / speed, speed))
                candidate = self._next_calibration_candidate(reason)
                session["last_rejected_spread_mm"] = spread
                self._info(reason + "; restart from impact discovery at %.2f g" % candidate)
                self._recenter(axis)
                continue
            if session["successes"] < REQUIRED_SUCCESSES:
                self._recenter(axis)
                continue
            if session.get("auto_notch") and session["auto_notch_phase"] == "raw_reference":
                session["auto_notch_controller"].select(session)
                continue
            if not (self.gentle_homing or session.get("auto_notch") or session.get("beta")):
                self._verify_cruise_threshold()
            self._save_model()
            return

    def _verify_cruise_threshold(self):
        """Derive a cruise threshold from the qualified homes and test it with more homes."""
        session = self.session
        axis = session["axis"]
        qualified = session["validation_records"]
        discovery = session["records"][session["candidate_attempt"] - 1]
        peaks = [record.get("cruise_peak_g") for record in [discovery] + qualified]
        if any(type(peak) not in (int, float) or not math.isfinite(peak) for peak in peaks):
            self._info("%s cruise threshold: steady travel was not measured on every qualified home; "
                       "no cruise threshold is saved" % axis.upper())
            return
        worst = max(peaks)
        # The calibration grid, below its start too, never under CRUISE_MIN_THRESHOLD_G;
        # exact decimal arithmetic as for the noise-selected start.
        start, step = Decimal(str(session["start_threshold_g"])), Decimal(str(session["threshold_step_g"]))
        candidate = float(start + math.ceil((cruise_threshold_floor(worst) - start) / step) * step)
        # The same inputs as in _save_model, so this is the threshold that will be saved.
        threshold = self._calibration_saved_threshold(session["candidate"], self._weakest_impact_peak(qualified),
                                                      self._pre_contact_readings()["worst_g"])
        evidence = session["cruise_threshold_calibration"] = {
            "result": None, "reason": None, "cruise_peak_g": peaks, "worst_cruise_peak_g": worst,
            "candidate_g": candidate, "margin_factor": CRUISE_PEAK_MARGIN_FACTOR,
            "margin_g": CRUISE_PEAK_MARGIN_G, "max_threshold_fraction": CRUISE_MAX_THRESHOLD_FRACTION,
            "threshold_g": threshold, "verification_homes_required": CRUISE_VERIFICATION_HOMES,
            "verification_homes": 0, "verification_cruise_peak_g": [],
            "min_commanded_travel_mm": None, "max_commanded_travel_mm": None}
        if not candidate < CRUISE_MAX_THRESHOLD_FRACTION * threshold:
            evidence.update(result="not_offered", reason="candidate not below %.0f%% of the threshold"
                            % (CRUISE_MAX_THRESHOLD_FRACTION * 100.0))
            self._info("%s cruise threshold not offered: steady travel peaked at %.6g g, so the candidate "
                       "%.6g g is not below %.0f%% of the %.6g g threshold (%.6g g); no cruise threshold "
                       "is saved" % (axis.upper(), worst, candidate, CRUISE_MAX_THRESHOLD_FRACTION * 100.0,
                                     threshold, CRUISE_MAX_THRESHOLD_FRACTION * threshold))
            return
        if not candidate < session["candidate"]:
            # The check homes run at the tested threshold, and only a lower cruise value is armed.
            # A saved threshold raised for pre-contact margin can leave room for such a candidate.
            evidence.update(result="not_offered", reason="candidate not below the tested threshold")
            self._info("%s cruise threshold not offered: steady travel peaked at %.6g g, so the candidate "
                       "%.6g g is not below the tested %.6g g threshold and the check homes could not use "
                       "it; no cruise threshold is saved" % (axis.upper(), worst, candidate, session["candidate"]))
            return
        self._validate_calibration_threshold(candidate, "cruise threshold candidate")
        checks, check_peaks = [], evidence["verification_cruise_peak_g"]
        verification = session["cruise_verification"] = {"threshold_g": candidate, "active": True,
                                                         "records": checks, "result": None}
        self._info("%s cruise threshold candidate %.6g g (steady travel peaked at %.6g g); %d more centered "
                   "homes at %.6g g with it active once the move cruises" % (
                       axis.upper(), candidate, worst, CRUISE_VERIFICATION_HOMES, session["candidate"]))
        failure = quality = None
        try:
            while failure is None and len(checks) < CRUISE_VERIFICATION_HOMES:
                self._recenter(axis)
                record, _capture = self._home(axis, session["candidate"])
                quality, reason = self._quality(axis, record)
                if quality == "implausible":
                    raise self._error(self._mark_implausible_calibration(
                        axis, session["terminal_home"][2], reason))
                if quality == "fatal":
                    raise self._error(reason + "; calibration aborted during the cruise threshold check")
                checks.append(record)
                peak = record.get("cruise_peak_g")
                check_peaks.append(peak if type(peak) in (int, float) and math.isfinite(peak) else None)
                spread = None
                if quality == "early" and record.get("cruise_threshold_active") is not True:
                    failure = ("start-up trigger at %.3f mm on the normal %.6g g threshold, before the cruise "
                               "threshold became active, so the cruise value was not tested; the normal "
                               "threshold is too close to the start-up jolt, and a lower homing_accel "
                               "(now %.6g mm/s^2) softens it" % (
                                   record.get("travel_mm_exact", record.get("travel_mm")), session["candidate"],
                                   self._effective_homing_motion(axis)[1]))
                elif quality == "early":
                    failure = reason
                elif record.get("cruise_threshold_active") is not True:
                    failure = "the cruise threshold never became active"
                else:
                    spread = self._repeatability_spread(qualified + checks)
                    # The candidate needs the same margin over this home as over the first eleven.
                    needed = None if check_peaks[-1] is None else cruise_threshold_floor(check_peaks[-1])
                    if spread > CALIBRATION_REPEATABILITY_MM:
                        failure = ("commanded travel spread %s mm over the ten checks and this home "
                                   "exceeds %.2f mm" % (spread, CALIBRATION_REPEATABILITY_MM))
                    elif needed is None:
                        failure = "steady travel was not measured on this home"
                    elif needed > Decimal(str(candidate)):
                        failure = ("steady travel read %.6g g on this home, which needs a cruise threshold "
                                   "of at least %.6g g" % (check_peaks[-1], float(needed)))
                self._info("%s cruise check %d/%d at %.6g g: %s; commanded travel %.3f mm%s" % (
                    axis.upper(), len(checks), CRUISE_VERIFICATION_HOMES, candidate,
                    "passed" if failure is None else "failed (%s)" % failure,
                    record.get("travel_mm_exact", record.get("travel_mm")),
                    "" if spread is None else ", spread %s mm" % spread))
        finally:
            verification["active"] = False
        travels = [record.get("travel_mm_exact", record["travel_mm"]) for record in checks]
        evidence.update(verification_homes=len(checks), min_commanded_travel_mm=min(travels),
                        max_commanded_travel_mm=max(travels))
        if failure is None:
            verification["result"] = evidence["result"] = "verified"
            return
        verification["result"] = evidence["result"] = "verification_failed"
        evidence["reason"] = failure
        # The failed home is not qualified: never release or recenter from it.
        if quality == "early":
            try:
                self._return_early_calibration(axis, checks[-1])
            finally:
                self._invalidate_calibration_axis(session)
            ending = "The early home was reversed by its recorded commanded travel and %s is left unhomed"
        else:
            self._invalidate_calibration_axis(session)
            ending = "%s is left unhomed where that home stopped"
        self._info("%s cruise threshold dropped: %s. %s; the final back-off is skipped. The threshold "
                   "qualified by the ten checks is still saved, without a cruise threshold" % (
                       axis.upper(), failure, ending % axis.upper()))

    def _full_step_hz(self, axis, speed):
        """Motor full-step frequencies at this speed, from the rail's stepper config."""
        settings = self._status("configfile").get("settings", {})
        rail = self.owner.rails_by_axis[axis]
        steppers = rail.get_steppers() if callable(getattr(rail, "get_steppers", None)) else []
        rates = set()
        for stepper in steppers:
            values = settings.get(stepper.get_name().lower()) if isinstance(settings, dict) else None
            if not isinstance(values, dict):
                continue
            distance, steps = values.get("rotation_distance"), values.get("full_steps_per_rotation", 200)
            if all(type(value) in (int, float) and math.isfinite(value) and value > 0
                   for value in (distance, steps)):
                rates.add(round(speed / distance * steps, 1))
        return sorted(rates)

    def _pre_contact_readings(self):
        """Readings before contact on the discovery and validation homes; worst_g sets the saved threshold."""
        session = self.session
        window = [session["records"][session["candidate_attempt"] - 1]] + session["validation_records"]

        def measured(key):
            return [value if type(value) in (int, float) and math.isfinite(value) else None
                    for value in (record.get(key) for record in window)]

        noise, cruise = measured("noise_g"), measured("cruise_peak_g")
        worst_noise = max((value for value in noise if value is not None), default=None)
        worst_cruise = max((value for value in cruise if value is not None), default=None)
        worst = max((value for value in (worst_noise, worst_cruise) if value is not None), default=None)
        return {"homes": "discovery_and_validation", "noise_g": noise, "cruise_peak_g": cruise,
                "worst_noise_g": worst_noise, "worst_cruise_peak_g": worst_cruise, "worst_g": worst,
                "larger": (None if worst is None or worst_cruise is None else
                           "steady_travel" if worst_cruise >= worst else "start_up")}

    def _pre_contact_margin(self, axis, readings, plan):
        """Those readings against the threshold being saved, and what kept it from the level they ask for."""
        worst, threshold = readings["worst_g"], plan["threshold_g"]
        speed, accel = self._effective_homing_motion(axis)
        return {**readings,
                "threshold_g": threshold, "threshold_fraction": None if worst is None else worst / threshold,
                "warning_fraction": PRE_CONTACT_WARNING_FRACTION,
                "warning": worst is not None and worst >= PRE_CONTACT_WARNING_FRACTION * threshold,
                "margin_factor": CALIBRATION_PRE_CONTACT_FACTOR, "wanted_threshold_g": plan["wanted_g"],
                "threshold_ceiling_g": plan["ceiling_g"], "threshold_bound": plan["bound"],
                "homing_speed_mm_s": speed, "homing_accel_mm_s2": accel,
                "full_step_hz": self._full_step_hz(axis, speed)}

    def _impact_groups_text(self, axis, margin, weakest_peak):
        """Advice only: the ten checks split into weak and much stronger impacts at the same travel.

        Empty unless the margin warning is printed and the weakest impact is what limits the threshold.
        """
        if not margin["warning"] or margin["threshold_bound"] != "weakest_impact":
            return ""
        checks = self.session["validation_records"]
        peaks = [record["impact_peak_g"] for record in checks]
        weak = [peak for peak in peaks if peak <= 2.0 * weakest_peak]
        # Amplitude-limited peaks are lower bounds, so they can only belong further up.
        strong = [peak for peak in peaks if peak >= 4.0 * weakest_peak]
        if len(weak) < 2 or len(strong) < 2 or len(weak) + len(strong) != len(peaks):
            return ""
        return (". Within %.2f mm of travel, %d of the ten checks peaked at %.6g g or less and %d at %.6g g or "
                "more. The weak ones are most likely contacts with the stop, not false triggers, and the strong "
                "ones can be the motor slipping after such a contact went unnoticed. Do not raise %s_threshold "
                "by hand: the motor would push on after a weak contact and lose steps before the stronger "
                "reading triggers" % (self._repeatability_spread(checks), len(weak), max(weak), len(strong),
                                      min(strong), axis))

    def _pre_contact_notice(self, axis, margin, weakest_peak):
        if not margin["warning"]:
            return
        speed, accel = margin["homing_speed_mm_s"], margin["homing_accel_mm_s2"]
        tone = ("%s Hz" % "/".join("%.6g" % rate for rate in margin["full_step_hz"]) if margin["full_step_hz"]
                else "homing_speed / rotation_distance * full_steps_per_rotation")
        startup = "lower homing_accel (now %.6g mm/s^2)" % accel
        steady = ("try a different homing_speed or the notch filter; at %.6g mm/s the motor full-step "
                  "frequency, the usual tone, is %s" % (speed, tone))
        advice = {
            "start_up": "The start-up jolt is the larger one, so ordinary homes can trigger early as the move "
                        "starts; %s and calibrate again." % startup,
            "steady_travel": "The steady-travel vibration is the larger one, so ordinary homes can trigger early "
                             "mid-travel; %s. Calibrate again after the change." % steady,
        }.get(margin["larger"], "Steady travel was not measured, so the larger source is unknown. For a start-up "
                                "jolt, %s; for steady-travel vibration, %s." % (startup, steady))
        if (margin["larger"] == "start_up"
                and margin["worst_cruise_peak_g"] >= margin["warning_fraction"] * margin["threshold_g"]):
            # Less start-up jolt alone would leave the warning in place.
            advice = ("The start-up jolt is the larger one, but both readings are that high, so ordinary homes can "
                      "trigger early as the move starts or mid-travel. For the start-up jolt, %s; for the "
                      "steady-travel vibration, %s. Calibrate again after the change." % (startup, steady))
        # A warning means the raise to margin_factor x the largest reading was stopped short.
        wanted = "%.6g g, %.3g x the largest reading" % (margin["wanted_threshold_g"], margin["margin_factor"])
        if margin["threshold_bound"] == "weakest_impact":
            limit = ("The threshold could not be raised to %s: the impacts are too weak relative to this "
                     "vibration, and the weakest one (%.6g g) limits the saved threshold to %.6g g" % (
                         wanted, weakest_peak, margin["threshold_ceiling_g"]))
            limit += self._impact_groups_text(axis, margin, weakest_peak)
        elif margin["threshold_bound"] == "sensor_range":
            limit = ("The threshold could not be raised to %s: the sensor-range ceiling limits the saved "
                     "threshold to %.6g g" % (wanted, margin["threshold_ceiling_g"]))
        else:
            limit = ("The threshold was not raised to %s: an impact peak was not measured on every home, so "
                     "nothing shows that a higher threshold is still reached" % wanted)
        cruise = margin["worst_cruise_peak_g"]
        self._info("%s calibration margin warning: before contact the discovery and validation homes read up to "
                   "%.6g g over the whole move (steady travel: %s), %.0f%% of the %.6g g threshold being "
                   "saved (warning from %.0f%%). %s %s" % (
                       axis.upper(), margin["worst_noise_g"] if margin["worst_noise_g"] is not None else cruise,
                       "not measured" if cruise is None else "%.6g g" % cruise,
                       100.0 * margin["threshold_fraction"], margin["threshold_g"],
                       100.0 * PRE_CONTACT_WARNING_FRACTION, advice, limit))

    def _qualified_validation_records(self):
        """Recheck the entire current-candidate window before any config writes."""
        session = self.session
        message = ("cannot save calibration without a discovery impact after 20 mm and ten distinct "
                   "current-candidate validation homes with commanded travel spread "
                   "<= %.2f mm" % CALIBRATION_REPEATABILITY_MM)
        if not isinstance(session, dict):
            raise self._error(message)
        axis, threshold = session.get("axis"), session.get("candidate")
        threshold_limit = self._threshold_limit()
        candidate_attempt = session.get("candidate_attempt")
        record_offset = session.get("auto_notch_record_offset", 0) if session.get("auto_notch") else 0
        records, qualified = session.get("records"), session.get("validation_records")
        # Cruise threshold checks follow the window; they never count towards it.
        verification = session.get("cruise_verification")
        checks = [] if verification is None else verification.get("records")
        extra = len(checks) if isinstance(checks, list) else -1
        if session.get("mode") != "calibration" or session.get("state") != "running" \
                or not isinstance(axis, str) or axis not in AXES \
                or session.get("candidate_qualified") is not True \
                or session.get("successes") != REQUIRED_SUCCESSES \
                or not isinstance(threshold, (int, float)) or isinstance(threshold, bool) \
                or not math.isfinite(threshold) or threshold < 0.5 \
                or (threshold_limit is not None and threshold > threshold_limit) \
                or type(candidate_attempt) is not int or candidate_attempt < 1 \
                or type(session.get("attempts")) is not int \
                or not 0 <= extra <= CRUISE_VERIFICATION_HOMES \
                or (verification is not None and (self.gentle_homing or session.get("auto_notch")
                                                  or session.get("beta"))) \
                or session.get("attempts") != candidate_attempt + REQUIRED_SUCCESSES + extra \
                or type(record_offset) is not int or record_offset < 0 \
                or not isinstance(records, list) or len(records) + record_offset != session["attempts"] \
                or candidate_attempt <= record_offset \
                or not isinstance(qualified, list) or len(qualified) != REQUIRED_SUCCESSES \
                or not isinstance(session.get("run_id"), str) or not session["run_id"] \
                or type(session.get("save_config")) is not bool:
            raise self._error(message)
        discovery = records[candidate_attempt - 1 - record_offset]
        window = [discovery] + qualified
        end = len(records) - extra
        if len({id(record) for record in window + checks}) != REQUIRED_SUCCESSES + 1 + extra \
                or any(actual is not expected for actual, expected in
                       zip(qualified + checks, records[end - REQUIRED_SUCCESSES:])):
            raise self._error(message)
        for index, record in enumerate(checks):
            if not isinstance(record, dict) or record.get("axis") != axis \
                    or record.get("run_id") != session["run_id"] \
                    or type(record.get("workflow_attempt")) is not int \
                    or record.get("workflow_attempt") != candidate_attempt + REQUIRED_SUCCESSES + 1 + index \
                    or record.get("workflow_threshold_g") != threshold \
                    or record.get("workflow_phase") != "cruise_verification":
                raise self._error(message)
        for index, record in enumerate(window):
            if not isinstance(record, dict) or record.get("axis") != axis \
                    or record.get("run_id") != session["run_id"] \
                    or type(record.get("workflow_attempt")) is not int \
                    or record.get("workflow_attempt") != candidate_attempt + index \
                    or record.get("workflow_threshold_g") != threshold \
                    or record.get("workflow_phase") != ("discovery" if index == 0 else "validation") \
                    or self._quality(axis, record)[0] != "good":
                raise self._error(message)
        if self.gentle_homing:
            info = self.owner.rails_by_axis[axis].get_homing_info()
            if any(r.get("homing_speed_mm_s") != info.speed
                   or r.get("homing_accel_mm_s2") != self.owner.homing_accel for r in window):
                raise self._error("gentle qualification homes must match the saved speed and acceleration")
        if self._repeatability_spread(qualified) > CALIBRATION_REPEATABILITY_MM:
            raise self._error(message)
        return qualified

    def _save_model(self):
        qualified = self._qualified_validation_records()
        session = self.session
        axis, tested_threshold = session["axis"], session["candidate"]
        minimum = min(r.get("travel_mm_exact", r["travel_mm"]) for r in qualified)
        maximum = max(r.get("travel_mm_exact", r["travel_mm"]) for r in qualified)
        spread = self._repeatability_spread(qualified)
        verification = session.get("cruise_verification")
        if verification is None:
            self._release_terminal_home(axis, qualified[-1])
        elif verification["result"] == "verified":
            self._release_terminal_home(axis, verification["records"][-1])
        elif verification["result"] != "verification_failed":
            raise self._error("cruise threshold check did not finish")
        if session["axis_mapping_context"] != self.owner.noise_sensor_context():
            raise self._error("automatic axis mapping sensor context changed during final release; recalibrate")
        # Final release may yield while its motion completes. Recheck all ten
        # accepted trials before staging any model settings.
        self._qualified_validation_records()
        exact = bool(self.gentle_homing or session.get("auto_notch"))
        weakest_peak = None if exact else self._weakest_impact_peak(qualified)
        # Collected once: the same readings set the saved threshold and its margin report.
        readings = None if exact else self._pre_contact_readings()
        plan = None if exact else self._calibration_threshold_plan(tested_threshold, weakest_peak,
                                                                   readings["worst_g"])
        threshold = tested_threshold if exact else plan["threshold_g"]
        noise_png = None
        if session.get("deferred_noise_result") is not None:
            generation, preflight = self.owner.operation_generation, self.preflight_generation
            snapshot, context = self._noise_snapshot(), self._noise_context()

            def current_noise_report():
                self._check_running(session)
                self._noise_idle_queue()
                if (self.owner.operation_generation != generation
                        or self.preflight_generation != preflight
                        or self._noise_snapshot() != snapshot or self._noise_context() != context):
                    raise self._error("calibration context changed while preparing its stationary noise PNG")

            noise_png = prepare_noise(session["run_id"], session["iterations"],
                                      session["recommendation"], "complete",
                                      renderer=self.renderer, check_running=current_noise_report)
            current_noise_report()
            self._qualified_validation_records()
            # Rendering can yield; the final value must still fit the current
            # sensor headroom, not just the lower threshold used by the trials.
            if not exact:
                plan = self._calibration_threshold_plan(tested_threshold, weakest_peak, readings["worst_g"])
                threshold = plan["threshold_g"]
        self._validate_calibration_threshold(threshold, "saved calibration threshold")
        pre_contact = None if exact else self._pre_contact_margin(axis, readings, plan)
        margin = 0.0 if exact else float(Decimal(str(threshold)) - Decimal(str(tested_threshold)))
        # Below the usual margin: the weakest-impact cap. Above it: the pre-contact raise.
        margin_reduced = not exact and margin < CALIBRATION_THRESHOLD_MARGIN_G - CALIBRATION_MARGIN_TOLERANCE_G
        margin_raised = not exact and margin > CALIBRATION_THRESHOLD_MARGIN_G + CALIBRATION_MARGIN_TOLERANCE_G
        excess = self._travel_excess_summary(axis, qualified)
        effective_speed, effective_accel = self._effective_homing_motion(axis)
        metadata = {"run_id": session["run_id"], **self._model_context(axis),
                    "axis_mapping": self._validate_current_axis_mapping(session["axis_mapping"], axis),
                    "axis_mapping_context": session["axis_mapping_context"],
                    "signal_filter": self._filter_settings(axis),
                    "polarity_policy": POLARITY_POLICY,
                    "signal_quality": [self._signal_metadata(record) for record in qualified],
                    "created_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    "expected_center_travel_mm": self._geometry(axis)[1],
                    "travel_tolerance_fraction": self.travel_tolerance,
                    "min_commanded_travel_mm": minimum,
                    "max_commanded_travel_mm": maximum,
                    "repeatability_spread_mm": spread,
                    "repeatability_limit_mm": CALIBRATION_REPEATABILITY_MM,
                    "calibration_algorithm": SIMPLE_CALIBRATION, "impact_metric": "mapped_axis",
                    "minimum_impact_travel_mm": CALIBRATION_MIN_TRAVEL_MM,
                    "discovery_impact_required": True, "recenter_policy": "selected_axis_midpoint",
                    "travel_plausibility_required": True,
                    "recenter_acceleration_policy": "restored_normal_limit",
                    "onset_g": [r.get("onset_g") for r in qualified],
                    "impact_peak_g": [r.get("impact_peak_g") for r in qualified],
                    "calibration_start_threshold_g": session["start_threshold_g"],
                    "calibration_step_g": session["threshold_step_g"],
                    "tested_threshold_g": tested_threshold,
                    "saved_threshold_g": threshold,
                    "threshold_margin_g": margin,
                    "saved_threshold_tested": exact or threshold == tested_threshold,
                    "calibration_quiet_range_enforced": session["quiet_range_enforced"],
                    "calibration_settle_time_s": session["calibration_settle_time_s"],
                    "recovery": self._calibration_recovery_status(session),
                    "effective_homing_speed_mm_s": effective_speed,
                    "effective_homing_accel_mm_s2": effective_accel,
                    "min_travel_excess_mm": excess["min_mm"],
                    "median_travel_excess_mm": excess["median_mm"],
                    "max_travel_excess_mm": excess["max_mm"],
                    "physical_position_verified": False}
        if not exact:
            metadata.update(weakest_impact_peak_g=weakest_peak, threshold_margin_reduced=margin_reduced,
                            threshold_margin_raised=margin_raised,
                            impact_threshold_fraction=CALIBRATION_IMPACT_FRACTION,
                            pre_contact_margin_factor=CALIBRATION_PRE_CONTACT_FACTOR,
                            pre_contact_worst_g=readings["worst_g"],
                            pre_contact_margin=copy.deepcopy(pre_contact))
        if self.gentle_homing:
            metadata.update(gentle_homing=True, gentle_motion_noise=copy.deepcopy(session["gentle_motion_noise"]),
                            center_tolerance_mm=GENTLE_CENTER_TOLERANCE_MM,
                            max_commanded_post_trigger_mm=GENTLE_MAX_POST_TRIGGER_MM,
                            recenter_acceleration_policy="qualified_homing_acceleration")
        metadata["runtime_threshold_setting"] = {
            "version": 1, "section": self.config.get_name(), "option": axis + "_threshold",
            "threshold_g": threshold, "run_id": session["run_id"]}
        if session.get("noise_seed") is not None:
            metadata["stationary_noise_seed"] = dict(session["noise_seed"])
        if session.get("stationary_noise") is not None:
            metadata["stationary_noise_measurement"] = dict(session["stationary_noise"])
        cruise = session.get("cruise_threshold_calibration")
        if cruise is not None:
            metadata["cruise_threshold_calibration"] = copy.deepcopy(cruise)
            if cruise["result"] == "verified":
                metadata["cruise_threshold_g"] = cruise["candidate_g"]
        if metadata["signal_filter"]["type"] != "disabled":
            rates = [r.get("signal_filter", {}).get("sample_rate_hz") for r in qualified]
            if (any(type(rate) not in (int, float) or not math.isfinite(rate) or rate <= 0 for rate in rates)
                    or any(any(r.get("signal_filter", {}).get(key) != value
                               for key, value in metadata["signal_filter"].items()) for r in qualified)
                    or any(abs(rate / rates[0] - 1) > 0.02 for rate in rates)):
                raise self._error("qualified notch homes do not have a consistent sensor sample rate")
            metadata["filter_sample_rate_hz"] = rates[0]
        encoded_metadata = json.dumps(metadata, separators=(",", ":"), allow_nan=False)
        # That notice advises a lower homing_speed; the two-group text of the margin warning the opposite.
        if pre_contact is None or not self._impact_groups_text(axis, pre_contact, weakest_peak):
            self._travel_excess_notice(axis, excess, "validation homes")
        if pre_contact is not None:
            self._pre_contact_notice(axis, pre_contact, weakest_peak)
        if session.get("auto_notch"):
            session["auto_notch_controller"].complete(session, metadata, qualified, noise_png)
            return
        configfile = self.printer.lookup_object("configfile")
        recovery = session.get("accuracy_recovery")
        encoded_threshold = "%.17g" % threshold
        staged = getattr(self, "staged_filter_axes", set())
        if not hasattr(self, "staged_filter_axes") and self.model is not None:
            staged = {a for a in self.model.thresholds
                      if self.model.metadata[a].get("signal_filter", {}).get("type", "disabled") != "disabled"}
        staged = set(staged)
        if metadata["signal_filter"]["type"] == "disabled":
            staged.discard(axis)
        else:
            staged.add(axis)
        staged_metadata = {axis: metadata}
        entries = [(self.model_section, "version", "2" if staged else "1"),
                   (self.model_section, axis + "_threshold", encoded_threshold),
                   (self.model_section, axis + "_successes", str(REQUIRED_SUCCESSES)),
                   (self.model_section, axis + "_metadata", encoded_metadata)]
        conflict = session.get("axis_mapping_peer_conflict")
        if conflict is not None:
            other = conflict["axis"]
            if self._staged_or_saved_metadata(other) != conflict["metadata"]:
                raise self._error("other-axis model changed during automatic mapping; restart calibration")
            invalidated = copy.deepcopy(conflict["metadata"])
            invalidated["axis_mapping_invalidated"] = {
                "reason": "sensor orientation changed or channel reassigned by qualified opposite-axis calibration",
                "by_axis": axis, "by_run_id": session["run_id"]}
            staged_metadata[other] = invalidated
            entries.append((self.model_section, other + "_metadata",
                            json.dumps(invalidated, separators=(",", ":"), allow_nan=False)))
        entries.append((self.config.get_name(), axis + "_threshold", encoded_threshold))
        result = {"result": "calibrated", "axis": axis, "threshold_g": threshold,
                  "impact_metric": "mapped_axis", "axis_mapping": metadata["axis_mapping"],
                  "tested_threshold_g": tested_threshold, "saved_threshold_g": threshold,
                  "threshold_margin_g": metadata["threshold_margin_g"],
                  "saved_threshold_tested": metadata["saved_threshold_tested"],
                  "travel_excess_mm": excess,
                  "successes": REQUIRED_SUCCESSES, "model": self.model_name,
                  "run_id": session["run_id"], "save_config": session["save_config"],
                  "repeatability_spread_mm": spread,
                  "repeatability_limit_mm": CALIBRATION_REPEATABILITY_MM,
                  "algorithm": SIMPLE_CALIBRATION, "restarts": session["restarts"],
                  "cruise_threshold_g": metadata.get("cruise_threshold_g")}
        if cruise is not None:
            result["cruise_threshold_calibration"] = copy.deepcopy(cruise)
        if self.gentle_homing:
            result.update(gentle_homing=True, gentle_motion_noise=metadata["gentle_motion_noise"])
        else:
            result.update(weakest_impact_peak_g=weakest_peak, threshold_margin_reduced=margin_reduced,
                          threshold_margin_raised=margin_raised,
                          pre_contact_margin_factor=CALIBRATION_PRE_CONTACT_FACTOR,
                          pre_contact_worst_g=readings["worst_g"],
                          pre_contact_margin=copy.deepcopy(pre_contact))
        if recovery is not None:
            result.update(accuracy_recovery=dict(recovery), source_accuracy=session["source_accuracy"])
        save = session["save_config"]
        self._finish(result)
        # Complete stream/motion cleanup before staging threshold and mapping as
        # one qualified pair. A failed cleanup must not replace a pending model.
        rollback_target = None
        try:
            if self.calibration_config_save is None:
                self.calibration_config_save = CalibrationConfigSave(self.printer, self.config.get_name())
            rollback_target = self.calibration_config_save.register_threshold(axis, encoded_threshold)
            self._stage_model_settings(configfile, entries)
        except Exception as exc:
            if rollback_target is not None:
                rollback_target()
            self.last_result.update(result="aborted", save_config=False,
                                    reason="calibration model staging failed: %s" % exc)
            raise
        self.staged_filter_axes = staged
        self.pending_model_metadata.update(copy.deepcopy(staged_metadata))
        if conflict is not None:
            self.last_result["invalidated_axis"] = conflict["axis"]
            self._info("%s saved mapping was invalidated by the new %s mapping; recalibrate %s "
                       "before ordinary homing" % (conflict["axis"].upper(), axis.upper(), conflict["axis"].upper()))
        if self.gentle_homing:
            self._info("%s gentle model: staging the tested %.12g g threshold after ten homes "
                       "with a commanded travel spread of %s mm" % (axis.upper(), threshold, spread))
        else:
            if margin_reduced:
                self._info("%s weakest qualifying impact peaked at %.6g g; the %.1f g margin was reduced to "
                           "%.6g g so the saved threshold %.12g g stays at or below %.0f%% of that peak "
                           "(never below the tested %.12g g)" % (
                               axis.upper(), weakest_peak, CALIBRATION_THRESHOLD_MARGIN_G, margin, threshold,
                               CALIBRATION_IMPACT_FRACTION * 100.0, tested_threshold))
            if margin_raised:
                allows = ("the sensor range allows" if plan["bound"] == "sensor_range" else
                          "the weakest impact (%.6g g) allows" % weakest_peak)
                times = "%.3g x that reading" % CALIBRATION_PRE_CONTACT_FACTOR
                reached = threshold >= plan["wanted_g"] - CALIBRATION_MARGIN_TOLERANCE_G
                self._info("%s read up to %.6g g before contact, so the saved threshold is %.12g g%s instead of "
                           "the tested %.12g g + %.1f g; %s" % (
                               axis.upper(), readings["worst_g"], threshold, ", %s," % times if reached else "",
                               tested_threshold, CALIBRATION_THRESHOLD_MARGIN_G,
                               "%s up to %.6g g" % (allows, plan["ceiling_g"]) if reached else
                               "%s is %.6g g, but %s only up to %.6g g" % (
                                   times, plan["wanted_g"], allows, plan["ceiling_g"])))
            self._info("%s model %s: ten qualified homes tested at %.12g g with commanded "
                       "travel spread %s mm <= %.2f mm and travel %+.3f/%+.3f/%+.3f mm (min/median/max) "
                       "beyond the midpoint-to-stop distance; staging %.12g g "
                       "(tested threshold + %.6g g). %s %s" % (
                           axis.upper(), self.model_name, tested_threshold, spread, CALIBRATION_REPEATABILITY_MM,
                           excess["min_mm"], excess["median_mm"], excess["max_mm"], threshold, margin,
                           "The saved threshold was not tested by those homes." if threshold != tested_threshold
                           else "The saved threshold is the tested one.",
                           "The calibrated %s_threshold and model become active after SAVE_CONFIG and restart." % axis))
            if "cruise_threshold_g" in metadata:
                self._info("%s cruise threshold %.12g g passed %d homes (commanded travel %.3f..%.3f mm) and is "
                           "saved with the model; an explicit %s_cruise_threshold or cruise_threshold in "
                           "[%s] overrides it" % (
                               axis.upper(), metadata["cruise_threshold_g"], cruise["verification_homes"],
                               cruise["min_commanded_travel_mm"], cruise["max_commanded_travel_mm"], axis,
                               self.config.get_name()))
        if save:
            if recovery is not None:
                self._info("After SAVE_CONFIG succeeds and Klipper restarts, release and manually center XY, "
                           "then rerun: %s" % recovery["rerun_command"])
            self._info("Saving model to printer.cfg SAVE_CONFIG block; Klipper will restart")
            try:
                self.gcode.run_script_from_command("SAVE_CONFIG")
            except Exception as exc:
                self.last_result["result"] = "save_failed"
                self.last_result["save_config"] = False
                if recovery is not None:
                    self.last_result["reason"] = "Recovery calibration passed, but SAVE_CONFIG failed: %s" % exc
                    self._info("Recovery calibration passed, but SAVE_CONFIG failed; persistence and restart "
                               "were not confirmed. Resolve the reported save error before rerunning accuracy")
                raise
        else:
            self._info("Threshold and model staged only. Homing, including ACCEL_HOMING_TEST and G28, keeps "
                       "using the previous %s threshold until you run SAVE_CONFIG and Klipper restarts" % axis.upper())
        if noise_png is not None:
            try:
                # Qualification, motion cleanup and any required SAVE_CONFIG
                # have succeeded. Publishing already-rendered bytes does not
                # yield back to the reactor during a requested restart.
                paths = publish_noise(self.charts_directory, noise_png)
                self.last_result["stationary_noise"]["summary_paths"] = dict(paths)
                self._announce_pngs(paths, "Stationary noise", self.last_result)
            except Exception as exc:
                self.last_result["chart_error"] = str(exc)
                logging.exception("accel_homing: qualified calibration noise PNG publication failed")

    @staticmethod
    def _stage_model_settings(configfile, entries):
        """Stage synchronously; preserve stock Klipper/Kalico pending data on failure."""
        autosave = getattr(configfile, "autosave", None)
        parser = getattr(autosave, "fileconfig", None)
        snapshot = None
        if isinstance(parser, configparser.RawConfigParser):
            # Modern Klipper owns these fields on ConfigAutoSave; Kalico and
            # older Klipper own them on PrinterConfig itself.
            state = (autosave if hasattr(autosave, "status_save_pending")
                     and hasattr(autosave, "save_config_pending") else configfile)
            snapshot = (copy.deepcopy(parser), copy.deepcopy(state.status_save_pending),
                        state.save_config_pending)
        try:
            # Native configfile.set does not yield to the reactor.
            for section, option, value in entries:
                configfile.set(section, option, value)
        except Exception:
            if snapshot is not None:
                autosave.fileconfig, state.status_save_pending, state.save_config_pending = snapshot
            raise

    def _weakest_impact_peak(self, qualified):
        """Smallest impact peak of the discovery and ten validation homes, or None if any is missing."""
        session = self.session
        offset = session.get("auto_notch_record_offset", 0) if session.get("auto_notch") else 0
        discovery = session["records"][session["candidate_attempt"] - 1 - offset]
        peaks = [record.get("impact_peak_g") for record in [discovery] + list(qualified)]
        if any(type(peak) not in (int, float) or not math.isfinite(peak) for peak in peaks):
            return None
        return min(peaks)

    def _calibration_threshold_plan(self, tested_threshold, weakest_peak=None, worst_pre_contact=None):
        """Saved threshold of ordinary calibration, with the level and ceiling of its pre-contact raise."""
        # Always derive from the qualified candidate, never from an earlier
        # saved/staged value. Trial records continue to describe that candidate.
        threshold = float(Decimal(str(tested_threshold)) + Decimal(str(CALIBRATION_THRESHOLD_MARGIN_G)))
        if (not math.isfinite(threshold)
                or not math.isclose(threshold - tested_threshold, CALIBRATION_THRESHOLD_MARGIN_G,
                                    rel_tol=1e-12, abs_tol=0.0)):
            raise self._error("saved calibration threshold must preserve the full finite +0.5 g margin")
        wanted = (None if worst_pre_contact is None else
                  float(Decimal(str(CALIBRATION_PRE_CONTACT_FACTOR)) * Decimal(str(worst_pre_contact))))
        # Without a known weakest impact nothing proves a higher value is still reached.
        ceiling, bound = None, "impact_unknown"
        if weakest_peak is not None:
            # Peaks of amplitude-limited samples are lower bounds, so this stays conservative.
            ceiling, bound = max(tested_threshold, CALIBRATION_IMPACT_FRACTION * weakest_peak), "weakest_impact"
            threshold = min(threshold, ceiling)
            limit = self._threshold_limit()
            if limit is not None and limit < ceiling:
                ceiling, bound = limit, "sensor_range"
            if wanted is not None:
                # Only ever a raise: never below the value the margin and the impact cap give alone.
                threshold = max(threshold, min(wanted, ceiling))
        self._validate_calibration_threshold(threshold, "saved calibration threshold (tested threshold + 0.5 g)")
        return {"threshold_g": threshold, "wanted_g": wanted, "ceiling_g": ceiling, "bound": bound}

    def _calibration_saved_threshold(self, tested_threshold, weakest_peak=None, worst_pre_contact=None):
        return self._calibration_threshold_plan(tested_threshold, weakest_peak, worst_pre_contact)["threshold_g"]

    def cmd_CALIBRATE(self, gcmd):
        notch = gcmd.get("NOTCH", None)
        if gcmd.get("CONTACT_ONLY", None) is not None and str(notch).strip().upper() != "AUTO":
            raise gcmd.error("CONTACT_ONLY requires NOTCH=AUTO to capture the diagnostic ZIP")
        if notch is not None or (self.gentle_homing and self.session is None):
            if notch is not None and str(notch).strip().upper() != "AUTO":
                raise gcmd.error("NOTCH must be AUTO when specified")
            if __package__:
                from .accel_homing_backends import load_companion_module
            else:
                from accel_homing_backends import load_companion_module
            load_companion_module("accel_homing_auto").AutoNotchCalibration(self).run(gcmd)
            return
        if self.session is None:
            self._clear_noise_seeds()
        axis = gcmd.get("AXIS", "").lower()
        if axis not in AXES:
            raise gcmd.error("AXIS must be X or Y")
        self._require_centered(gcmd)
        session = self.session
        if session is not None:
            if session["mode"] != "calibration" or session["axis"] != axis \
                    or session.get("state") != "waiting":
                raise gcmd.error("A workflow is already active; resume calibration on its "
                                 "same axis or use ACCEL_HOMING_CANCEL first")
            if gcmd.get("SAVE_CONFIG", None) is not None and bool(gcmd.get_int(
                    "SAVE_CONFIG", minval=0, maxval=1)) != session["save_config"]:
                raise gcmd.error("SAVE_CONFIG cannot change while resuming calibration")
            self._calibration_grid(gcmd, session)
            self._continue_calibration()
            return
        grid = self._calibration_grid(gcmd)
        self._begin(gcmd, "calibration", axis, calibration_grid=grid)
        self._run_calibration()

    def _run_calibration(self):
        session = self.session
        try:
            snapshot, generation = self._snapshot(), self.owner.operation_generation
            self._chart_preflight()
            self._check_running(session)
            if self._snapshot() != snapshot or self.owner.operation_generation != generation:
                raise self._error("printer state changed before automatic mapping; manually recenter and retry")
            self._calibration_axis_mapping(session)
            self._gentle_collect_motion_noise(session)
            self._calibration_noise_preflight(session)
            self._calibrate_trials()
        except Exception as exc:
            if self.session is session:
                export_pending = bool(session.get("_axis_mapping_failure_evidence"))
                if export_pending:
                    # Keep the aborted, finishing session reserved while the
                    # renderer yields; no new workflow may start motion.
                    session["axis_mapping_export_pending"] = True
                try:
                    self._finish({"result": "aborted", "reason": str(exc)},
                                 release=(session["mode"] == "calibration"
                                          and session.get("axis_touched", False)
                                          and not session.get("early_return_cleanup", False)
                                          and not session.get("axis_only_cleanup", False)))
                    if export_pending:
                        self._export_axis_mapping_failure(session)
                finally:
                    if export_pending:
                        if session.pop("_axis_mapping_failure_evidence", None) is not None:
                            self.last_result["axis_mapping_diagnostics"]["export_skipped"] = \
                                "workflow cleanup did not complete"
                        session.pop("axis_mapping_export_pending", None)
                        if self.session is session:
                            self.session = None
            raise

    def _export_axis_mapping_failure(self, session):
        """Publish retained inference evidence only after motion cleanup."""
        evidence = session.pop("_axis_mapping_failure_evidence")
        diagnostic = self.last_result["axis_mapping_diagnostics"]
        if session.get("axis_mapping_cleanup_errors"):
            diagnostic["export_skipped"] = "automatic mapping cleanup did not complete"
            return
        if (self._axis_mapping_stream_active() or self.owner.homing_active
                or self.owner.attempt is not None or getattr(self.owner, "pending_move", None) is not None):
            diagnostic["export_skipped"] = "capture or motion ownership remained active after cleanup"
            return
        try:
            paths = write_axis_mapping_failure(self.charts_directory, session["axis"],
                                               evidence["passes"], copy.deepcopy(diagnostic),
                                               renderer=self.renderer)
            diagnostic["paths"] = dict(paths)
            for key in ("chart_error", "archive_error"):
                if paths.get(key):
                    diagnostic[key] = str(paths[key])[:384]
            evidence_path = paths.get("axis_mapping_zip") or paths.get("axis_mapping_json")
            if evidence_path:
                self._info("Automatic mapping failure evidence: %s" % evidence_path)
        except Exception as exc:
            diagnostic["export_error"] = str(exc)[:384]
            logging.exception("accel_homing: automatic mapping failure evidence export failed")

    def _axis_mapping_stream_active(self):
        owner = self.owner
        return bool(getattr(owner, "stream_on", False)
                    or getattr(getattr(owner, "backend", None), "active", False)
                    or any(getattr(owner, name, None) is not None for name in (
                        "noise_session", "noise_window", "beta_motion_capture", "beta_capture", "capture_batches")))

    def _axis_mapping_reset_closed_fault(self, session):
        """Retire one inactive latch before setup; later faults are always fatal."""
        owner = self.owner
        if getattr(owner, "sensor_fault", None) is None:
            return
        lock = getattr(owner, "sensor_fault_lock", None)
        if lock is None:
            return  # Without the fault lock, preserve the latch and fail closed.
        self._check_running(session)
        with lock:
            if (self._axis_mapping_stream_active() or owner.homing_active
                    or any(getattr(owner, name, None) is not None for name in (
                        "attempt", "pending_move", "capture_attempt"))):
                return
            shared = getattr(owner, "_noise_shared_client", None)
            if (not callable(shared) or shared()
                    or getattr(getattr(owner, "helper", None), "_stream_en", False)):
                return
            fault = owner.sensor_fault
            if fault is not None:
                session["axis_mapping_previous_fault"] = fault
                session["_axis_mapping_previous_timing_fault"] = getattr(owner, "sample_timing_fault", None)
                session["axis_mapping_previous_fault_cleared"] = True
                owner.sensor_fault = None

    def _axis_mapping_note_failure(self, session, reason):
        """Freeze the first fault while window evidence still exists."""
        if session.get("axis_mapping_diagnostics") is not None:
            return
        owner, backend = self.owner, getattr(self.owner, "backend", None)
        window = getattr(owner, "noise_window", None)
        timing = getattr(owner, "sample_timing_fault", None)
        previous_timing = session.get("_axis_mapping_previous_timing_fault")
        diagnostic = {"version": 1, "axis": session.get("axis"),
                      "phase": session.get("axis_mapping_phase", "preflight"), "reason": reason,
                      "sensor_fault": getattr(owner, "sensor_fault", None),
                      "backend_fault": getattr(backend, "fault", None),
                      "previous_closed_stream_fault": session.get("axis_mapping_previous_fault"),
                      "previous_fault_cleared": session.get("axis_mapping_previous_fault_cleared", False),
                      "capture_started": session.get("axis_mapping_capture_started", False),
                      "stream_active": self._axis_mapping_stream_active(),
                      "noise_session_active": getattr(owner, "noise_session", None) is not None,
                      "moving_capture_active": getattr(owner, "beta_motion_capture", None) is not None,
                      "operation_generation": owner.operation_generation,
                      "expected_operation_generation": session.get("axis_mapping_generation"),
                      "last_sample_age_s": getattr(backend, "last_age", None),
                      "observed_rate_hz": getattr(backend, "observed_rate", None),
                      "sample_timing_fault": timing if timing is not previous_timing else None,
                      "previous_closed_stream_timing_fault": previous_timing,
                      "window_fault_details": window.get("fault_details") if isinstance(window, dict) else None}
        budget = [96]
        def bounded(value, depth=0):
            budget[0] -= 1
            if budget[0] < 0 or depth > 4:
                return "truncated"
            if value is None or type(value) in (bool, int):
                return value
            if isinstance(value, float):
                return value if math.isfinite(value) else None
            if isinstance(value, str):
                return value[:384]
            if isinstance(value, dict):
                return {str(key)[:64]: bounded(item, depth + 1)
                        for key, item in list(value.items())[:24]}
            if isinstance(value, (tuple, list)):
                return [bounded(item, depth + 1) for item in value[:8]]
            return type(value).__name__
        session["axis_mapping_diagnostics"] = bounded(diagnostic)

    def _axis_mapping_error(self, session, reason):
        self._axis_mapping_note_failure(session, reason)
        return self._error("automatic axis mapping failed during %s: %s" % (
            session.get("axis_mapping_phase", "preflight"), reason))

    def _axis_mapping_check(self, session):
        try:
            self._check_running(session)
        except Exception as exc:
            raise self._axis_mapping_error(session, str(exc)) from exc
        if session.get("finishing"):
            raise self._axis_mapping_error(session, session.get("finish_interrupted", "workflow is finishing"))
        if self.owner.operation_generation != session["axis_mapping_generation"]:
            raise self._axis_mapping_error(session, "operation generation changed (motors released or workflow interrupted)")
        try:
            changed = self.owner.noise_sensor_context() != session["axis_mapping_context"]
        except Exception as exc:
            raise self._axis_mapping_error(session, "sensor context unavailable: %s" % exc) from exc
        if changed:
            raise self._axis_mapping_error(session, "sensor context changed")
        active = self._axis_mapping_stream_active()
        if active:
            session["axis_mapping_capture_started"] = True
        fault = getattr(self.owner, "sensor_fault", None)
        if fault is not None:
            raise self._axis_mapping_error(session, "accelerometer fault: %s" % fault)

    def _axis_mapping_plan(self, axis):
        """A bounded central stroke; it does not change configured homing speed."""
        toolhead = self.owner.toolhead
        for name in ("start_beta_motion_capture", "stop_beta_motion_capture", "_enable_motors", "_set_accel"):
            if not callable(getattr(self.owner, name, None)):
                raise self._error("automatic axis mapping requires capture capability %s before motion" % name)
        extractor = self._beta_extractor()
        current_helper, current_context = self._beta_current_context(axis)
        velocity, original_accel = toolhead.get_max_velocity()
        low, high = self.owner.rails_by_axis[axis].get_range()
        center = (low + high) * .5
        distance = min(15., (high - low) * .125)
        speed, accel = min(20., velocity, self.reposition_speed), min(500., original_accel)
        status = toolhead.get_status(self.reactor.monotonic())
        ratio = status.get("minimum_cruise_ratio", getattr(toolhead, "min_cruise_ratio", None))
        if ratio is None and hasattr(toolhead, "max_accel_to_decel"):
            ratio = 1. - toolhead.max_accel_to_decel / original_accel
        if (not all(type(value) in (int, float) and math.isfinite(value) and value > 0
                    for value in (distance, velocity, original_accel, speed, accel))
                or type(ratio) not in (int, float) or not math.isfinite(ratio) or not 0 <= ratio < 1
                or not low < center - distance < center + distance < high):
            raise self._error("automatic axis mapping cannot establish a bounded central motion plan")
        if distance <= speed * speed / (accel * (1. - ratio)):
            raise self._error("automatic axis mapping central stroke cannot include acceleration, cruise and braking")
        return {"axis": axis, "center_mm": center, "distance_mm": distance,
                "effective_speed_mm_s": speed, "effective_accel_mm_s2": accel,
                "original_accel_mm_s2": original_accel, "minimum_duration_s": distance / speed + speed / accel,
                "extractor": extractor, "current_helper": current_helper,
                "driver_current_context": current_context}

    def _calibration_axis_mapping(self, session):
        """Use an explicit sensor declaration or learn a signed channel."""
        axis, toolhead = session["axis"], self.owner.toolhead
        continuation = bool(session.get("accuracy_recovery"))
        self._preflight([axis], continuation=continuation)
        self._require_unhomed_xy()
        session.update(state="mapping", axis_mapping_generation=self.owner.operation_generation,
                       axis_mapping_context=self.owner.noise_sensor_context(), axis_mapping_phase="preflight",
                       axis_mapping_capture_started=False)
        self._axis_mapping_reset_closed_fault(session)
        self._axis_mapping_check(session)
        configured = getattr(self.owner, "configured_axis_mapping", None)
        mapping = configured(axis) if callable(configured) else None
        if mapping is not None:
            try:
                mapping = self._validate_current_axis_mapping(mapping, axis)
            except (TypeError, ValueError) as exc:
                raise self._axis_mapping_error(session, str(exc)) from exc
            self._axis_mapping_peer_conflict(session, mapping)
            self._axis_mapping_check(session)
            session.update(axis_mapping=mapping, axis_mapping_phase="qualified", state="starting")
            declaration = mapping["configuration"]
            self._info("%s uses explicitly configured [%s] %s: %s; automatic mapping strokes skipped" % (
                axis.upper(), declaration["sensor_section"], declaration["option"],
                ", ".join(declaration["axes_map"])))
            return
        plan = self._axis_mapping_plan(axis)
        index, kin = AXES[axis], toolhead.get_kinematics()
        original_position, original_limit = toolhead.get_position()[index], kin.limits[index]
        current_attempted = completed = False
        failure, token, passes = None, None, []
        self._info("Automatically mapping %s using +%.3f/-%.3f mm central strokes at %.3f mm/s "
                   "and %.3f mm/s^2; the manually confirmed center is assumed" % (
                       axis.upper(), plan["distance_mm"], plan["distance_mm"],
                       plan["effective_speed_mm_s"], plan["effective_accel_mm_s2"]))
        try:
            session["axis_mapping_phase"] = "center_frame"
            position = toolhead.get_position()
            position[index] = plan["center_mm"]
            toolhead.set_position(position)
            self._axis_mapping_check(session)
            kin.limits[index] = self.owner.rails_by_axis[axis].get_range()
            session["axis_mapping_phase"] = "mapping_acceleration"
            self.owner._set_accel(plan["effective_accel_mm_s2"])
            self._axis_mapping_check(session)
            session["axis_mapping_phase"] = "motor_enable"
            self.owner._enable_motors(axis)
            self._axis_mapping_check(session)
            if plan["current_helper"] is not None:
                session["axis_mapping_phase"] = "homing_current"
                current_attempted = True
                plan["current_helper"]([axis], True)
                self._axis_mapping_check(session)
            session["axis_mapping_phase"] = "motor_settle"
            toolhead.wait_moves()
            self._axis_mapping_check(session)
            for direction in (1, -1):
                session["axis_mapping_phase"] = "reference_positive" if direction > 0 else "reference_negative"
                token = self.owner.start_beta_motion_capture(lambda: self._axis_mapping_check(session))
                # A completed start owns fresh evidence even when an adapter
                # does not expose its live stream state to this workflow.
                session["axis_mapping_capture_started"] = True
                self._axis_mapping_check(session)
                rate = token.get("sample_rate_hz")
                duration = plan["minimum_duration_s"] + 1. + 2. * self.owner.stream_timeout
                if (type(rate) not in (int, float) or not math.isfinite(rate) or rate <= 0
                        or not math.isfinite(duration * rate)
                        or math.ceil(duration * rate) >= self.owner.capture_limit):
                    raise self._error("automatic axis mapping exceeds validated capture capacity")
                start = toolhead.get_last_move_time()
                target = [None, None, None]
                target[index] = plan["center_mm"] + direction * plan["distance_mm"]
                session["axis_mapping_phase"] = "positive_stroke" if direction > 0 else "negative_stroke"
                toolhead.manual_move(target, plan["effective_speed_mm_s"])
                self._axis_mapping_check(session)
                end = toolhead.get_last_move_time()
                token["motion_end_time_s"] = end
                toolhead.wait_moves()
                self._axis_mapping_check(session)
                segments = self._beta_profile(dict(plan, target_mm=target[index]), start, end,
                                               token["capture_cutoff_time_s"])
                closing, token = token, None
                session["axis_mapping_phase"] = "capture_positive" if direction > 0 else "capture_negative"
                capture = self.owner.stop_beta_motion_capture(closing, lambda: self._axis_mapping_check(session))
                if session.get("auto_notch"):
                    session["auto_notch_controller"].retain_debug_capture(
                        session, "mapping", 1 if direction > 0 else 2, capture,
                        record={"direction": direction, "segments": segments})
                self._axis_mapping_check(session)
                rows = capture.get("samples", ())
                if (capture.get("fault") or capture.get("dropped") or capture.get("amplitude_limited")
                        or capture.get("raw_samples_validated") is not True or len(rows) < 2
                        or capture.get("sensor_context") != session["axis_mapping_context"]
                        or rows[0][0] > segments[0]["start_time_s"] + 2. / rate
                        or rows[-1][0] < end - 1. / rate):
                    raise self._error("automatic axis mapping capture is incomplete, clipped or changed context")
                passes.append({"direction": direction, "capture": capture, "segments": segments})
                session["axis_mapping_phase"] = "return_to_center"
                target[index] = plan["center_mm"]
                toolhead.manual_move(target, plan["effective_speed_mm_s"])
                self._axis_mapping_check(session)
                toolhead.wait_moves()
                self._axis_mapping_check(session)
                if self.calibration_settle_time:
                    toolhead.dwell(self.calibration_settle_time)
                    self._axis_mapping_check(session)
                    toolhead.wait_moves()
                    self._axis_mapping_check(session)
            session["axis_mapping_phase"] = "inference"
            inference_diagnostics = {}
            try:
                mapping = validate_axis_mapping(infer_axis_mapping(
                    axis, passes, diagnostics=inference_diagnostics), axis)
            except Exception as exc:
                # Both subscriptions are closed and both central returns have
                # completed. Keep exact configured-stream g rows for replay;
                # only the bounded inference report enters console status.
                session["_axis_mapping_failure_evidence"] = {"passes": copy.deepcopy(passes)}
                self._axis_mapping_note_failure(session, str(exc))
                session["axis_mapping_diagnostics"].update(
                    inference=copy.deepcopy(inference_diagnostics),
                    sensor_context=copy.deepcopy(session["axis_mapping_context"]),
                    plan={**{key: plan[key] for key in (
                        "axis", "center_mm", "distance_mm", "effective_speed_mm_s",
                        "effective_accel_mm_s2", "original_accel_mm_s2", "minimum_duration_s")},
                          "driver_current_context": copy.deepcopy(plan["driver_current_context"]),
                          "homing_current_applied": bool(current_attempted),
                          "calibration_settle_time_s": self.calibration_settle_time})
                raise
            self._axis_mapping_peer_conflict(session, mapping)
            self._axis_mapping_check(session)
            completed = True
        except Exception as exc:
            failure = exc
            self._axis_mapping_note_failure(session, str(exc))
            if "automatic axis mapping failed during " in str(exc):
                raise
            raise self._axis_mapping_error(session, str(exc)) from exc
        finally:
            session["axis_mapping_phase"] = "cleanup"
            cleanup_errors = []
            if token is not None:
                try:
                    partial_capture = self.owner.stop_beta_motion_capture(token, lambda: self._axis_mapping_check(session))
                    if session.get("auto_notch"):
                        session["auto_notch_controller"].retain_debug_capture(
                            session, "mapping-partial", 1 if direction > 0 else 2, partial_capture,
                            record={"phase": session.get("axis_mapping_phase")})
                except Exception as exc:
                    cleanup_errors.append("capture: %s" % exc)
            if current_attempted:
                try:
                    plan["current_helper"]([axis], False)
                except Exception as exc:
                    cleanup_errors.append("homing current: %s" % exc)
            try:
                self.owner._set_accel(plan["original_accel_mm_s2"])
                if completed and not cleanup_errors:
                    self._axis_mapping_check(session)
                    position = toolhead.get_position()
                    position[index] = original_position
                    toolhead.set_position(position)
                    self._axis_mapping_check(session)
            except Exception as exc:
                cleanup_errors.append("acceleration/frame: %s" % exc)
            finally:
                kin.limits[index] = original_limit
            if cleanup_errors:
                session["axis_mapping_cleanup_errors"] = cleanup_errors
                if session.get("axis_mapping_diagnostics") is not None:
                    session["axis_mapping_diagnostics"]["cleanup_errors"] = list(cleanup_errors)
                if failure is None:
                    session["axis_mapping_phase"] = "cleanup"
                    raise self._axis_mapping_error(session, "automatic axis mapping cleanup failed: " + "; ".join(cleanup_errors))
        self._axis_mapping_check(session)
        session.update(axis_mapping=mapping, axis_mapping_phase="qualified", state="starting")
        self._info("%s mapped to configured sensor %s%s; bidirectional free-motion evidence qualified" % (
            axis.upper(), "+" if mapping["sign"] > 0 else "-", "XYZ"[mapping["source_axis"]]))

    def _axis_mapping_peer_conflict(self, session, mapping):
        axis = session["axis"]
        other = "y" if axis == "x" else "x"
        metadata = self._staged_or_saved_metadata(other)
        previous = self._staged_or_saved_metadata(axis)
        orientation_changed = False
        if (previous is not None and previous.get("impact_metric") == "mapped_axis"
                and not previous.get("axis_mapping_invalidated")
                and previous.get("axis_mapping_context") == session["axis_mapping_context"]):
            old_map = validate_axis_mapping(previous.get("axis_mapping"), axis)
            orientation_changed = any(old_map[key] != mapping[key] for key in ("source_axis", "sign"))
        if (metadata is not None and metadata.get("impact_metric") == "mapped_axis"
                and not metadata.get("axis_mapping_invalidated")
                and metadata.get("axis_mapping_context") == session["axis_mapping_context"]
                and (orientation_changed or
                     validate_axis_mapping(metadata.get("axis_mapping"), other)["source_axis"] == mapping["source_axis"])):
            session["axis_mapping_peer_conflict"] = {"axis": other, "metadata": copy.deepcopy(metadata)}

    def _beta_extractor(self):
        report = self.printer.lookup_object("motion_report", None)
        for name in ("dtrapqs", "trapqs"):
            queues = getattr(report, name, {})
            queue = queues.get("toolhead") if isinstance(queues, dict) else None
            extractor = getattr(queue, "extract_trapq", None)
            if callable(extractor):
                return extractor
        raise self._error("Beta requires the actual toolhead motion_report trapq extractor before motion")

    def _beta_current_context(self, axis, purpose="Beta"):
        settings = self._status("configfile").get("settings", {})
        steppers = {stepper.get_name() for stepper in self.owner.toolhead.get_kinematics().get_steppers()
                    if stepper.is_active_axis(axis)}
        configured = {}
        changed = False
        for name, values in (settings.items() if isinstance(settings, dict) else ()):
            if name.split(" ", 1)[-1] not in steppers or not isinstance(values, dict):
                continue
            currents = {key: values[key] for key in ("run_current", "hold_current", "homing_current")
                        if key in values}
            if currents:
                configured[name] = currents
                if values.get("homing_current") is not None \
                        and values.get("homing_current") != values.get("run_current"):
                    changed = True
        native = getattr(_PRINTER_G28, "__globals__", {}).get("Homing")
        factory = native if isinstance(native, type) else None
        helper = None
        if factory is not None and callable(getattr(factory, "_set_homing_current", None)):
            if not callable(getattr(self.owner.toolhead, "get_active_rails_for_axis", None)):
                raise self._error("%s native homing-current helper lacks its active-rail API before motion"
                                  % purpose)
            # Newer Kalico requires a G28 command on its Homing state. Creating
            # the axis-specific command provides context without dispatching it.
            try:
                parameters = inspect.signature(factory).parameters
                kwargs = {"gcmd": self._axis_g28_command(axis)} if "gcmd" in parameters else {}
                state = factory(self.printer, **kwargs)
            except (TypeError, ValueError) as exc:
                raise self._error("cannot initialize native homing-current helper before motion: %s" % exc) from exc
            native_helper = state._set_homing_current

            def helper(axes, pre_homing):
                # Use the same representation for activation and restoration;
                # a failed activation may already have changed some drivers.
                try:
                    return native_helper([_HomingCurrentAxis(value) for value in axes], pre_homing)
                except TypeError as exc:
                    raise self._error(
                        "native homing-current helper failed; check Kalico/accel_homing API "
                        "compatibility and include klippy.log when reporting this error: %s" % exc) from exc
        context = {"configured": configured, "settings_available": isinstance(settings, dict) and bool(settings),
                   "native_helper": None if helper is None else native.__module__ + ".Homing._set_homing_current",
                   "matching": "native_homing_current_helper" if helper is not None else
                               "no_changed_homing_current_exposed", "physical_current_verified": False}
        if self.session is not None and self.session.get("beta"):
            self.session["beta_driver_current_context"] = context
        if changed and helper is None:
            context["matching"] = "unsupported_changed_homing_current"
            raise self._error("%s found changed homing_current but the installed native homing-current "
                              "helper is unavailable; current conditions cannot be matched before motion"
                              % purpose)
        return helper, context

    def _beta_motion_plan(self, session):
        axis = session["axis"]
        toolhead = self.owner.toolhead
        extractor = self._beta_extractor()
        for name in ("start_beta_motion_capture", "stop_beta_motion_capture",
                     "finish_beta_home_capture", "beta_home_telemetry", "_enable_motors", "_set_accel"):
            if not callable(getattr(self.owner, name, None)):
                raise self._error("Beta capture capability %s is unavailable before motion" % name)
        if not callable(getattr(toolhead, "set_position", None)):
            raise self._error("Beta requires a temporary selected-axis coordinate before motion")
        current_helper, current_context = self._beta_current_context(axis)
        velocity, normal_accel = toolhead.get_max_velocity()
        info = self.owner.rails_by_axis[axis].get_homing_info()
        speed = min(info.speed, velocity)
        accel = min(normal_accel, self.owner.homing_accel) if self.owner.homing_accel else normal_accel
        rail_accel = getattr(info, "accel", None)
        if rail_accel is not None:
            accel = rail_accel
        low, high = self.owner.rails_by_axis[axis].get_range()
        center = low + (high - low) * 0.5
        sign = 1.0 if info.positive_dir else -1.0
        clearance = (info.position_endstop - center) * sign
        distance = clearance * 0.5
        target = center + sign * distance
        if (not all(math.isfinite(value) for value in (center, clearance, distance, target))
                or clearance <= 0 or not min(center, info.position_endstop) < target < max(center, info.position_endstop)):
            raise self._error("Beta requires a finite central stroke strictly before the configured directional endstop")
        status = toolhead.get_status(self.reactor.monotonic())
        ratio = status.get("minimum_cruise_ratio", getattr(toolhead, "min_cruise_ratio", None))
        if ratio is None and hasattr(toolhead, "max_accel_to_decel"):
            ratio = 1.0 - toolhead.max_accel_to_decel / normal_accel
        if (not all(type(value) in (int, float) and math.isfinite(value) and value > 0
                    for value in (velocity, normal_accel, speed, accel, distance))
                or type(ratio) not in (int, float) or not math.isfinite(ratio) or not 0 <= ratio < 1):
            raise self._error("Beta cannot establish finite speed, acceleration and planner cruise settings")
        # Include the planner's smoothing/minimum-cruise constraint, not merely
        # the unsmoothed v^2/a ramp distance. Actual segments are checked again.
        ramp_distance = speed * speed / (accel * (1.0 - ratio))
        duration = distance / speed + speed / accel
        if not math.isfinite(ramp_distance) or distance <= ramp_distance or not math.isfinite(duration):
            raise self._error("Beta central stroke cannot reach the existing effective homing speed; "
                              "speed was not reduced")
        return {"axis": axis, "center_mm": center,
                "target_mm": target, "selected_endstop_mm": info.position_endstop,
                "center_to_selected_endstop_mm": clearance,
                "distance_mm": distance, "configured_speed_mm_s": info.speed,
                "effective_speed_mm_s": speed, "effective_accel_mm_s2": accel,
                "rail_homing_accel_override_mm_s2": rail_accel,
                "original_accel_mm_s2": normal_accel, "minimum_cruise_ratio": ratio,
                "minimum_duration_s": duration, "extractor": extractor,
                "current_helper": current_helper, "driver_current_context": current_context}

    def _beta_check(self, session):
        self._check_running(session)
        if session.get("finishing"):
            raise self._error(session.get("finish_interrupted", "Beta is finishing or was cancelled"))
        if (self.owner.operation_generation != session["beta_generation"]
                or getattr(self.owner, "sensor_fault", None) is not None):
            raise self._error("Beta was interrupted or the accelerometer reported a fault")
        if session.get("auto_notch_axis_mapping") is not None:
            expected_filter = ({"type": "disabled"} if session["auto_notch_phase"] == "raw_reference"
                               else session["auto_notch_analysis"]["profile"])
            if (self._validate_current_axis_mapping(session.get("axis_mapping"), session["axis"])
                    != session["auto_notch_axis_mapping"]
                    or self.owner.noise_sensor_context() != session["axis_mapping_context"]
                    or self._filter_settings(session["axis"]) != expected_filter):
                raise self._error("AUTO mapped detector, sensor context or filter changed")

    def _beta_profile(self, plan, start, end, cutoff):
        extracted, references = plan["extractor"](start, end)
        segments = []
        index = AXES[plan["axis"]]
        sign = 1.0 if plan["target_mm"] > plan["center_mm"] else -1.0
        for move in extracted:
            values = (move.print_time, move.move_t, move.start_v, move.accel,
                      move.x_r, move.y_r, move.z_r)
            current_motion = self.session.get("beta_current_motion") if self.session else None
            if isinstance(current_motion, dict):
                observed = current_motion.setdefault("observed_planner_segments", [])
                if len(observed) < 32:
                    observed.append(dict(zip(("start_time_s", "duration_s", "start_velocity_mm_s",
                                              "acceleration_mm_s2", "x_direction", "y_direction", "z_direction"), values)))
            if not all(math.isfinite(value) for value in values) or move.move_t <= 0:
                raise self._error("Beta received an invalid actual planner segment")
            direction = (move.x_r, move.y_r, move.z_r)
            if move.start_v == 0 and move.accel == 0:
                continue
            left, right = max(start, move.print_time), min(end, move.print_time + move.move_t)
            if right <= left:
                continue
            if (not math.isclose(direction[index], sign, abs_tol=1e-9)
                    or any(abs(value) > 1e-9 for i, value in enumerate(direction) if i != index)):
                raise self._error("Beta actual planner profile contains another axis or direction")
            velocity = move.start_v + move.accel * (left - move.print_time)
            phase = "acceleration" if move.accel > 0 else "braking" if move.accel < 0 else "cruise"
            segments.append({"phase": phase, "axis": plan["axis"],
                             "start_time_s": left, "end_time_s": right,
                             "start_velocity_mm_s": velocity, "acceleration_mm_s2": move.accel})
        # Keep the CFFI backing references alive until all segments are copied.
        del references
        segments.sort(key=lambda item: item["start_time_s"])
        phases = {item["phase"] for item in segments}
        if phases != {"acceleration", "cruise", "braking"}:
            raise self._error("Beta actual motion did not contain acceleration, cruise and braking")
        for previous, current in zip(segments, segments[1:]):
            if not math.isclose(previous["end_time_s"], current["start_time_s"], abs_tol=1e-6):
                raise self._error("Beta actual planner profile is discontinuous")
        for item in segments:
            if item["phase"] in ("acceleration", "braking") and not math.isclose(
                    abs(item["acceleration_mm_s2"]), plan["effective_accel_mm_s2"], rel_tol=1e-6, abs_tol=1e-6):
                raise self._error("Beta actual central motion did not match the effective homing acceleration")
            if item["phase"] == "cruise" and not math.isclose(
                    item["start_velocity_mm_s"], plan["effective_speed_mm_s"], rel_tol=1e-6, abs_tol=1e-6):
                raise self._error("Beta actual central motion did not reach the effective homing speed")
        if cutoff < segments[0]["start_time_s"]:
            segments.insert(0, {"phase": "startup", "axis": plan["axis"],
                                "start_time_s": cutoff, "end_time_s": segments[0]["start_time_s"],
                                "start_velocity_mm_s": 0.0, "acceleration_mm_s2": 0.0,
                                "description": "pre-motion startup before commanded acceleration"})
        return segments

    def _beta_motion_noise(self, session, plan):
        mapping = (self._validate_current_axis_mapping(session["axis_mapping"], session["axis"])
                   if self.gentle_homing else None)
        capture_options = {"axis_mapping": mapping} if mapping is not None else {}
        toolhead = self.owner.toolhead
        kin = toolhead.get_kinematics()
        index = AXES[session["axis"]]
        original_position = toolhead.get_position()[index]
        original_limit = kin.limits[index]
        completed = False
        failure = None
        current_attempted = False
        restore = session.setdefault("beta_restore", {})
        restore.update(central_selected_frame_restored=False, central_selected_limit_restored=False,
                       central_profile_accel_restored=False,
                       central_driver_current_restored=plan["current_helper"] is None)
        session["beta_phase"] = "motion_noise"
        try:
            # CENTERED=1 supplies this estimated coordinate. No Z or other-axis
            # coordinate/limit is rewritten, including during cleanup.
            position = toolhead.get_position()
            position[index] = plan["center_mm"]
            toolhead.set_position(position)
            self._beta_check(session)
            kin.limits[index] = self.owner.rails_by_axis[session["axis"]].get_range()
            self.owner._set_accel(plan["effective_accel_mm_s2"])
            self._beta_check(session)
            self.owner._enable_motors(session["axis"])
            self._beta_check(session)
            if plan["current_helper"] is not None:
                current_attempted = True
                plan["current_helper"]([session["axis"]], True)
                self._beta_check(session)
            toolhead.wait_moves()
            self._beta_check(session)
            session["beta_motor_settle_complete_time_s"] = toolhead.get_last_move_time()
            for iteration in range(1, NOISE_ITERATIONS + 1):
                session["beta_current_motion"] = {"iteration": iteration, "stage": "baseline",
                                                   "observed_planner_segments": []}
                token = None
                capture = None
                capture_failure = None
                try:
                    token = self.owner.start_beta_motion_capture(lambda: self._beta_check(session), **capture_options)
                    self._beta_check(session)
                    rate = token.get("sample_rate_hz")
                    baseline = token.get("baseline_samples", ())
                    if (type(rate) not in (int, float) or not math.isfinite(rate) or rate <= 0
                            or len(baseline) < 50):
                        raise self._error("Beta cannot establish moving-capture sample rate/capacity")
                    duration = plan["minimum_duration_s"] + 1.0 + 2.0 * self.owner.stream_timeout
                    if (not math.isfinite(duration * rate)
                            or math.ceil(duration * rate) >= self.owner.capture_limit):
                        raise self._error("Beta central stroke exceeds the existing capture capacity")
                    start = toolhead.get_last_move_time()
                    session["beta_current_motion"].update(stage="forward_motion", start_time_s=start,
                        capture_cutoff_time_s=token["capture_cutoff_time_s"], sample_rate_hz=rate)
                    target = [None, None, None]
                    target[index] = plan["target_mm"]
                    toolhead.manual_move(target, plan["effective_speed_mm_s"])
                    self._beta_check(session)
                    end = toolhead.get_last_move_time()
                    token["motion_end_time_s"] = end
                    session["beta_current_motion"].update(end_time_s=end, stage="waiting_for_motion")
                    toolhead.wait_moves()
                    self._beta_check(session)
                    segments = self._beta_profile(plan, start, end, token["capture_cutoff_time_s"])
                    session["beta_current_motion"].update(stage="capture_completion", segments=segments)
                    self._beta_check(session)
                    closing_token = token
                    token = None
                    capture = self.owner.stop_beta_motion_capture(closing_token, lambda: self._beta_check(session))
                    if mapping is not None:
                        capture = self._mapped_noise_capture(capture, mapping, lambda: self._beta_check(session))
                    if session.get("auto_notch"):
                        session["auto_notch_controller"].retain_debug_capture(
                            session, "motion", iteration, capture, record=session.get("beta_current_motion"))
                    self._beta_check(session)
                    samples = capture.get("samples", ())
                    interval = 1.0 / rate
                    if (len(samples) < 2
                            or samples[0][0] > segments[0]["start_time_s"] + 2.0 * interval
                            or samples[-1][0] < end - interval):
                        raise self._error("Beta capture does not cover the complete forward motion interval")
                    record = {key: value for key, value in plan.items() if key not in ("extractor", "current_helper")}
                    record.update(self._signal_metadata(capture))
                    if mapping is not None:
                        record.update(axis_mapping=dict(mapping), sample_layout="mapped_axis_v1",
                                      impact_metric="mapped_axis")
                    record.update(run_id=session["run_id"], beta=True, iteration=iteration,
                                  segments=segments, phase_time_source="actual_commanded_trapq",
                                  motor_settle_complete_time_s=session["beta_motor_settle_complete_time_s"])
                    record.update(beta_motion_statistics(capture, record))
                    cruises = [item for item in segments if item["phase"] == "cruise"]
                    if not any(sum(item["start_time_s"] <= sample[0] < item["end_time_s"]
                                   for sample in capture["samples"]) >= 2 for item in cruises):
                        raise self._error("Beta capture does not cover actual full-speed cruise")
                    session["beta_motion_iterations"].append({"record": record, "capture": capture})
                    session["beta_current_motion"]["stage"] = "return_to_assumed_center"
                except Exception as exc:
                    capture_failure = exc
                    raise
                finally:
                    if token is not None and getattr(self.owner, "beta_motion_capture", None) is token:
                        try:
                            partial_capture = self.owner.stop_beta_motion_capture(token, lambda: self._beta_check(session))
                            if session.get("auto_notch"):
                                if mapping is not None:
                                    partial_capture = self._mapped_noise_capture(partial_capture, mapping)
                                session["auto_notch_controller"].retain_debug_capture(
                                    session, "motion-partial", iteration, partial_capture,
                                    record=session.get("beta_current_motion"))
                        except Exception as exc:
                            session["beta_capture_cleanup_error"] = str(exc)
                            if capture_failure is None:
                                raise
                self._beta_check(session)
                target = [None, None, None]
                target[index] = plan["center_mm"]
                toolhead.manual_move(target, plan["effective_speed_mm_s"])
                self._beta_check(session)
                toolhead.wait_moves()
                self._beta_check(session)
                if self.calibration_settle_time:
                    toolhead.dwell(self.calibration_settle_time)
                    self._beta_check(session)
                    toolhead.wait_moves()
                    self._beta_check(session)
                session["beta_current_motion"]["stage"] = "completed"
            completed = True
        except Exception as exc:
            failure = exc
            raise
        finally:
            cleanup_errors = []
            try:
                if current_attempted:
                    try:
                        plan["current_helper"]([session["axis"]], False)
                        restore["central_driver_current_restored"] = True
                    except Exception as exc:
                        cleanup_errors.append("homing current: %s" % exc)
                try:
                    self.owner._set_accel(plan["original_accel_mm_s2"])
                    restore["central_profile_accel_restored"] = True
                    if completed and not cleanup_errors:
                        self._beta_check(session)
                        position = toolhead.get_position()
                        position[index] = original_position
                        toolhead.set_position(position)
                        self._beta_check(session)
                        restore["central_selected_frame_restored"] = True
                except Exception as exc:
                    cleanup_errors.append("acceleration/frame: %s" % exc)
            finally:
                # Failure never restores a guessed coordinate over an unknown
                # displacement, nor leaves the temporary selected axis homed.
                kin.limits[index] = original_limit
                restore["central_selected_limit_restored"] = kin.limits[index] == original_limit
            if cleanup_errors:
                restore["cleanup_errors"] = cleanup_errors
                if failure is None:
                    raise self._error("Beta cleanup failed: " + "; ".join(cleanup_errors))

    def _beta_seed(self, session):
        peaks = [item["record"]["seed_magnitude_peak_g"] for item in session["beta_motion_iterations"]]
        if len(peaks) != NOISE_ITERATIONS or any(
                type(value) not in (int, float) or not math.isfinite(value) or value < 0 for value in peaks):
            raise self._error("Beta requires three valid independent forward-motion noise recordings")
        peak = max(peaks)
        start = Decimal(str(session["start_threshold_g"]))
        step = Decimal(str(session["threshold_step_g"]))
        required = max(start, Decimal("1.2") * Decimal(str(peak)), Decimal(str(peak)) + Decimal("0.1"))
        candidate = float(start + math.ceil((required - start) / step) * step)
        explicit = session["explicit_start_threshold"]
        selected = session["start_threshold_g"] if explicit else candidate
        if not explicit and self._threshold_limit() is None:
            raise self._error("Beta automatic motion-noise seed requires a known sensor range; "
                              "specify START_THRESHOLD explicitly")
        self._validate_calibration_threshold(selected, "Beta initial candidate")
        if not explicit and selected <= peak:
            raise self._error("Beta motion-noise seed must exceed the measured forward-motion peak")
        session["beta_motion_summary"] = {
            "source": "independent_forward_motion_noise", "iterations": NOISE_ITERATIONS,
            "seed_phases": ["startup", "acceleration", "cruise"],
            "excluded_seed_phases": ["braking", "return"], "seed_peak_g": peak,
            "initial_threshold_source": "explicit_start_threshold" if explicit else "motion_noise",
            "required_threshold_g": float(required), "initial_threshold_g": selected,
            "step_g": session["threshold_step_g"], "margin_factor": 1.2, "margin_g": 0.1,
            "phase_records": [item["record"] for item in session["beta_motion_iterations"]]}
        session.update(candidate=selected, start_threshold_g=selected, beta_phase="homing")
        self._info("Beta forward-motion peak %.6g g; initial candidate %.6g g (%s). "
                   "Braking/return peaks are diagnostic only" % (
                       peak, selected, session["beta_motion_summary"]["initial_threshold_source"]))

    def _beta_return_rejected(self, axis, record):
        session = self.session
        terminal = session.get("terminal_home")
        if (terminal is None or terminal[0] != axis or terminal[1] is not record
                or self.owner.last.get(axis) is not terminal[2]
                or record.get("run_id") != session["run_id"]
                or record.get("workflow_attempt") != session["attempts"]):
            raise self._error("Beta rejection has no current recorded home")
        halt = record.get("halt_travel_mm_signed")
        if (type(halt) not in (int, float) or not math.isfinite(halt)
                or halt != terminal[2].get("halt_travel_mm_signed")):
            raise self._error("Beta rejection requires its current finite signed halt displacement")
        def current():
            self._beta_check(session)
            if (self.owner.last.get(axis) is not terminal[2]
                    or terminal[2].get("halt_travel_mm_signed") != halt):
                raise self._error("Beta rejected-return result changed")
        current()
        toolhead = self.owner.toolhead
        index = AXES[axis]
        target = toolhead.get_position()[index] - halt
        if not math.isfinite(target):
            raise self._error("Beta rejected-return target must be finite")
        coordinates = [None, None, None]
        coordinates[index] = target
        info = self.owner.rails_by_axis[axis].get_homing_info()
        try:
            self.owner._limit_accel()
            current()
            if halt:
                toolhead.manual_move(coordinates, min(self.reposition_speed, info.speed))
                current()
                toolhead.wait_moves()
                current()
            if self.calibration_settle_time:
                toolhead.dwell(self.calibration_settle_time)
                current()
                toolhead.wait_moves()
                current()
        finally:
            self.owner._restore_accel()
        current()
        record["beta_rejected_return_mm_signed"] = -halt
        session["recovery"].update(count=session["recovery"]["count"] + 1, last_return_mm_signed=-halt)

    def _beta_trials(self):
        session = self.session
        axis = session["axis"]
        while True:
            discovery = not session["candidate_qualified"]
            try:
                record, capture = self._home(axis, session["candidate"])
            except Exception as exc:
                source = self.owner.last.get(axis)
                partial = (dict(source) if isinstance(source, dict)
                           and source is not session.get("home_old_record") else {"axis": axis})
                partial.update(axis=axis, run_id=session["run_id"], workflow_attempt=session["attempts"],
                               workflow_threshold_g=session["candidate"],
                               workflow_phase="discovery" if discovery else "validation",
                               beta_decision="incomplete", beta_reason=str(exc), capture_valid=False)
                if session["beta_homes"] and session["beta_homes"][-1]["record"].get(
                        "workflow_attempt") == session["attempts"]:
                    session["beta_homes"][-1]["record"].update(partial)
                else:
                    self._append_beta_home(session, {"record": partial, "capture": {"samples": []}})
                raise
            del capture
            quality, reason = self._quality(axis, record)
            record.update(beta_decision="pending", beta_quality=quality, beta_reason=reason)
            if quality not in ("good", "early"):
                record["beta_decision"] = "aborted"
                session["beta_homes"][-1]["record"].update(record)
                raise self._error(reason + "; Beta aborted without a threshold proposal")
            reject = quality == "early"
            if not discovery and not reject:
                session["validation_records"].append(record)
                session["successes"] = len(session["validation_records"])
                session["repeatability_spread_mm"] = self._repeatability_spread(session["validation_records"])
                reject = session["repeatability_spread_mm"] > CALIBRATION_REPEATABILITY_MM
                if reject:
                    reason = "Beta running validation spread %.6g mm exceeds 2 mm" % session["repeatability_spread_mm"]
            if reject:
                record.update(beta_decision="rejected", beta_reason=reason,
                              beta_running_spread_mm=session.get("repeatability_spread_mm"))
                session["beta_homes"][-1]["record"].update(record)
                session["early_return_cleanup"] = True
                try:
                    self._next_calibration_candidate(reason, apply=False)
                    self._beta_return_rejected(axis, record)
                    self._next_calibration_candidate(reason)
                finally:
                    session["beta_homes"][-1]["record"].update(record)
                    self._invalidate_calibration_axis(session)
                continue
            if discovery:
                record["beta_decision"] = "discovery_excluded"
                session["beta_homes"][-1]["record"].update(record)
                session.update(candidate_qualified=True, candidate_attempt=record["workflow_attempt"])
                self._recenter(axis)
                continue
            record.update(beta_decision="accepted_validation",
                          beta_running_spread_mm=session["repeatability_spread_mm"])
            session["beta_homes"][-1]["record"].update(record)
            if session["successes"] < REQUIRED_SUCCESSES:
                self._recenter(axis)
                continue
            qualified = self._qualified_validation_records()
            self._release_terminal_home(axis, qualified[-1])
            self._qualified_validation_records()
            self._finish({"result": "beta_proposed", "beta": True,
                          "proposed_threshold_g": session["candidate"], "axis": axis,
                          "successes": REQUIRED_SUCCESSES, "save_config": False,
                          "model_staged": False, "run_id": session["run_id"]})
            return

    def _beta_result(self, session, result):
        if session.get("beta_exported"):
            return result
        session["beta_exported"] = True
        result = dict(result, beta=True, save_config=False, model_staged=False,
                      beta_home_history=self._beta_home_history(session))
        if session.get("finish_interrupted"):
            primary = result.get("reason")
            result.update(result="aborted", operation_reason=primary,
                          reason=(str(primary) + "; " if primary else "") + session["finish_interrupted"],
                          proposed_threshold_g=None)
        report_generation, operation = self.preflight_generation, self.owner.operation_generation
        def check_report():
            if (self.session is not session or self.preflight_generation != report_generation
                    or self.owner.operation_generation != operation):
                raise self._error("Beta report export was cancelled or interrupted")
        try:
            if result.get("result") != "beta_proposed":
                paths = None
            else:
                paths = write_beta_motion(
                    self.charts_directory, session["run_id"], session["axis"],
                    session["beta_motion_iterations"], homes=session["beta_homes"],
                    home_history=self._beta_home_history(session),
                    result=result["result"], reason=result.get("reason"),
                    proposed_threshold_g=result.get("proposed_threshold_g"), renderer=self.renderer,
                    check_running=check_report)
            if paths is not None:
                check_report()
                result["summary_paths"] = paths
        except Exception as exc:
            logging.exception("accel_homing: Beta PNG export failed")
            result.update(chart_error=str(exc), result="aborted", proposed_threshold_g=None)
            result.setdefault("reason", "Beta PNG export failed: %s" % exc)
        if result.get("summary_paths"):
            self._announce_pngs(result["summary_paths"], "Beta calibration experiment", result)
        try:
            diagnostics = self._beta_diagnostics(session, result)
            result["beta_diagnostics"] = diagnostics
            self._beta_print_diagnostics(diagnostics)
        except Exception as exc:
            # Reporting is optional cleanup. It must never hide a motion,
            # capture, cancellation or restore failure.
            result["diagnostic_error"] = str(exc)
            logging.exception("accel_homing: Beta console diagnostics failed")
        return result

    def _beta_diagnostics(self, session, result):
        errors = []
        def optional(label, getter):
            try:
                return getter()
            except Exception as exc:
                errors.append("%s: %s" % (label, exc))
                return None
        def source_hashes():
            import hashlib
            hashes = {}
            for name in ("accel_homing_workflows.py", "beacon_accel_homing.py", "accel_homing_charts.py",
                         "accel_homing_backends.py"):
                with Path(__file__).with_name(name).open("rb") as stream:
                    content = stream.read(2 * 1024 * 1024 + 1)
                if len(content) > 2 * 1024 * 1024:
                    raise ValueError("plugin source exceeds diagnostic hash bound")
                hashes[name] = hashlib.sha256(content).hexdigest()
            return hashes
        backend = getattr(self.owner, "backend", None)
        firmware = optional("firmware", lambda: {
            key: value for key, value in self.printer.get_start_args().items()
            if key in ("software_version", "git_version")})
        restore = dict(session.get("beta_restore", {}))
        restore.update(thresholds_restored=self.owner.threshold_g == session["saved_thresholds"],
                       back_off_restored=self.owner.back_off_dist == session["saved_back_off"],
                       model_unchanged=self.model is session.get("beta_model_object"),
                       cleanup_error=session.get("beta_cleanup_error"),
                       capture_cleanup_error=session.get("beta_capture_cleanup_error"))
        restore["capture_closed"] = optional("capture restoration", lambda: all((
            getattr(self.owner, "beta_motion_capture", None) is None,
            getattr(self.owner, "beta_capture", None) is None,
            getattr(self.owner, "noise_session", None) is None,
            getattr(self.owner, "capture_batches", None) is None)))
        plan = session.get("beta_motion_plan", {})
        observed = optional("final acceleration", lambda: self.owner.toolhead.get_max_velocity()[1])
        restore["final_observed_accel_mm_s2"] = observed
        initial = plan.get("original_accel_mm_s2")
        restore["final_accel_matches_initial"] = (math.isclose(observed, initial, rel_tol=1e-9)
            if type(observed) in (int, float) and type(initial) in (int, float) else None)
        expected = self._geometry(session["axis"])[1]
        summary = dict(session.get("beta_motion_summary") or {})
        summary.pop("phase_records", None)
        trial_keys = ("axis", "pass", "result", "workflow_attempt", "workflow_phase",
                      "workflow_threshold_g", "threshold_g", "arm_time_s", "onset_time_s",
                      "trigger_onset_time_s", "capture_clock_shift_s", "travel_mm", "travel_mm_exact",
                      "trigger_travel_mm_signed", "halt_travel_mm_signed", "beta_decision", "beta_quality",
                      "beta_reason", "beta_running_spread_mm", "beta_rejected_return_mm_signed",
                      "beta_telemetry", "capture_valid")
        trials = [{key: item["record"].get(key) for key in trial_keys if key in item["record"]}
                  for item in session["beta_homes"]]
        motions = []
        for item in session["beta_motion_iterations"][:NOISE_ITERATIONS]:
            record = dict(item["record"])
            record["capture_quality"] = item["capture"].get("beta_capture_diagnostics")
            record["sensor_context"] = item["capture"].get("sensor_context")
            motions.append(record)
        diagnostics = {
            "schema": "accel_homing_beta/v1", "run_id": session["run_id"],
            "initial_arguments": session["beta_arguments"],
            "environment": {"kinematics": self.kinematics_name, "firmware": firmware,
                            "on_disk_plugin_sha256": optional("source identity", source_hashes),
                            "source_identity_scope": "on-disk bytes; loaded runtime bytes may differ until restart"},
            "sensor": optional("sensor context", self.owner.noise_sensor_context),
            "timing_policy": {"stream_timeout_s": getattr(self.owner, "stream_timeout", None),
                              "reference_max_age_s": optional("reference age", lambda: self.owner._reference_max_age()),
                              "homing_batch_max_age_s": (None if backend is not None else getattr(self.owner, "stream_timeout", None)),
                              "sample_age_limit_enforced": backend is None,
                              "configured_max_sample_age_s": getattr(backend, "max_age", None),
                              "receipt_timeout_s": getattr(self.owner, "stream_timeout", None),
                              "max_future_s": 0.005, "report_interval_s": getattr(backend, "interval", None),
                              "capture_sample_limit": getattr(self.owner, "capture_limit", None)},
            "motion_plan": plan, "driver_current_context": session.get("beta_driver_current_context"),
            "seed": summary, "motions": motions, "trials": trials,
            "home_history": self._beta_home_history(session),
            "current_motion": session.get("beta_current_motion"),
            "capture_health": optional("capture diagnostics", lambda: self.owner.beta_capture_diagnostics()),
            "qualification": {"expected_center_travel_mm": expected,
                              "plausible_min_mm": expected * (1.0 - self.travel_tolerance),
                              "plausible_max_mm": expected * (1.0 + self.travel_tolerance),
                              "discovery_excluded": True, "checks_required": REQUIRED_SUCCESSES,
                              "spread_limit_mm": CALIBRATION_REPEATABILITY_MM,
                              "running_spread_mm": session.get("repeatability_spread_mm")},
            "restoration": restore,
            "outcome": {key: result.get(key) for key in ("result", "reason", "operation_reason", "proposed_threshold_g", "attempts",
                                                        "attempt_limit", "attempts_remaining", "restarts",
                                                        "successes", "summary_paths", "chart_error")},
            "diagnostic_collection_errors": errors, "physical_position_verified": False,
            "threshold_applied": False, "model_staged": False}
        def clean(value, depth=0):
            if depth > 14:
                return "diagnostic nesting bound reached"
            if value is None or type(value) in (bool, int):
                return value
            if isinstance(value, float):
                return value if math.isfinite(value) else None
            if isinstance(value, str):
                return value[:2048]
            if isinstance(value, dict):
                return {str(key): clean(item, depth + 1) for key, item in list(value.items())[:128]
                        if key not in ("samples", "baseline_samples", "trace", "extractor", "current_helper")}
            if isinstance(value, (tuple, list)):
                return [clean(item, depth + 1) for item in value[:128]]
            return "unavailable diagnostic type"
        return clean(diagnostics)

    def _beta_print_diagnostics(self, diagnostics):
        outcome = diagnostics["outcome"]
        self._info("Beta complete: %s; proposed threshold %s g; no threshold/model saved. PNG %s" % (
            outcome.get("result"), outcome.get("proposed_threshold_g"), outcome.get("summary_paths")))
        def emit(section, data):
            self._info("Beta diagnostic " + json.dumps({
                "schema": diagnostics["schema"], "run_id": diagnostics["run_id"],
                "section": section, "data": data}, separators=(",", ":"), allow_nan=False))
        for key, value in diagnostics.items():
            if key in ("schema", "run_id", "motions", "trials"):
                continue
            emit(key, value)
        for index, motion in enumerate(diagnostics["motions"], 1):
            phases = motion.get("phases", [])
            emit("motion.%d" % index, {key: value for key, value in motion.items() if key != "phases"})
            for number, phase in enumerate(phases, 1):
                emit("motion.%d.phase.%d" % (index, number), phase)
        for index, trial in enumerate(diagnostics["trials"], 1):
            attempt = trial.get("workflow_attempt", index)
            metrics = trial.get("beta_telemetry", {})
            emit("attempt.%d" % attempt, {key: value for key, value in trial.items() if key != "beta_telemetry"})
            if isinstance(metrics, dict):
                for key, value in metrics.items():
                    emit("attempt.%d.%s" % (attempt, key), value)

    def cmd_BETA_CALIBRATE(self, gcmd):
        if self.gentle_homing:
            raise gcmd.error("Gentle homing requires mapped-axis ACCEL_HOMING_CALIBRATE")
        axis = gcmd.get("AXIS", "").lower()
        if axis not in AXES:
            raise gcmd.error("AXIS must be X or Y")
        if self._filter_settings(axis)["type"] != "disabled":
            raise gcmd.error("Beta moving-noise calibration does not support notch filtering; "
                             "use ACCEL_HOMING_CALIBRATE for this axis")
        self._require_centered(gcmd)
        if gcmd.get_int("SAVE_CONFIG", 0, minval=0, maxval=1):
            raise gcmd.error("Beta produces a PNG and threshold suggestion only; SAVE_CONFIG=1 is unsupported")
        if self.session is not None:
            raise gcmd.error("A workflow is already active; cancel it before starting Beta")
        grid = self._calibration_grid(gcmd)
        self._preflight([axis])
        self._require_unhomed_xy()
        # No beta path calls _save_model or configfile.set.
        self._begin(gcmd, "calibration", axis, calibration_grid=grid, save_config_default=0)
        session = self.session
        session.update(beta=True, save_config=False, state="running", beta_phase="preflight",
                       beta_generation=self.owner.operation_generation,
                       beta_motion_iterations=[], beta_homes=[], beta_homes_omitted=0,
                       beta_model_object=self.model,
                       beta_arguments={key: gcmd.get(key, None) for key in (
                           "AXIS", "CENTERED", "START_THRESHOLD", "STEP", "SAVE_CONFIG")})
        try:
            self._chart_preflight()
            self._beta_check(session)
            self._preflight([axis])
            self._require_unhomed_xy()
            plan = self._beta_motion_plan(session)
            session["beta_motion_plan"] = {key: value for key, value in plan.items()
                                           if key not in ("extractor", "current_helper")}
            self._info("Beta %s: configured homing speed %.6g mm/s, effective %.6g mm/s, "
                       "acceleration %.6g mm/s^2; three central forward recordings, no model save" % (
                           axis.upper(), plan["configured_speed_mm_s"], plan["effective_speed_mm_s"],
                           plan["effective_accel_mm_s2"]))
            self._info("Beta driver/current context: %s; physical current is not measured" %
                       plan["driver_current_context"]["matching"])
            self._beta_motion_noise(session, plan)
            self._beta_check(session)
            self._require_unhomed_xy()
            self._beta_seed(session)
            self._beta_trials()
        except Exception as exc:
            if self.session is session:
                self._finish({"result": "aborted", "reason": str(exc)},
                             release=bool(session.get("axis_touched")
                                          and not session.get("early_return_cleanup")
                                          and not session.get("axis_only_cleanup")))
            raise
        finally:
            pending = session.get("beta_pending_result", {"result": "aborted", "reason": "Beta did not finish"})
            if self.session is session:
                try:
                    self.last_result = self._beta_result(session, pending)
                finally:
                    if self.session is session:
                        self.session = None

    def _continue_calibration(self):
        session = self.session
        try:
            if self.reactor.monotonic() >= session["expires"]:
                raise self._error("manual-centering wait expired")
            self._preflight([session["axis"]], continuation=True)
            if self._snapshot() != session["snapshot"]:
                raise self._error("printer state changed while awaiting manual recentering; restart workflow")
            self._require_unhomed_xy()
            session["state"] = "running"
            if self.gentle_homing:
                self._gentle_validate_motion_seed(session)
            self.reactor.update_timer(self.timer, self.reactor.NEVER)
            self._calibrate_trials()
        except Exception as exc:
            if self.session is not None:
                self._finish({"result": "aborted", "reason": str(exc)},
                             release=(not self.session.get("early_return_cleanup", False)
                                      and not self.session.get("axis_only_cleanup", False)))
            raise

    def cmd_CANCEL(self, gcmd):
        self.preflight_generation += 1
        self._clear_noise_seeds()
        if self.session is None:
            gcmd.respond_info("No accelerometer homing workflow is active")
            return
        self._finish({"result": "cancelled", "reason": "operator cancelled"})
        gcmd.respond_info("Accelerometer homing workflow cancelled; settings restored")

    def _start_xy(self, gcmd, mode, axes=("x", "y")):
        self._require_centered(gcmd)
        if mode == "charts":
            self._chart_preflight()
        self._begin(gcmd, mode, axes=axes)
        try:
            self.session.update(state="running", axes=axes)
            self._test_xy()
        except Exception as exc:
            if self.session is not None:
                self._finish({"result": "aborted", "reason": str(exc)}, release=True)
            raise

    def cmd_TEST(self, gcmd):
        self._start_xy(gcmd, "test")

    def cmd_CHARTS(self, gcmd):
        requested = gcmd.get("AXIS", None)
        axes = ("x", "y")
        if requested is not None:
            axis = str(requested).strip().lower()
            if axis not in AXES:
                raise gcmd.error("AXIS must be X or Y; omit AXIS to chart both axes")
            axes = (axis,)
        self._start_xy(gcmd, "charts", axes=axes)

    def _accuracy_capture_directory(self):
        roots = [Path(self.charts_directory).resolve()]
        if self.chart_config_root is not None:
            roots.append(Path(self.chart_config_root).resolve())
        main_config = self.chart_start_args.get("config_file")
        if main_config:
            roots.append(Path(main_config).expanduser().resolve().parent)
        # TMPDIR may point into Moonraker's watched config tree. Check each
        # parent before creating a directory there; /tmp and /var/tmp are
        # explicit Linux fallbacks when the environment selects that tree.
        for candidate in dict.fromkeys((tempfile.gettempdir(), "/tmp", "/var/tmp")):
            parent = Path(candidate).resolve()
            if any(parent == root or root in parent.parents for root in roots):
                continue
            try:
                return tempfile.TemporaryDirectory(prefix="accel_homing_accuracy_", dir=str(parent))
            except OSError:
                continue
        raise self._error("cannot prepare temporary accuracy captures outside the chart/config directories")

    @staticmethod
    def _public_accuracy_results(session):
        return {axis: {key: value for key, value in item.items()
                       if key not in ("capture_paths", "discovery_capture_paths", "rejection_capture_paths")}
                for axis, item in session["axis_results"].items()}

    def _cleanup_accuracy_captures(self, temporary, session, error_active):
        if session is not None:
            session.pop("capture_directory", None)
            for item in session.get("axis_results", {}).values():
                for key in ("capture_paths", "discovery_capture_paths", "rejection_capture_paths"):
                    item.pop(key, None)
        if temporary is None:
            return
        try:
            temporary.cleanup()
        except Exception as exc:
            logging.exception("accel_homing: unable to remove temporary accuracy captures")
            if (session is not None and self.last_result is not None
                    and self.last_result.get("run_id") == session["run_id"]):
                self.last_result["capture_cleanup_error"] = str(exc)
                if self.last_result["result"] == "complete":
                    self.last_result.update(result="aborted", reason="temporary accuracy capture cleanup failed: %s" % exc)
            # An original motion/restoration/cancellation error keeps priority.
            if not error_active:
                raise self._error("temporary accuracy capture cleanup failed: %s" % exc) from exc

    def _accuracy_position_reference(self):
        toolhead = self.owner.toolhead
        return (tuple(toolhead.get_position()),
                tuple((stepper, stepper.get_mcu_position())
                      for stepper in toolhead.get_kinematics().get_steppers()),
                tuple(line.is_motor_enabled() for line in self._xy_enable_lines()))

    def _accuracy_recovery_context(self):
        # Backoff is deliberately restored by _finish; no movement is permitted
        # between this snapshot and replacement of the owned accuracy session.
        snapshot = self._noise_snapshot()
        return (self._accuracy_position_reference(), snapshot[1:5], snapshot[6:])

    def _prepare_accuracy_recovery(self, session, axis, record, reason):
        """Return to the confirmed start using current step/halt evidence only."""
        self._check_running(session)
        finite = lambda value: type(value) in (int, float) and math.isfinite(value)
        threshold = session["saved_thresholds"][axis]
        candidate = float(Decimal(str(threshold)) + Decimal("0.25"))
        self._validate_calibration_threshold(candidate, "accuracy recovery START_THRESHOLD")
        if candidate <= threshold:
            raise self._error("accuracy recovery cannot complete a fresh calibration candidate")
        center, expected = self._geometry(axis)
        if expected <= CALIBRATION_MIN_TRAVEL_MM:
            raise self._error("accuracy recovery requires center-to-endstop travel greater than 20 mm")
        if not callable(getattr(self.printer.lookup_object("configfile", None), "set", None)):
            raise self._error("accuracy recovery cannot stage a saved calibration")
        source = self.owner.last.get(axis)
        terminal, halt = session.get("terminal_home"), session.get("accuracy_halt")
        if (not isinstance(halt, dict) or terminal is None or terminal[0] != axis
                or terminal[1] is not record or terminal[2] is not source
                or halt.get("source") is not source or source is session.get("home_old_record")
                or halt.get("attempt") != session["attempts"]
                or not session["accuracy_started_centered"]
                or record.get("capture_valid") is not True or record.get("pass") != 1
                or record.get("run_id") != session["run_id"]
                or record.get("workflow_attempt") != session["attempts"]):
            raise self._error("early accuracy recovery lacks current halt/capture or confirmed center evidence")
        travel = source.get("travel_mm_exact")
        trigger, displacement = halt["trigger"], halt["halt"]
        info = self.owner.rails_by_axis[axis].get_homing_info()
        sign = 1 if info.positive_dir else -1
        if (not all(finite(value) for value in (travel, trigger, displacement)) or travel < 0
                or travel >= expected * (1.0 - self.travel_tolerance)
                or trigger * sign < 0 or displacement * sign < trigger * sign
                or displacement * sign >= expected * (1.0 - self.travel_tolerance)
                or not math.isclose(abs(trigger), travel, rel_tol=1e-9, abs_tol=1e-6)
                or record.get("halt_travel_mm_signed") != displacement
                or source.get("halt_travel_mm_signed") != displacement
                or source.get("trigger_travel_mm_signed") != trigger):
            raise self._error("early accuracy recovery requires consistent short signed trigger/halt travel")
        start, start_steps, _enabled = session["accuracy_home_start"]
        positions = halt["positions"]
        active = {stepper for stepper, _position in start_steps if stepper.is_active_axis(axis)}
        if (len(positions) != len(active) or {item[0] for item in positions} != active
                or any(not all(finite(value) for value in item[1:]) for item in positions)):
            raise self._error("early accuracy recovery lacks complete current stepper halt positions")
        step_positions = {stepper: (first, triggered, stopped)
                          for stepper, first, triggered, stopped in positions}
        moved = {stepper.get_name(): 0.0 for stepper, _position in start_steps}
        triggered = dict(moved)
        for stepper, first in start_steps:
            if stepper in active:
                recorded_start, trig, stopped = step_positions[stepper]
                if first != recorded_start or stepper.get_mcu_position() != stopped:
                    raise self._error("early accuracy recovery stepper start/halt evidence changed")
                distance = stepper.get_step_dist()
                moved[stepper.get_name()] = (stopped - first) * distance
                triggered[stepper.get_name()] = (trig - first) * distance
            elif stepper.get_mcu_position() != first:
                raise self._error("unrelated axis moved during the rejected accuracy home")
        index = AXES[axis]
        kin = self.owner.toolhead.get_kinematics()
        for measured, reported in ((kin.calc_position(moved)[index], displacement),
                                   (kin.calc_position(triggered)[index], trigger)):
            if not finite(measured) or not math.isclose(measured, reported, rel_tol=1e-9, abs_tol=1e-6):
                raise self._error("early accuracy recovery travel disagrees with stepper halt evidence")
        toolhead = self.owner.toolhead
        before = tuple(toolhead.get_position())
        expected_position = info.position_endstop + displacement - trigger
        if (not finite(before[index])
                or not math.isclose(before[index], expected_position, rel_tol=1e-9, abs_tol=1e-6)
                or any(value != start[number] for number, value in enumerate(before) if number != index)
                or self.owner._homed(axis) is not True or self.owner.saved_accel is not None):
            raise self._error("rejected accuracy home lost its commanded start/stop coordinate reference")
        halted_reference = self._accuracy_position_reference()
        returning = False

        def current():
            self._check_running(session)
            if (self.owner.operation_generation != session["accuracy_generation"]
                    or halt["generation"] != session["accuracy_generation"]
                    or self.preflight_generation != session["accuracy_preflight_generation"]
                    or self.owner.last.get(axis) is not source
                    or source.get("halt_travel_mm_signed") != displacement
                    or source.get("trigger_travel_mm_signed") != trigger
                    or source.get("travel_mm_exact") != travel
                    or self.owner.homing_active or self.owner.attempt is not None
                    or getattr(self.owner, "sensor_fault", None) is not None
                    or (not returning and self._accuracy_position_reference() != halted_reference)
                    or any(value != before[number] for number, value in enumerate(toolhead.get_position())
                           if number != index)):
                raise self._error("early accuracy recovery was cancelled or its halt/center reference changed")

        current()
        target = before[index] - displacement
        if not finite(target):
            raise self._error("early accuracy recovery requires a finite return target")
        coordinates = [None, None, None]
        coordinates[index] = target
        try:
            self.owner._limit_accel()
            current()
            if displacement:
                returning = True
                toolhead.manual_move(coordinates, min(self.reposition_speed, info.speed))
                current()
                toolhead.wait_moves()
                current()
            if self.calibration_settle_time:
                toolhead.dwell(self.calibration_settle_time)
                current()
                toolhead.wait_moves()
                current()
        finally:
            self.owner._restore_accel()
        current()
        if toolhead.get_position()[index] != target or any(
                abs(stepper.get_mcu_position() - position) > 1 for stepper, position in start_steps):
            raise self._error("early accuracy recovery did not complete its commanded return")
        # Discard G28's rejected coordinate assignment without releasing motors
        # or inventing a midpoint coordinate. Discovery will establish it anew.
        kin.limits[0] = kin.limits[1] = (1.0, -1.0)
        session["accuracy_recovery_pending"] = {
            "axis": axis, "source_run_id": session["run_id"], "reason": reason,
            "previous_threshold_g": threshold, "start_threshold_g": candidate,
            "initial_increment_g": 0.25, "threshold_step_g": self.threshold_step,
            "return_mm_signed": -displacement,
            "physical_position_verified": False,
            "rerun_command": "ACCEL_HOMING_ACCURACY AXIS=%s SAMPLES=%d CENTERED=1" % (
                "".join(session["axes"]).upper(), session["samples_requested"])}
        session["accuracy_recovery_context"] = self._accuracy_recovery_context()
        self._info(reason + "; returned by reversing recorded commanded halt travel; "
                   "finalizing accuracy before one calibration starting at %.6g g" % candidate)

    def _check_accuracy_recovery(self, session):
        self._check_running(session)
        pending = session.get("accuracy_recovery_pending")
        result = self.last_result
        if (not pending or session.get("finish_interrupted")
                or self.preflight_generation != session["accuracy_preflight_generation"]
                or self.owner.operation_generation != session["accuracy_generation"]
                or getattr(self.owner, "sensor_fault", None) is not None
                or self._accuracy_recovery_context() != session["accuracy_recovery_context"]
                or self.owner.last.get(pending["axis"]) is not session["accuracy_halt"]["source"]
                or result is None or result.get("run_id") != session["run_id"]
                or result.get("result") != "aborted" or result.get("chart_error")
                or result.get("capture_cleanup_error")):
            raise self._error("accuracy recovery interrupted during finalization; manually recenter before retrying")

    def _start_accuracy_recalibration(self, session):
        self._check_accuracy_recovery(session)
        pending = session["accuracy_recovery_pending"]
        source_accuracy = self.last_result
        params = {"AXIS": pending["axis"].upper(), "START_THRESHOLD": str(pending["start_threshold_g"]),
                  "SAVE_CONFIG": "1"}
        gcmd = self.gcode.create_gcode_command("ACCEL_HOMING_CALIBRATE", "ACCEL_HOMING_CALIBRATE", params)
        grid = self._calibration_grid(gcmd)
        self._begin(gcmd, "calibration", pending["axis"], calibration_grid=grid, previous_accuracy=session)
        self.session.update(accuracy_recovery=dict(pending), source_accuracy=source_accuracy)
        self._run_calibration()

    def cmd_FIND_SIZE(self, gcmd):
        if self.find_size is None:
            try:
                module = _ah_compat_sibling_module("accel_homing_find_size", __package__, __file__)
                self.find_size = module.FindSize(self)
            except Exception as exc:
                raise gcmd.error("ACCEL_HOMING_FIND_SIZE could not load: %s. Update the complete "
                                 "accel_homing checkout before retrying; no motion was requested"
                                 % exc) from exc
        self.find_size.command(gcmd)

    def cmd_TROUBLESHOOT(self, gcmd):
        requested = str(gcmd.get("AXIS", "XY")).strip().lower()
        if requested not in ("x", "y", "xy"):
            raise gcmd.error("AXIS must be X, Y or XY")
        for key in gcmd.get_command_parameters():
            if key not in ("AXIS", "SAMPLES", "CENTERED"):
                raise gcmd.error("%s is not supported by ACCEL_HOMING_TROUBLESHOOT" % key)
        samples = gcmd.get_int("SAMPLES", 50, minval=2, maxval=50)
        self._require_centered(gcmd)
        try:
            _load_troubleshoot_module()
        except Exception as exc:
            raise gcmd.error("ACCEL_HOMING_TROUBLESHOOT diagnostics could not load: %s. "
                             "Update the complete accel_homing checkout and rerun ./install.sh "
                             "for this Klipper instance before retrying; no motion was requested" % exc) from exc
        self._run_diagnostic(gcmd, list(requested), samples)

    def cmd_EXPERIMENT(self, gcmd):
        previous_result = self.last_result
        diagnostic_module, log_cursor = None, None
        try:
            if self._experiment_export_idle():
                diagnostic_module = _load_troubleshoot_module()
                cursor = getattr(diagnostic_module, "debug_log_cursor", None)
                if callable(cursor):
                    log_cursor = cursor(self.printer)
        except Exception:
            # Preserve the ordinary command's exact missing-module error.
            pass
        try:
            response = self._cmd_EXPERIMENT(gcmd)
        except Exception as exc:
            current = self.last_result if self.last_result is not previous_result else None
            artifacts = current.get("artifacts") if isinstance(current, dict) else None
            if not artifacts or not artifacts.get("archive"):
                if not self._experiment_export_idle():
                    self._info("Experiment failure evidence was not exported while another workflow or motion is active")
                    raise
                try:
                    module = diagnostic_module or _load_troubleshoot_module()
                    result = module.export_experiment_failure(self, gcmd, str(exc),
                        log_cursor=log_cursor, partial=current,
                        exception=module.exception_context(exc, "command" if current else "preflight"))
                    # A rejected command must not replace an active workflow's
                    # result or borrow its run ID and evidence directory.
                    if self.session is None:
                        self.last_result = result
                    paths = result["artifacts"]
                    self._info("Experiment evidence folder: %s" % paths["folder"])
                    self._info("Experiment shareable ZIP: %s" % paths["archive"])
                except Exception as export_error:
                    self._info("Experiment failure evidence could not be exported: %s" % export_error)
            raise
        else:
            current = self.last_result if self.last_result is not previous_result else None
            if (isinstance(current, dict) and current.get("export_error")
                    and not (current.get("artifacts") or {}).get("archive")
                    and self._experiment_export_idle()):
                try:
                    module = diagnostic_module or _load_troubleshoot_module()
                    self.last_result = module.export_experiment_failure(self, gcmd, current["export_error"],
                        log_cursor=log_cursor, partial=current, exception=current.get("export_exception"))
                    paths = self.last_result["artifacts"]
                    self._info("Experiment evidence folder: %s" % paths["folder"])
                    self._info("Experiment shareable ZIP: %s" % paths["archive"])
                except Exception as export_error:
                    self._info("Experiment failure evidence could not be exported: %s" % export_error)
            return response

    def _experiment_export_idle(self):
        """Never perform preflight log/file work during unrelated printer motion."""
        try:
            if (self.session is not None or self.owner.homing_active
                    or self.owner.attempt is not None or self._printing()):
                return False
            queued, estimated, empty = self.owner.toolhead.check_busy(self.reactor.monotonic())
            return bool(empty and queued <= estimated + .1)
        except Exception:
            return False

    def _cmd_EXPERIMENT(self, gcmd):
        axis = str(gcmd.get("AXIS", "")).strip().lower()
        if axis not in AXES:
            raise gcmd.error("ACCEL_HOMING_EXPERIMENT requires AXIS=X or AXIS=Y")
        experiment_mode = str(gcmd.get("MODE", "LIVE")).strip().upper()
        if self.gentle_homing:
            self._check_gentle_model(axis)
            if experiment_mode != "COMPARE":
                raise gcmd.error("Gentle homing requires the mapped-axis experiment MODE=COMPARE")
        # Only the transport comparison can use a mapped calibration. The
        # historical fitter and live/shadow paths still require XYZ evidence.
        profiles = [self.pending_model_metadata.get(axis)]
        if self.model is not None and axis in self.model.thresholds:
            profiles.append(self.model.metadata.get(axis))
        mapped_compare = any(isinstance(profile, dict) and profile.get("impact_metric") == "mapped_axis"
                             for profile in profiles)
        if mapped_compare and experiment_mode != "COMPARE":
            raise gcmd.error("ACCEL_HOMING_EXPERIMENT uses XYZ thresholds and cannot use a mapped-axis "
                             "calibration. Use ACCEL_HOMING_TROUBLESHOOT AXIS=%s CENTERED=1 "
                             "for mapped-axis homing diagnostics; no motion requested" % axis.upper())
        for key in gcmd.get_command_parameters():
            if key not in ("AXIS", "SAMPLES", "CENTERED", "SPEED", "GC_GUARD", "MAX_SAMPLE_AGE", "MODE"):
                raise gcmd.error("%s is not supported by ACCEL_HOMING_EXPERIMENT" % key)
        if experiment_mode not in ("LIVE", "SHADOW", "COMPARE"):
            raise gcmd.error("MODE must be LIVE, SHADOW or COMPARE")
        if not mapped_compare and self._filter_settings(axis).get("type") != "disabled":
            raise gcmd.error("historical XYZ experiments require an unfiltered calibrated threshold; "
                             "an active notch cannot reuse its filtered threshold as RAW XYZ. "
                             "Use mapped-axis MODE=COMPARE after calibration; no motion requested")
        samples = gcmd.get_int("SAMPLES", 10, minval=2, maxval=40)
        guard = bool(gcmd.get_int("GC_GUARD", 1, minval=0, maxval=1))
        max_age = gcmd.get_float("MAX_SAMPLE_AGE", .040, minval=.001, maxval=.5)
        if not math.isfinite(max_age):
            raise gcmd.error("MAX_SAMPLE_AGE must be finite")
        self._require_centered(gcmd)
        self._preflight([axis])
        self._require_unhomed_xy()
        configured_speed = self.owner.rails_by_axis[axis].get_homing_info().speed
        speed = gcmd.get_float("SPEED", configured_speed, minval=0.0, maxval=configured_speed)
        if not math.isfinite(speed) or speed != configured_speed:
            raise gcmd.error("SPEED must equal the configured, qualified homing speed (%.6g mm/s); "
                             "a saved threshold is not qualified at a different speed. No motion requested"
                             % configured_speed)
        frozen_detector = self._mapped_comparison_detector(axis) if mapped_compare else None
        if guard:
            self._experimental_gc_preflight()
        try:
            module = _load_experiment_module()
            _load_troubleshoot_module()
            if mapped_compare and not callable(getattr(module, "validate_mapped_comparison_capture", None)):
                raise ImportError("experiment module does not support mapped MODE=COMPARE")
            if not mapped_compare and experiment_mode in ("SHADOW", "COMPARE") and not callable(getattr(module, "replay_shadow_capture", None)):
                raise ImportError("experiment module does not support MODE=%s" % experiment_mode)
        except Exception as exc:
            raise gcmd.error("ACCEL_HOMING_EXPERIMENT modules could not load: %s. "
                             "Update the complete accel_homing checkout and rerun ./install.sh "
                             "for this Klipper instance before retrying; no motion was requested" % exc) from exc
        experiment = {
            "schema": "accel_homing_experiment_workflow_v2", "axis": axis,
            "mode": experiment_mode, "shadow_results": [],
            "baseline_samples": 10, "training_samples": 6, "heldout_samples": 4,
            "trial_samples_requested": samples, "gc_guard_requested": guard,
            "max_sample_age_s": max_age,
            "freshness_semantics": "oldest eligible sample at detector processing, after arm/duplicate boundary trimming; reactor-dependent",
            "gc_policy": "same guard for discovery, training, holdout, candidate and shadow homes; stationary collection before each guarded native home",
            "speed_mm_s": configured_speed, "speed_policy": "fixed configured speed; no automatic speed search",
            "raw_threshold_g": self.owner.threshold_g[axis],
            "comparison_design": ("raw XYZ homes with frozen-profile replay after motion; shadow decisions never control a home"
                                  if experiment_mode == "SHADOW" else
                                  "sequential raw XYZ reference homes versus frozen weighted candidate; not randomized or physical ground truth; no independent GC causal estimate"),
            "center_declaration": "CENTERED=1 is an operator declaration, not measured position or pressed-stop detection",
            "limits": ["Host freshness checks and watchdogs are reactor-dependent; no MCU-independent stop-time guarantee.",
                       "No automatic notch selection, speed search, firmware change or persistence.",
                       "Weighted fitting and holdout consistency do not establish physical contact or missed steps.",
                       "A rejected or faulted home stops without an automatic return."],
            "fit": None, "phase": "discovery", "candidate_activated": False}
        if experiment_mode == "COMPARE":
            experiment.update(
                comparison_design="paired raw XYZ homes; alternate control/fast then fast/control; frozen shadow replay never controls motion",
                trial_pairs_requested=samples, trial_samples_requested=samples * 2,
                gc_policy="same guard for discovery, training, holdout and every control/fast RAW home; stationary collection before each guarded native home",
                noise_margin_policy={"fraction": .10, "minimum_g": .5,
                                     "scope": "separate startup and cruise; raw bypass and weighted score"},
                shadow_validation={"status": "pending", "live_use_authorized": False},
                limits=experiment["limits"] + [
                    "An invalid shadow profile does not stop qualified raw delivery-comparison homes.",
                    "Delivery interval is not sensor sampling rate or proof of less physical impact."])
        if mapped_compare:
            experiment.update(
                impact_metric="mapped_axis", frozen_detector=frozen_detector,
                baseline_samples=0, training_samples=0, heldout_samples=0,
                discovery_samples=0, raw_threshold_g=None,
                detector_threshold_g=frozen_detector["threshold_g"],
                comparison_design="paired calibrated mapped-axis homes; alternate control/fast then fast/control; no discovery, XYZ fitting or replay",
                gc_policy="same guard for every mapped-axis control/fast home; stationary collection before each guarded native home",
                noise_margin_policy=None,
                shadow_validation={"status": "not_applicable", "live_use_authorized": False,
                                   "reason": "mapped transport comparison does not fit or replay XYZ profiles"},
                limits=["Host freshness checks and watchdogs are reactor-dependent; no MCU-independent stop-time guarantee.",
                        "Mapping, calibrated threshold and any fixed notch are frozen for the entire comparison.",
                        "No automatic notch selection, XYZ fitting, speed search or persistence.",
                        "Delivery interval is not sensor sampling rate or proof of less physical impact.",
                        "A rejected or faulted home stops without an automatic return."])
        self._run_diagnostic(gcmd, [axis], samples, experiment=experiment,
                             fitter=None if mapped_compare else module.fit_experimental_profile,
                             shadow_replayer=getattr(module, "replay_shadow_capture", None),
                             mapped_validator=getattr(module, "validate_mapped_comparison_capture", None))

    def _mapped_comparison_detector(self, axis):
        """Require a loaded calibrated detector; manual/staged limits are not its qualification."""
        self._check_pending_mapping(axis)
        model = self.model
        if model is None or axis not in model.thresholds:
            raise self._error("mapped comparison requires a loaded calibrated model; SAVE_CONFIG and restart first")
        metadata = model.metadata[axis]
        if metadata.get("impact_metric") != "mapped_axis":
            raise self._error("mapped comparison requires a loaded mapped-axis model")
        pending = self.pending_model_metadata.get(axis)
        if pending is not None and pending != metadata:
            raise self._error("mapped comparison has a staged calibration; SAVE_CONFIG and restart first")
        threshold = self.owner.threshold_g[axis]
        if (axis in self.manual_axes or self._temporary_manual_threshold(axis)
                or type(threshold) not in (int, float) or not math.isfinite(threshold)
                or threshold <= 0 or threshold != model.thresholds[axis]):
            raise self._error("mapped comparison requires the calibrated threshold without a manual override")
        mapping = self.detection_axis_mapping(axis)
        if mapping is None:
            raise self._error("mapped comparison lacks its calibrated axis mapping")
        context = self._model_context(axis)
        if any(metadata.get(key) != value for key, value in context.items()):
            raise self._error("mapped comparison calibration context changed; recalibrate before motion")
        signal_filter = self._filter_settings(axis)
        if metadata.get("signal_filter", {"type": "disabled"}) != signal_filter:
            raise self._error("mapped comparison calibration uses a different signal filter; recalibrate before motion")
        filter_rate = metadata.get("filter_sample_rate_hz")
        if signal_filter.get("type") != "disabled" and (
                type(filter_rate) not in (int, float) or not math.isfinite(filter_rate) or filter_rate <= 0):
            raise self._error("mapped comparison calibrated notch lacks its sensor sample rate; recalibrate before motion")
        return json.loads(json.dumps({"impact_metric": "mapped_axis", "axis": axis,
            "axis_mapping": mapping, "threshold_g": threshold, "signal_filter": signal_filter,
            "filter_sample_rate_hz": metadata.get("filter_sample_rate_hz"),
            "model_context": context}, allow_nan=False))

    def _check_mapped_comparison_detector(self, session):
        expected = session["experiment"]["frozen_detector"]
        if self._mapped_comparison_detector(expected["axis"]) != expected:
            raise self._error("mapped comparison detector changed; no further motion or automatic return")

    def _diagnostic_recenter(self, session, recorder, axis):
        before = troubleshoot_snapshot(self)
        start = self.owner.toolhead.get_position()[AXES[axis]]
        center = self._geometry(axis)[0]
        speed = min(self.reposition_speed, session["configured_speeds"][axis])
        recorder.record_event("return_planned", axis=axis,
                              commanded_delta_mm_signed=center - start,
                              target_mm=center, speed_mm_s=speed,
                              restored_velocity_and_acceleration=before.get("max_velocity_and_acceleration"), before=before)
        recorder.current_home["return_planned"] = {
            "commanded_delta_mm_signed": center - start, "target_mm": center, "speed_mm_s": speed,
            "restored_velocity_and_acceleration": before.get("max_velocity_and_acceleration"),
            "settle_time_s": self.calibration_settle_time}
        self._recenter(axis)
        after = troubleshoot_snapshot(self)
        recorder.current_home.update(return_completed=True, return_after=after,
            return_commanded_delta_mm_signed=self.owner.toolhead.get_position()[AXES[axis]] - start)
        recorder.record_event("return_completed", after=after,
                              commanded_delta_mm_signed=self.owner.toolhead.get_position()[AXES[axis]] - start)

    @staticmethod
    def _experimental_reference_envelope(captures, maximum):
        observed, errors = [], []
        for number, capture in enumerate(captures, 1):
            value = (capture.get("detector") or {}).get("experimental_envelope")
            envelope = dict(value) if isinstance(value, dict) else {}
            oldest, newest = envelope.get("max_oldest_eligible_age_s"), envelope.get("max_newest_eligible_age_s")
            count = envelope.get("eligible_batches")
            valid = (type(oldest) in (int, float) and math.isfinite(oldest)
                     and type(newest) in (int, float) and math.isfinite(newest)
                     and type(count) is int and count > 0
                     and type(envelope.get("future_sample_seen")) is bool)
            if not valid:
                errors.append("reference %d lacks complete detector-processing age evidence" % number)
            elif envelope["future_sample_seen"]:
                errors.append("reference %d contains future sample timing" % number)
            elif oldest > maximum:
                errors.append("reference %d oldest eligible sample age %.6g s exceeds MAX_SAMPLE_AGE=%.6g s"
                              % (number, oldest, maximum))
            elif newest > oldest + 1e-9:
                errors.append("reference %d has inconsistent detector-processing ages" % number)
            observed.append(dict(envelope, reference_sample=number))
        if len(captures) != 10:
            errors.append("exactly ten reference age envelopes are required")
        return {"accepted": not errors, "max_sample_age_s": maximum,
                "semantics": "maximum oldest eligible post-trim sample age at detector processing; not freshest sample or transport-only latency",
                "references": observed, "errors": errors,
                "physical_stop_deadline_guaranteed": False}

    def _experimental_delivery_preflight(self, session, pairs):
        """Inspect only the existing backend interface; never discover driver APIs by trial."""
        backend = getattr(self.owner, "backend", None)
        order = [{"pair": pair + 1, "order": slot + 1, "variant": variant}
                 for pair in range(pairs)
                 for slot, variant in enumerate(("control", "fast") if pair % 2 == 0
                                                else ("fast", "control"))]
        comparison = {"backend": getattr(backend, "kind", "beacon_raw") if backend is not None else "beacon_raw",
                      "pairs_requested": pairs, "homes_requested": pairs * 2,
                      "planned_order": order, "supported": False, "preflight_safe": True,
                      "reason": "Beacon raw transport has no adjustable delivery interval",
                      "normal_requested_interval_s": None, "control_interval_s": None,
                      "fast_requested_interval_s": None, "fast_effective_interval_s": None,
                      "intervention_requested": False, "intervention_observed": False,
                      "sensor_sampling_rate_changed": False,
                      "restoration": {"complete": True, "errors": [], "policy":
                          "only restore our unchanged override after stream stop; preserve external changes"}}
        session["experiment"]["delivery_comparison"] = comparison
        if backend is None:
            return comparison
        def reject(reason):
            comparison.update(reason=reason, preflight_safe=False)
            return comparison
        if getattr(backend, "kind", None) != "klipper_batch":
            return reject("unsupported backend kind; no known delivery-interval interface")
        helper = getattr(backend, "helper", None)
        legacy = getattr(backend, "legacy", None)
        attrs = (getattr(backend, "interval_attr", None), getattr(backend, "timer_attr", None))
        expected = ("update_interval", "update_timer") if legacy is True else ("batch_interval", "batch_timer")
        if (type(legacy) is not bool or attrs != expected or helper is None
                or not callable(getattr(helper, "add_client", None))
                or (legacy and not isinstance(getattr(helper, "clients", None), dict))
                or not callable(getattr(backend, "start", None))
                or not callable(getattr(backend, "stop", None))):
            return reject("unsupported driver helper shape; no motion requested")
        normal, helper_interval = getattr(backend, "interval", None), getattr(helper, attrs[0], None)
        valid = lambda value: type(value) in (float, int) and math.isfinite(value) and value > 0.
        if not valid(normal) or not valid(helper_interval) or not .001 <= normal <= .020:
            return reject("invalid backend or helper delivery interval; no motion requested")
        if (getattr(backend, "active", None) is not False
                or getattr(self.owner, "stream_on", None) is not False
                or getattr(backend, "saved_interval", object()) is not None
                or getattr(backend, "applied_interval", object()) is not None):
            return reject("delivery stream is active or its interval state is not clean; no motion requested")
        control, fast = min(normal, helper_interval), min(normal, .002)
        comparison.update(normal_requested_interval_s=normal, control_interval_s=control,
                          fast_requested_interval_s=fast, fast_effective_interval_s=min(fast, helper_interval),
                          original_helper_interval_s=helper_interval)
        session["delivery_state"] = {"backend": backend, "helper": helper,
                                     "interval_attr": attrs[0], "timer_attr": attrs[1],
                                     "normal": normal, "helper_interval": helper_interval,
                                     "override": None}
        if normal > .005:
            comparison["reason"] = "interval above 5 ms also affects startup safety budgets; delivery-only intervention unsupported"
        elif min(fast, helper_interval) >= control:
            comparison["reason"] = "effective delivery interval is already at or below 2 ms; no shortening available"
        else:
            comparison.update(supported=True, intervention_requested=True,
                              reason="known Klipper batch helper; existing start/stop applies and restores the reporting interval")
        return comparison

    def _experimental_delivery_check(self, session, expected_interval):
        state = session.get("delivery_state")
        if state is None:
            return
        backend, helper = state["backend"], state["helper"]
        if (getattr(self.owner, "backend", None) is not backend
                or getattr(backend, "helper", None) is not helper
                or getattr(backend, "interval_attr", None) != state["interval_attr"]
                or getattr(backend, "timer_attr", None) != state["timer_attr"]):
            raise self._error("delivery backend interface changed; no further motion")
        if (getattr(self.owner, "stream_on", None) is not False
                or getattr(backend, "active", None) is not False
                or getattr(backend, "saved_interval", object()) is not None
                or getattr(backend, "applied_interval", object()) is not None):
            raise self._error("delivery stream did not stop cleanly; no further motion")
        if getattr(backend, "interval", None) != expected_interval:
            raise self._error("delivery interval changed externally; preserving that value, no further motion")
        if getattr(helper, state["interval_attr"], None) != state["helper_interval"]:
            raise self._error("driver helper interval changed or was not restored; preserving that value, no further motion")

    def _experimental_delivery_restore(self, session):
        state = session.get("delivery_state")
        if state is None:
            return
        comparison = session["experiment"]["delivery_comparison"]
        restoration = comparison["restoration"]
        backend = state["backend"]
        expected = state["normal"] if state["override"] is None else state["override"]
        try:
            # Check independently before writing: a conflicting helper interval
            # must not prevent restoring our own backend request while stopped.
            if (getattr(self.owner, "backend", None) is backend
                    and getattr(self.owner, "stream_on", None) is False
                    and getattr(backend, "active", None) is False
                    and getattr(backend, "saved_interval", object()) is None
                    and getattr(backend, "applied_interval", object()) is None
                    and getattr(backend, "interval", None) == expected):
                backend.interval = state["normal"]
                state["override"] = None
            self._experimental_delivery_check(session, state["normal"])
        except Exception as exc:
            restoration["complete"] = False
            if str(exc) not in restoration["errors"]:
                restoration["errors"].append(str(exc))
            raise
        finally:
            restoration.update(backend_interval_after_s=getattr(backend, "interval", None),
                               helper_interval_after_s=getattr(state["helper"], state["interval_attr"], None))

    @contextlib.contextmanager
    def _experimental_delivery_scope(self, session, planned_variant):
        comparison = session["experiment"]["delivery_comparison"]
        home = session["troubleshoot_recorder"].current_home
        supported, state = comparison["supported"], session.get("delivery_state")
        requested = (comparison["fast_requested_interval_s"] if planned_variant == "fast"
                     else comparison["normal_requested_interval_s"])
        home.update(delivery_variant=planned_variant if supported else "unavailable",
                    delivery_planned_variant=planned_variant, delivery_supported=supported,
                    delivery_control_interval_s=comparison["control_interval_s"],
                    delivery_requested_interval_s=requested if supported else comparison["normal_requested_interval_s"],
                    delivery_effective_interval_s=None, delivery_intervention_applied=False,
                    delivery_unavailable_reason=None if supported else comparison["reason"],
                    delivery_interval_restored=None)
        try:
            if state is not None:
                self._experimental_delivery_check(session, state["normal"])
                if supported:
                    state["backend"].interval = requested
                    state["override"] = requested
            if self.owner.experimental_profile is not None:
                raise self._error("raw delivery comparison cannot arm an experimental profile")
            yield
            if supported:
                observation = home.get("delivery_observation") or {}
                effective = min(state["helper_interval"], requested)
                if (not observation.get("count") or observation.get("consistent") is not True
                        or home.get("delivery_effective_interval_s") != effective):
                    raise self._error("delivery interval was not consistently observed at the requested value; no automatic return")
                comparison["intervention_observed"] |= home["delivery_intervention_applied"]
        finally:
            try:
                self._experimental_delivery_restore(session)
                home["delivery_interval_restored"] = True
            except Exception:
                home["delivery_interval_restored"] = False
                raise

    def _run_diagnostic(self, gcmd, axes, samples, experiment=None, fitter=None, shadow_replayer=None,
                        mapped_validator=None):
        # Same idle/native-home/unhomed/geometry preflight as ACCURACY. PNG
        # dependencies are deliberately optional: evidence must survive failure.
        self._begin(gcmd, "troubleshoot", axes=axes)
        session, recorder = self.session, None
        mode = "experiment" if experiment else "troubleshoot"
        shadow_mode = bool(experiment and experiment.get("mode") == "SHADOW")
        compare_mode = bool(experiment and experiment.get("mode") == "COMPARE")
        mapped_compare = bool(compare_mode and experiment.get("impact_metric") == "mapped_axis")
        total_samples = samples * (2 if compare_mode else 1) + (10 if experiment and not mapped_compare else 0)
        first_sample = 1 if mapped_compare else 0
        session.update(state="running", axes=axes, samples_requested=samples,
                       attempt_limit=len(axes) * (total_samples + 1 - first_sample), sample_index=0,
                       configured_speeds={axis: self.owner.rails_by_axis[axis].get_homing_info().speed
                                          for axis in axes},
                       pending_record=None, last_arm_time=None,
                       accuracy_generation=self.owner.operation_generation,
                       accuracy_preflight_generation=self.preflight_generation,
                       accuracy_center_reference=None,
                       axis_results={axis: {"trials": [], "discovery": None, "rejected": None}
                                     for axis in axes})
        baseline_captures, baseline_records = [], []
        def experiment_checkpoint():
            self._check_running(session)
            self.reactor.pause(self.reactor.monotonic())
            self._check_running(session)
        if experiment:
            session.update(experiment=experiment, experiment_phase="discovery",
                           saved_experimental_profile=getattr(self.owner, "experimental_profile", None))
        try:
            if experiment:
                self.owner.experimental_profile = None
            recorder = TroubleshootRecorder(self, session)
            session["troubleshoot_recorder"] = recorder
            self.owner.troubleshoot = recorder
            recorder.start()
            recorder.record_event("workflow_start", axes=axes, samples_requested=samples,
                                  thresholds_g=session["saved_thresholds"],
                                  speeds_mm_s=session["configured_speeds"], homing_accel_mm_s2=self.owner.homing_accel)
            if compare_mode:
                delivery = self._experimental_delivery_preflight(session, samples)
                recorder.record_event("experimental_delivery_preflight", comparison=delivery)
                if not delivery["preflight_safe"]:
                    raise self._error("delivery comparison preflight rejected: " + delivery["reason"])
                if mapped_compare:
                    self._info("Experiment COMPARE: %d pairs (%d mapped-axis homes), alternating control/fast then fast/control. "
                               "Calibrated mapping, threshold and fixed notch are frozen; no discovery, fitting or persistence"
                               % (samples, samples * 2))
                else:
                    self._info("Experiment COMPARE: one discovery, 6 training and 4 heldout RAW homes, then "
                           "%d pairs (%d RAW homes), alternating control/fast then fast/control. "
                           "Original threshold, configured speed and same GC guard; no weighted activation or persistence"
                           % (samples, samples * 2))
                if not delivery["supported"]:
                    self._info("Delivery intervention unavailable: %s. Homes retain the active detector and are labelled unavailable; "
                               "this run cannot demonstrate a delivery speedup" % delivery["reason"])
            elif shadow_mode:
                self._info("Experiment SHADOW: one discovery, 6 training and 4 heldout raw homes, then "
                           "%d additional RAW homes if the frozen shadow profile passes its diagnostic checks. "
                           "Weighted decisions are replayed after each home and NEVER control motion; "
                           "same configured speed, threshold and GC guard; no persistence" % samples)
            elif experiment:
                self._info("Experiment: one discovery, 6 training and 4 heldout reference homes, then "
                           "%d frozen-profile candidate homes if fitting passes. Fixed configured speed, "
                           "same GC guard in all phases; no persistence or physical-contact claim" % samples)
            else:
                self._info("Troubleshoot keeps active speeds, acceleration and thresholds fixed; "
                           "%d measured homes per axis plus one excluded discovery. "
                           "Bad homes stop without automatic return or recalibration" % samples)
            session["accuracy_center_reference"] = self._accuracy_position_reference()
            for axis_index, axis in enumerate(axes):
                session["axis"] = axis
                for sample in range(first_sample, total_samples + 1):
                    self._check_running(session)
                    session.update(sample_index=sample, pending_record=None)
                    recorder.begin_home(axis, sample)
                    recorder.current_home["expected_travel_mm"] = self._geometry(axis)[1]
                    planned_variant = "control"
                    if experiment:
                        phase = ("discovery" if sample == 0 else "training" if sample <= 6
                                 else "holdout" if sample <= 10 else "shadow" if shadow_mode else "candidate")
                        if compare_mode:
                            plan_index = sample - 1 if mapped_compare else sample - 11
                            plan = delivery["planned_order"][plan_index] if plan_index >= 0 else None
                            planned_variant = plan["variant"] if plan else "control"
                            recorder.current_home.update(comparison_pair=plan["pair"] if plan else None,
                                                         comparison_order=plan["order"] if plan else None)
                            if plan:
                                phase = "delivery_" + (planned_variant if delivery["supported"] else "unavailable")
                                self._info("COMPARE pair %d/%d, home %d/2: %s%s; %s detector"
                                           % (plan["pair"], samples, plan["order"], planned_variant.upper(),
                                              "" if delivery["supported"] else " (intervention unavailable)",
                                              "calibrated mapped-axis" if mapped_compare else "RAW XYZ"))
                        session["experiment_phase"] = experiment["phase"] = phase
                        recorder.current_home.update(phase=phase,
                            gc_guard={"requested": experiment["gc_guard_requested"], "restored": None},
                            profile_frozen=(mapped_compare or phase in ("candidate", "shadow") or
                                            (compare_mode and sample > 10 and
                                             session.get("comparison_shadow_profile") is not None)))
                    try:
                        if mapped_compare:
                            self._check_mapped_comparison_detector(session)
                            recorder.current_home["frozen_detector"] = experiment["frozen_detector"]
                        home_scope = (self._experimental_delivery_scope(session, planned_variant)
                                      if compare_mode else contextlib.nullcontext())
                        with home_scope:
                            record, capture = self._home(axis)
                        if mapped_compare:
                            self._check_mapped_comparison_detector(session)
                            try:
                                receipt = mapped_validator(capture, record, experiment["frozen_detector"],
                                                           max_age_s=experiment["max_sample_age_s"])
                            except (ValueError, TypeError, KeyError, IndexError) as exc:
                                raise self._error("mapped comparison capture rejected: %s; no automatic return" % exc)
                            recorder.current_home["mapped_comparison_receipt"] = receipt
                            record["mapped_comparison_verified"] = True
                        quality, reason = self._quality(axis, record)
                        recorder.current_home["quality"] = quality
                        if experiment:
                            record["experiment_quality"] = quality
                        if quality != "good":
                            session["axis_results"][axis]["rejected"] = record
                            raise self._error(reason + ("; %s stopped without automatic return "
                                              "or recalibration; manually recenter before another run" % mode))
                        shadow_profile = session.get("comparison_shadow_profile") if compare_mode else None
                        if (shadow_mode or (compare_mode and shadow_profile is not None)) and sample > 10:
                            self._check_running(session)
                            profile = shadow_profile if compare_mode else experiment["fit"]["shadow"]["profile"]
                            try:
                                outcome = shadow_replayer(profile, capture, record, axis=axis,
                                                          checkpoint=experiment_checkpoint)
                            except Exception as exc:
                                if not compare_mode:
                                    raise
                                self._check_running(session)
                                outcome = {"error": str(exc), "within_negative_guard": False,
                                           "no_later_than_reference": False,
                                           "noise_margin": {"qualified": False, "reason_codes": ["invalid_replay_evidence"]}}
                            recorder.current_home.update(shadow=outcome, shadow_profile=profile)
                            experiment["shadow_results"].append(dict(outcome,
                                home_id=recorder.current_home.get("home_id")))
                            recorder.record_event("experimental_shadow_replay", outcome=outcome,
                                                  live_use_authorized=False)
                            self._check_running(session)
                            valid_shadow = bool(outcome.get("within_negative_guard") and outcome.get("no_later_than_reference"))
                            if compare_mode:
                                valid_shadow &= (outcome.get("noise_margin") or {}).get("qualified") is True
                                if not valid_shadow:
                                    experiment["shadow_validation"].update(status="invalid", reason="fresh raw home failed frozen shadow replay or noise margin")
                                    self._info("Frozen shadow profile failed a replay or noise-margin check. "
                                               "Qualified RAW delivery comparison continues; live use remains unauthorized")
                            elif not valid_shadow:
                                raise self._error("shadow replay detected outside the near-event window; "
                                                  "raw home retained, stopped without automatic return")
                            record["shadow_capture_verified"] = valid_shadow
                        if sample == 0:
                            session["axis_results"][axis]["discovery"] = record
                        elif mapped_compare or not experiment or sample > 10:
                            session["axis_results"][axis]["trials"].append(record)
                        if experiment and not mapped_compare and 1 <= sample <= 10:
                            baseline_captures.append(capture)
                            baseline_records.append(record)
                            if sum(len(item["samples"]) for item in baseline_captures) > 1000000:
                                raise self._error("reference capture memory limit reached; experiment stopped without automatic return")
                        recorder.finish_home(record)
                    except Exception as exc:
                        pending = session.get("pending_record")
                        # Faults may occur before the ordinary record exists.
                        # Do not substitute a previous home's record.
                        recorder.finish_home(pending, exc)
                        raise
                    if experiment and not mapped_compare and sample == 10:
                        self._check_running(session)
                        envelope = self._experimental_reference_envelope(
                            baseline_captures, experiment["max_sample_age_s"])
                        experiment["freshness_preflight"] = envelope
                        recorder.record_event("experimental_freshness_preflight", envelope=envelope)
                        if not envelope["accepted"] and not compare_mode:
                            raise self._error("experimental freshness preflight rejected: %s; "
                                              "no candidate homes or automatic return" % "; ".join(envelope["errors"]))
                        fit_options = {"shadow": True} if shadow_mode or compare_mode else {}
                        if compare_mode:
                            fit_options.update(noise_margin_fraction=.10, noise_margin_g=.5)
                        if compare_mode and not envelope["accepted"]:
                            experiment["fit"] = {"accepted": False, "profile": None,
                                "reason": "reference freshness envelope rejected",
                                "shadow": {"status": "rejected", "profile": None,
                                           "reason": "reference freshness envelope rejected", "errors": envelope["errors"]}}
                        else:
                            try:
                                experiment["fit"] = fitter(baseline_captures, baseline_records,
                                                            axis=axis, max_age_s=experiment["max_sample_age_s"],
                                                            checkpoint=experiment_checkpoint, **fit_options)
                            except Exception as exc:
                                if not compare_mode:
                                    raise
                                self._check_running(session)
                                experiment["fit"] = {"accepted": False, "profile": None,
                                    "reason": "shadow fitting failed: %s" % exc,
                                    "shadow": {"status": "rejected", "profile": None,
                                               "reason": "shadow fitting failed: %s" % exc}}
                        self._check_running(session)
                        baseline_captures.clear()
                        recorder.record_event("experimental_profile_fit", fit=experiment["fit"])
                        if shadow_mode or compare_mode:
                            shadow = experiment["fit"].get("shadow") or {}
                            profile = shadow.get("profile")
                            if profile:
                                for phase in ("training", "holdout"):
                                    homes = [home for home in recorder.homes if home.get("phase") == phase]
                                    for home, outcome in zip(homes, shadow.get(phase, [])):
                                        home.update(shadow=outcome, shadow_profile=profile)
                            ready = shadow.get("status") == "ready" and bool(profile)
                            if compare_mode:
                                experiment["shadow_validation"].update(status="ready" if ready else "rejected",
                                    reason=shadow.get("reason", experiment["fit"].get("reason")))
                                session["comparison_shadow_profile"] = (json.loads(json.dumps(profile, allow_nan=False))
                                                                         if ready else None)
                            if not ready and not compare_mode:
                                raise self._error("experimental shadow profile rejected: %s; stopped without automatic return"
                                                  % shadow.get("reason", experiment["fit"].get("reason")))
                            if ready:
                                self._info("Shadow profile frozen for diagnostic replay only; live detector remains raw XYZ. "
                                           "Near-event anticipation is not verified physical contact")
                            else:
                                self._info("Shadow profile rejected; qualified RAW delivery comparison continues without replay. "
                                           "No live profile is authorized")
                        elif not experiment["fit"].get("accepted") or not experiment["fit"].get("profile"):
                            raise self._error("experimental profile rejected: %s; stopped without automatic return"
                                              % experiment["fit"].get("reason", "no accepted profile"))
                        # Freeze a private JSON-only profile; neither subsequent
                        # candidate evidence nor detector instances retrain it.
                        if not (shadow_mode or compare_mode):
                            self.owner.experimental_profile = json.loads(json.dumps(
                                experiment["fit"]["profile"], allow_nan=False))
                            experiment["candidate_activated"] = True
                    del capture
                    if sample < total_samples or axis_index < len(axes) - 1:
                        if mapped_compare:
                            self._check_mapped_comparison_detector(session)
                        if compare_mode and session.get("delivery_state"):
                            self._experimental_delivery_check(session, session["delivery_state"]["normal"])
                        self._diagnostic_recenter(session, recorder, axis)
            axis, record, _source = session["terminal_home"]
            if mapped_compare:
                self._check_mapped_comparison_detector(session)
            if compare_mode and session.get("delivery_state"):
                self._experimental_delivery_check(session, session["delivery_state"]["normal"])
            recorder.record_event("terminal_release_planned", axis=axis,
                                  back_off_mm=session["saved_back_off"][axis],
                                  before=troubleshoot_snapshot(self))
            self._release_terminal_home(axis, record)
            recorder.record_event("terminal_release_completed", after=troubleshoot_snapshot(self))
            self._finish({"result": "complete", "mode": mode})
        except Exception as exc:
            if experiment:
                experiment["failure_exception"] = _load_troubleshoot_module().exception_context(
                    exc, session.get("experiment_phase", "diagnostic"))
            if self.session is session and not session.get("finishing"):
                self._finish({"result": "aborted", "mode": mode, "reason": str(exc)}, release=True)
            raise
        finally:
            # Cancellation may finalize inside native G28. Its capture and core
            # cleanup unwind before this outer export; never write from a hook.
            self.owner.troubleshoot = None
            delivery_cleanup_error = None
            if compare_mode:
                try:
                    self._experimental_delivery_restore(session)
                except Exception as exc:
                    delivery_cleanup_error = str(exc)
                    experiment["delivery_cleanup_exception"] = _load_troubleshoot_module().exception_context(
                        exc, "delivery_cleanup")
            if experiment:
                self.owner.experimental_profile = session["saved_experimental_profile"]
                baseline_captures.clear()
            if recorder is not None:
                recorder.timing.close()
            result = dict(self.last_result or {"result": "aborted"}, mode=mode,
                          run_id=session["run_id"], axes=axes, samples_requested=samples,
                          attempts=session["attempts"],
                          completed_samples={axis: len(item["trials"]) for axis, item in session["axis_results"].items()},
                          statistics={axis: self._accuracy_statistics(item["trials"])
                                      for axis, item in session["axis_results"].items()})
            if delivery_cleanup_error:
                result.update(result="aborted", delivery_cleanup_error=delivery_cleanup_error,
                              reason=result.get("reason") or delivery_cleanup_error)
            if experiment:
                experiment["statistics"] = {phase: self._accuracy_statistics(
                    [record for record in session["records"] if record.get("workflow_phase") == phase
                     and record.get("capture_valid") and record.get("experiment_quality") == "good"
                     and (phase != "shadow" or record.get("shadow_capture_verified"))])
                    for phase in (("delivery_control", "delivery_fast", "delivery_unavailable") if mapped_compare else
                                  ("training", "holdout", "delivery_control", "delivery_fast", "delivery_unavailable")
                                  if compare_mode else ("training", "holdout", "shadow") if shadow_mode else
                                  ("training", "holdout", "candidate"))}
                experiment["runtime_restored"] = {
                    "thresholds": self.owner.threshold_g == session["saved_thresholds"],
                    "speeds": all(self.owner.rails_by_axis[axis].get_homing_info().speed == speed
                                  for axis, speed in session["configured_speeds"].items()),
                    "profile": self.owner.experimental_profile is session["saved_experimental_profile"]}
                experiment["runtime_restored"]["gc"] = (all(
                    home.get("gc_guard", {}).get("restored") is True for home in recorder.homes
                    if home.get("gc_guard", {}).get("stationary_collection")) if recorder else True)
                if compare_mode:
                    experiment["runtime_restored"]["interval"] = bool(
                        experiment.get("delivery_comparison", {}).get("restoration", {}).get("complete", False)
                        and delivery_cleanup_error is None)
                if mapped_compare:
                    try:
                        self._check_mapped_comparison_detector(session)
                        experiment["runtime_restored"]["detector"] = True
                    except Exception as exc:
                        experiment["runtime_restored"]["detector"] = False
                        experiment["frozen_detector_cleanup_error"] = str(exc)
                        result.update(result="aborted", reason=result.get("reason") or str(exc))
                result["experiment"] = experiment
            try:
                if recorder is not None:
                    recorder.record_event("workflow_cleanup_observed", result=result["result"],
                                          cleanup_complete=session.get("troubleshoot_cleanup_complete", False))
                    recorder.close()  # Detach hooks even if export cannot start.
                    result["artifacts"] = recorder.export(result)
                    self._info("%s evidence folder: %s" % (mode.capitalize(), result["artifacts"]["folder"]))
                    if result["artifacts"].get("archive"):
                        self._info("%s shareable ZIP: %s" % (mode.capitalize(), result["artifacts"]["archive"]))
                    else:
                        self._info("%s ZIP could not be created: %s; evidence remains in %s" % (
                            mode.capitalize(), result["artifacts"].get("zip_error", "archive unavailable"),
                            result["artifacts"]["folder"]))
                    if result["artifacts"]["render"]["result"] != "complete":
                        self._info("Troubleshoot PNG export failed; raw CSV and manifest remain available")
            except Exception as exc:
                result["export_error"] = str(exc)
                if experiment:
                    result["export_exception"] = _load_troubleshoot_module().exception_context(exc, "export")
                result["artifact_folder"] = getattr(recorder, "folder", None)
                self._info("Troubleshoot evidence export failed: %s; partial folder: %s" % (
                    exc, result["artifact_folder"]))
            finally:
                self.last_result = result
                if self.session is session:
                    self.session = None
                self.reactor.update_timer(self.timer, self.reactor.NEVER)

    def cmd_ACCURACY(self, gcmd):
        requested = str(gcmd.get("AXIS", "XY")).strip().lower()
        if requested not in ("x", "y", "xy"):
            raise gcmd.error("AXIS must be X, Y or XY")
        samples = gcmd.get_int("SAMPLES", 10, minval=2, maxval=50)
        # Saving belongs only to a fully successful recovery calibration.
        if gcmd.get("SAVE_CONFIG", None) is not None:
            raise gcmd.error("SAVE_CONFIG is not supported by ACCEL_HOMING_ACCURACY")
        self._require_centered(gcmd)
        self._chart_preflight()
        axes = list(requested)
        session = None
        recovery = False
        try:
            self._begin(gcmd, "accuracy", axes=axes)
            session = self.session
            session.update(state="running", axes=axes, samples_requested=samples,
                           attempt_limit=len(axes) * (samples + 1), sample_index=0,
                           configured_speeds={axis: self.owner.rails_by_axis[axis].get_homing_info().speed
                                              for axis in axes},
                            pending_record=None, last_arm_time=None,
                            accuracy_generation=self.owner.operation_generation,
                            accuracy_preflight_generation=self.preflight_generation,
                            accuracy_center_reference=None,
                           axis_results={axis: {"requested_samples": samples, "complete": False,
                                                "discovery": None, "discovery_capture_paths": None,
                                                "trials": [], "statistics": None,
                                                "capture_paths": [], "rejected": None}
                                         for axis in axes})
            self._info("Accuracy uses the configured homing speed and threshold. CENTERED=1 "
                       "confirms manually centered XY with nozzle clearance; each axis's first "
                       "home is discovery only and is excluded from measured statistics")
            try:
                self._check_running(session)
                session["accuracy_center_reference"] = self._accuracy_position_reference()
                self._check_running(session)
                self._accuracy_trials(session)
                self._check_running(session)
                if session.get("accuracy_recovery_pending"):
                    self._finish({"result": "aborted", "reason": session["accuracy_recovery_pending"]["reason"],
                                  "recovery": dict(session["accuracy_recovery_pending"])})
                    recovery = True
                    return
                # Validate immutable in-memory captures before terminal release.
                # Failed attempts and aborted runs never create capture PNGs.
                try:
                    validate_accuracy(self.charts_directory, session["run_id"], session["axis_results"],
                                      **self._chart_options(session))
                except (ValueError, OSError) as exc:
                    raise self._error("accuracy summary validation failed: %s" % exc) from exc
                axis, record, _source = session["terminal_home"]
                self._release_terminal_home(axis, record)
                self._finish({"result": "complete"})
                if self.last_result["result"] != "complete":
                    raise self._error(self.last_result.get("reason", "accuracy export failed"))
            except Exception as exc:
                if self.session is session:
                    self._finish({"result": "aborted", "reason": str(exc)}, release=True)
                raise
        finally:
            error_active = sys.exc_info()[0] is not None
            try:
                self._cleanup_accuracy_captures(None, session, error_active)
                if recovery and not error_active:
                    self._start_accuracy_recalibration(session)
            finally:
                if self.session is session and session is not None and session.get("accuracy_recovery_pending"):
                    self.session = None
                    self.reactor.update_timer(self.timer, self.reactor.NEVER)

    @staticmethod
    def _accuracy_statistics(records):
        return accuracy_statistics(records)

    def _accuracy_trials(self, session):
        for axis_index, axis in enumerate(session["axes"]):
            session["axis"] = axis
            axis_result = session["axis_results"][axis]
            for sample_index in range(session["samples_requested"] + 1):
                self._check_running(session)
                session["sample_index"] = sample_index
                session["pending_record"] = None
                record, capture = self._home(axis)
                quality, reason = self._quality(axis, record)
                if quality != "good":
                    axis_result["rejected"] = record
                elif sample_index == 0:
                    axis_result["discovery"] = record
                else:
                    record["travel_excess_mm"] = self._travel_excess(axis, record)
                    axis_result["trials"].append(record)
                    axis_result["capture_paths"].append(None)
                    axis_result["statistics"] = self._accuracy_statistics(axis_result["trials"])
                    axis_result["complete"] = len(axis_result["trials"]) == session["samples_requested"]
                try:
                    if quality != "good":
                        if quality == "early":
                            try:
                                self._prepare_accuracy_recovery(session, axis, record, reason)
                            except self.printer.command_error as exc:
                                raise self._error("%s; no automatic move follows this error; manually recenter" % exc) from exc
                            return
                        raise self._error(reason + "; no automatic move follows this result; manually recenter")
                    paths = prepare_capture(
                                          "%s_a%03d" % (session["run_id"], session["attempts"]),
                                          axis, capture, record,
                                          check_running=lambda: self._chart_check(session))
                except (ValueError, OSError) as exc:
                    raise self._error("accuracy capture export failed: %s" % exc) from exc
                finally:
                    # Bound memory to one capture, even on export rejection.
                    del capture
                self._check_running(session)
                if sample_index == 0:
                    axis_result["discovery_capture_paths"] = paths
                    self._info("%s discovery home qualified; excluded from accuracy statistics" % axis.upper())
                else:
                    axis_result["capture_paths"][-1] = paths
                    self._info("%s accuracy measurement %d/%d retained; travel %+.3f mm beyond the "
                               "midpoint-to-stop distance" % (
                                   axis.upper(), sample_index, session["samples_requested"],
                                   record["travel_excess_mm"]))
                # Only a qualified current home authorizes a return to center.
                # X must also return after its final trial before Y discovery.
                if sample_index < session["samples_requested"] or axis_index < len(session["axes"]) - 1:
                    self._recenter(axis)

    def _accuracy_result(self, session, ending):
        pending = session.get("pending_record")
        if pending is not None:
            axis_result = session["axis_results"][session["axis"]]
            if pending is not axis_result["discovery"] and not any(
                    pending is record for record in axis_result["trials"]):
                axis_result["rejected"] = pending
        for axis, axis_result in session["axis_results"].items():
            stats = axis_result["statistics"] = self._accuracy_statistics(axis_result["trials"])
            count = len(axis_result["trials"])
            axis_result["complete"] = count == session["samples_requested"]
            detail = ("count %d/%d; no qualified measured homes" % (count, session["samples_requested"])
                      if stats is None else
                      "count %d/%d; min %.3f mm; max %.3f mm; mean %.6f mm; spread %.3f mm; "
                      "stddev %s mm; variance %s mm^2 (%s)" % (
                          count, session["samples_requested"], stats["min_mm"], stats["max_mm"],
                          stats["mean_mm"], stats["spread_mm"],
                          "unavailable" if stats["stddev_mm"] is None else "%.6f" % stats["stddev_mm"],
                          "unavailable" if stats["variance_mm2"] is None else "%.9f" % stats["variance_mm2"],
                          stats["variance_definition"]))
            excess = axis_result["travel_excess_mm"] = self._travel_excess_summary(axis, axis_result["trials"])
            if excess is not None:
                detail += "; travel %+.3f/%+.3f/%+.3f mm (min/median/max) beyond the midpoint-to-stop distance" % (
                    excess["min_mm"], excess["median_mm"], excess["max_mm"])
            self._info("%s accuracy %s: %s" % (axis.upper(),
                                              "complete" if axis_result["complete"] else "incomplete", detail))
            self._travel_excess_notice(axis, excess, "measured homes")
            if stats is not None and stats["spread_mm"] >= REPEATABILITY_LIMIT_MM:
                self._info("%s observed spread is at or above the existing %.2f mm calibration "
                           "criterion; all qualified accuracy trials remain in this report" % (
                               axis.upper(), REPEATABILITY_LIMIT_MM))
        result = {"mode": "accuracy", "run_id": session["run_id"],
                  "axes": list(session["axes"]), "samples_requested": session["samples_requested"],
                  "fixed_thresholds_g": {axis: session["saved_thresholds"][axis]
                                         for axis in session["axes"]},
                  "configured_homing_speeds_mm_s": dict(session["configured_speeds"]),
                  "attempts": session["attempts"], "axis_results": self._public_accuracy_results(session),
                  "records": list(session["records"]), "paths": list(session["paths"]), **ending}
        paths = {}
        if result["result"] != "complete":
            self._info("Accuracy run %s: %s. Commanded travel is reported to 0.001 mm; "
                       "these measurements do not certify physical stop position" % (
                           session["run_id"], result["result"]))
            return result
        try:
            write_accuracy(self.charts_directory, session["run_id"],
                           session["axis_results"], result["result"], result.get("reason"),
                           published_paths=paths,
                           **self._chart_options(session))
        except Exception as exc:
            logging.exception("accel_homing: unable to export accuracy summary")
            result["chart_error"] = str(exc)
            if result["result"] == "complete":
                result["result"] = "aborted"
                result["reason"] = "accuracy summary export failed: %s" % exc
        if paths:
            result["summary_paths"] = dict(paths)
            self._announce_pngs(paths, "Accuracy", result)
        self._info("Accuracy run %s: %s. Commanded travel is reported to 0.001 mm; "
                   "these measurements do not certify physical stop position" % (
                       session["run_id"], result["result"]))
        return result

    def _test_xy(self):
        session = self.session
        axes = session["axes"]
        prepared = []
        for index, axis in enumerate(axes):
            record, capture = self._home(axis)
            quality, reason = self._quality(axis, record)
            if quality != "good":
                paths = list(session["paths"])
                self._finish({"result": "rejected", "reason": reason, "paths": paths}, release=True)
                raise self._error(reason + "; no automatic move follows this result; manually recenter")
            if session["mode"] == "charts":
                prepared.append(prepare_capture(session["run_id"], axis, capture, record,
                                                 check_running=lambda: self._chart_check(session)))
            del capture
            if index + 1 < len(axes):
                # Return only the trusted axis to center when another axis
                # follows; the next axis retains its manually confirmed center.
                self._recenter(axis)
        self._release_terminal_home(axis, record)
        session["chart_pending"] = bool(prepared)
        self._finish({"result": "complete", "mode": session["mode"],
                      "run_id": session["run_id"], "records": list(session["records"]),
                      "paths": list(session["paths"])})
        if prepared:
            try:
                paths = publish_captures(self.charts_directory, prepared, renderer=self.renderer,
                                         check_running=lambda: self._chart_check(session))
                session["paths"] = [{"axis": current_axis, **current_paths}
                                    for current_axis, current_paths in zip(axes, paths)]
                self.last_result["paths"] = list(session["paths"])
            except Exception as exc:
                self.last_result.update(result="aborted", reason="chart export failed: %s" % exc,
                                        chart_error=str(exc), paths=[])
                raise
            finally:
                session.pop("chart_pending", None)
                if self.session is session:
                    self.session = None
                    self.reactor.update_timer(self.timer, self.reactor.NEVER)
        for item in session["paths"]:
            self._announce_pngs({key: value for key, value in item.items() if key != "axis"},
                                item["axis"].upper() + " measured acceleration", self.last_result)
        self._info("%s %s complete; these measurements do not certify physical stop position"
                   % (" and ".join(axis.upper() for axis in axes), session["mode"]))

    def get_status(self, eventtime):
        session = self.session
        active = None if session is None else {
            key: session.get(key) for key in ("mode", "state", "axis", "candidate", "successes",
                                             "candidate_qualified", "attempts", "run_id", "expires",
                                             "repeatability_spread_mm")}
        if session is not None and session["mode"] == "troubleshoot":
            active = {key: session.get(key) for key in ("mode", "state", "axis", "attempts", "run_id",
                                                       "samples_requested", "sample_index")}
            active["completed_samples"] = {axis: len(item["trials"])
                                            for axis, item in session["axis_results"].items()}
            if session.get("experiment"):
                active.update(mode="experiment", phase=session.get("experiment_phase"),
                              baseline_samples=10, training_samples=6, heldout_samples=4,
                              max_sample_age_s=session["experiment"]["max_sample_age_s"],
                              gc_guard_requested=session["experiment"]["gc_guard_requested"])
        elif session is not None and session["mode"] == "accuracy":
            active = {key: session.get(key) for key in ("mode", "state", "axis", "attempts", "run_id")}
            active.update(axes=list(session["axes"]),
                          samples_requested=session["samples_requested"],
                          sample_index=session["sample_index"],
                          fixed_thresholds_g={axis: session["saved_thresholds"][axis]
                                              for axis in session["axes"]},
                          configured_homing_speeds_mm_s=dict(session["configured_speeds"]),
                          completed_samples={axis: len(item["trials"])
                                             for axis, item in session["axis_results"].items()},
                          axis_results=self._public_accuracy_results(session))
        elif session is not None and session["mode"] == "noise":
            active = {"mode": "noise", "state": session["state"], "run_id": session["run_id"],
                      "iteration": session["iteration"], "iterations_requested": NOISE_ITERATIONS,
                      "iterations_completed": len(session["iterations"]),
                      "duration_per_iteration_s": NOISE_DURATION}
            if session.get("calibration_preflight"):
                active.update(purpose="calibration_preflight", calibration_axis=session["axis"])
        elif active is not None:
            if session.get("axis_mapping") is not None:
                active["axis_mapping"] = dict(session["axis_mapping"])
            if session.get("axis_mapping_phase") is not None:
                active["axis_mapping_phase"] = session["axis_mapping_phase"]
            active["repeatability_limit_mm"] = (CALIBRATION_REPEATABILITY_MM
                                                  if session["mode"] == "calibration" else REPEATABILITY_LIMIT_MM)
            if session["mode"] == "calibration":
                active.update({key: session[key] for key in (
                    "start_threshold_g", "threshold_step_g", "explicit_calibration_grid", "quiet_range_enforced",
                    "calibration_settle_time_s")})
                active.update(self._calibration_attempt_status(session))
                active["recovery"] = self._calibration_recovery_status(session)
                if session.get("beta"):
                    active["beta_home_history"] = self._beta_home_history(session)
                active.update(algorithm=session.get("algorithm"), restarts=session.get("restarts", 0),
                              minimum_impact_travel_mm=CALIBRATION_MIN_TRAVEL_MM,
                              discovery_impact_required=True, recenter_policy="selected_axis_midpoint",
                              phase="cruise_verification" if session.get("cruise_verification")
                              else "validation" if session["candidate_qualified"] else "discovery")
                if session.get("stationary_noise") is not None:
                    active["stationary_noise"] = dict(session["stationary_noise"])
        if active is not None and session.get("auto_notch"):
            active["auto_notch"] = session["auto_notch_controller"].summary(session)
        return {"model": self.model_name, "gentle_homing": self.gentle_homing,
                "manual_threshold_overrides": sorted(self.manual_axes),
                "stale_model_axes": {a: dict(self.stale_model_axes[a]) for a in sorted(self.stale_model_axes)},
                "active": active, "last_result": self.last_result,
                "noise_recommendation": self.noise_recommendation,
                "noise_seed_axes": sorted(self.noise_seeds),
                "charts_directory": self.charts_directory}

    def cmd_STATUS(self, gcmd):
        self.owner.cmd_STATUS(gcmd)
        gcmd.respond_info(json.dumps(self.get_status(self.reactor.monotonic()), sort_keys=True))

    def cmd_REPORT(self, gcmd):
        axis = gcmd.get("AXIS", "").lower()
        if axis not in AXES:
            raise gcmd.error("AXIS must be X or Y")
        def check_idle():
            if not self._experiment_export_idle():
                raise ValueError("report requires an idle printer")
        def cooperate():
            check_idle()
            self.reactor.pause(self.reactor.monotonic() + .001)
            check_idle()
        root = Path(self.charts_directory).expanduser().resolve() / "notch-auto"
        archive = root / ("gentle-%s-report.zip" % axis.upper())
        try:
            check_idle()
            diagnostics = _load_troubleshoot_module()
            if not root.is_dir():
                raise ValueError("no gentle calibration archives in %s" % root)
            with tempfile.TemporaryDirectory(dir=str(root)) as empty:
                diagnostics.write_run_archive(empty, archive, cooperate=cooperate,
                    append=lambda bundle: diagnostics.append_gentle_history(
                        bundle, root, axis, None, cooperate))
        except (OSError, ValueError) as exc:
            raise gcmd.error("Cannot export gentle calibration report: %s" % exc)
        self._info("Gentle %s diagnostic ZIP: %s" % (axis.upper(), archive))
