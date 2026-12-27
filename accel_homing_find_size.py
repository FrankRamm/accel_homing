# Axis size between both mechanical stops for accelerometer homing. GPLv3.
"""ACCEL_HOMING_FIND_SIZE: travel back and forth between the two stops of one axis.

The size is the commanded-step distance between the accelerometer triggers at
both stops. No encoder is available: trigger latency, belt loading and skipped
steps remain physical uncertainties. Nothing here certifies physical position,
saves a setting or leaves the axis homed.
"""
import inspect
import logging
import math
import statistics


AXES = {"x": 0, "y": 1}
POLARITY_POLICY = "absolute_after_reference_subtraction_v1"
DEFAULT_SAMPLES = 4
DEFAULT_SEARCH_MARGIN_MM = 20.0
MAX_SEARCH_MM = 1000.0
# The first contact starts at the manually confirmed centre.
MIN_FIRST_TRAVEL_MM = 20.0
# Unarmed move off the stop just touched, so the next resting reading and the
# start of the next search do not see the loaded belts let go.
RELEASE_MM = 5.0
# Traverses that disagree by more than this give no suggestion.
MAX_SPREAD_MM = 1.5


class _HomingInfo:
    def __init__(self, original, direction, target):
        self.original = original
        self.positive_dir, self.position_endstop = direction > 0, target
        self.retract_dist = self.min_home_dist = 0.0

    def __getattr__(self, name):
        return getattr(self.original, name)


class _Rail:
    """Give one search its direction and finite length without editing the rail."""
    def __init__(self, original, direction, distance):
        self.original, self.target = original, direction * distance
        self.info = _HomingInfo(original.get_homing_info(), direction, self.target)

    def get_homing_info(self):
        return self.info

    def get_range(self):
        return min(0.0, self.target), max(0.0, self.target)

    def __getattr__(self, name):
        return getattr(self.original, name)


def suggest(minimum, endstop, positive_dir, size):
    """Coordinates for a measured size; values never exceed the measurement."""
    def down(value):
        return math.floor(value * 100.0 + 1e-6) / 100.0
    if positive_dir:
        # The far stop keeps position_min; the homing stop is one size above it.
        maximum = down(minimum + size)
        return {"position_endstop": maximum, "position_max": maximum, "anchor": "position_min"}
    # The homing stop keeps its coordinate; the far stop is one size above it.
    return {"position_endstop": endstop, "position_max": down(endstop + size),
            "anchor": "position_endstop"}


class FindSize:

    def __init__(self, workflows):
        self.workflows, self.owner = workflows, workflows.owner

    def _error(self, message):
        return self.workflows._error("find size: " + message)

    def _check(self, session):
        self.workflows._check_running(session)
        if self.owner.operation_generation != session["find_size_generation"]:
            raise self._error("motors were switched off or the connection changed")

    def _native_classes(self):
        native = self.workflows._native_g28()
        namespace = getattr(getattr(native, "__func__", native), "__globals__", {})
        state, move = namespace.get("Homing"), namespace.get("HomingMove")
        if (not isinstance(state, type) or not isinstance(move, type)
                or not callable(getattr(move, "homing_move", None))):
            raise self._error("native Homing/HomingMove APIs are unavailable before motion")
        return state, move

    def _native_state(self, state_class, axis):
        # Newer Kalico requires a G28 command on its Homing state. Creating the
        # axis-specific command provides context without dispatching it.
        try:
            parameters = inspect.signature(state_class).parameters
            kwargs = {"gcmd": self.workflows._axis_g28_command(axis)} if "gcmd" in parameters else {}
            state = state_class(self.workflows.printer, **kwargs)
            state.set_axes([AXES[axis]])
        except (TypeError, ValueError, AttributeError) as exc:
            raise self._error("cannot initialize native homing state before motion: %s" % exc)
        return state

    def _native_move(self, move_class, axis, endstops):
        # Klipper looks the toolhead up itself; Kalico requires it and a G28 command.
        try:
            parameters = inspect.signature(move_class).parameters
            kwargs = {}
            if "toolhead" in parameters:
                kwargs["toolhead"] = self.owner.toolhead
            if "gcmd" in parameters:
                kwargs["gcmd"] = self.workflows._axis_g28_command(axis)
            return move_class(self.workflows.printer, endstops, **kwargs)
        except (TypeError, ValueError, AttributeError) as exc:
            raise self._error("cannot initialize a native homing move before motion: %s" % exc)

    def _steppers(self, axis):
        kin = self.owner.toolhead.get_kinematics()
        active = [s for s in kin.get_steppers() if s.is_active_axis(axis)]
        attached = self.owner.endstops[axis].get_steppers()
        if not active or {id(s) for s in active} != {id(s) for s in attached}:
            raise self._error("%s endstop does not cover exactly the steppers of this axis" % axis.upper())
        if len({s.get_name() for s in active}) != len(active):
            raise self._error("ambiguous stepper names on this axis")
        for stepper in active:
            distance = stepper.get_step_dist()
            if not math.isfinite(distance) or distance <= 0:
                raise self._error("step distance must be finite and positive")
        return active

    def _plan(self, axis, margin):
        w, owner = self.workflows, self.owner
        state_class, move_class = self._native_classes()
        rail = owner.rails_by_axis[axis]
        low, high = rail.get_range()
        info = rail.get_homing_info()
        span, budget = high - low, high - low + margin
        if not all(math.isfinite(value) for value in (span, budget)) or span <= MIN_FIRST_TRAVEL_MM:
            raise self._error("configured travel must be finite and exceed 20 mm")
        if budget > MAX_SEARCH_MM:
            raise self._error("configured travel plus SEARCH_MARGIN exceeds the %.0f mm search bound"
                              % MAX_SEARCH_MM)
        endstops = rail.get_endstops()
        if len(endstops) != 1 or endstops[0][0] is not owner.endstops[axis]:
            raise self._error("the %s rail must have exactly this module's endstop" % axis.upper())
        steppers = self._steppers(axis)
        self._native_move(move_class, axis, endstops)
        current, _context = w._beta_current_context(axis, purpose="Find size")
        rail_accel = getattr(info, "accel", None)
        state = None
        if rail_accel is not None:
            state = self._native_state(state_class, axis)
            if (not math.isfinite(rail_accel) or rail_accel <= 0
                    or not callable(getattr(state, "_set_homing_accel", None))):
                raise self._error("configured rail homing acceleration has no supported native helper")
        # Mirror the detector's own record: a saved or configured axis mapping
        # reports "mapped_axis".
        if w.detection_axis_mapping(axis) is not None:
            metric = "mapped_axis"
        else:
            metric = "xyz_magnitude" if owner._uses_vector_detector(axis) else "selected_axis"
        _center, expected = w._geometry(axis)
        return {"axis": axis, "minimum": low, "maximum": high, "endstop": info.position_endstop,
                "span": span, "home_direction": 1 if info.positive_dir else -1,
                "budget": budget, "margin": margin, "speed": info.speed,
                # After a missed contact the motor pushes into the stop for the
                # rest of the search, so the first one stays near the expected travel.
                "first_distance": min(budget, expected * (1.0 + w.travel_tolerance) + margin),
                "minimum_span": max(MIN_FIRST_TRAVEL_MM, span * (1.0 - w.travel_tolerance)),
                "move_speed": min(w.reposition_speed, info.speed),
                "rail_accel": rail_accel, "state": state, "move_class": move_class,
                "current_helper": current, "steppers": steppers, "metric": metric}

    def _positions(self):
        return {s.get_name(): s.get_mcu_position()
                for s in self.owner.toolhead.get_kinematics().get_steppers()}

    def _delta(self, before, after, axis):
        kin = self.owner.toolhead.get_kinematics()
        moved = {s.get_name(): (after[s.get_name()] - before[s.get_name()]) * s.get_step_dist()
                 for s in kin.get_steppers()}
        delta = kin.calc_position(moved)
        tolerance = max(0.000001, max(s.get_step_dist() for s in kin.get_steppers()) * 2.0)
        if (len(delta) < 3 or not all(math.isfinite(value) for value in delta[:3])
                or any(abs(value) > tolerance for index, value in enumerate(delta[:3])
                       if index != AXES[axis])):
            raise self._error("stepper positions show movement on another axis")
        return delta[AXES[axis]], tolerance

    def _restore_live_accel(self, accel):
        if self.owner.toolhead.get_max_velocity()[1] != accel:
            self.owner._set_accel(accel)
        if self.owner.toolhead.get_max_velocity()[1] != accel:
            raise self._error("could not restore the original acceleration limit")

    def _search(self, session, plan, direction, distance, phase):
        """One armed move towards a stop. Returns signed trigger and halt travel."""
        self._check(session)
        axis, w, owner = plan["axis"], self.workflows, self.owner
        index = AXES[axis]
        toolhead, kin = owner.toolhead, owner.toolhead.get_kinematics()
        original, limits = owner.rails_by_axis[axis], kin.limits[index]
        live_accel = toolhead.get_max_velocity()[1]
        proxy = _Rail(original, direction, distance)
        old_record = owner.last.get(axis)
        current_started = accel_started = False
        session["attempts"] += 1
        session["phase"] = phase
        w.in_home, w.home_axis = True, axis
        operation_error = None
        try:
            owner._handle_rails_begin(plan["state"], [proxy])
            self._check(session)
            if not owner.homing_active:
                raise self._error("homing preparation did not remain active")
            # Same order as native home_rails: rail acceleration, then current.
            if plan["rail_accel"] is not None:
                accel_started = True
                plan["state"]._set_homing_accel(plan["rail_accel"], pre_homing=True)
                self._check(session)
            if plan["current_helper"] is not None:
                current_started = True
                plan["current_helper"]([axis], True)
                self._check(session)
            position = toolhead.get_position()
            position[index] = 0.0
            toolhead.set_position(position)
            self._check(session)
            kin.limits[index] = proxy.get_range()
            target = list(position)
            target[index] = direction * distance
            hmove = self._native_move(plan["move_class"], axis, proxy.get_endstops())
            # HomingMove's own begin/end events keep the resting reading, sensor
            # faults, trsync and trigger/halt bookkeeping of ordinary homing.
            self._check(session)
            try:
                hmove.homing_move(target, plan["speed"], probe_pos=True)
            except w.printer.command_error as exc:
                if "no trigger" in str(exc).lower():
                    w._info("%s search moved its full %.1f mm without a detected impact. Past the stop "
                            "the motor pushed into it for the rest of that distance. Check the "
                            "threshold, the homing speed and the configured axis length"
                            % (axis.upper(), distance))
                raise
            toolhead.wait_moves()
            self._check(session)
            record = owner.last.get(axis)
            if (not isinstance(record, dict) or record is old_record
                    or record.get("axis") != axis or record.get("pass") != 1
                    or record.get("result") != "impact"
                    or record.get("impact_metric") != plan["metric"]
                    # Ordinary homing accepts a selected_axis impact only with
                    # proof of motion; vector and mapped metrics need none.
                    or (record["impact_metric"] == "selected_axis"
                        and not (record.get("moving") or record.get("motion_seen")))
                    or record.get("polarity_policy") != POLARITY_POLICY):
                raise self._error("%s search returned no new valid impact (%s); a pressed, early or "
                                  "missing trigger cannot locate a stop" % (
                                      axis.upper(), record.get("result") if isinstance(record, dict) else None))
            positions = hmove.stepper_positions
            expected = {id(s) for s in plan["steppers"]}
            if (len(positions) != len(expected) or {id(sp.stepper) for sp in positions} != expected
                    or any(type(value) is not int for sp in positions
                           for value in (sp.start_pos, sp.trig_pos, sp.halt_pos))):
                raise self._error("native move returned incomplete trigger/halt stepper positions")
            zero = self._positions()
            starts, triggers, halts = dict(zero), dict(zero), dict(zero)
            for sp in positions:
                starts[sp.stepper_name], triggers[sp.stepper_name], halts[sp.stepper_name] = (
                    sp.start_pos, sp.trig_pos, sp.halt_pos)
            trigger, tolerance = self._delta(starts, triggers, axis)
            halt, _ = self._delta(starts, halts, axis)
            if (not 0 < direction * trigger <= distance + tolerance
                    or direction * (halt - trigger) < -tolerance):
                raise self._error("trigger/halt positions have the wrong sign or exceed the search")
            for key, value in (("trigger_travel_mm_signed", trigger), ("halt_travel_mm_signed", halt)):
                reported = record.get(key)
                if type(reported) not in (int, float) or not math.isfinite(reported) \
                        or abs(reported - value) > tolerance:
                    raise self._error("detector and native move disagree on the step displacement")
            return {"phase": phase, "direction": "+" if direction > 0 else "-",
                    "search_distance_mm": distance, "trigger_travel_mm_signed": trigger,
                    "halt_travel_mm_signed": halt, "post_trigger_mm": abs(halt - trigger),
                    "threshold_g": owner.threshold_g[axis], "onset_g": record.get("onset_g"),
                    "impact_peak_g": record.get("impact_peak_g")}
        except Exception as exc:
            operation_error = exc
            raise
        finally:
            cleanup = []
            if accel_started:
                cleanup.append(("rail acceleration", lambda: plan["state"]._set_homing_accel(
                    plan["rail_accel"], pre_homing=False)))
            if current_started:
                cleanup.append(("homing current", lambda: plan["current_helper"]([axis], False)))
            cleanup.extend((("sensor session", owner._end_session),
                            ("acceleration limit", lambda: self._restore_live_accel(live_accel))))
            errors = []
            for name, callback in cleanup:
                try:
                    callback()
                except Exception as exc:
                    errors.append("%s cleanup: %s" % (name, exc))
            owner.rails_by_axis[axis] = original
            # The axis is never left homed: its coordinate is a temporary frame.
            kin.limits[index] = limits
            w.in_home, w.home_axis = False, None
            if errors:
                if operation_error is None:
                    raise self._error("; ".join(errors))
                logging.error("accel_homing: find size cleanup after an error: %s", "; ".join(errors))

    def _move(self, session, plan, distance):
        """One unarmed move of this axis only, checked against the stepper counts."""
        self._check(session)
        if not math.isfinite(distance) or abs(distance) > plan["budget"]:
            raise self._error("refusing a move outside the measured travel")
        axis = plan["axis"]
        index = AXES[axis]
        toolhead, kin = self.owner.toolhead, self.owner.toolhead.get_kinematics()
        limits, before = kin.limits[index], self._positions()
        try:
            position = toolhead.get_position()
            position[index] = 0.0
            toolhead.set_position(position)
            kin.limits[index] = (min(0.0, distance), max(0.0, distance))
            coordinates = [None, None, None]
            coordinates[index] = distance
            toolhead.manual_move(coordinates, plan["move_speed"])
            toolhead.wait_moves()
        finally:
            kin.limits[index] = limits
        self._check(session)
        delta, tolerance = self._delta(before, self._positions(), axis)
        if abs(delta - distance) > tolerance:
            raise self._error("completed move disagrees with the stepper positions")
        return delta

    def _settle(self, session):
        settle = self.workflows.calibration_settle_time
        if settle:
            self.owner.toolhead.dwell(settle)
            self.owner.toolhead.wait_moves()
            self._check(session)

    def _run(self, session, plan, samples):
        w, owner = self.workflows, self.owner
        axis, name = plan["axis"], plan["axis"].upper()
        owner.back_off_dist = dict.fromkeys(owner.back_off_dist, 0.0)
        direction = plan["home_direction"]
        w._info("%s size: first to the homing stop (%s), then %d traverses between both stops at "
                "%.6g mm/s with threshold %.6g g. The first search is limited to %.1f mm, each "
                "traverse to %.1f mm" % (name, "+" if direction > 0 else "-", samples, plan["speed"],
                                         owner.threshold_g[axis], plan["first_distance"], plan["budget"]))
        # One commanded-step frame for the whole run: the confirmed centre is zero.
        first = self._search(session, plan, direction, plan["first_distance"], "first_contact")
        session["first_contact"] = first
        if abs(first["trigger_travel_mm_signed"]) <= MIN_FIRST_TRAVEL_MM:
            raise self._error("first impact after %.2f mm; it must come after more than 20 mm from the "
                              "centre. Inspect the axis and centre it again by hand"
                              % abs(first["trigger_travel_mm_signed"]))
        trigger, position = first["trigger_travel_mm_signed"], first["halt_travel_mm_signed"]
        spans = []
        for number in range(1, samples + 1):
            position += self._move(session, plan, -direction * RELEASE_MM)
            self._settle(session)
            direction = -direction
            found = self._search(session, plan, direction, plan["budget"], "traverse_%d" % number)
            reached = position + found["trigger_travel_mm_signed"]
            position += found["halt_travel_mm_signed"]
            span = abs(reached - trigger)
            found["span_mm"] = span
            session["traverses"].append(found)
            if not math.isfinite(span) or span < plan["minimum_span"]:
                raise self._error("traverse %d triggered %.2f mm from the previous stop, below the "
                                  "plausible minimum %.2f mm for the configured %.2f mm. Something "
                                  "triggered early, or the configured axis length is far off"
                                  % (number, span, plan["minimum_span"], plan["span"]))
            trigger = reached
            spans.append(span)
            w._info("%s traverse %d/%d towards %s: %.3f mm between triggers"
                    % (name, number, samples, found["direction"], span))
        spread = max(spans) - min(spans)
        if spread > MAX_SPREAD_MM:
            raise self._error("traverses differ by %.3f mm (%s), above %.1f mm. Steps were lost at a "
                              "stop or something triggered early; no suggestion"
                              % (spread, ", ".join("%.3f" % span for span in spans), MAX_SPREAD_MM))
        size = statistics.median(spans)
        # The last trigger is the stop in the current direction; go to the middle.
        self._move(session, plan, trigger - direction * size * 0.5 - position)
        positive = plan["home_direction"] > 0
        return {"result": "complete", "mode": "find_size", "run_id": session["run_id"], "axis": axis,
                "samples": samples, "size_mm": size, "min_mm": min(spans), "max_mm": max(spans),
                "spread_mm": spread, "first_contact": first, "traverses": list(session["traverses"]),
                "max_post_trigger_mm": max(item["post_trigger_mm"]
                                           for item in [first] + session["traverses"]),
                "configured": {"position_min": plan["minimum"], "position_max": plan["maximum"],
                               "position_endstop": plan["endstop"], "homing_positive_dir": positive},
                "proposed": suggest(plan["minimum"], plan["endstop"], positive, size),
                "homing_speed_mm_s": plan["speed"], "threshold_g": owner.threshold_g[axis],
                "measurement_basis": "commanded_steps_between_accelerometer_triggers",
                "physical_position_verified": False, "save_config": False}

    def _report(self, result):
        w, name = self.workflows, result["axis"].upper()
        configured, proposed = result["configured"], result["proposed"]
        w._info("%s size: %.2f mm between the stops (median of %d traverses, %.3f to %.3f mm, "
                "spread %.3f mm). Largest commanded push after a trigger: %.2f mm"
                % (name, result["size_mm"], result["samples"], result["min_mm"], result["max_mm"],
                   result["spread_mm"], result["max_post_trigger_mm"]))
        section = "[stepper_%s]" % result["axis"]
        if proposed["anchor"] == "position_min":
            shift = proposed["position_endstop"] - configured["position_endstop"]
            w._info("Suggested %s position_endstop: %.2f and position_max: %.2f (configured %.6g and "
                    "%.6g), with position_min kept at %.6g as the far stop. The new position_endstop "
                    "moves every %s coordinate by %+.2f mm: check bed mesh, probe and parking positions"
                    % (section, proposed["position_endstop"], proposed["position_max"],
                       configured["position_endstop"], configured["position_max"],
                       configured["position_min"], name, shift))
        else:
            w._info("Suggested %s position_max: %.2f (configured %.6g), with position_endstop kept at "
                    "%.6g as the homing stop, so existing %s coordinates do not move"
                    % (section, proposed["position_max"], configured["position_max"],
                       configured["position_endstop"], name))
        w._info("Nothing was saved. The values come from motor steps between accelerometer triggers, "
                "not from a measured position: trigger delay, belt stretch and lost steps are in them. "
                "%s is at the measured middle and stays unhomed; home it before normal moves" % name)
        if w.model is not None and result["axis"] in w.model.thresholds \
                and result["axis"] not in w.manual_axes:
            w._info("The saved %s calibration belongs to the configured values. After changing them, "
                    "run ACCEL_HOMING_CALIBRATE AXIS=%s CENTERED=1 again" % (name, name))

    def command(self, gcmd):
        w = self.workflows
        axis = str(gcmd.get("AXIS", "")).strip().lower()
        if axis not in AXES:
            raise gcmd.error("AXIS must be X or Y")
        w._require_centered(gcmd)
        samples = gcmd.get_int("SAMPLES", DEFAULT_SAMPLES, minval=2, maxval=20)
        margin = gcmd.get_float("SEARCH_MARGIN", DEFAULT_SEARCH_MARGIN_MM, minval=0.0, maxval=100.0)
        if not math.isfinite(margin):
            raise gcmd.error("SEARCH_MARGIN must be finite")
        if w.gentle_homing:
            raise gcmd.error("ACCEL_HOMING_FIND_SIZE does not support gentle_homing: its searches "
                             "start at a stop, not at the centre a gentle contact is checked against")
        w._begin(gcmd, "find_size", axis=axis)
        session = w.session
        try:
            session.update(state="running", samples_requested=samples, search_margin_mm=margin,
                           traverses=[], find_size_generation=self.owner.operation_generation)
            result = self._run(session, self._plan(axis, margin), samples)
            self._check(session)
        except Exception as exc:
            if w.session is session:
                w._finish({"result": "aborted", "mode": "find_size", "axis": axis, "reason": str(exc),
                           "first_contact": session.get("first_contact"),
                           "traverses": list(session.get("traverses", ()))}, release=True)
            raise
        w._finish(result)
        self._report(result)
