"""confirm_dist against a physical rail: seeded Monte Carlo of whole G28 homes.

test_confirm_home scripts the travel of every touch. Here the travels come from
a model of the rail: a carriage with a true position the plugin never sees, a
stop at one end, and false triggers at the start of a move and during travel,
at about the rates of the klippy.log that led to confirm_dist. The real hook
(_home_with_retract and its home_rails wrapper) homes X and Y on it.
"""
import math
import random
import types
import unittest

from harness import CommandError, make_homing, plugin
from test_retract_noise import PositionedToolhead
from test_session import FakeRail, info, with_endstops
from test_workflows import Kin

RAIL = (0.0, 350.0)
SPEED = 100.0                  # mm/s
PUSH = (0.1, 0.4)              # mm commanded into the stop after a real contact, and lost
# Stated here, not read from the plugin: the documented window, retry limit and
# how long the steps must have been steady before a trigger.
TOLERANCE = 1.5                # mm
REHOMES = 5
STEADY = 0.050                 # s after the ramp
HOMES = 1500                   # G28 per parameter set, X and Y each
# 6 Dec log: the 3.25 g cruise threshold stopped X mid-travel on a 3.36 g reading.
CRUISE = {"cruise_threshold_active": True, "cruise_threshold_g": 3.25,
          "onset_g": 3.36, "threshold_g": 4.75}


def rates(name, p_start=0.0, cruise=0.0, stray=0.0, accel=2000.0, zone=(1.0, 3.5), wind_up=None,
          push=PUSH, stretch=0.0):
    """The false triggers of one machine.

    p_start: share of approaches that stop inside zone (mm of travel) while the
    move starts. cruise: triggers per mm once the cruise threshold applies.
    stray: triggers per mm over the normal threshold, on any approach beyond zone.
    wind_up: mm of commanded travel (low, high) before a home that starts with
    the carriage resting on the stop triggers; the belts take it up.
    stretch: mm of travel by which the steps turn steady later than the plugin
    estimates from homing_accel (input shaping).
    """
    return types.SimpleNamespace(name=name, p_start=p_start, cruise=cruise, stray=stray,
                                 accel=accel, zone=zone, wind_up=wind_up, push=push, stretch=stretch)


CLEAN = rates("clean")
LOGGED = rates("logged", p_start=0.15, cruise=2e-4)     # cruise: about 3 % of the homes
LOGGED_STRAY = rates("logged, stray", p_start=0.15, cruise=2e-4, stray=2e-5)
HOSTILE = rates("hostile", p_start=0.4, cruise=6e-4)
HOSTILE_STRAY = rates("hostile, stray", p_start=0.4, cruise=6e-4, stray=2e-3)
# 500 mm/s^2 ramps for 10 mm: start triggers reach further and the back-off grows to 17 mm.
SLOW_RAMP = rates("slow ramp", p_start=0.15, cruise=2e-4, accel=500.0, zone=(1.0, 11.0))
# A home that starts on the stop triggers late, with the belts wound up.
WOUND = rates("wound up", p_start=0.15, cruise=2e-4, wind_up=(0.5, 6.0))
# A slow sensor path: up to 1.9 mm commanded into the stop after contact, all of it lost.
LOSSY = rates("lossy", p_start=0.15, cruise=2e-4, push=(1.0, 1.9))
# Steady only from 11.5 mm of travel: a touch from the 10 mm back-off still accelerates.
STRETCHED = rates("stretched", p_start=0.15, wind_up=(0.5, 6.0), stretch=4.0)


class Carriage:
    """Where one axis really is. The plugin only knows the commanded position."""

    def __init__(self, stop, far):
        self.stop, self.far, self.true, self.wound, self.lost = stop, far, far, 0.0, 0.0
        self.toward = 1.0 if stop > far else -1.0

    def place(self, rng):
        """Anywhere on the rail; one start in five is at or within 15 mm of an end."""
        length, pick = abs(self.stop - self.far), rng.random()
        near = rng.choice((0.0, rng.uniform(0.0, 15.0)))
        gap = near if pick < 0.1 else length - near if pick < 0.2 else rng.uniform(0.0, length)
        self.true, self.wound, self.lost = self.stop - self.toward * gap, 0.0, 0.0

    def shift(self, delta):
        """A commanded move. Returns the mm lost into (the stop end, the far end)."""
        away = -delta * self.toward
        if away > 0.0 and self.wound:
            # The belts unwind before the carriage leaves the stop.
            unwound = min(self.wound, away)
            self.wound -= unwound
            delta += unwound * self.toward
        if away > 0.0 and self.lost:
            # Steps lost in the push: the move away ends that much further from the stop.
            delta -= self.lost * self.toward
            self.lost = 0.0
        wanted = self.true + delta
        self.true = min(max(wanted, RAIL[0]), RAIL[1])
        lost = (wanted - self.true) * self.toward
        return max(lost, 0.0), max(-lost, 0.0)

    def approach(self, rng, machine, limit, cruise_live):
        """Home toward the stop until the first trigger: (commanded travel, kind, push)."""
        events = [((self.stop - self.true) * self.toward, "stop")]
        if rng.random() < machine.p_start:
            events.append((rng.uniform(*machine.zone), "start"))
        if cruise_live and machine.cruise:
            settled = SPEED * SPEED / (2.0 * machine.accel) + plugin.CRUISE_SETTLE * SPEED
            events.append((settled + rng.expovariate(machine.cruise), "cruise"))
        if machine.stray:
            events.append((machine.zone[1] + rng.expovariate(machine.stray), "stray"))
        travel, kind = min(events)
        if travel > limit:
            return None, None, 0.0
        if kind == "stop" and travel <= 0.0 and machine.wind_up:
            # Resting on the stop: no impact, the trigger comes while the motors stall.
            self.wound = travel = rng.uniform(*machine.wind_up)
            return travel, kind, 0.0
        self.true += self.toward * travel
        push = 0.0
        if kind == "stop":
            self.true = self.stop
            self.lost = push = rng.uniform(*machine.push)
        return travel, kind, push


class Toolhead(PositionedToolhead):
    machine = None

    def manual_move(self, coord, speed):
        before = list(self.position)
        super().manual_move(coord, speed)
        self.machine.moved(before, self.position)


class Homing:
    def __init__(self, machine):
        self.machine = machine

    def home_rails(self, rails, forcepos, homepos):
        self.machine.touch(self, rails[0], forcepos, homepos)


class Machine:
    """The real plugin on fake kinematics. X homes to its maximum, Y to its minimum.

    direct: the first homes bypass home_rails, so the plugin cannot verify X
    before Y starts and confirms both after kinematics.home.
    """

    def __init__(self, machine_rates, options=None, direct=False):
        self.rates, self.direct, self.rng, self.log, self.order = machine_rates, direct, None, {}, []
        self.kin = Kin()
        self.kin.home = self.stock_home
        self.obj = make_homing(kin=self.kin, toolhead_cls=Toolhead, options=dict(
            {"homing_accel": str(machine_rates.accel)}, **(options or {})))
        self.obj.toolhead.machine = self
        self.obj.fake_printer.objects["gcode"].respond_info = lambda message: None
        endstops = with_endstops(self.obj, ("x", "y"))
        self.carriages = {"x": Carriage(RAIL[1], RAIL[0]), "y": Carriage(RAIL[0], RAIL[1])}
        for axis, carriage in self.carriages.items():
            rail_info = info(speed=SPEED, retract=0.0)._replace(
                positive_dir=carriage.toward > 0.0, position_endstop=carriage.stop)
            self.obj.rails_by_axis[axis] = FakeRail(endstops[axis], rail_info, "stepper_" + axis, RAIL)
        self.homing = Homing(self)

    def stock_home(self, homing):
        """As cartesian and CoreXY kinematics: one full-range home per axis, X first."""
        for axis, index in sorted(plugin.AXES.items()):
            rail = self.obj.rails_by_axis[axis]
            rail_info, (low, high) = rail.get_homing_info(), rail.get_range()
            homepos = [None] * 4
            homepos[index] = rail_info.position_endstop
            forcepos = list(homepos)
            forcepos[index] += (-1.5 * (rail_info.position_endstop - low) if rail_info.positive_dir
                                else 1.5 * (high - rail_info.position_endstop))
            if self.direct:
                self.touch(homing, rail, forcepos, homepos)
            else:
                homing.home_rails([rail], forcepos, homepos)

    def touch(self, homing, rail, forcepos, homepos):
        obj = self.obj
        axis = next(a for a in self.carriages if obj.rails_by_axis[a] is rail)
        index = plugin.AXES[axis]
        # prepare() applies the cruise threshold on these terms.
        context = obj.ordinary_home
        cruise_live = (not (context is not None and context.get("verifying"))
                       and axis not in obj.cruise_suspended)
        # As prepare(): a confirmation touch seeks no further than its budget.
        low, high = rail.get_range()
        limit = (high - low) * obj.travel_margin
        budget = None if context is None else context.get("travel_budget", {}).get(axis)
        if context is not None and context.get("verifying") and budget is not None:
            limit = min(limit, budget)
        travel, kind, push = self.carriages[axis].approach(self.rng, self.rates, limit, cruise_live)
        if kind is None:
            raise CommandError("no impact within the expected travel on %s (limit %.3f mm)"
                               % (axis, limit))
        self.order.append(axis)
        # The step history: steady from 50 ms after the ramp of this machine.
        steady = (travel > SPEED * SPEED / (2.0 * self.rates.accel) + STEADY * SPEED
                  + self.rates.stretch)
        self.log[axis].touches.append((travel, kind))
        self.log[axis].detail.append((push, steady))
        self.log[axis].cruise_live.append(cruise_live)
        record = {"axis": axis, "result": "impact", "moving": True, "motion_seen": True,
                  "travel_mm_exact": travel, "post_trigger_mm": push or None,
                  "steady_before_trigger": steady}
        if kind == "cruise":
            record.update(CRUISE)
        obj.homing_active = True
        obj.session_axes = {axis: rail}
        obj.homed_before = None
        obj.first_pass = None
        obj.last[axis] = record
        obj.last_pass = types.SimpleNamespace(axis=axis, reason="impact", record=record)
        self.kin.limits[index] = rail.get_range()
        # Klipper now has the axis at its stop, wherever the carriage really is.
        obj.toolhead.position[index] = homepos[index]
        obj._handle_rails_end(homing, [rail])

    def moved(self, before, after):
        for axis, index in plugin.AXES.items():
            if after[index] != before[index]:
                into_stop, into_far = self.carriages[axis].shift(after[index] - before[index])
                self.log[axis].into_stop.append(into_stop)
                self.log[axis].into_far.append(into_far)

    def g28(self, rng, restart=True):
        """One G28 from random places. Returns the CommandError text, or None."""
        obj, self.rng, self.order = self.obj, rng, []
        if restart:
            obj.cruise_suspended.clear()
        for axis, carriage in self.carriages.items():
            carriage.place(rng)
            self.log[axis] = types.SimpleNamespace(touches=[], detail=[], cruise_live=[], into_stop=[],
                                                   into_far=[], start=carriage.true)
        self.kin.limits[:2] = [(1.0, -1.0), (1.0, -1.0)]
        for kept in (obj.toolhead.moves, obj.toolhead.dwells, obj.toolhead.waits):
            del kept[:]
        try:
            self.kin.home(self.homing)
        except CommandError as exc:
            return str(exc)
        return None


class ConfirmSimulationTests(unittest.TestCase):
    def simulate(self, machine_rates, seed, options=None, homes=HOMES, restart=True, direct=False):
        """Run the homes and hold each of them to the rules that always apply."""
        machine = Machine(machine_rates, options, direct)
        stats = types.SimpleNamespace(
            rates=machine_rates, machine=machine, homes=0, touches=0, recovered=0, errors=0,
            wrong=0, coincidences=[], max_miss=0.0, false_first=0, cruise_false=0, cruise_proven=0,
            far_pushes=0, max_far_push=0.0, wound_homes=0, wound_short=0, wound_early=0,
            distance=machine.obj._confirm_distance("x", machine.obj.rails_by_axis["x"]))
        for number in range(homes):
            error = machine.g28(random.Random(seed * 1000003 + number), restart)
            where = "%s, seed %d, G28 %d" % (machine_rates.name, seed, number)
            if machine.obj.ordinary_home is not None or "home_rails" in vars(machine.homing):
                self.fail("%s: the home_rails hook outlived the G28" % where)
            # Y, and any Z homed by the same call, never starts from an unconfirmed X.
            if not direct and machine.order != sorted(machine.order):
                self.fail("%s: Y started before X was confirmed: %s" % (where, "".join(machine.order)))
            if error and "%s stop not confirmed" % machine.order[-1].upper() not in error:
                self.fail("%s: unexpected error: %s" % (where, error))
            for axis in machine.carriages:
                log = machine.log[axis]
                failed = error is not None and axis == machine.order[-1]
                if not log.touches or (direct and error and not failed and len(log.touches) == 1):
                    continue    # X failed before Y started, or before Y was confirmed
                self.check_home(stats, machine, axis, failed, error is None,
                                "%s, %s from %.3f: %s" % (where, axis.upper(), log.start, " ".join(
                                    "%s %.3f" % (kind, travel) for travel, kind in log.touches)))
        return stats

    def check_home(self, stats, machine, axis, failed, finished, where):
        obj, carriage, log = machine.obj, machine.carriages[axis], machine.log[axis]
        distance = obj._confirm_distance(axis, obj.rails_by_axis[axis])
        # The final back-off comes once, after the last axis; not after an error.
        back_off = obj.back_off_dist[axis] if finished else 0.0
        travels = [travel for travel, _kind in log.touches]
        kinds = [kind for _travel, kind in log.touches]
        stats.homes += 1
        stats.touches += len(kinds)
        stats.false_first += kinds[0] != "stop"
        wound = bool(machine.rates.wind_up) and kinds[0] == "stop" and log.start == carriage.stop
        stats.wound_homes += wound
        stats.wound_short += wound and len(travels) > 1 and travels[1] < distance - TOLERANCE
        stats.wound_early += wound and any(
            kind == "stop" and not detail[1] for kind, detail in zip(kinds[1:], log.detail[1:]))
        stats.cruise_false += kinds.count("cruise")
        # 3. The rules, restated from the documentation. A touch past the start
        # of the move confirms when it travels the back-off again, or repeats a
        # short touch from the same start that was past it too; steps lost in
        # the push before it may lengthen it by that push, at most 1.5 mm. An
        # error is raised exactly when none of the five re-homes confirms.
        def within(travel, expected, push):
            return -TOLERANCE <= travel - expected <= TOLERANCE + min(push, TOLERANCE)

        confirmed, proven, first_is_candidate = None, False, True
        pushes = [push for push, _steady in log.detail]
        # A first touch nearer than the confirmation distance: back off behind its start.
        target = distance + (travels[0] if travels[0] < distance else 0.0)
        candidate_push, tried = pushes[0], []    # tried: (travel, push, steady) from this start
        for number, travel in enumerate(travels[1:], 2):
            push, steady = log.detail[number - 1]
            again = within(travel, target, candidate_push)
            repeat = any(item[2] and within(travel, item[0], item[1]) for item in tried)
            if steady and (again or repeat):
                confirmed = number
                break
            if travel < target:
                tried.append((travel, push, steady))
                continue
            # Ran past the candidate. Only a clear run-on blames a cruise trigger.
            proven = proven or (first_is_candidate and kinds[0] == "cruise"
                                and travel - target > 2.0 * TOLERANCE + min(candidate_push, TOLERANCE))
            candidate_push, tried, first_is_candidate, target = push, [], False, distance
        expected = 1 if not distance else confirmed or 1 + REHOMES
        if (len(kinds) != expected or len(kinds) > 1 + REHOMES
                or failed != bool(distance and confirmed is None)):
            self.fail("%s: %d touches, %s; expected %d of at most %d, and an error only after those"
                      % (where, len(kinds), "error" if failed else "no error", expected, 1 + REHOMES))
        told = obj.last[axis].get("confirm_travels_mm")
        if told != (None if failed or not distance else tuple(round(travel, 3) for travel in travels)):
            self.fail("%s: the record has the travels %s" % (where, told))
        # Re-homes never use the cruise threshold. One that fired on the first
        # touch and that a later approach clearly ran past is off until restart.
        stats.cruise_proven += proven
        if any(log.cruise_live[1:]) or proven != (log.cruise_live[0] and axis in obj.cruise_suspended):
            self.fail("%s: cruise threshold live %s, suspended on %s"
                      % (where, log.cruise_live, sorted(obj.cruise_suspended)))
        # 5. No move pushes into the stop. At most one per home pushes into the
        # far end, and by no more than the confirmation distance.
        pushes = [lost for lost in log.into_far if lost > 1e-9]
        if (any(log.into_stop) or len(pushes) > 1
                or max(pushes + [0.0]) > max(distance, obj.back_off_dist[axis]) + 1e-9):
            self.fail("%s: pushed %s mm into the stop end, %s mm into the far end"
                      % (where, log.into_stop, log.into_far))
        stats.far_pushes += len(pushes)
        stats.max_far_push = max([stats.max_far_push] + pushes)
        if len(log.into_far) != (REHOMES if failed else len(kinds) - 1 + bool(back_off)):
            self.fail("%s: %d moves for %d touches" % (where, len(log.into_far), len(kinds)))
        if failed:
            stats.errors += 1
            return
        stats.recovered += len(kinds) > 2
        # 1. The accepted origin is the real stop: the final back-off leaves
        # the carriage that far from it.
        miss = abs(carriage.true - (carriage.stop - carriage.toward * back_off))
        if miss <= TOLERANCE + machine.rates.push[1]:
            stats.max_miss = max(stats.max_miss, miss)
            return
        stats.wrong += 1
        stats.coincidences.append(where)
        # Only two false triggers that agree with each other can do that.
        if distance and len(kinds) - kinds.count("stop") < 2:
            self.fail("%s: accepted %.3f mm from the stop after fewer than two false triggers"
                      % (where, miss))

    def test_clean_machine_takes_exactly_two_touches(self):
        stats = self.simulate(CLEAN, seed=1)
        self.assertEqual(stats.distance, 10.0)
        self.assertEqual(stats.homes, 2 * HOMES)
        self.assertEqual(stats.touches, 2 * stats.homes)
        self.assertEqual((stats.errors, stats.recovered, stats.wrong, stats.far_pushes), (0, 0, 0, 0))
        # The push of the last touch is lost, so the final back-off ends that much further away.
        self.assertLessEqual(stats.max_miss, PUSH[1])

    def test_logged_rates_always_end_at_the_real_stop(self):
        for machine_rates, seed, direct in ((LOGGED, 2, False), (LOGGED, 2, True), (SLOW_RAMP, 3, False)):
            with self.subTest(rates=machine_rates.name, direct=direct):
                stats = self.simulate(machine_rates, seed, direct=direct)
                # 10 mm of ramp at 500 mm/s^2, then 50 ms of travel and 2 mm.
                self.assertEqual(stats.distance, 17.0 if machine_rates is SLOW_RAMP else 10.0)
                # The model does see the logged failures: false first triggers
                # at the start of the move and mid-travel.
                self.assertGreater(stats.false_first, 0.12 * stats.homes)
                self.assertGreater(stats.cruise_false, 0.01 * stats.homes)
                self.assertGreater(stats.recovered, 0.2 * stats.homes)
                # Start and cruise triggers alone can never agree with each other.
                self.assertEqual(stats.wrong, 0, stats.coincidences)
                self.assertLess(stats.errors, 0.005 * stats.homes)
                # The accepted blind back-off into the far end does happen.
                self.assertGreater(stats.far_pushes, 0)

    def test_hostile_machine_errors_instead_of_accepting_a_false_stop(self):
        stats = self.simulate(HOSTILE, seed=4)
        self.assertEqual(stats.wrong, 0, stats.coincidences)
        self.assertGreater(stats.errors, 0)
        self.assertLess(stats.errors, 0.08 * stats.homes)
        self.assertGreater(stats.recovered, 0.5 * stats.homes)

    def test_two_agreeing_false_triggers_stay_below_the_stated_bound(self):
        # Accepting a false stop takes a stray trigger within the tolerance of a
        # false candidate or of a short touch: at most 2 * TOLERANCE * stray for
        # each of the two, on each of the re-homes.
        for machine_rates, seed in ((LOGGED_STRAY, 5), (HOSTILE_STRAY, 6)):
            with self.subTest(rates=machine_rates.name):
                stats = self.simulate(machine_rates, seed)
                bound = math.ceil(stats.homes * REHOMES * 4.0 * TOLERANCE * machine_rates.stray)
                self.assertLessEqual(stats.wrong, bound, stats.coincidences)
                if machine_rates is HOSTILE_STRAY:
                    # The simulation can see such a coincidence.
                    self.assertGreater(stats.wrong, 0)

    def test_home_that_starts_resting_on_the_stop_is_confirmed(self):
        # The first trigger comes up to 6 mm late. The back-off goes that much
        # further, so with the belts wound up the next touch stops short by
        # that much; repeated, it stops there again.
        stats = self.simulate(WOUND, seed=8)
        self.assertEqual(stats.wrong, 0, stats.coincidences)
        self.assertLess(stats.errors, 0.005 * stats.homes)
        self.assertGreater(stats.wound_homes, 0.03 * stats.homes)
        self.assertGreater(stats.wound_short, 0)
        # The further back-off after a short first touch keeps those touches steady.
        self.assertEqual(stats.wound_early, 0)

    def test_ramp_longer_than_estimated_is_learned_from_any_start(self):
        # After every restart the first home of an axis finds the stop while
        # the move still accelerates and has to lengthen its back-off: from
        # mid-rail, and from resting on the stop with the belts wound up, where
        # that touch is outside the window of the late first trigger.
        machine = Machine(STRETCHED)
        homes = errors = on_stop = learned = 0
        for number in range(600):
            machine.obj.confirm_extra.clear()    # as after a restart
            error = machine.g28(random.Random(11 * 1000003 + number))
            where = "stretched, G28 %d" % number
            for axis, carriage in machine.carriages.items():
                log = machine.log[axis]
                if not log.touches:
                    continue    # X failed before Y started
                homes += 1
                began_on_stop = log.start == carriage.stop
                on_stop += began_on_stop
                if error is not None and axis == machine.order[-1]:
                    self.assertIn("%s stop not confirmed" % axis.upper(), error, where)
                    # Never a home that began on the stop and only ever touched the stop.
                    self.assertFalse(began_on_stop and all(kind == "stop" for _t, kind in log.touches),
                                     "%s: %s %s" % (where, axis, log.touches))
                    errors += 1
                    continue
                if error is None:
                    # The accepted origin is the real stop.
                    miss = abs(carriage.true - (carriage.stop - carriage.toward * 5.0))
                    self.assertLessEqual(miss, TOLERANCE + PUSH[1], "%s: %s %s" % (where, axis, log.touches))
                # Confirmed by a steady touch. The back-off grew for that, unless
                # the home began so near the stop that the longer first back-off
                # was enough; never when it began on the stop.
                self.assertIs(log.detail[-1][1], True, where)
                grew = machine.obj.confirm_extra.get(axis, 0.0) > 0.0
                gap = abs(log.start - carriage.stop)
                self.assertTrue(grew or 0.0 < gap < 10.0, "%s: %s %s" % (where, axis, log.touches))
                learned += grew
        self.assertGreater(on_stop, 0.03 * homes)
        self.assertGreater(learned, 0.9 * homes)
        self.assertLess(errors, 0.01 * homes)

    def test_steps_lost_against_the_stop_do_not_fail_the_confirmation(self):
        stats = self.simulate(LOSSY, seed=9)
        self.assertEqual(stats.wrong, 0, stats.coincidences)
        self.assertLess(stats.errors, 0.005 * stats.homes)
        # Without false triggers such a machine still takes exactly two touches.
        clean = self.simulate(rates("lossy, clean", push=(1.0, 1.9)), seed=9, homes=300)
        self.assertEqual((clean.touches, clean.errors), (2 * clean.homes, 0))

    def test_without_confirm_dist_a_false_first_trigger_is_accepted(self):
        stats = self.simulate(LOGGED, seed=2, options={"confirm_dist": "0"})
        self.assertEqual(stats.touches, stats.homes)
        self.assertEqual(stats.errors, 0)
        self.assertGreater(stats.wrong, 0.12 * stats.homes)
        self.assertLessEqual(stats.wrong, stats.false_first)
        # The same homes with confirm_dist: none of them is accepted.
        self.assertEqual(self.simulate(LOGGED, seed=2).wrong, 0)

    def test_cruise_threshold_that_fired_mid_travel_stays_off_until_restart(self):
        often = rates("cruise", p_start=0.15, cruise=2e-3)
        stats = self.simulate(often, seed=7, homes=300, restart=False)
        self.assertEqual(stats.machine.obj.cruise_suspended, {"x", "y"})
        self.assertEqual(stats.cruise_proven, 2)    # once per axis
        self.assertGreater(self.simulate(often, seed=7, homes=300).cruise_proven, 100)


if __name__ == "__main__":
    unittest.main()
