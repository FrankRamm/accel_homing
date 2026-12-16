"""Stall guard: Python's own pauses stay out of a reference and its armed move."""
import gc
import importlib
from pathlib import Path
import sys
import types
import unittest
from unittest import mock

from harness import CommandError, FakeReactor, make_homing
from test_session import FakeRail, start_session, with_endstops
import test_troubleshoot_imports as upgrade_tests
import accel_homing_stop as stop


class IdleReactor(FakeReactor):
    """Current Klipper: the garbage_collection module collects from an idle notifier."""
    def __init__(self):
        super().__init__()
        self.collector = lambda eventtime, start_busy_time: True
        self._idle_callback = self.collector

    def set_idle_notifier(self, callback):
        self._idle_callback = callback


class GateReactor(FakeReactor):
    """Kalico and older Klipper: the reactor checks a boolean before collecting."""
    def __init__(self, check=True):
        super().__init__()
        self._check_gc = check


class GcHoldTest(unittest.TestCase):
    def setUp(self):
        self.addCleanup(gc.enable if gc.isenabled() else gc.disable)

    def test_interfaces_are_recognized_by_what_they_offer(self):
        self.assertEqual(stop.gc_interface(GateReactor()), "check_gc")
        self.assertEqual(stop.gc_interface(IdleReactor()), "idle_notifier")
        self.assertIsNone(stop.gc_interface(FakeReactor()))
        # A non-boolean attribute of that name is not the known gate.
        odd = FakeReactor()
        odd._check_gc = "yes"
        self.assertIsNone(stop.gc_interface(odd))

    def test_boolean_gate_is_closed_and_put_back_as_found(self):
        for previous in (True, False):
            for python_gc in (True, False):
                with self.subTest(previous=previous, python_gc=python_gc):
                    (gc.enable if python_gc else gc.disable)()
                    reactor = GateReactor(previous)
                    hold = stop.GcHold(reactor)
                    hold.hold()
                    self.assertFalse(reactor._check_gc)
                    self.assertFalse(gc.isenabled())
                    hold.hold()         # a second hold changes nothing
                    hold.release()
                    self.assertEqual(reactor._check_gc, previous)
                    self.assertEqual(gc.isenabled(), python_gc)
                    hold.release()      # nor does a second release
                    self.assertEqual(reactor._check_gc, previous)

    def test_idle_notifier_is_replaced_by_one_that_does_nothing(self):
        reactor = IdleReactor()
        hold = stop.GcHold(reactor)
        hold.hold()
        self.assertIsNot(reactor._idle_callback, reactor.collector)
        self.assertFalse(reactor._idle_callback(1.0, 0.5))
        hold.release()
        self.assertIs(reactor._idle_callback, reactor.collector)

    def test_a_notifier_set_by_someone_else_meanwhile_is_left_alone(self):
        reactor = IdleReactor()
        hold = stop.GcHold(reactor)
        hold.hold()
        other = lambda eventtime, start_busy_time: False
        reactor.set_idle_notifier(other)
        hold.release()
        self.assertIs(reactor._idle_callback, other)

    def test_unknown_reactor_still_holds_python_collection(self):
        gc.enable()
        hold = stop.GcHold(FakeReactor())
        hold.hold()
        self.assertFalse(gc.isenabled())
        hold.release()
        self.assertTrue(gc.isenabled())


class StallGuardTest(unittest.TestCase):
    def setUp(self):
        self.interval = sys.getswitchinterval()
        self.addCleanup(sys.setswitchinterval, self.interval)
        self.addCleanup(gc.enable if gc.isenabled() else gc.disable)

    def test_enter_and_exit_restore_switch_interval_and_collection(self):
        reactor = GateReactor()
        guard = stop.StallGuard(reactor)
        guard.enter()
        self.assertAlmostEqual(sys.getswitchinterval(), stop.SWITCH_INTERVAL, places=5)
        self.assertFalse(reactor._check_gc)
        self.assertTrue(guard.get_status()["active"])
        guard.enter()               # already active
        guard.exit()
        self.assertAlmostEqual(sys.getswitchinterval(), self.interval, places=5)
        self.assertTrue(reactor._check_gc)
        self.assertFalse(guard.get_status()["active"])
        guard.exit()
        self.assertAlmostEqual(sys.getswitchinterval(), self.interval, places=5)

    def test_a_shorter_interval_set_by_the_host_is_kept(self):
        sys.setswitchinterval(0.0001)
        guard = stop.StallGuard(GateReactor())
        guard.enter()
        self.assertAlmostEqual(sys.getswitchinterval(), 0.0001, places=5)
        guard.exit()
        self.assertAlmostEqual(sys.getswitchinterval(), 0.0001, places=5)

    def test_disabled_guard_touches_nothing(self):
        reactor = GateReactor()
        guard = stop.StallGuard(reactor, enabled=False)
        with mock.patch.object(stop.gc, "collect") as collect:
            guard.enter()
        collect.assert_not_called()
        self.assertTrue(reactor._check_gc)
        self.assertAlmostEqual(sys.getswitchinterval(), self.interval, places=5)
        self.assertEqual(guard.get_status()["enabled"], False)

    def test_due_collection_runs_once_on_entry_at_the_reactors_level(self):
        for counts, level in (((699, 50, 50), None), ((700, 0, 0), 0), ((900, 10, 3), 1),
                              ((900, 10, 10), 2)):
            with self.subTest(counts=counts):
                guard = stop.StallGuard(GateReactor())
                with mock.patch.object(stop.gc, "get_count", return_value=counts), \
                        mock.patch.object(stop.gc, "collect") as collect:
                    guard.enter()
                guard.exit()
                if level is None:
                    collect.assert_not_called()
                else:
                    collect.assert_called_once_with(level)


class LifecycleTest(unittest.TestCase):
    def setUp(self):
        self.interval = sys.getswitchinterval()
        self.addCleanup(sys.setswitchinterval, self.interval)
        self.addCleanup(gc.enable if gc.isenabled() else gc.disable)

    def session(self, options=None):
        obj = make_homing(options=options)
        obj.reactor._check_gc = True
        endstop = with_endstops(obj)["x"]
        start_session(obj, FakeRail(endstop))
        return obj, endstop

    def begin(self, obj, endstop):
        obj._handle_move_begin(types.SimpleNamespace(get_mcu_endstops=lambda: [endstop]))

    def test_guard_spans_reference_and_armed_move_and_ends_at_disarm(self):
        obj, endstop = self.session()
        self.assertFalse(obj.stall_guard.get_status()["active"])
        self.begin(obj, endstop)
        self.assertTrue(obj.stall_guard.get_status()["active"])
        self.assertFalse(obj.reactor._check_gc)
        attempt = obj.prepare(endstop, obj.reactor.now + 0.1)
        obj.arm(attempt)
        self.assertTrue(obj.stall_guard.get_status()["active"])
        obj.disarm()
        self.assertFalse(obj.stall_guard.get_status()["active"])
        self.assertTrue(obj.reactor._check_gc)
        self.assertAlmostEqual(sys.getswitchinterval(), self.interval, places=5)
        # A second pass of the same home gets its own window.
        self.begin(obj, endstop)
        self.assertTrue(obj.stall_guard.get_status()["active"])
        obj._end_session()
        self.assertFalse(obj.stall_guard.get_status()["active"])

    def test_failed_preparation_releases_the_guard(self):
        obj, endstop = self.session()
        obj.reactor.on_pause = None      # the stream goes silent: no reference
        with self.assertRaises(CommandError):
            self.begin(obj, endstop)
        self.assertFalse(obj.stall_guard.get_status()["active"])
        self.assertTrue(obj.reactor._check_gc)
        self.assertAlmostEqual(sys.getswitchinterval(), self.interval, places=5)

    def test_disconnect_and_shutdown_release_the_guard(self):
        for event in ("klippy:disconnect", "klippy:shutdown", "stepper_enable:motor_off"):
            with self.subTest(event=event):
                obj, endstop = self.session()
                self.begin(obj, endstop)
                self.assertTrue(obj.stall_guard.get_status()["active"])
                obj.fake_printer.send_event(event)
                self.assertFalse(obj.stall_guard.get_status()["active"])
                self.assertTrue(obj.reactor._check_gc)

    def test_experiment_homes_keep_their_own_gc_guard_choice(self):
        obj, endstop = self.session()
        obj.workflows._experimental_home = lambda axis: axis == "x"
        with mock.patch.object(stop.gc, "collect") as collect:
            self.begin(obj, endstop)
        collect.assert_not_called()
        self.assertFalse(obj.stall_guard.get_status()["active"])
        self.assertTrue(obj.reactor._check_gc)

    def test_option_switches_the_guard_off(self):
        obj, endstop = self.session({"stall_guard": False})
        self.begin(obj, endstop)
        self.assertFalse(obj.stall_guard.get_status()["active"])
        self.assertTrue(obj.reactor._check_gc)
        self.assertAlmostEqual(sys.getswitchinterval(), self.interval, places=5)
        self.assertEqual(obj.get_status(0.0)["stall_guard"]["enabled"], False)

    def test_status_names_the_interface_in_use(self):
        obj = make_homing()
        self.assertEqual(obj.get_status(0.0)["stall_guard"],
                         {"enabled": True, "active": False, "gc_interface": None,
                          "switch_interval_s": stop.SWITCH_INTERVAL})
        obj.reactor._check_gc = True
        self.assertEqual(obj.get_status(0.0)["stall_guard"]["gc_interface"], "check_gc")

    def test_git_only_update_loads_the_stop_module_from_the_checkout(self):
        fixture = upgrade_tests.TroubleshootImportTests()
        for entrypoint in ("accel_homing", "beacon_accel_homing"):
            with self.subTest(entrypoint=entrypoint), fixture.installation() as (checkout, extras):
                before = list(sys.path)
                importlib.import_module("extras." + entrypoint)
                helper = sys.modules["extras.accel_homing_stop"]
                self.assertEqual(Path(helper.__file__), checkout / "accel_homing_stop.py")
                self.assertFalse((extras / "accel_homing_stop.py").exists())
                self.assertEqual(sys.path, before)


if __name__ == "__main__":
    unittest.main()
