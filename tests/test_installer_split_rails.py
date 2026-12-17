"""Installer: an X/Y rail spread over several [stepper_x] blocks.

Toolboard partial configs add a second [stepper_x] that holds only its
endstop_pin, and Klipper merges the blocks: a later value replaces an
earlier one. The plans here are written to a disposable directory and read
back the way Klipper reads them.
"""
import unittest

import test_installer as base

installer = base.installer
# LDO's Nitehawk partial config, shortened: the endstop on the toolboard.
TOOLBOARD = "## XES - Toolhead PCB\n[stepper_x]\nendstop_pin: nhk:gpio13\n\n[fan]\npin: nhk:gpio6\n"
INCLUDE = "[include toolboard.cfg]\n"
OWN_PIN = "endstop_pin: tmc2209_stepper_x:virtual_endstop\n"


class SplitRailTest(unittest.TestCase):
    plan = base.HostFixture.plan
    setUp = base.UninstallFixture.setUp
    install = base.UninstallFixture.install
    remove = base.UninstallFixture.remove

    def layout(self, last=True, axes=base.AXES, toolboard=TOOLBOARD, extra=""):
        """The toolboard file is included after the rails (LDO's advice) or before them."""
        config = (base.CONFIG + INCLUDE if last else
                  base.CONFIG.replace("[include axes.cfg]\n", INCLUDE + "[include axes.cfg]\n"))
        self.assertEqual(config.count(INCLUDE), 1)
        self.config.write_bytes((config + extra + base.SAVED).encode())
        self.board = self.config.parent / "toolboard.cfg"
        self.board.write_bytes(toolboard.encode())
        self.axes.write_bytes(axes.encode())

    def klipper(self, section="stepper_x"):
        parsed = base.klipper_parse(self.config)
        return dict(parsed.items(section))

    def test_toolboard_file_included_last_is_changed_where_its_pin_is_in_use(self):
        self.layout(last=True)
        self.assertEqual(self.klipper()["endstop_pin"], "nhk:gpio13")       # what Klipper used before
        changes, messages, sensor = self.plan()
        self.assertIn("[stepper_x] has 2 blocks (%s line 1, %s line 2). They are read as Klipper merges"
                      " them: a later value replaces an earlier one, and each setting is changed in the"
                      " block whose value is in use." % (self.axes.resolve(), self.board.resolve()),
                      messages)
        self.install()
        rail = self.klipper()
        self.assertEqual((rail["endstop_pin"], rail["homing_retract_dist"]), ("accel_homing:x", "0"))
        self.assertNotIn("homing_accel", rail)
        self.assertNotIn("min_home_dist", rail)
        self.assertEqual(self.board.read_text(), TOOLBOARD.replace("nhk:gpio13", "accel_homing:x"))
        # The value Klipper never used stays as the operator wrote it.
        self.assertIn(OWN_PIN, self.axes.read_text())
        self.assertEqual(self.klipper("stepper_y")["endstop_pin"], "accel_homing:y")

    def test_partial_config_pasted_into_the_same_file(self):
        # Instead of including the toolboard file, its blocks were pasted below the rails.
        self.layout(last=True, toolboard="[fan]\npin: nhk:gpio6\n", axes=base.AXES + TOOLBOARD)
        self.assertEqual(self.klipper()["endstop_pin"], "nhk:gpio13")
        changes, messages, sensor = self.plan()
        self.assertTrue([message for message in messages if "[stepper_x] has 2 blocks" in message])
        self.install()
        self.assertEqual(self.klipper()["endstop_pin"], "accel_homing:x")
        self.assertTrue(self.axes.read_text().endswith(TOOLBOARD.replace("nhk:gpio13", "accel_homing:x")))
        self.assertIn(OWN_PIN, self.axes.read_text())

    def test_toolboard_file_included_first_with_the_only_pin(self):
        # A tester's layout: the main rail has no endstop_pin of its own.
        self.layout(last=False, axes=base.AXES.replace(OWN_PIN, ""))
        self.assertEqual(self.klipper()["endstop_pin"], "nhk:gpio13")
        self.install()
        self.assertEqual(self.klipper()["endstop_pin"], "accel_homing:x")
        self.assertIn("[stepper_x]\nendstop_pin: accel_homing:x\n", self.board.read_text())
        self.assertNotIn("accel_homing:x", self.axes.read_text())
        self.assertEqual(self.klipper()["homing_retract_dist"], "0")

    def test_toolboard_file_included_first_and_replaced_by_the_main_rail(self):
        self.layout(last=False)
        self.assertEqual(self.klipper()["endstop_pin"], "tmc2209_stepper_x:virtual_endstop")
        self.install()
        self.assertEqual(self.klipper()["endstop_pin"], "accel_homing:x")
        self.assertEqual(self.board.read_text(), TOOLBOARD)               # not in use, not touched
        self.assertIn("endstop_pin: accel_homing:x\n", self.axes.read_text())

    def test_settings_the_installer_comments_out_go_in_every_block(self):
        toolboard = TOOLBOARD.replace("nhk:gpio13\n", "nhk:gpio13\nhoming_accel: 500\nmin_home_dist: 3\n")
        self.layout(last=True, toolboard=toolboard)
        self.assertEqual(self.klipper()["homing_accel"], "500")
        self.install()
        rail = self.klipper()
        self.assertNotIn("homing_accel", rail)
        self.assertNotIn("min_home_dist", rail)
        for text in (self.board.read_text(), self.axes.read_text()):
            self.assertRegex(text, r"(?m)^# homing_accel: \d+$")
            self.assertRegex(text, r"(?m)^# min_home_dist: \d+$")
        # The distance in use moved to the plugin section, not the one it replaced.
        managed = (self.config.parent / installer.MANAGED).read_text()
        self.assertIn("x_min_home_dist: 3\n", managed)

    def test_a_setting_no_block_has_goes_to_the_block_that_defines_the_rail(self):
        axes = base.AXES.replace("homing_retract_dist: 5\n", "").replace(
            "[stepper_x]\n", "[stepper_x]\nstep_pin: PB10\n")
        self.layout(last=True, axes=axes)
        self.install()
        self.assertEqual(self.klipper()["homing_retract_dist"], "0")
        self.assertNotIn("homing_retract_dist", self.board.read_text())
        self.assertIn("homing_retract_dist: 0\n", self.axes.read_text().split("[stepper_y]")[0])

    def test_without_a_step_pin_anywhere_it_goes_to_the_last_block(self):
        # Nothing replaces it there.
        self.layout(last=True, axes=base.AXES.replace("homing_retract_dist: 5\n", ""))
        self.install()
        self.assertEqual(self.klipper()["homing_retract_dist"], "0")
        self.assertIn("homing_retract_dist: 0\n", self.board.read_text())

    def test_an_explicit_speed_is_set_where_the_speed_in_use_is(self):
        self.layout(last=True, toolboard=TOOLBOARD.replace("nhk:gpio13\n", "nhk:gpio13\nhoming_speed: 60\n"))
        self.assertEqual(self.klipper()["homing_speed"], "60")
        self.install("--homing-speed", "80", "--axes", "x")
        self.assertEqual(self.klipper()["homing_speed"], "80")
        self.assertIn("homing_speed: 80\n", self.board.read_text())
        self.assertIn("homing_speed: 150\n", self.axes.read_text())        # replaced before, left alone

    def test_both_rails_and_three_blocks(self):
        toolboard = TOOLBOARD + "[stepper_y]\nendstop_pin: nhk:gpio12\n"
        extra = "[include more.cfg]\n"
        self.layout(last=True, toolboard=toolboard, extra=extra)
        (self.config.parent / "more.cfg").write_text("[stepper_x]\nhoming_retract_dist: 2\n")
        changes, messages, sensor = self.plan()
        self.assertEqual(len([message for message in messages if "blocks" in message]), 2)
        self.assertTrue([message for message in messages if "[stepper_x] has 3 blocks" in message])
        self.install()
        for section in ("stepper_x", "stepper_y"):
            rail = self.klipper(section)
            self.assertEqual((rail["endstop_pin"], rail["homing_retract_dist"]),
                             ("accel_homing:" + section[-1], "0"))
        self.assertEqual((self.config.parent / "more.cfg").read_text(), "[stepper_x]\nhoming_retract_dist: 0\n")
        self.assertIn("homing_retract_dist: 5\n", self.axes.read_text().split("[stepper_y]")[0])

    def test_installing_again_changes_nothing(self):
        self.layout(last=True)
        self.install()
        changes, messages, sensor = self.plan()
        self.assertNotIn(self.board, changes)
        self.assertNotIn(self.axes, changes)
        self.assertNotIn(self.config, changes)

    def test_uninstall_cleans_each_block_where_it_is(self):
        self.layout(last=True)
        self.install()
        plan = self.remove()
        self.assertIn("%s [stepper_x] endstop_pin" % self.board.resolve(), plan["manual_config"])
        for path in (self.board, self.axes, self.config):
            self.assertNotIn("accel_homing:", path.read_text())
        self.assertNotIn("endstop_pin", self.klipper("stepper_y"))
        # The value the plugin pin had replaced is the one Klipper reads again.
        self.assertEqual(self.klipper()["endstop_pin"], "tmc2209_stepper_x:virtual_endstop")
        self.assertEqual(self.board.read_text(), TOOLBOARD.replace("endstop_pin: nhk:gpio13\n", ""))
        self.assertEqual(self.remove()["entries"], [])

    def test_legacy_pin_names_are_renamed_in_the_block_that_has_them(self):
        legacy = "\n[beacon_accel_homing]\nbeacon: beacon\naccel_chip: beacon\nx_threshold: 6.1\ny_threshold: 7.2\n"
        self.layout(last=True, toolboard=TOOLBOARD.replace("nhk:gpio13", "beacon_accel:x"), extra=legacy,
                    axes=base.AXES.replace("min_home_dist: 10\n", "").replace("!PA0", "beacon_accel:y"))
        changes, messages, sensor = self.plan("--generic-names")
        self.assertIn(b"[stepper_x]\nendstop_pin: accel_homing:x\n", changes[self.board]["data"])
        self.assertIn(b"endstop_pin: accel_homing:y", changes[self.axes]["data"])
        self.assertIn(b"[accel_homing]\n", changes[self.config]["data"])

    def test_what_is_ambiguous_is_still_refused(self):
        # The same option twice in one block.
        self.layout(last=True, toolboard=TOOLBOARD.replace("nhk:gpio13\n", "nhk:gpio13\nendstop_pin: nhk:gpio14\n"))
        with self.assertRaisesRegex(installer.InstallError, r"Duplicate endstop_pin in \[stepper_x\]"):
            self.plan()
        # Other sections in two places, here the driver of the rail.
        self.layout(last=True, toolboard=TOOLBOARD + "[tmc2209 stepper_x]\nrun_current: 1.0\n")
        with self.assertRaisesRegex(installer.InstallError,
                                    r"Expected exactly one \[tmc2209 stepper_x\], found 2"):
            self.plan()
        # A rail that is missing altogether.
        self.layout(last=True, toolboard="[fan]\npin: nhk:gpio6\n",
                    axes=base.AXES.replace("[stepper_x]", "[stepper_a]"))
        with self.assertRaisesRegex(installer.InstallError, r"Expected exactly one \[stepper_x\], found 0"):
            self.plan()

    def test_one_block_is_the_plain_section_as_before(self):
        self.layout(last=True, toolboard="[fan]\npin: nhk:gpio6\n")
        graph = installer.ConfigGraph(self.config)
        self.assertIs(graph.rail("x"), graph.one("stepper_x"))
        self.assertIsNone(installer.ConfigGraph(self.config).rail("x", False) and None)
        changes, messages, sensor = self.plan()
        self.assertFalse([message for message in messages if "blocks" in message])


if __name__ == "__main__":
    unittest.main()
