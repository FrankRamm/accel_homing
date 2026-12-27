"""Installer: interrupt_pin is set by itself on boards told by their [adxl345] pins.

Plans only; nothing is written or restarted. The pins are those of the
makers' own sample configurations.
"""
import unittest

import test_installer as base

installer = base.installer
BEACON = "[beacon]\nserial: /dev/serial/by-id/fixture-only\n"
SB2040 = ("[adxl345]\ncs_pin: sb2040:gpio1\nspi_software_sclk_pin: sb2040:gpio0\n"
          "spi_software_mosi_pin: sb2040:gpio3\nspi_software_miso_pin: sb2040:gpio2\n")
NITEHAWK_SB = ("[adxl345]\ncs_pin: nhk:gpio21\nspi_software_sclk_pin: nhk:gpio18\n"
               "spi_software_mosi_pin: nhk:gpio20\nspi_software_miso_pin: nhk:gpio19\n")
NITEHAWK_36 = NITEHAWK_SB.replace("gpio21", "gpio27")
SHT36_V2 = "[adxl345]\ncs_pin: sht36v2:PA9\nspi_bus = spi2\n"
SHT36_V2_SOFTWARE = ("[adxl345]\ncs_pin: sht36v2:PA9\nspi_software_sclk_pin: sht36v2:PB13\n"
                     "spi_software_mosi_pin: sht36v2:PB15\nspi_software_miso_pin: sht36v2:PB14\n")
CARTOGRAPHER_V4 = ("[mcu cartographer]\nserial: /dev/serial/by-id/fixture-probe\n"
                   "[cartographer]\nmcu: cartographer\n"
                   "[adxl345]\ncs_pin: cartographer:PA0\nspi_bus: spi1\n")
SCANNER_V4 = "[scanner]\nserial: /dev/serial/by-id/fixture-probe\n[adxl345]\ncs_pin: scanner:PA0\nspi_bus: spi1\n"
EXISTING = "\n[accel_homing]\naccel_chip: adxl345\n"


class InterruptPinInstallTest(unittest.TestCase):
    setUp = base.HostFixture.setUp
    plan = base.HostFixture.plan

    def configure(self, sensor, extra=""):
        self.assertIn(BEACON, base.CONFIG)
        self.config.write_bytes((base.CONFIG.replace(BEACON, sensor) + extra + base.SAVED).encode())

    def created(self, changes):
        return changes[self.config.parent / installer.MANAGED]["data"].decode()

    def main(self, changes):
        return changes[self.config]["data"].decode()

    def assert_left_alone(self, *flags):
        changes, messages, sensor = self.plan(*flags)
        for change in changes.values():
            self.assertNotIn(b"interrupt_", change.get("data", b""))
        return messages

    def test_recognised_boards_get_their_pin_on_a_fresh_install(self):
        for board, sensor, pin, output in (
                ("Mellow Fly SB2040", SB2040, "sb2040:gpio21", "int1"),
                ("LDO Nitehawk-SB", NITEHAWK_SB, "nhk:gpio27", "int1"),
                ("Mellow Fly SHT36 V2", SHT36_V2, "sht36v2:PA10", "int1"),
                ("Mellow Fly SHT36 V2", SHT36_V2_SOFTWARE, "sht36v2:PA10", "int1"),
                ("Cartographer V4", CARTOGRAPHER_V4, "cartographer:PA1", "int2"),
                ("Cartographer V4", SCANNER_V4, "scanner:PA1", "int2")):
            with self.subTest(pin):
                self.configure(sensor)
                changes, messages, chosen = self.plan()
                self.assertEqual(chosen, "adxl345")
                created = self.created(changes)
                self.assertIn("[accel_homing]\naccel_chip: adxl345\n", created)
                self.assertTrue(created.endswith("interrupt_pin: %s\ninterrupt_output: %s\n" % (pin, output)),
                                created)
                note = [message for message in messages if message.startswith("Recognised")]
                self.assertEqual(len(note), 1)
                self.assertIn("Recognised %s by the pins of [adxl345]: set interrupt_pin %s and"
                              " interrupt_output %s" % (board, pin, output), note[0])
                self.assertIn("--no-interrupt-pin", note[0])
                # The sensor section itself is never edited.
                self.assertIn(sensor, self.main(changes))

    def test_the_mcu_name_is_kept_as_written(self):
        self.configure(NITEHAWK_SB.replace("nhk:", "Toolhead_1: "))
        changes, messages, chosen = self.plan()
        self.assertIn("interrupt_pin: Toolhead_1:gpio27\n", self.created(changes))

    def test_other_boards_and_sensors_are_left_as_they_are(self):
        for label, sensor in (
                ("Nitehawk-36: that pin is its chip select", NITEHAWK_36),
                ("Cartographer V3", CARTOGRAPHER_V4.replace("PA0", "PA3")),
                ("the V4 pins without a probe section", "[adxl345]\ncs_pin: cartographer:PA0\nspi_bus: spi1\n"),
                ("a probe on another MCU", CARTOGRAPHER_V4.replace("mcu: cartographer", "mcu: other")),
                ("SB2040 pins on the main MCU", SB2040.replace("sb2040:", "")),
                ("one pin of the four differs", SB2040.replace("sb2040:gpio2\n", "sb2040:gpio4\n")),
                ("pins on two MCUs", SB2040.replace("sb2040:gpio3", "other:gpio3")),
                ("the hardware bus of another board", "[adxl345]\ncs_pin: kusba:gpio1\nspi_bus: spi0a\n"),
                ("another bus on the SHT36 pin", SHT36_V2.replace("spi2", "spi1"))):
            with self.subTest(label):
                self.configure(sensor)
                messages = self.assert_left_alone()
                self.assertFalse([message for message in messages if "Recognised" in message])
        # Beacon, the fixture's own sensor.
        self.config.write_bytes((base.CONFIG + base.SAVED).encode())
        self.assertFalse([message for message in self.assert_left_alone() if "Recognised" in message])

    def test_a_lower_rate_leaves_it_off_and_says_so(self):
        self.configure(NITEHAWK_SB + "rate: 1600\n")
        messages = self.assert_left_alone()
        self.assertIn("Recognised LDO Nitehawk-SB by the pins of [adxl345], but interrupt_pin needs its"
                      " default rate: 3200. Left off.", messages)
        self.configure(NITEHAWK_SB + "rate: 3200\n")
        changes, messages, chosen = self.plan()
        self.assertIn("interrupt_pin: nhk:gpio27\n", self.created(changes))

    def test_a_pin_the_config_already_uses_is_never_claimed(self):
        for label, extra in (("another section", "[fan_generic spare]\npin: nhk:gpio27\n"),
                             ("with modifiers", "[gcode_button spare]\npin: ^!nhk: gpio27\npress_gcode:\n"),
                             ("an alias", "[board_pins nhk]\nmcu: nhk\naliases:\n    SPARE=gpio27, EXP=<GND>\n")):
            with self.subTest(label):
                self.configure(NITEHAWK_SB, extra)
                messages = self.assert_left_alone()
                self.assertIn("Recognised LDO Nitehawk-SB by the pins of [adxl345], but nhk:gpio27 is already"
                              " used in %s. interrupt_pin left off." % self.config.resolve(), messages)
        # A comment, another MCU's pin of that name and a longer pin name do not count.
        self.configure(NITEHAWK_SB, "# pin: nhk:gpio27\n[fan_generic a]\npin: gpio27\n"
                                    "[fan_generic b]\npin: other:gpio27\n[fan_generic c]\npin: nhk:gpio270\n")
        changes, messages, chosen = self.plan()
        self.assertIn("interrupt_pin: nhk:gpio27\n", self.created(changes))

    def test_an_existing_plugin_section_gets_the_two_lines(self):
        self.configure(NITEHAWK_SB, EXISTING)
        changes, messages, chosen = self.plan()
        main = self.main(changes)
        # At the end of that section, after what the installer moves into it.
        added = "interrupt_pin: nhk:gpio27\ninterrupt_output: int1\n"
        self.assertLess(main.index("[accel_homing]\naccel_chip: adxl345\n"), main.index(added))
        self.assertLess(main.index(added), main.index(installer.SAVE_MARKER))
        self.assertNotIn("[", main[main.index("[accel_homing]") + 1:main.index(added)])
        self.assertTrue(main.endswith(base.SAVED))
        self.assertNotIn(self.config.parent / installer.MANAGED, changes)
        self.assertTrue([message for message in messages if message.startswith("Recognised")])

    def test_what_the_operator_has_decided_is_not_touched(self):
        for label, lines in (("their own pin", "interrupt_pin: nhk:gpio5\n"),
                             ("switched off with an empty value", "interrupt_pin:\n"),
                             ("commented out", "#interrupt_pin: nhk:gpio27\n"),
                             ("commented out with a space", "  # interrupt_pin = nhk:gpio27\n"),
                             ("an output of their own", "interrupt_output: int2\n"),
                             ("the firmware patch", "mcu_trigger: True\n"),
                             ("the firmware patch declined", "mcu_trigger: False\n")):
            with self.subTest(label):
                self.configure(NITEHAWK_SB, EXISTING + lines)
                changes, messages, chosen = self.plan()
                main = changes.get(self.config, {}).get("data", self.config.read_bytes()).decode()
                self.assertIn(EXISTING + lines, main)
                self.assertEqual(main.count("interrupt_pin"), lines.count("interrupt_pin"))
                self.assertEqual(main.count("interrupt_output"), lines.count("interrupt_output"))
                self.assertFalse([message for message in messages if "Recognised" in message])

    def test_installed_once_it_stays_as_it_is(self):
        self.configure(NITEHAWK_SB, EXISTING + "interrupt_pin: nhk:gpio27\ninterrupt_output: int1\n")
        changes, messages, chosen = self.plan()
        main = changes.get(self.config, {}).get("data", self.config.read_bytes()).decode()
        self.assertEqual((main.count("interrupt_pin"), main.count("interrupt_output")), (1, 1))

    def test_the_flag_leaves_it_off(self):
        self.configure(NITEHAWK_SB)
        messages = self.assert_left_alone("--no-interrupt-pin")
        self.assertFalse([message for message in messages if "Recognised" in message])
        self.assertTrue(installer.arguments(["--no-interrupt-pin"]).no_interrupt_pin)
        self.assertFalse(installer.arguments([]).no_interrupt_pin)

    def test_a_sensor_section_in_two_files_is_read_as_one(self):
        head, pins = NITEHAWK_SB.split("\n", 2)[0] + "\n", NITEHAWK_SB.split("\n", 2)
        part = self.config.parent / "toolhead.cfg"
        part.write_bytes((head + pins[2]).encode())                 # the SPI pins
        self.configure(head + pins[1] + "\n[include toolhead.cfg]\n")   # the chip select
        changes, messages, chosen = self.plan()
        self.assertIn("interrupt_pin: nhk:gpio27\n", self.created(changes))
        # Two files that disagree are not a known board.
        part.write_bytes((head + pins[2] + "cs_pin: nhk:gpio1\n").encode())
        self.assertFalse([message for message in self.assert_left_alone() if "Recognised" in message])

    def test_every_board_in_the_table_is_documented(self):
        page = (base.Path(installer.__file__).resolve().parent / "docs/advanced/interrupt-pin.md").read_text()
        for board, pins, target, output in installer.INTERRUPT_BOARDS:
            self.assertIn(":%s`" % target, page, board)
            self.assertIn("`%s`" % output, page, board)


if __name__ == "__main__":
    unittest.main()
