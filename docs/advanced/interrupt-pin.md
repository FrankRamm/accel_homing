# Interrupt pin (dev, experimental)

Without this, every stop goes through the host: the accelerometer's MCU sends
the samples, Python finds the contact, and the stop request travels to the
stepper MCU. The [fast stop](../guide/configuration.md#fast-stop) shortens
that path; it cannot remove it.

The ADXL345 has two interrupt outputs, INT1 and INT2. Some boards connect one
of them to an input of the MCU that reads the chip. With `interrupt_pin` the
chip raises that output when a reading on the homing axis is over the
threshold, and that MCU stops the homing move itself, the way it stops on an
endstop switch. Steppers on the same MCU stop at once. Steppers on another
MCU are stopped through Klipper's C dispatcher. Python is not in that path.

The firmware stays stock: there is nothing to patch or flash. For a board
without that connection, [MCU trigger](mcu-trigger.md) does the same with
patched firmware.

The normal detector still runs on the same samples. It finds the trigger
sample, sets the position and raises every data fault, as before.

Only simulated so far. Try it supervised.

## What it needs

- An ADXL345 as `accel_chip`, on Klipper's own `[adxl345]` driver, at its
  default `rate: 3200`.
- A board that connects INT1 or INT2 of that chip to an input of the same
  MCU. Leave the option unset on any other board.

## Boards

The installer recognises these boards by the pins of their `[adxl345]`
section and sets the two options itself.

| Board | `interrupt_pin` | `interrupt_output` | Where the pin comes from |
| --- | --- | --- | --- |
| Cartographer V4 | `NAME:PA1` | `int2` | Cartographer's Klipper setup page |
| Mellow Fly SB2040, SB2040 Pro | `NAME:gpio21` | `int1` | Mellow's pin table |
| Mellow Fly SHT36 V2 | `NAME:PA10` | `int1` | Mellow states that INT1 is connected; the pin is from the adxl345-probe project's board list |
| LDO Nitehawk-SB V1.5 | `NAME:gpio27` | `int1` | Read from LDO's V1.5.2 schematic; LDO's own config leaves that pin unused |

`NAME` is the name of that board's `[mcu NAME]` section, for example
`cartographer` or `nhk`.

None of these was tested with this plugin. Check the pin against your
board's own pinout before setting it. The adxl345-probe project lists
`gpio21` for a Nitehawk; on the Nitehawk-SB that pin is the chip select of
the ADXL345 and Klipper does not start with it.

## Set it up

On the boards above there is nothing to set. `install.sh` writes the two
lines into the plugin section and names the board and the pin in its output:

```ini
[accel_homing]
interrupt_pin: cartographer:PA1
interrupt_output: int2
```

- It does that on a fresh installation and when it is run again on an
  existing one. The section is the existing `[accel_homing]` wherever it is,
  or the new one in `accel_homing.cfg`.
- It leaves the lines out, and says why, when `rate` of the `[adxl345]`
  section is not 3200 or the pin is already used elsewhere in the
  configuration.
- It never changes an `interrupt_pin`, `interrupt_output` or `mcu_trigger`
  that is already in the section.
- To keep it off, comment the `interrupt_pin` line out, which the installer
  then leaves alone, or install with `--no-interrupt-pin`.

On another board that has the connection, write the two lines yourself and
restart Klipper.

`ACCEL_HOMING_STATUS` shows `MCU trigger on (interrupt_pin: ...)`. Until the
first home it adds that the pin is still to be checked.

Klipper does not start, and names the reason, when the pin is already used
by another section, is on another MCU than the ADXL345, when the sensor is
not an ADXL345 at 3200 Hz, or when `mcu_trigger` is set as well.

## Wiring check

Nothing is armed before the plugin has seen the pin follow the chip. Once
after each Klipper start, before the first home and with the toolhead at
rest, it makes the chip raise its interrupt output on gravity alone and looks
at the pin: low while the chip's interrupt is off, high when the configured
output is raised, low again afterwards. Nothing moves for it.

If the pin does not behave like that, the console says which step failed,
the feature stays off until Klipper restarts and homing continues through
the host. No home fails for it. When the pin follows the chip's other output,
the line names the `interrupt_output` to set.

## What changes

- The homing dispatch of both axes is created on the accelerometer's MCU.
  When that is not the stepper MCU, Klipper's rules for homing across MCUs
  apply: the MCUs must hear from each other within 25 ms during a home, or it
  ends with `Communication timeout during homing`. With
  [`max_push`](../guide/configuration.md#push-limit) the push limit takes
  that timeout over.
- Before each move, with the toolhead at rest, the host writes the chip's
  activity threshold for the chip axis the detector reads, sends it to the
  configured output and enables it. After the move it switches it off again.
- The chip compares the size of its reading, in steps of 62.5 mg. It does not
  subtract the resting reading. Its threshold is therefore the axis threshold
  plus the resting reading of that chip axis, rounded up to the next step.
- That is the normal threshold, also when a
  [cruise threshold](../guide/configuration.md#cruise-threshold-dev) is
  active. The detector on the host may then stop first.
- The MCU looks at the pin every 0.1 ms, from 2 ms after the move starts.
- The status line of a home the MCU stopped first has `MCU stop`.
  `mcu_trigger` of each home has `source: interrupt_pin`, whether the pin
  fired, the chip threshold in steps, and how long after the trigger sample
  the MCU saw the pin.

It is not armed, and the home runs as without it, for the notch filter,
gentle homing, TROUBLESHOOT, EXPERIMENT and Beta, for a threshold the chip
cannot hold (about 15 g), and for a move that starts less than 0.1 s after it
was prepared. `mcu_trigger` of that home has the reason.

## When the two disagree

Every reading the chip fires on is also over the detector's threshold, so a
stop by the MCU is a stop the detector confirms a few milliseconds later. Two
cases break that and fail the home, with no position set:

- `the batch detector found no impact where the accelerometer MCU stopped the
  move`: nothing followed within 100 ms.
- `the accelerometer MCU stopped the move before the sample the batch
  detector triggered on`: the steppers had stopped before that sample, so it
  is not the contact.

After either, it stays off until Klipper restarts and homing continues
through the host.

Three more cases switch it off until restart without failing a home, with a
console line: the [wiring check](#wiring-check) fails, the chip reports a
reading over its threshold while the toolhead is at rest, or one of its
registers cannot be written.

Please report any of these with the board, the Klipper or Kalico version and
the `mcu_trigger` entry of that home.

## Limits

- ADXL345 only. Beacon has no pin that Klipper can reach. The other
  accelerometer drivers are not covered.
- 3200 Hz only. The chip compares its unfiltered readings. This plugin takes
  those to be the samples the driver gets at 3200 Hz. At a lower rate the
  chip sees peaks the samples do not show.
- A stop across MCUs needs the host process to pass it on. It does that in C,
  not in Python, but a host that is stopped altogether passes nothing on. A
  [push limit](../guide/configuration.md#push-limit) covers that case; a stop
  on the same MCU needs no host at all.

## Undo

Remove `interrupt_pin` and `interrupt_output` and restart Klipper. Nothing
was flashed, and the chip keeps none of it after a power cycle.
