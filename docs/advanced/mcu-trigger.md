# MCU trigger (dev, experimental)

Without this, every stop goes through the host: the accelerometer's MCU sends
the samples, Python finds the contact, and the stop request travels to the
stepper MCU. The [fast stop](../guide/configuration.md#fast-stop) shortens
that path; it cannot remove it.

With `mcu_trigger` the accelerometer's own MCU compares each sample it reads
with the threshold and stops the homing move itself. Steppers on the same MCU
stop at once. Steppers on another MCU are stopped through Klipper's C
dispatcher, the same way a real endstop on a toolhead board stops them.
Python is not in that path.

The normal detector still runs on the same samples. It finds the trigger
sample, sets the position and raises every data fault, as before.

Only simulated so far. Needs firmware you build yourself. Try it supervised.

On a board that connects the chip's interrupt output to its MCU,
[interrupt pin](interrupt-pin.md) does the same on stock firmware.

## What it needs

- An ADXL345 as `accel_chip`, on Klipper's own `[adxl345]` driver.
- Klipper or Kalico firmware built with
  [the patch](../../firmware/adxl345-accel-homing.patch) on the MCU the
  ADXL345 is wired to. Other MCUs keep their firmware.

The patch changes `src/sensor_adxl345.c` only and is the same for Klipper and
Kalico. It adds two commands to that driver. Nothing else in the firmware or
on the host uses them, so patched firmware behaves like stock firmware until
`mcu_trigger` is set.

## Build and flash

With the printer idle, in the firmware source of that MCU:

```bash
cd ~/klipper     # or the Kalico checkout
git apply --check ~/accel_homing/firmware/adxl345-accel-homing.patch
git apply ~/accel_homing/firmware/adxl345-accel-homing.patch
make menuconfig  # the settings this board was flashed with before
make
```

Flash the result the way that board was flashed before. Then set the option
and restart Klipper:

```ini
[accel_homing]
mcu_trigger: True
```

Klipper refuses to start with `mcu_trigger needs accelerometer MCU firmware
with the accel_homing patch` when that MCU runs firmware without it.

The firmware source is modified after `git apply`. Moonraker shows the
checkout as dirty and does not update it. To update Klipper, undo the patch,
update, apply it again and flash again:

```bash
git -C ~/klipper checkout src/sensor_adxl345.c
```

## What changes

- The homing dispatch of both axes is created on the accelerometer's MCU.
  When that is not the stepper MCU, Klipper's rules for homing across MCUs
  apply: the MCUs must hear from each other within 25 ms during a home, or it
  ends with `Communication timeout during homing`. With
  [`max_push`](../guide/configuration.md#push-limit) the push limit takes
  that timeout over.
- For each move the host arms a range on the chip axis the detector reads:
  the resting reading plus and minus the threshold, in chip counts, rounded
  outwards. It takes effect 2 ms after the move starts. A sample outside the
  range triggers the dispatch once.
- The range uses the normal threshold, also when a
  [cruise threshold](../guide/configuration.md#cruise-threshold-dev) is
  active. The detector on the host may then stop first.
- `ACCEL_HOMING_STATUS` shows `MCU trigger on`, and the status line of a home
  the MCU stopped first has `MCU stop`. `mcu_trigger` of each home has
  whether it fired, the chip value, and how long after the trigger sample it
  was read.

It is not armed, and the home runs as without it, for the notch filter,
gentle homing, TROUBLESHOOT, EXPERIMENT and Beta.

## When the two disagree

Every sample outside the armed range is also over the detector's threshold,
so a stop by the MCU is a stop the detector confirms a few milliseconds
later. Two cases break that and fail the home, with no position set:

- `the batch detector found no impact where the accelerometer MCU stopped the
  move`: nothing followed within 100 ms.
- `the accelerometer MCU stopped the move before the sample the batch
  detector triggered on`: the steppers had stopped before that sample, so it
  is not the contact.

After either, the MCU trigger stays off until Klipper restarts and homing
continues through the host. Please report it with the board, the sensor and
the Klipper or Kalico version.

## Limits

- ADXL345 only. Beacon firmware is closed.
- The driver reads the chip's buffer every 1.25 ms at 3200 Hz, so the MCU
  sees a sample up to that long after it was taken.
- A stop across MCUs needs the host process to pass it on. It does that in C,
  not in Python, but a host that is stopped altogether passes nothing on. A
  [push limit](../guide/configuration.md#push-limit) covers that case; a stop
  on the same MCU needs no host at all.

## Undo

Remove `mcu_trigger` and restart Klipper. The patched firmware can stay; it
does nothing without the option. To return to stock firmware, undo the patch
as above, build and flash.
