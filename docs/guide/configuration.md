# Configuration

[← Documentation](../README.md)

> **What this page tells you:** every setting of the plugin in your `printer.cfg`, what it does and which values are accepted.
>
> **What you need:** the installer already finished, and a way to edit [printer.cfg](glossary.md#printercfg) (Mainsail/Fluidd can open it).
>
> **Time:** 2 minutes for the basics, longer for the full list.

## Most people only need

The installer writes the settings for you. In most cases you only need the plugin section and the stepper entries shown under [Sensor and endstops](#sensor-and-endstops). The plugin section is:

```ini
[accel_homing]
accel_chip: auto
```

In the existing `[stepper_x]` you need `endstop_pin: accel_homing:x` and `homing_retract_dist: 0`. In the existing `[stepper_y]` you need `endstop_pin: accel_homing:y` and `homing_retract_dist: 0`. The [threshold](glossary.md#threshold) is normally set for you by [calibration](glossary.md#calibration). Every G28 touches each stop twice: the second touch [confirms the first](#confirmation-touch). The rest of this page is reference for when you want to change something.

Use the installer-created configuration as your starting point. Do not paste a
second `[accel_homing]` section or duplicate stepper sections. The annotated
[complete example](../../examples/accel_homing.cfg) lists the same options.

## Sensor and endstops

This section tells the plugin which accelerometer to use and connects it to your X and Y endstops.

A minimal plugin section is:

```ini
[accel_homing]
accel_chip: auto
```

`auto` requires exactly one recognized configured sensor. With several sensor
sections, select the full section name, preserving its suffix case:

```ini
[accel_homing]
accel_chip: adxl345 ToolHead
```

Configure the sensor's normal MCU, bus, wiring and driver separately. For
Cartographer, select its separate standard `[adxl345 ...]` or `[lis2dw ...]`
object; `[scanner]`/probe distance data is not an accelerometer.

The installed axes use these values in their **existing** stepper sections:

```ini
# In the existing [stepper_x]:
endstop_pin: accel_homing:x
homing_retract_dist: 0

# In the existing [stepper_y]:
endstop_pin: accel_homing:y
homing_retract_dist: 0
```

Keep the machine's correct `position_min`, `position_max`, `position_endstop`,
`homing_positive_dir` and suitable homing speed. Do not copy another printer's
geometry or current. Workflows also require `min_home_dist` absent/zero.
`homing_retract_dist: 0` leaves the second touch to the plugin's
[confirmation touch](#confirmation-touch), which starts far enough back to be
at full speed.
Installation preserves speed unless `--homing-speed` explicitly changes it.

## Thresholds and saved models

The threshold is how hard a hit must be before the plugin treats it as the end of the rail. Calibration finds it and saves it for you. You can also set it by hand.

Threshold units are **g**. For each axis, restart-time precedence is:

1. Explicit `x_threshold` or `y_threshold`.
2. Explicit legacy shared `threshold`.
3. The selected saved model's threshold.
4. Sensor-aware defaults: normally 8 g for the known 16 g generic drivers,
   4 g for the known 8 g MPU9250 driver, and the native Beacon default.

For example, manual overrides belong in the existing plugin section:

```ini
x_threshold: 0.5
y_threshold: 0.5
```

Manual values must be finite and positive. They have no fixed 0.5/3 g minimum
or 15 g maximum. When the sensor range is known, a threshold must be at most
80% of that full-scale range; the active stream is checked again before arming.
The raw trigger representation must also remain finite and positive. Recognized
sensor rails/Beacon clipping estimates are accepted as bounded observations
with unknown excess amplitude; they do not relax threshold headroom or other
data-fault checks. Do not paste an 8 g threshold for
an 8 g MPU9250 sensor.

The homing acceleration alone reads `accel / 9806.65` g on the motion axis,
0.51 g at the default `homing_accel: 5000`, plus ringing. A manual
`x_threshold`, `y_threshold` or shared `threshold` below twice that value,
rounded to 0.1 g, can trigger at the start of the move and leave the origin
at the start position. `accel` is the lower of the live `max_accel` and
`homing_accel` (when not 0). Such a value gives a startup warning and the same
advice after `SET_ACCEL_HOMING`. It is advice only; the value is used as set.
At the defaults the limit is 1.0 g, so the default calibration start of 1.0 g
and thresholds written by calibration do not warn.

Successful calibration replaces the selected axis's old manual value by saving
`x_threshold` or `y_threshold` alongside its qualified model. You do not need to
comment out those overrides before calibrating. Existing selected-axis entries
are commented when `SAVE_CONFIG` writes the new setting, including entries in
included configuration files. The shared `threshold` is retained for the other
axis; the new per-axis value takes precedence for the calibrated axis.
In the main `printer.cfg`, keep section headers and threshold option names
unindented so the native SAVE_CONFIG serializer can comment replaced entries.
An unsupported main-file layout is reported before included files are modified.

A later explicit manual threshold changes the numeric threshold. When a valid mapped-axis model exists,
its configured or learned orientation and mapped detector remain active with that manual
value. Without a mapped model, manual thresholds retain the legacy configured
channel behavior. RAW detection subtracts its fresh signed reference before
the absolute value; homing direction controls commanded travel, not polarity.
A manual value above the weakest impact its calibration measured
(`weakest_impact_peak_g`) can miss the contact and
[lose steps before it triggers](troubleshooting.md#steps-lost-before-the-trigger).
Klipper then shows a warning at start, as long as the saved model still matches the sensor, geometry and filter and the axis does not home
faster than it was calibrated. It is advice only; the value is used as set.
The detector and mapping in use are part of the model/status context.
Older XYZ-magnitude profiles require fresh per-axis calibration before ordinary
homing, including when a manual threshold is present. Their qualification is
not transferable to the mapped metric. A saved selected-axis profile with legacy/unknown sign-gated
qualification is refused before homing unless it records the current polarity
policy (including the recognized native policy). Recalibrate that axis or
choose an explicit manual threshold; the plugin does not rewrite old models.

`model: default` selects `[accel_homing_model default]` in the generated
SAVE_CONFIG block. Leave the generated **DO NOT EDIT** block alone. Models keep
each axis independently, ten-success qualification and sensor/geometry metadata.
New calibration stores `impact_metric: mapped_axis` and a versioned
`axis_mapping` with machine axis, source channel, sign and selection method.
An explicit `accel_axes_map` in the selected Beacon section, or `axes_map` in
the selected other sensor section, uses method `configured_axes_map_v1` and
records that declaration. Included settings and explicit `x,y,z` are recognized;
omitted identity defaults are not. Without an explicit declaration, automatic
mapping uses `bidirectional_velocity_v1` with measured confidence and diagnostics.
Its coordinate frame is the configured sensor stream, after the driver's map.
The plugin does not edit or apply that setting twice. X/Y homing
uses only its own selected physical component. Gentle homing records that
component once mapping is known. A changed sensor/orientation/axes map
requires recalibration.
Changed context can prevent a model from being accepted; recalibrate after
reviewing the reported mismatch rather than editing generated metadata.

Successful normal calibration defaults to `SAVE_CONFIG=1`: it writes the
selected axis model and runtime threshold, then restarts Klipper.
`SAVE_CONFIG=0` stages both in memory, without changing configuration files.
Its threshold is the qualified candidate plus a 0.5 g final margin, raised to
1.5 times the largest reading before contact when that is higher, and reduced
if needed so the saved value stays at or below 80% of the weakest measured impact
and never below the candidate; the
ten qualification homes test the candidate before that addition. Both values
must satisfy known-range headroom. Saving or reloading never adds the margin again.
The generated threshold is tied to its qualified model and keeps the model's
sensor, geometry and speed checks. A later user-written override remains a
manual override, even when its numeric value matches the calibration.
The former active thresholds are restored when that workflow ends; saving and
reloading are still required to activate the staged values. An ordinary restart
discards unsaved staged values. See [calibration](calibration.md).

## Common plugin options

These are the everyday settings with their defaults. You only need to list one in your config to change it.

Defaults and bounds below describe the runtime. All numeric values must be
finite. Sensor timing options do not make host-delivered stopping real time.

| Option | Default | Meaning and accepted range |
| --- | --- | --- |
| `accel_chip` | `auto` | Full configured sensor object; exactly one recognized object for auto. |
| `model` | `default` | Saved model name; letters, numbers, underscore and hyphen only. |
| `x_threshold`, `y_threshold` | Model/sensor default | Manual independent thresholds in g; finite positive with known-range headroom. |
| `threshold` | Native default 8 g | Historical shared manual fallback; omit when using saved models. |
| `x_impact_sign`, `y_impact_sign` | `0` | Accepted compatibility values: `-1`, `0`, `1`. RAW impact detection remains independent of acceleration polarity. |
| `homing_accel` | `5000` | Homing/release/early-return acceleration cap in mm/s²; nonnegative; `0` leaves the live limit unchanged. Never raises a lower live acceleration. |
| `back_off_dist` | `5` | Shared fallback for the final successful XY release and cross-axis release in mm; at least 0, no maximum, zero disables. Not a second touch. |
| `x_back_off_dist`, `y_back_off_dist` | `back_off_dist` | Per-axis override of the release distance in mm; at least 0, no maximum, zero disables that axis. There is no Z back-off option. |
| `confirm_dist` | `10` | Every ordinary G28 home is confirmed by a second touch: the axis backs off this distance in mm and touches again, and the home counts once that touch stops at the same place within 1.5 mm. A trigger away from the stop is re-homed. Lengthened when the acceleration ramp needs more room. 0 leaves a single, unconfirmed touch. Not used by calibration workflows. See [confirmation touch](#confirmation-touch). |
| `x_confirm_dist`, `y_confirm_dist` | `confirm_dist` | Per-axis override. |
| `min_home_dist` | `0` | With `confirm_dist`, on a rail without Klipper's own second touch: only lengthens the confirmation back-off to this distance in mm. With `confirm_dist: 0`, or on a rail with `homing_retract_dist` above zero: minimum G28 travel before a home is trusted; a shorter home backs off this distance and homes again (up to 2 times, at homing_speed), and a longer one is accepted as it is. With `homing_retract_dist` set, the first approach is judged, not the second touch. 0 disables. Not used by calibration workflows. |
| `x_min_home_dist`, `y_min_home_dist` | `min_home_dist` | Per-axis override. |
| `cruise_threshold` | Saved model, else off | Lower trigger threshold in g that replaces the axis threshold once the homing move cruises: after the acceleration ramp plus 0.25 s. Replaces the value calibration saved; 0 disables. See [cruise threshold](#cruise-threshold-dev). |
| `x_cruise_threshold`, `y_cruise_threshold` | `cruise_threshold` | Per-axis override; also replaces the saved value, 0 included. |
| `enable_settle_time` | `0.25` | Seconds after enabling disabled homing motors; 0–2. Another axis backing off its stop, and the `baseline_time` after that move, count towards it. |
| `baseline_time` | `0.1` | Fresh reference duration in seconds; 0.05–1, with at least 50 contiguous samples. |
| `baseline_batches` | `25` | Retained baseline batch capacity; integer 10–200. |
| `baseline_noise_floor` | `0.7` | Generic legacy quiet-reference floor in g; 0–0.7. Does not apply to the simple mapped-axis detector or change native Beacon's separate policy. |
| `stream_timeout` | `0.05` | Independent stream receipt watchdog in seconds (0.01–0.5). Generic data renews it through validated relevant rows. Native Beacon retains its timing policy. |
| `travel_margin` | `1.1` | Full-move travel/time margin multiplier; 1–2. |
| `watchdog_margin` | `0.15` | Additional full-move watchdog allowance in seconds; 0–2. |
| `charts_directory` | `accel_homing_charts/` beside main config | PNG output directory; use a writable path with hard-link support. |

The Kalico stepper-section `min_home_dist` stays disabled; this plugin option provides the behaviour on both Klipper and Kalico.

## Confirmation touch

The detector stops the move on the first reading over the threshold. The stop
does that. So, now and then, does vibration: while the move starts, or during
travel. One trigger is therefore not proof of the stop, and a home taken from
a false one leaves the origin wrong by the distance that was still to go.

With `confirm_dist` (default 10 mm) every ordinary G28 home touches twice:

1. The axis homes as before. The trigger is only a candidate.
2. It backs off `confirm_dist` from that trigger and homes again.
3. If this touch stops after the same distance, within 1.5 mm, the stop is
   confirmed. The origin is this last touch.

After a false trigger the second approach does not stop after `confirm_dist`.
It runs on to the real stop, which becomes the candidate and is confirmed the
same way: three touches. A touch that stops short of its candidate is repeated
from the same start. If two touches from one start stop at the same place,
both well after the start of the move, that place is the stop: this is a home
that began with the carriage resting on the stop, where the first trigger
comes late. After five re-homes without agreement G28 fails
with [`stop not confirmed`](troubleshooting.md#stop-not-confirmed).

Each axis is confirmed before the next one homes, so Y and Z never start from
an unconfirmed X. The console stays quiet when both touches agree. When a
trigger was away from the stop it prints one line with the travel of every
touch; see [a home triggers before the stop](troubleshooting.md#a-home-triggers-before-the-stop).

```ini
[accel_homing]
confirm_dist: 10      # default; 0 keeps a single, unconfirmed touch
# x_confirm_dist: 15  # per axis
```

Details:

- Cost: one more impact per axis and roughly a second per axis on every G28.
- The back-off is lengthened when 10 mm is not enough to reach `homing_speed`
  and leave the start of the move behind: ramp distance + 50 ms of travel +
  2 mm. `min_home_dist`, when larger, is used instead. `ACCEL_HOMING_STATUS`
  shows the distance in use.
- A trigger while the move still accelerates, or within 40 ms after, confirms
  nothing: false triggers of the start of a move repeat at the same travel.
  The plugin reads this from the step history of the move.
- When a confirmation touch finds the stop again while the move still
  accelerated, the estimate of the ramp was too short (input shaping stretches
  it). The back-off of that axis then grows by 30 ms of travel, at least 2 mm,
  and stays longer until Klipper restarts; at most five times, and never past
  the end of the rail. The log has one line; that home takes one more touch,
  two when it began on the stop.
- After a first touch that travelled less than the confirmation distance, the
  back-off goes that much further, as far as the rail has room: to the
  confirmation distance behind where the home began. A home that began on the
  stop triggers late by up to that travel, and its next touch is then past the
  start of the move either way.
- Steps lost while a touch pushes into the stop make the next approach longer.
  The window allows for that push (`post_trigger_mm`, at most 1.5 mm more).
  Steps lost before the trigger, after a contact too weak to reach the
  threshold, are not part of `post_trigger_mm` and can be more; see
  [steps lost before the trigger](troubleshooting.md#steps-lost-before-the-trigger).
- Re-homes use the normal threshold, never the
  [cruise threshold](#cruise-threshold-dev). A cruise threshold that fired
  mid-travel is switched off for that axis until Klipper restarts.
- A confirmation touch seeks no further than the rail still allows after the
  touches before it, so a missed stop is pushed for less time than a whole
  rail takes. It then fails as any missed stop: `no impact within the expected
  travel`.
- A rail with `homing_retract_dist` above zero keeps Klipper's own second
  touch and gets no confirmation touch when that second touch ran. It starts
  only the retract distance away, usually inside the start of the move, so it
  is the weaker check. Kalico with `use_sensorless_homing` only retracts;
  those homes are confirmed.
- Calibration and the other workflows are not confirmed. They judge each home
  against the known distance from the centre.

Limits:

- The back-off is blind. After a false trigger right at the start of a move
  that began next to the far end of the rail, it pushes into that end before
  the home recovers: up to the back-off in use, which `ACCEL_HOMING_STATUS`
  shows.
- Something that triggers at one fixed position (a cable that snags, a damaged
  rail) triggers there twice and is confirmed like a stop.
- A trigger within the window of the stop is taken as the stop. The origin
  can then be off by up to 1.5 mm plus the steps lost by the touch before it.
- Two false triggers can agree. A trigger while a move starts, followed by a
  trigger at steady speed within the window of it (3 to 4.5 mm of travel), is
  confirmed away from the stop. So are two triggers at steady speed at the
  same place. After a first touch shorter than the confirmation distance, two
  such triggers no more than that travel plus 1.5 mm before it read as a home
  that began on its stop, and the console stays quiet. Each needs a reading
  over the normal threshold during steady
  travel. A longer back-off does not prevent this: in the home that lengthens
  it, the touches that follow start further back, reach steady speed and can
  agree in the same way.
- A Kalico stepper-section `min_home_dist` adds Kalico's own re-home to a
  short touch. A false trigger on the confirmation touch then ends G28 with an
  error instead of being repeated. Leave that option disabled.

`confirm_dist: 0` restores a single touch. A false trigger is then accepted
as the origin wherever it happens; `min_home_dist` only catches the ones near
the start of the move.

## Cruise threshold (dev)

The start of a homing move shakes the sensor more than steady travel, so the
axis threshold has to stay above that start-up transient. A contact then builds
for several milliseconds before it reaches the threshold, and the motor keeps
pushing into the stop during that time.

`x_cruise_threshold` / `y_cruise_threshold` set a second, lower threshold that
applies only once the move is cruising: `homing_speed / acceleration` after the
start of the move, plus 0.25 s. Before that, and on short homes that end
earlier, the normal threshold applies. The stop is detected sooner; the first
contact is not softer, only the push after it is shorter.

Calibration finds the value: after the ten checks it derives a candidate from
the vibration of steady travel, tests it with five more homes and saves it with
the model only if they pass (see [calibration](calibration.md#cruise-threshold)).
Every first-pass home reports that vibration as `cruise_peak_g` (status line:
`cruise peak ... g`). `ACCEL_HOMING_STATUS` shows the active cruise threshold
and its source.

A saved value is used only with 1.5 times margin over the steady travel that
its calibration recorded. One saved by an earlier version without that margin
is ignored: Klipper shows a warning at start and `ACCEL_HOMING_STATUS` shows
`off (saved ... g is below the ... g now required for the ... g steady travel
of its calibration; calibrate X again)`. The axis homes with its normal
threshold until it is calibrated again.

A manual value replaces the saved one, and 0 turns it off:

```ini
[accel_homing]
x_cruise_threshold: 3.0
```

Choose a value above the vibration the axis shows while travelling and below
its normal threshold; the largest `cruise_peak_g` of several homes is the level
to stay above, and calibration keeps 1.5 times that level. A manual value is
not checked. A value at or above the axis threshold has no effect.

Without a manual value or a usable saved one it is off. It applies to the first pass
of ordinary G28 and to the TEST, ACCURACY and TROUBLESHOOT workflows. The
saved value applies only while its model's calibrated threshold is in force,
not with a manual or temporary threshold. Calibration homes (except its own
five checks), gentle homing and ACCEL_HOMING_EXPERIMENT ignore it. A home that
used it reports `cruise threshold ... g` in its status line and
`cruise_threshold_active` in its record. Too low a value triggers mid-travel.
The [confirmation touch](#confirmation-touch) then re-homes the axis and
switches the cruise threshold off until Klipper restarts, with a console line;
`ACCEL_HOMING_STATUS` shows `off until restart, it fired mid-travel`. With
`confirm_dist: 0` such a trigger leaves a wrong origin, and `min_home_dist`
does not catch a false trigger that happens after its distance. Check several
homes after setting a manual value.

## Stop delay (dev)

The plugin detects contact on the host, so the motor keeps pushing into the
stop until the sensor data has arrived, the host has reacted and the stepper
MCU has stopped. `post_trigger_mm` of every home shows that push; see
[lost steps](troubleshooting.md#the-axis-loses-position-or-skips-steps-after-homing).
The options in this section shorten or limit it. None of them changes where a
home is.

### Fast stop

For configured batch accelerometers. Beacon already works this way. Klipper's
accelerometer drivers hand their data to the plugin on a timer, 5 ms apart
during homing. With `fast_stop` the plugin also looks at each raw sensor block
the moment it arrives and sends the stop request from there. The normal
detector then processes the same samples a few milliseconds later, as before:
it still finds the trigger sample, sets the position and raises every data
fault.

| Option | Default | Meaning |
| --- | --- | --- |
| `fast_stop` | `True` | Send the stop request from raw sensor blocks. `False` keeps the timer path only. |

It checks itself. After each Klipper start, the first impact of an axis is
only compared: the raw decision is recorded, nothing is sent early, and that
home is as slow as before. If it picked the same sample as the normal
detector, later homes of that axis use it. `ACCEL_HOMING_STATUS` shows `fast
stop X on` or `checking`, and the status line of a home that used it has
`fast stop`.

It stays off, with the reason in `ACCEL_HOMING_STATUS`, for the notch filter,
gentle homing, TROUBLESHOOT, EXPERIMENT and Beta, for a driver without raw
blocks (old Klipper `api_dump`), and after any
[disagreement with the normal detector](troubleshooting.md#fast-stop-switched-off)
until Klipper restarts.

### Stall guard

Python pauses every thread of the Klipper host while it collects garbage. A
full collection takes tens of milliseconds on a small host, more on Kalico
and older Klipper, which collect the whole heap each time. If one starts just
before the carriage reaches the stop, the motor pushes for as long as it
lasts, or the home fails with `no fresh accelerometer data`. A busy main
thread can also keep the thread that reads the sensor waiting for up to 5 ms.

With `stall_guard` the plugin runs a collection that is due before the
resting reading, while nothing moves, and holds further collection until the
homing move is disarmed. It also lets Python switch threads every 0.5 ms
during that time. Both are put back afterwards, also when the home fails.

| Option | Default | Meaning |
| --- | --- | --- |
| `stall_guard` | `True` | Hold garbage collection and shorten the thread switch interval from the resting reading until the move is disarmed. `False` leaves both alone. |

`ACCEL_HOMING_STATUS` shows `stall guard on` or `off`. ACCEL_HOMING_EXPERIMENT
keeps its own `GC_GUARD` choice for its homes.

### Push limit

Off by default. Klipper stops a homing move on the stepper MCU when the host
has not answered for 250 ms, or 25 ms with steppers on more than one MCU. That
check knows nothing about the accelerometer. If its data stops or falls
behind, the motor pushes until the plugin's own check notices, and that check
runs on the same host as everything else.

With `max_push` the stepper MCU stops the move by itself unless quiet
accelerometer data keeps arriving. Every batch the detector found quiet moves
the stop time to that batch's time plus `max_push` divided by the homing
speed. When the sensor, the link, the host or the detector falls behind by
more than that, the move stops there, the home fails and no position is set.

| Option | Default | Meaning |
| --- | --- | --- |
| `max_push` | `0` (off) | Travel in mm the steppers may be driven without fresh accelerometer data. `0.2` to `20`. |
| `x_max_push`, `y_max_push` | `max_push` | The same for one axis. |

During the resting reading before each move the plugin measures how long data
takes to arrive. If the limit leaves too little room for that, it
[refuses the home before any motion](troubleshooting.md#push-limit-stopped-or-refused-the-home)
and names the smallest value that fits. Start with `2` at 100 mm/s. The status
line of each home shows `push limit headroom`: the least time the limit had
left when it was renewed. Lower the value while a few milliseconds remain.

- Data arrives sooner with the [fast stop](#fast-stop), so a smaller value
  fits. On the first home of an axis after a restart the fast stop is only
  being checked. The plugin then widens the limit for that home to what the
  timer path needs, and says so.
- The first stop time of a move is 20 ms later than the rule above, to let
  the first batches after the start arrive.
- It limits the time without fresh data. It does not find a contact the
  detector misses: a threshold that is too high still pushes for the whole
  travel of the move.
- It needs the trsync dispatch helper of Klipper and Kalico. A version
  without it is reported at start; remove the option there.

`ACCEL_HOMING_STATUS` shows `push limit X ..., Y ...`. Only simulated so far:
try it supervised, like any change to homing.

### MCU trigger

Off by default, experimental, ADXL345 only. With firmware you patch and flash
yourself, the accelerometer's own MCU stops the homing move, without the host
in between. The normal detector still sets the position. See
[MCU trigger](../advanced/mcu-trigger.md) before setting it.

| Option | Default | Meaning |
| --- | --- | --- |
| `mcu_trigger` | `False` | Let patched ADXL345 firmware stop the move itself. Klipper does not start with it on unpatched firmware. |

### Interrupt pin

Off by default, experimental, ADXL345 only, and only for boards that connect
the chip's interrupt output to their MCU. The chip then stops the homing move
through that pin, on stock firmware, without the host in between. The normal
detector still sets the position. See
[Interrupt pin](../advanced/interrupt-pin.md) for the boards and their pins
before setting it. On the boards listed there the installer sets both options
itself.

| Option | Default | Meaning |
| --- | --- | --- |
| `interrupt_pin` | unset (off) | MCU pin that INT1 or INT2 of the ADXL345 is connected to, on the MCU that reads the chip. For example `cartographer:PA1`. Not together with `mcu_trigger`. |
| `interrupt_output` | `int1` | Which output of the chip that pin is connected to: `int1` or `int2`. |

## Trigger position between samples (dev)

The detector stops the move at the first sample over the threshold. The
reading crossed the threshold somewhere in the sample period before that
sample: up to 0.3 ms at 3200 Hz and 0.6 ms at 1600 Hz, which is 0.03 and
0.06 mm at 100 mm/s, and different on every home.

With `trigger_interpolation` the position of the home is taken where a
straight line from the sample before to that sample crosses the threshold.
Nothing else changes: the stop request, the recorded onset sample,
`onset_time_s` and captures keep the sample itself. `travel_mm` follows the
position.

| Option | Default | Meaning |
| --- | --- | --- |
| `trigger_interpolation` | `True` | Take the home position at the threshold crossing between two samples. `False` takes it at the first sample over the threshold. |

- The position moves by at most one sample period of travel, towards the
  start of the move. `trigger_lead_ms` of each home shows by how much.
- It stays at the sample when no usable sample comes before it: the first
  sample after the start of the move, missing samples, or a threshold that
  changed between the two (cruise threshold).
- ACCEL_HOMING_EXPERIMENT profiles keep their own decision time.

Only simulated so far, like the options under [Stop delay](#stop-delay-dev).

## Experimental notch filter (dev)

This optional filter removes one vibration frequency from the sensor signal. It is part of the test version. It is optional.

| Option | Default | Meaning and accepted range |
| --- | --- | --- |
| `notch_frequency` | `0` | Shared notch frequency in Hz. Finite, nonnegative; zero disables. Enabled frequency must be below half the sensor sample rate. |
| `notch_q` | `10` | Shared notch quality factor; finite, 0.5–1000. Higher Q rejects a narrower band. |
| `x_notch_frequency`, `y_notch_frequency` | `notch_frequency` | Per-homing-axis frequency override. Zero explicitly disables filtering for that machine axis. |
| `x_notch_q`, `y_notch_q` | `notch_q` | Per-homing-axis quality-factor override, with the same accepted range. |

Choose frequency from moving captures, or use
`ACCEL_HOMING_CALIBRATE AXIS=Y CENTERED=1 NOTCH=AUTO` for automatic selection.
AUTO defaults to report-only and stages nothing; explicit `SAVE_CONFIG=1`
measures, qualifies and saves the chosen per-axis profile and model together.
For a mapped-axis calibration, the stop decision uses the filtered component
for that machine axis. Filter settings belong to the
calibration: changing them requires requalification of affected saved models.
See [configuration, calibration and comparison](../advanced/notch.md).

## Compatibility and release settings

This section covers old compatibility options and how far the toolhead backs away after homing.

The compatibility sign options do not select detector polarity. An
`IMPACT_SIGN`-only SET changes the retained setting but does not register an
explicit manual threshold or requalify an old selected-axis model. Supply an
explicit `THRESHOLD` or complete fresh calibration when that model's
qualification is refused.

The back-off distances are not clamped: a target outside the rail limits fails
G28 like Kalico's own retract ("Move out of range"). They respect the existing
firmware release and do not repeat an already sufficient release. It applies to ordinary
successful homes and the final qualified axis of a workflow. Suspect,
failed or cancelled trials do not receive a speculative final release.
No plugin final release requests a Z move.
The status field `back_off_dist` (`get_status()`, as read by macros through
the plugin's printer object) is a per-axis dict such as
`{"x": 5.0, "y": 50.0}`; `ACCEL_HOMING_STATUS` prints both values.

## Calibration options

These settings change how calibration searches for a threshold. Calibration uses these defaults unless you change them.

| Option | Default | Meaning and accepted range |
| --- | --- | --- |
| `calibration_start_threshold` | `1.0` | Noise-selection grid origin in g; at least 0.5. |
| `calibration_step` | `0.25` | Candidate increment in g; 0.1–3. |
| `calibration_max_attempts` | Ignored | Deprecated compatibility option; accepted without numeric validation, with a warning. |
| `calibration_confirm_timeout` | `300` | Pending calibration confirmation timeout in seconds; 30–1800. |
| `calibration_travel_tolerance` | `0.20` | Midpoint-to-endstop plausibility fraction; 0.05–0.40. |
| `workflow_reposition_speed` | `50` | Return-to-center speed in mm/s; 1–150. |
| `calibration_settle_time` | `0.25` | Extra seconds after completed CALIBRATE/ACCURACY midpoint returns and early reversals; 0–2. |

There is no configurable calibration g ceiling or fixed 15 g maximum.
`calibration_max_threshold` is deprecated: it is accepted but ignored with a
warning. Ordinary and Beta calibration have no total homing-attempt limit;
`calibration_max_attempts` is also deprecated and ignored. The sensor-range
headroom and finite representation checks still apply. Calibration/model
thresholds have a 0.5 g minimum.

## Generic sensor options

These settings tune how the plugin reads standard accelerometers.

These apply to configured batch accelerometers rather than the native Beacon
raw adapter. Known standard driver ranges are listed in
[compatibility](compatibility.md#sensors).

| Option | Default | Meaning and accepted range |
| --- | --- | --- |
| `stream_interval` | `0.005` | Requested reporting interval in seconds; 0.001–0.020 and strictly less than `max_sample_age`. Restored afterward. |
| `max_sample_age` | `0.070` | Nominal reporting and selected-axis startup-deadline assumption in seconds (0.005–0.070). Existing lower values remain planning inputs. |
| `min_sample_rate` | `1000` | Minimum delivered/configured rate in Hz; 800–10000. |
| `sensor_range` | Known driver range | Actual full-scale g range; positive, at most 1000; required for an unknown compatible object. |
| `fast_stop` | `True` | Send the stop request from raw sensor blocks; see [fast stop](#fast-stop). |
| `max_report_travel` | Disabled when absent | Optional nominal reporting-distance policy, 0.1–2.0 mm. |
| `max_startup_travel` | Disabled when absent | Optional nominal startup-request-distance policy, 0.1–5.0 mm. |

Generic samples from the current stream/reference/measurement window remain
eligible when they arrive 80 ms or more after their sensor timestamp. A fixed
stream-start cutoff excludes prior-generation warmup; measurement cutoffs
still exclude earlier reference/window data, and pre-arm impacts cannot hit.
The 5 ms future guard, continuity, rate, error/overflow, frozen-data checks and
full-move deadlines remain. Receipt silence is independent: only validated
relevant rows renew `stream_timeout`. Existing initial acquisition allowances
apply before a window receives its first eligible samples.

Generic status reports `sample_age_limit_enforced: false` and null actual
`max_sample_age_s` / reference `max_sample_age_ms` limits. The retained nominal
value is labelled `configured_max_sample_age_s` (or `_ms` in reference status).
Receipt timing has its own `last_receipt_time_s` / `receipt_timeout_ms` fields.
The selected-axis startup deadline still includes the nominal age assumption
when optional travel budgets are absent. `stream_timeout` remains independent
of that assumption.
Native Beacon's timestamp-age protection is unchanged.

Leave optional limits absent to disable them; do not write `None`. No default
50 mm/s cap or startup-distance cap is added. Explicit limits can reject a
configured plan, including after a macro lowers live acceleration. They do
not automatically edit speed, acceleration or receipt timeouts. They describe nominal
command travel before a host request, not physical stopping distance. See
[the formulas and limitations](../advanced/technical-reference.md#timing-and-optional-travel-policies).

## Historical Beacon names

Older Beacon-based configurations used different names. They still work.

`[beacon_accel_homing]`, `beacon: beacon`, `beacon_accel:x/y`,
`BEACON_ACCEL_HOMING_STATUS` and `SET_BEACON_ACCEL_HOMING` remain supported.
Load only one of `[accel_homing]` and `[beacon_accel_homing]`.
The [legacy example](../../examples/beacon_accel_homing.cfg) is for an existing
configuration, not an additional section to paste beside a new installation.

## Gentle homing (dev)

This is a slower, softer way of homing in the test version.

The workflow and console commands are in [Gentle homing (dev)](commands.md#gentle-homing-dev).

The installer enables `gentle_homing: True`, caps the existing plugin axes at
40 mm/s and their homing acceleration at 1000 mm/s², and preserves lower
positive settings. Driver currents retain their configured values. Review the
printed installation plan if a rail uses a second pass or a separate acceleration
override. Each axis needs a new calibration at its effective speed and acceleration
before ordinary homing.

New calibration uses the selected sensor's explicit `accel_axes_map` (Beacon)
or `axes_map` (other accelerometers). With that setting, X homing uses the
configured stream's X component and Y uses Y, without automatic mapping strokes.
An explicitly written `x,y,z` counts; an omitted option with an internal identity
default does not. Without the setting, calibration learns the channel and sign
from gentle central strokes. Sensor configuration is preserved and its map is
applied only once. Ambiguous automatic mappings abort before threshold qualification. Older
XYZ-magnitude models require per-axis recalibration; their thresholds are not
silently reused as mapped-axis thresholds.

Next: [Printer console commands](commands.md)
