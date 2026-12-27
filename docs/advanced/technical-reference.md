# Technical reference

[← Documentation](../README.md)

Start with [configuration](../guide/configuration.md) and [console commands](../guide/commands.md)
for operation. This page explains detector, preparation and transport policies.
The [calibration sequence](../guide/calibration.md) and
[accuracy recovery](accuracy.md) are documented separately.

## Detector paths

The core registers host-triggered X/Y endstop aliases and uses the stepper
MCU's trigger dispatch to stop a homing move. Acceleration reaches Python on
the host before it requests that stop. This is not an MCU-local contact switch
or a hard real-time endstop.

| Context | Metric and preparation |
| --- | --- |
| New simple calibration | Explicit sensor map, or gentle bidirectional central mapping if absent; fresh XYZ resting offset; absolute selected physical-axis component at each sample; no quiet-range gate or integrated homing-motion proof. |
| New saved model with `impact_metric: mapped_axis` | Same mapped detector during ordinary homing, TEST, CHARTS, ACCURACY and TROUBLESHOOT after reload; persisted mapping is tied to sensor context. |
| Older saved `xyz_magnitude` qualification | Requires fresh per-axis calibration; cannot be silently reused as mapped-axis qualification. |
| Manual threshold with a valid mapped model | Manual scalar threshold with the selected physical-axis orientation and mapped reference policy. |
| Unmapped manual thresholds / accepted legacy selected-axis models | Absolute configured-channel deviation about a fresh quiet reference, with legacy motion/pressed policies. |
| Beta calibration | Isolated moving-noise experiment and proposal; does not replace or save the ordinary model. |

The mapped detector evaluates
`abs(sign * (a[source_axis] - baseline[source_axis]))` in g about a fixed fresh
reference. The selected source channel is in the already configured sensor
stream, after driver `axes_map`; raw XYZ capture rows are not reordered.
The first sample reaching the threshold requests stopping; a later peak does
not delay that request. Other channels do not contribute to this metric.
Motion, vibration, binding and intended stop contact can all produce
the same threshold crossing. The full-move deadline and data-fault checks remain.
Beta, historical captures and explicit XYZ experiments retain vector support.

The selected-axis RAW detector similarly compares `abs(a-b)` with its
threshold; homing direction does not select an acceleration polarity.
Reference subtraction always precedes the absolute value. Source protocol
values, reference offsets and the signed evidence used for motion proof and
recovery retain their signs. PNG component curves apply the same absolute
display convention; travel and relative times keep their existing meaning.

Known finite sensor rails remain valid bounded observations. Native Beacon's
clipping sentinel has no measured sign or amplitude; it is decoded to a
bounded endpoint estimate using prior sensor sign. Diagnostics distinguish
these markers from finite rail values, disclose unknown excess amplitude and
retain separate capture and resting-reference scopes. Other invalid or
non-finite data still faults. These observations do not relax threshold
headroom or establish a physical impact peak.

Changing a threshold through temporary SET does not save a new detector/model.
Persistent manual overrides take precedence over saved model values on reload.
Successful calibration replaces its selected-axis override through SAVE_CONFIG;
the generated paired threshold retains the qualified model's context checks.
See [threshold precedence](../guide/configuration.md#thresholds-and-saved-models).

## Fresh reference and legacy quiet policies

Every pass completes queued setup/release/backoff, enables the required motors
(CoreXY needs both drives), waits `enable_settle_time` after newly enabling them,
and acquires a fresh contiguous reference. The default `baseline_time` is
0.1 s with at least 50 samples. Earlier buffered impacts cannot supply that
fresh reference. Preparation can time out if no usable window arrives.

When the session also moves another axis off its stop, that move and the
`baseline_time` after it run inside `enable_settle_time` instead of after it.
The reference is still taken at least `enable_settle_time` after the motors
switch on and at least `baseline_time` after that move ends. Only a printer
whose second axis has its own motor (cartesian) enables a motor and backs
another axis off in one session.

Simple mapped-axis references estimate only a fresh resting offset; the quiet gates
below do not apply to them. They still need valid, fresh, contiguous data.

For the **generic legacy detector**, each sensor axis's stationary peak-to-peak
limit is:

```text
max(0.20 * active_threshold_g, baseline_noise_floor)
```

The default floor is 0.7 g, configurable from 0 to 0.7. Zero restores the old
20% rule. This does not increase the impact threshold. Native Beacon has its
own bounded policy:

```text
max(0.20 * active_threshold_g, min(0.5, active_threshold_g))
```

For references admitted above the older 20% gate, legacy motion proof discounts
the observed per-axis noise bounds. Generic proof uses the maximum absolute
deviation from the accepted mean. Signed integration supplies motion-proof
evidence and does not select impact polarity: RAW impacts always use absolute
deviation from the reference. Expanded native references retain bounded
motion/pressed checks.
Ambiguous startup fails with `no_motion`; wider admission does not prove that
a low threshold or every acceleration is usable.

These observed bounds do not guarantee future noise. Preparation does not
measure physical motor current, prevent a hold-to-run transient, or prove that
a carriage moved. Data validity, delivery continuity and raw impacts remain separate.

## Timing and optional travel policies

Generic defaults request a 5 ms report interval. `max_sample_age` remains a
70 ms nominal planning assumption. Its existing numeric bounds and
`stream_interval < max_sample_age` configuration rule remain for compatibility.
It is not a past-timestamp acceptance limit or warmup trimming boundary.
Valid current-window samples can arrive 80 ms or more after measurement,
including during preparation, homing, stationary acquisition and Beta.
The adapter temporarily shortens driver batching and restores it afterward.

Generic liveness uses monotonic receipt of validated relevant rows and the
independent `stream_timeout`, default 50 ms. Pre-arm-only callbacks cannot
keep an armed move alive. Reference arming and stationary/Beta windows also
check receipt silence independently of sensor timestamp age.
Stationary acquisition must complete within the window duration plus 0.5 s.
This existing deadline also allows an initial delivery delay. The Beta
response tail retains its separate bounded wait. Stream/reference/window cutoffs, the
5 ms future guard and continuity/rate/error/overflow/frozen-data safeguards
remain. Native Beacon retains its separate timestamp-age policy.

Explicit reporting/startup distance policies still use the configured nominal
age. A higher value can tighten their speed limits. The selected-axis startup
deadline also includes this assumption when optional travel budgets are absent.
Regular delayed receipts can satisfy `stream_timeout` while the carriage
continues travelling or pushing until the host receives and acts on an older
contact sample. Nominal travel settings cannot cap that transport delay or
the resulting physical distance.

There is no default 50 mm/s cap, reporting-distance cap or startup-distance
cap. Configured finite positive homing speed is retained, subject to normal
live toolhead limits, numeric validity, sensor delivery and any explicit
policies. `homing_accel` caps live acceleration without raising a lower value.

Optional **generic** settings are independent:

| Policy | Accepted value | Test |
| --- | --- | --- |
| `max_report_travel` | 0.1–2.0 mm | Effective speed ≤ limit / `max_sample_age`. |
| `max_startup_travel` | 0.1–5.0 mm | Nominal travel before the host startup-stop request ≤ limit. |

Leave either absent to disable that policy. They never silently choose a speed
or change timing/acceleration. Installer flags of the same names opt in
explicitly and are rejected for native Beacon.

For legacy startup proof, let `v` be effective speed in mm/s, `a` effective
acceleration in mm/s², `age` the configured nominal age assumption and `interval` the
watchdog/report interval supplied by that path. The shared helper calculates:

```text
proof_window = max(0.004, min(0.050, 0.050 / v))
startup_timeout = v/a + 0.015 + age
                  + max(0.010, 2*interval, proof_window)
nominal_startup_request_travel = 0.5*v*(v/a)
                  + v*(0.018 + age
                       + max(0.010, 2*interval, proof_window))
```

The travel expression includes one 3 ms startup watchdog allowance.
It excludes host stalls, transport/MCU stopping delay and mechanical response.
A policy refusal describes a numerically planned command, not a measured
stopping distance. Runtime checks use current live limits, including changes
made by other macros. Simple mapped-axis detection omits the integrated startup
proof, while applicable generic plan/admission checks remain in place.

Receipt silence, future/invalid/nonmonotonic timestamps, rate/error/range faults and
the full-move deadline are not relaxed to admit a requested speed. Finite input
and finite derived raw trigger limits/deadlines are required.

## Fast stop

Klipper's bulk accelerometer drivers queue each `sensor_bulk_data` block in
the serial reader thread and decode the queue on a reactor timer, after a
blocking status query to the sensor MCU. The plugin shortens that timer to
`stream_interval` (5 ms), so a contact sample waits up to one interval, plus
that query, before the detector sees it.

With `fast_stop` the plugin registers its own handler in front of the
driver's queue for the duration of a homing stream. The handler passes every
block on unchanged, also when its own code fails. While a move is armed it
decodes the block with the driver's own converter (through a view object, so
the driver's error counter is not touched) and repeats the armed detector's
comparison: `(value / 9806.65 / 0.001 - baseline)^2 >= limit^2` for a mapped
axis, `abs(value / 9806.65 / 0.001 - baseline) > limit` for the legacy
selected axis. The limit is read from the armed move, so a cruise threshold
applies once the batch detector has switched to it. Sample times come from a
snapshot of the driver's clock translation taken at the previous batch;
samples in the first millisecond after arm are left to the batch detector.

A match sends `trsync_trigger` on the dedicated stop queue and nothing else.
The batch detector keeps processing the same samples: it records the onset,
returns the trigger time and raises every fault. `home_wait` waits for it, at
most 100 ms, before the move is disarmed. One stop command is sent per move.

Each axis starts in shadow mode after a restart: the raw decision is recorded
and nothing is sent. It goes live once a raw decision is within half a sample
period before, and at most 10 ms after, the batch onset of an impact. Any
other outcome switches that axis off until restart, with a console line: a raw
decision earlier or much later than the batch onset, an impact the raw path
missed, a raw decision without a batch impact, or a live stop the batch
detector did not reach in time (that home fails with `raw_stop_unconfirmed`).
A data fault after a live stop fails the home with that fault and changes
nothing else. The record of every home has `fast_stop` with the mode, whether
it decided and requested, and `after_onset_ms`.

It is not used with the notch filter, gentle homing, the XYZ magnitude
detector, TROUBLESHOOT, EXPERIMENT or Beta, which time or filter the batch
path, nor with the legacy `api_dump` adapter. Native Beacon already detects in
its serial reader thread. The delay that remains is the sensor MCU filling a
block (10 samples for an ADXL345, 8 for the other drivers), the link, and the
stop command.

## Stall guard

A garbage collection holds the interpreter lock for its whole duration, so
neither the reactor nor a serial reader thread runs: no detection, no
watchdog, no stop request. Klipper and Kalico disable automatic collection
and collect when the reactor is idle, which an armed homing move mostly is.
Kalico and older Klipper gate that with the reactor's `_check_gc`; current
Klipper collects from the reactor's idle notifier and freezes its start-up
heap, which makes its full collections much shorter.

`stall_guard` starts when `_prepare_reference` has seen the queued moves
finish. If at least 700 containers were allocated since the last collection
(the reactor's own rule), it runs the collection the reactor would run, at
the same generation. It then sets `_check_gc` to false, or replaces the idle
notifier with one that does nothing, disables Python's automatic collection
if it was on, and sets the thread switch interval to 0.5 ms unless it is
already shorter. `disarm`, the end of the homing session, motor-off, shutdown
and disconnect restore all of it; a notifier that something else set in the
meantime is left in place. A reactor with neither interface only gets the
automatic collection and switch interval part.

It does not cover an explicit `gc.collect()` by other code, a C extension
that holds the interpreter lock, or pauses outside Python (the operating
system, the link). ACCEL_HOMING_EXPERIMENT homes are left to that command's
`GC_GUARD`, which uses the same two reactor interfaces.

## Push limit

A homing move ends on the stepper MCU when its trsync triggers. Klipper arms
it with `trsync_start ... expire_reason=COMMS_TIMEOUT` and a stop time,
`trsync_set_timeout`, 250 ms after the start (25 ms with more than one MCU).
The host's C helper moves that time on from the MCU's `trsync_state` reports
for as long as the serial link answers.

With `max_push` the plugin owns that stop time for its homes:

- `home_start` puts a stand-in in place of the trsync's timeout command while
  `TriggerDispatch.start` runs. Klipper's own timeout is not sent; the first
  lease, start + `max_push` / speed + 20 ms, goes out instead on the same
  queue, requested for the start clock like `trsync_start`. If the start did
  not send exactly one timeout per trsync, the dispatch is stopped and the
  home fails before any motion.
- `trdispatch_mcu_setup` then tells the C helper that the timeout is at clock
  0, adds 0 ticks and needs 2^62 ticks to extend. Both forms of its comparison
  (unsigned before Klipper's fix of 2026-11, plain after) then never send.
- After each batch that left the move armed, `_inspect_data` sends
  `trsync_set_timeout` for the time of the batch's last sample plus the lease,
  on the dedicated stop queue of every stepper MCU, in that MCU's clock. With
  a live fast stop the raw block handler does the same from the serial
  thread, no further ahead of the batch detector than `stream_timeout`.

The firmware replaces a pending timeout with whatever arrives, and shuts down
with `Timer too close` if the new time is already past. Once the trsync has
triggered it ignores the command. A renewal is therefore sent only when it is
at least 1 ms later than the last one, and not at all once the host's clock
estimate says the last one has run out: a late renewal then finds a trsync
that has already stopped the move.

The room a lease needs is measured during the resting reading, per path:
the longest time from the last sample of one batch to the arrival of the
next, over at least three batches. That time times 1.25 plus 2 ms has to fit
`max_push` / speed, or `prepare` refuses the move. A home whose fast stop is
still in shadow mode is renewed by the batch path only; its lease is widened
to that path's need, at most `stream_timeout`, with a console line.

A lease that runs out makes the MCU report `REASON_COMMS_TIMEOUT`. `finish`
turns that into the push-limit error, and the record gets `result:
push_limit`. Every bounded home records `push_limit` with the configured and
applied limit, the lease in ms, the number of renewals, the smallest headroom
and the measured delivery. Each stepper MCU enforces its own copy of the
lease; the helper still passes a trigger of one on to the others.

The limit is about fresh data. A home that starts pressed against the stop,
or a threshold the contact does not reach, keeps receiving quiet data and is
left to the checks that already cover those cases.

## MCU trigger

The [firmware patch](../../firmware/adxl345-accel-homing.patch) adds to the
ADXL345 driver a range check on one chip axis and two commands:
`adxl345_home oid trsync_oid axis low high trigger_reason clock` arms it
(axis 0 to 2) or disarms it (any other axis), and `adxl345_query_home`
returns `adxl345_home_state` with `armed`, `fired`, the clock and the value
of the sample that fired. Each valid sample the driver reads from the chip's
buffer after `clock` is compared; one outside `low`..`high` calls
`trsync_do_trigger` once. Starting or stopping measurements disarms it. Its
state is kept apart from the driver's flag byte, which a timer also writes.

On the host, `mcu_trigger` creates the homing dispatch of each plugin endstop
on the accelerometer's MCU, so that its first trsync is there and the stepper
MCUs get theirs through `add_stepper`. `home_start` arms the range after the
dispatch has started: with `k` the driver's signed scale of that column in
detector units per chip count, the bounds are `(baseline - limit) / k` and
`(baseline + limit) / k`, the lower one rounded down and the upper one up,
for the configured limit. The clock is the arm time plus 2 ms, when the
chip's buffer only holds samples taken after arm.

`home_wait` reads the state once the dispatch has ended. If the MCU fired and
the batch detector has not finished, it waits for it for at most 100 ms, then
fails the move with `mcu_stop_unconfirmed`. At disarm the fire time is
compared with the onset sample: more than 0.5 ms before it turns the impact
into `mcu_stop_early`. Both switch the feature off until restart. The record
gets `mcu_trigger` with `armed`, `fired`, `value`, `after_onset_ms`, `first`
(`mcu` or `host`, by the host's own request time) and `agreed`.

The host's stop request still goes to every trsync of the dispatch, the one
on the accelerometer's MCU included, and the push limit leases all of them.

## Interrupt pin

`interrupt_pin` is the same stop without a firmware patch, for boards that
connect INT1 or INT2 of the ADXL345 to their MCU. `InterruptTrigger` in
`accel_homing_stop.py` replaces the two patch commands with the chip's
activity interrupt and Klipper's own endstop commands; the dispatch
placement, `home_wait`, the two failures and the record are shared with the
MCU trigger.

At config time the pin is reserved through `pins.lookup_pin` and becomes a
`config_endstop` object on the accelerometer's MCU. No Klipper endstop
object is created for it, so it has no trsync of its own.

Before the first homing reference after a start, with the toolhead at rest,
`check_wiring` proves that the pin is that output. It needs `POWER_CTL` to
show the chip measuring, and otherwise waits for the next move. It clears
`INT_ENABLE` and `INT_SOURCE` and reads the pin through `endstop_query_state`:
low. It sets `THRESH_ACT` 1 and all three axes in `ACT_INACT_CTL`, so that
gravity is activity, sends that to the configured output and reads the pin up
to three times: high. It clears both again: low. A pin that fails one of
these, or a check that cannot run, switches the feature off until restart;
when the other output raises the pin instead, the message names it. Until
the check has passed, `arm` leaves every move to the host.

`home_start` programs the chip after the dispatch has started, with the
toolhead at rest, through the driver's `set_reg` and `read_reg`. Each of
those waits for the chip's answer, so a move that starts less than 0.1 s
later is left to the host instead. The sequence:
`INT_ENABLE` 0, `THRESH_ACT`, `ACT_INACT_CTL` with the one chip axis the
detector reads and dc coupling, `INT_MAP`, a read of `INT_SOURCE` to clear an
earlier event, `INT_ENABLE` with the activity bit, and a second read of
`INT_SOURCE`. An activity bit in that read, or a write that fails, switches
the feature off until restart; the home continues through the host.

The chip compares the magnitude of its reading with `THRESH_ACT` in steps of
62.5 mg, which are 16 chip counts. With `k` the size of the driver's scale of
that column in detector units per chip count, the value is
`floor((limit + |baseline|) / (16 k)) + 1`, for the configured limit: a
reading of that many steps is more than `limit` away from the baseline. A
value above 255 is not armed.

`endstop_home` then makes the MCU look at the pin every 0.1 ms, with
Klipper's four samples 15 us apart, from 2 ms after arm or 50 ms after the
command is sent, whichever is later. It is sent on the plugin's stop queue
without a request clock, so that it never waits in front of a stop request.
The chip holds its output until `INT_SOURCE` is read, so no event is missed
between two looks.

`home_wait` reads `endstop_query_state`. A set pin means the chip fired, and
`next_clock` minus the 0.1 ms is when the MCU first saw it; a time before the
start of this move is the note of an earlier home and counts as not fired.
The driver stamps a sample about one and a half sample periods before the
chip makes it available, so the pin should be seen about 0.5 ms after the
onset sample. After the move the pin check and `INT_ENABLE` are cleared.

The record's `mcu_trigger` has `source: interrupt_pin` and
`threshold_steps`; `value` stays empty, since the chip does not report the
reading it fired on.

`installer.py` sets the two options for the boards in its `INTERRUPT_BOARDS`
table. A board is one whose `[adxl345]` section has exactly the chip select
and SPI pins, or the bus, of the maker's sample configuration, all on one
named MCU; a Cartographer in addition needs a `[cartographer]` or `[scanner]`
section on that MCU. `plan_interrupt_pin` adds nothing when the plugin
section already has `interrupt_pin`, `interrupt_output` or `mcu_trigger`, or
a commented-out `interrupt_pin`, when `rate` is not 3200, or when the target
pin appears anywhere else in the configuration or in a `[board_pins]` alias.
It never raises: what it cannot read leaves the options out.

## Trigger position between samples

`_onset` and `_inspect_vector` find the first sample whose reading is over
the limit. With `trigger_interpolation` they also keep `onset_fraction`: with
`before` the reading of the sample before it and `level` the reading of this
one, `(level - limit) / (level - before)` sample periods, when `before <=
limit < level`. The sample before is the previous one of the batch, or the
last one of the previous armed batch if this batch starts within 1.5 sample
periods of its end. Without one, or with `before` over the limit (the limit
dropped to the cruise threshold in between), the fraction is 0. The mapped
detector uses its own readings, after the notch filter when one is active.

`trigger_time`, which Klipper takes the stepper positions from, returns the
onset sample time minus that fraction of the batch's sample period, never
before the start of the move. `onset_time`, `onset_sample`, `onset_time_s`
and everything derived from them stay at the sample; `trigger_lead_ms` is
the difference. An experimental profile returns its decision time unchanged.

## Lost-step check

`_handle_move_end` compares the trigger travel of a first pass that reported
an impact with `believed_distance_to_stop_mm`, which exists when the axis was
homed as the session began. The period is the travel of the axis when one
motor of the kinematics is moved alone by 4 full steps (`microsteps` from the
config times its step distance, through `calc_position`): the motor's own
distance on a cartesian axis, half of it on CoreXY. A difference of at least
0.2 mm that lies within 0.2 periods of one, two or three periods is a match,
for a period of at least 0.3 mm. A shorter travel does not count during a
confirmation touch, where it is a trigger that came late or early.

The record gets `lost_steps` with `difference_mm`, `period_mm` and `periods`
(empty without a match). A match prints one console line and adds `N x 4 full
steps off its start position` to the status line. The home is not changed.

A re-home that verifies a G28 (a confirmation touch, or a `min_home_dist`
re-home) directly follows the touch before it. Its `lost_steps` also has
`previous_push_mm`, the `post_trigger_mm` of that touch, and `beyond_push`.
Both are missing on any other home, and when that touch was not an impact or
its push is unknown. A motor that is pushed against the stop slips once it is
2 full steps behind and springs back a whole cycle, so a push explains a loss
of up to itself plus 2 full steps of axis travel: half the sum of the 4-step
distances over all motors of the axis, 0.4 mm on cartesian and CoreXY with a
1.8° motor and a 20-tooth GT2 pulley. The travel also differs by how much
later after contact one touch triggered than the other, a few milliseconds
even with a good threshold. `beyond_push` is true when the difference

- is more than `previous_push_mm` + those 2 full steps + a margin of 4 ms at
  the homing speed, at least 0.1 mm,
- is at most 3 mm + `previous_push_mm` (counted up to 1.5 mm); further off,
  the touch before was elsewhere.

It does not ask for a multiple of the period, and is `null` when the period or
the speed is unknown. When true, the status line gets `... mm further than its
start position said, more than the push before explains`. One such touch does
not tell a push before either of the two triggers from a trigger away from the
stop, so the console line of a match names both. When a G28 has at least two
confirmation touches, all of them have `beyond_push` and
`steady_before_trigger` true and their differences agree within 0.5 mm, the
notice after extra touches and the `stop not confirmed` error say that steps
were probably lost before the trigger. None of it changes which homes are
accepted. See
[steps lost before the trigger](../guide/troubleshooting.md#steps-lost-before-the-trigger).

## Calibration qualification and saving

Current simple calibration uses the selected sensor's explicit map, or learns
a physical-axis channel/sign from gentle central bidirectional motion when
the option is absent, rejecting ambiguous measured results. It then uses
fresh three-window stationary noise on that mapped component to select
an initial candidate, then requires an impact beyond 20 mm inside the
midpoint-to-endstop travel band. It excludes discovery and requires ten fresh
validation homes at the candidate threshold with travel range at most 2 mm.
After qualification, the saved threshold is
`min(max(candidate + 0.5, 1.5 * w), max(candidate, 0.8 * p))`, where `p` is
the weakest impact peak and `w` the largest pre-contact reading (`noise_g` or
`cruise_peak_g`) of the discovery and ten validation homes. A missing `w`
drops its term; a missing `p` leaves the plain `candidate + 0.5`. The raise
for `w` also stops at the sensor headroom ceiling; the value without it,
`min(candidate + 0.5, max(candidate, 0.8 * p))`, must fit that ceiling or
calibration aborts. Metadata
distinguishes the tested candidate from the saved value, which those homes
did not test unless the margin was reduced to zero, and records the applied
margin, whether it was reduced or raised, the weakest peak, the worst
pre-contact reading, the effective homing speed and acceleration, and the
validation homes' travel beyond the midpoint-to-endstop distance.

Every first-pass home records `cruise_peak_g`, the largest detector reading
from cruise start (ramp plus 0.25 s) to 20 ms before the trigger batch, kept
per batch on the trigger path. Ordinary calibration (not gentle, AUTO or Beta)
takes the largest value `p` of the discovery and ten validation homes and
offers the smallest grid value at least `max(1.5 * p, p + 0.1)` (never below
1 g) as a cruise threshold if it is below 75% of the saved threshold and
below the tested threshold, at which the check homes arm it. Five
further midpoint homes at the tested threshold must each be plausible, use the
cruise threshold, record a `cruise_peak_g` that the candidate clears by the
same rule and keep the eleven-to-fifteen-home spread at most 2 mm; they
stay outside the qualification window, whose attempt and record checks account
for them explicitly. Only then is `cruise_threshold_g` saved in the metadata,
with the eleven peaks and the check-home peaks
(`verification_cruise_peak_g`) in `cruise_threshold_calibration`.
A failed check drops it, releases no home, leaves the axis unhomed (an early
home is reversed first) and still saves the qualified threshold. Ordinary
homing uses a saved value only while its model's generated threshold is in
force and only if the saved `worst_cruise_peak_g` and check-home peaks are
finite and the value satisfies that rule for the largest of them. Otherwise
the value is ignored (source `margin`), with one runtime warning at start; a
model saved with the earlier 1.2 factor is judged the same way. An explicit
cruise option, including 0, takes precedence and is not checked.

Premature impacts reverse recorded signed **start-to-halt** command travel,
not merely trigger travel; the workflow then settles, increases the candidate
and starts a new discovery. A running spread above 2 mm likewise rejects the
candidate. Ordinary and Beta calibration have no total monitored-home limit;
the deprecated `calibration_max_attempts` option is accepted without numeric
validation and ignored with a warning. Three narrow stops replace further
escalation: three consecutive premature triggers beyond 20 mm within 2 mm of
each other (after the third return), the third spread rejection in a run, and,
with an unknown sensor range (also Beta), a next candidate above 16 g.
Outside gentle mode, workflow homes command a seek bounded to the plausible
travel band plus the braking distance (gentle: midpoint + 2 mm), so a missed
contact pushes into the stop only for the remainder of that seek. Ordinary
G28 keeps the stock full-range seek. Qualification still requires discovery
plus ten checks. Cancellation, disconnects and sensor/motion faults still abort.
No encoder verifies those returns or the intended stop.

SAVE_CONFIG stores a named per-axis model and normal calibration defaults to
automatic save/restart. Explicit manual thresholds retain priority.
ACCURACY early-trigger recovery additionally stages the failing axis's explicit
override when necessary so its saved replacement is effective after reload;
native save/include conflicts are reported instead of editing includes by hand.

See [the full algorithm and exact boundaries](../guide/calibration.md) and
[accuracy recovery](accuracy.md).

## Output and diagnostics

STATUS retains active workflow phase/candidate/attempts, model and last result,
including bounded preparation and legacy motion-proof summaries when present.
Diagnostics may report current/best quiet candidate spans, per-axis peak-to-peak
g, sample/batch ages, rejection details and cleanup state. Those ages are
snapshots at the reported event, not continuously updated live measurements.

`home_wait` returns the onset sample time, so Klipper takes the trigger
position at that sample and the halt position where the steppers stopped.
Every homing-move record therefore carries `post_trigger_mm`, the absolute
difference of `halt_travel_mm_signed` and `trigger_travel_mm_signed`: travel
commanded into the stop after contact, roughly speed times sensor delivery,
host, stop-request and MCU stop delay. It is `null` without both step
positions. `stop_request_after_onset_ms` is the main-MCU print-time estimate
taken right after the stop request was sent, minus the onset sample time; both
are print times. It is `null` for stops other than an impact, without a clock
estimate, and for ACCEL_HOMING_EXPERIMENT decisions, whose recorded time is a
host decision time rather than a sample time. After an impact with more than
1 mm of post-trigger travel, one console notice per homing move explains the
push. Neither field nor the notice changes detection, motion or the homed
position. See [lost steps after homing](../guide/troubleshooting.md#the-axis-loses-position-or-skips-steps-after-homing).

`start_position_mm` and `expected_travel_mm` describe the forced start position
Klipper applies during homing (1.5 times the rail range). The record also
carries `axis_was_homed` and, for the first pass of a homed axis,
`believed_distance_to_stop_mm` from the commanded position at
`homing:home_rails_begin`, before the forced position. After the move,
`believed_minus_trigger_travel_mm` is that distance minus the measured trigger
travel. These are diagnostic only.

`min_home_dist` judges the first pass of each G28 (the long approach). With
`homing_retract_dist` above zero the second touch only travels the retract;
acceptance, the final release and record identity still use the final pass.
With `confirm_dist`, on a rail without Klipper's own second touch, it only
lengthens the confirmation back-off.

The confirmation touch (`confirm_dist`, see
[configuration](../guide/configuration.md#confirmation-touch)) verifies each
plugin axis right after its own `home_rails` call returns, so before the next
axis homes: the plugin wraps `home_rails` of the homing state for the duration
of `kinematics.home` and falls back to one pass after it. Every touch is a
complete `home_rails` call with a full-range seek, so events, homing current
and acceleration are applied per touch. A touch after the first seeks no
further than `rail range * travel_margin` minus the net travel so far, at
least twice the confirmation distance plus 3 mm. It is pass 1 of its own
session, runs on the normal threshold and adds one line to the history.

A touch confirms when it is past the start of the move and its travel is
within `-1.5 .. +1.5 mm + lost steps` of the distance its start lies behind
the candidate, or of an earlier touch from the same start that stopped short
and was past the start of its move too. For lost steps the window allows the
`post_trigger_mm` of the touch it is compared with (the candidate, or that
earlier touch), at most 1.5 mm; the real loss can be larger, see
[lost-step check](#lost-step-check). "Past the start of the move" comes from
`steady_before_trigger` in the record: the commanded step rate 40 ms before
the trigger sample was at least 95% of the rate at it, both taken over 10 ms
of step history. Without step history the estimate `speed^2 / (2 *
acceleration) + 40 ms * speed` of travel is used; it counts the Kalico rail
acceleration and the per-axis limits of `limited_cartesian` and
`limited_corexy`. The back-off is at least that estimate plus 10 ms of travel
and 2 mm. The first back-off of a home whose first touch travelled less than
the confirmation distance is longer by that travel, as far as the rail has
room. A touch with `steady_before_trigger` false adds 30 ms of travel (at
least 2 mm) to the back-off of that axis until restart, at most five times
and never past the room behind the stop, when it is within the window of the
candidate or, after such a longer first back-off, anywhere from the
confirmation distance less 1.5 mm up to that back-off. Within the window that
touch becomes the candidate. Short of it, it may be a false trigger: the
candidate stays and the approaches start that much further back. The short
touches of the old start are forgotten when the start moves (they still count
when the back-off or the rail has no room left to move it), so a place other
than the candidate still takes two touches past the start of their move. The
candidate itself takes one: when the first touch was a trigger while its move
started, the approaches from further back reach its window at steady speed,
and one trigger there confirms it. That is the limit "Two false triggers can
agree" of the [confirmation touch](../guide/configuration.md#confirmation-touch),
which a longer back-off does not remove.

The console notice is printed when a touch was not at the stop: a touch ran
past its candidate; a short touch was not repeated by the touch that
confirmed, unless it was forgotten when a touch short of the candidate
lengthened the back-off and moved the start (one kept because the start could
not move is compared with the confirming touch like any other); a short touch
was not past the start of its move, or not repeated, when a touch from its
start lengthened the back-off short of the candidate; the touch that
lengthened the back-off short of the candidate has no later touch from its
start within its window (a touch from before it does not count); or the stop
was found closer than the first trigger by more than 1.5 mm, plus the first
travel when that was below the confirmation distance (a home that began on
its stop triggers late by up to that travel). These comparisons are between
two touches, each with its own window. Where a touch lengthened the back-off
short of the candidate they chain: a short touch forgotten there was compared
with that touch only, and that touch is placed by any later one in its
window. Triggers that step up to the stop within the window each time are
therefore not reported, although the first can be more than one window short
of the stop. A first touch of the confirmation distance or more is never read
as a late trigger: when such a home did begin at its stop, two touches that
agree nearer than it get the notice. Touches that lengthen the back-off and
become the candidate count towards that distance. Two short touches that
agree, with no other short touch from that start, the first touch as
candidate and the stop within that distance, are logged as a home that began
on its stop. The record of a confirmed home has `stop_confirmed`,
`confirm_dist_mm` and `confirm_travels_mm` (every touch of that home). The
printer status has `confirm_dist` and `cruise_suspended`.

With a notch enabled, every armed packet is checked against the filter rate.
For decoded batches, the packet period must be within 2%, and the interval
across a packet boundary within 2% of the packet period. As in the offline
gentle analysis of decoded batches, one boundary interval may instead deviate
up to 4% from the filter period when its average with the previous and with
the current packet period is within 2% of it; a boundary after a packet with a
single eligible sample gets no such allowance. Native Beacon packet periods and
boundary intervals use the 25% Beacon packet tolerance, and the span from the
previous packet's first sample to the current packet's last must be within 2%
of the filter rate. A lost sample or a sustained rate change still stops the
move with `filter_rate`. On Beacon a sustained change below 25% is found at
the latest one packet later, when the two-packet span covers it.

Charts are PNG-only bounded diagnostic traces published only for successful
workflows. Per-home ACCURACY traces remain in memory; failures retain console
statistics without a chart. A successful Beta proposal emits a labelled PNG;
its same-command console diagnostics also cover failures. See [plots](plots.md) and
[Beta](beta.md).

Displayed acceleration components are nonnegative after signed-reference
subtraction. Bounded envelopes preserve signed extrema and absolute troughs;
they are not a full-resolution export. Range notes aggregate all displayed
homes/windows and report limited references separately without double counting.

The source/API references and unresolved physical limits are collected in
[compatibility](../guide/compatibility.md). Test evidence belongs to its exact revision
and environment; see [offline verification](../development/testing.md) rather than treating
old passing counts as current hardware evidence.
