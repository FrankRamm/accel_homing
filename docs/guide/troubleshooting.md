# Troubleshooting

[← Documentation](../README.md)

> **What this page is for:** finding the fix for a problem you can see, such as an error message or a printer that behaves oddly.
>
> **What you need:** the exact error text from the console or installer, and a few minutes.
>
> **Time:** a few minutes to find your problem. The fix itself varies.

Find the entry that matches what you see, then read the action or explanation next to or below it.
Some fixes need a [terminal on your printer](glossary.md#terminal). Terms such as
[homing](glossary.md#homing), [threshold](glossary.md#threshold) and
[calibration](glossary.md#calibration) are explained in the
[glossary](glossary.md).

Start with the exact console/installer error, the selected instance and
`ACCEL_HOMING_STATUS`. Keep the printer idle while fixing installation or
configuration. A failed workflow does not establish that the toolhead remains
centered or that SAVE_CONFIG succeeded.

Not sure where to start? Installer or update problems are in the first section,
errors when you start a command are in the second, and homing or calibration
problems are in the third. If nothing fits, see
[Reporting a problem](#reporting-a-problem).

## Installation and updater

These problems show up when you run the install script or update the plugin from
Mainsail or Fluidd.

| What you see | Check and next action |
| --- | --- |
| The installer says it found more than one Klipper instance or sensor | Use the reported full paths and `--config`, `--service`, `--klippy-socket`, `--klipper-path` and/or `--accel-chip`. Explicit selections must describe the same instance. |
| The installer rejects the source, origin, branch or upstream | Use the complete clean `~/accel_homing` native clone with canonical HTTPS origin, `main` and `origin/main`. Review local changes; do not force-reset them away. |
| The installer is blocked by an old backup section or changed [Moonraker](glossary.md#moonraker) lines | Update to the current standalone installer and run it directly. Installation backups are deprecated and ignored; existing backup folders remain untouched. The old MISC uninstaller is not required. See [migration](installation.md#migrate-from-the-misc-plugin). |
| The installer reports a shared checkout or consumer conflict | Keep the source and every affected instance intact. Do not replace shared links while another instance uses them; use a supported dedicated installation. |
| The installer says the service restart cannot be verified | Review the exact unit, checkout, config and socket. For an unsupported manager use `--no-restart`, then activate the selected processes manually while idle. |
| The install succeeded but the printer still behaves like the old version (a host-process restart means restarting Klipper on the printer's computer) | A full Klipper host-process restart is needed after source/link changes; console RESTART alone does not reload imported modules. |
| The plugin's update entry is missing after you edited the config by hand | Ensure one `[update_manager accel_homing]` across includes, correct standalone path/origin/main, and restart the matching Moonraker process. |
| The update buttons are disabled, or the version shows as unknown | Inspect Moonraker logs and its repository/tag/version status. See [official Git-repo configuration](https://moonraker.readthedocs.io/en/latest/configuration/#git-repo-configuration). Do not point it at the historical MISC subtree. |
| The installer fails its plot dependency or render check | Rerun the installer with the exact selected Klipper interpreter if needed. Check connectivity, supported binary wheels and output permissions; global package pins are not a repair shortcut. |

Do not delete `~/accel_homing` while extras links or a Moonraker updater entry
still reference it. Uninstall removes the matching current plugin registration
and preserves unrelated updater sections.

### Import failure after the first troubleshooting update

**What you see:** Klipper reports `No module named 'accel_homing_workflows'`
after an update, even though the plugin is installed.

Revision `cdfd898` eagerly imported the newly added diagnostic module. A native
Moonraker Git update could leave that module without an `extras` link. Nested
import fallbacks then reported `No module named 'accel_homing_workflows'`, even
when the workflow link existed. Later `main` revisions load diagnostics only
when requested and can load the file from the same resolved source checkout.

Refresh the updater and update `accel_homing` to current `main`, then ensure the
selected Klipper/Kalico host service restarts. Console `RESTART` or
`FIRMWARE_RESTART` alone does not reload imported Python code. This repair does
not require deleting configuration, recalibrating or reinstalling the plugin.

If the complete source checkout or an original module link is actually missing,
preserve the full traceback and inspect that separate installation problem.
The installer refuses writes while a running Klipper reports an error state;
`--no-restart` does not bypass that check. Do not disable the guard to repair a
missing file. See [service activation and instance selection](installation.md).

## Configuration and workflow admission

These problems show up when you send a plugin command and it refuses to start.
The plugin checks that the printer is safe and ready before it moves anything.

| What you see | Check and next action |
| --- | --- |
| The command says `CENTERED=1` is required | Physically center XY, leave both axes unhomed, establish Z/nozzle clearance and suitable XY currents, then issue the intended command once with CENTERED=1. |
| The command says XY is already homed (to unhome means to make the printer forget its position; do it in the way that suits your machine) | Follow your printer's appropriate procedure to release/unhome XY while supporting Z, then manually center. Do not assume a generic motor-off command affects only XY. |
| Your custom G28 setup (macro or wrapper) did not run before the command | Workflows call native selected-axis homing and bypass public G28 macros/wrappers. Prepare XY currents/enables and nozzle clearance independently; ordinary G28 keeps its configured sequence. |
| The command reports invalid geometry or not enough travel | Correct the actual rail limits, endstop position/direction and midpoint distance. Calibration needs more than 20 mm from configured midpoint to stop. |
| The command says the threshold exceeds the sensor range or headroom | Check actual configured/active sensor range. Use a justified value within the 80% software policy. Native clients can change the stream range. |
| The saved model does not match, or the active threshold is not the one you expected | Inspect selected sensor/model and manual X/Y/shared threshold precedence. Comment manual values to use a calibrated model; do not edit generated model metadata. |
| Homing an axis is refused with `does not match current ...` after you changed `axes_map`, geometry or homing speed (the saved model is stale) | Klipper still starts, but homing that axis is refused (`does not match current ...`) until it is recalibrated with `ACCEL_HOMING_CALIBRATE AXIS=X CENTERED=1`, or an explicit `x_threshold` is set in the regular `[accel_homing]` section. A threshold that calibration wrote to the SAVE_CONFIG block does not count as an override. After an `axes_map` or sensor change, a model from automatic/mapped calibration must be recalibrated, because a manual threshold does not replace the saved axis mapping. The stale axes are listed as `stale_model_axes` in `ACCEL_HOMING_STATUS`. |
| The command refuses because the printer is printing, paused or busy, or another program is using the sensor | Finish or cancel the competing operation normally and wait for a genuinely idle, stationary machine. Do not bypass the check. |

## Data and homing faults

These problems show up while the plugin is homing or calibrating: the printer
stops early, a command aborts with a sensor-data error, or the result looks
wrong. The entries below are written for people who want the full detail. Find the
**What you see** line that matches your problem; the text under it explains the
cause and what to do.

**What you see:** an abort that mentions missing, future, frozen or invalid sensor
data.

Missing valid deliveries, future/invalid/nonmonotonic timestamps, frozen or
non-finite data requires fixing
the sensor/transport/configuration issue. Inspect `BEACON_ACCEL_HOMING_STATUS`
for retained preparation/timing details. A reported `ok` at the end of one
reference does not prove sustained stream health; inspect rejection counts,
sample/batch ages and failure context.

**What you see:** a note about a delayed stream, or an abort when the stream goes
silent.

For generic sensors, an old current-window timestamp alone is accepted,
including 80 ms or more of delivery delay. `max_sample_age` is a nominal
planning input and no longer caps that age. Check monotonic receipt intervals
against the independent `stream_timeout`, future timestamps, measurement
cutoffs and continuity instead. A pre-arm impact still cannot hit, and
pre-arm-only callbacks do not renew armed liveness. Native Beacon retains its
separate age checks. Actual silence can still abort a delayed stream.

**What you see:** a clipping or sensor-range note in the result (not an error by
itself).

Recognized finite sensor rails and native Beacon clipping markers are accepted
as bounded RAW observations, with range provenance and unknown excess
amplitude. Beacon markers are endpoint estimates with unknown true sign/peak.
They do not by themselves establish invalid transport or a measured impact
peak. Threshold headroom and other acquisition/data-fault safeguards still
apply; inspect capture and resting-reference notes separately.

**What you see:** a `no_motion` result.

A legacy `no_motion` means the required conservative proof was unavailable
within its deadline. It does not establish that the motor physically stayed
still or that raising a threshold or receipt timeout is the correct fix. New
simple mapped-axis models use a different detector and omit that integrated proof during homing.
Do not compare thresholds between those metrics as if they were identical.

**What you see:** homing or calibration stops before the axis reaches the end, or
aborts after an unexpected early impact.

Unexpected early impact can come from motion noise, an obstruction, binding or
true stop contact from a wrong starting point. Normal calibration reverses the
current recorded halt displacement and retries only within its documented
bounds. Above-band travel, missing impact, a sensor fault or failed return
aborts; inspect the machine and manually prepare XY before a new command.
Commanded return completion is not physical arrival feedback.

**What you see:** calibration stops with `is hitting something repeatably at
about ... mm from the start`.

Three premature triggers in a row landed within 2 mm of each other, more than
20 mm into the move, at rising thresholds. That is a contact, not noise:
usually the toolhead was not centred, or something blocks the axis. Raising the
threshold further would only hit it harder, so calibration stops after the
third return. Centre XY again and check the travel path. If the spot is a known
harmless vibration, restart with a higher `START_THRESHOLD`.

**What you see:** calibration succeeds but prints `calibration margin warning`,
or ordinary homes of a freshly calibrated axis trigger early.

Calibration raises the saved threshold to 1.5 times the largest reading before
contact, but never above 80% of the weakest impact. For example, X tested at
4.25 g that read 3.94 g before contact with impacts of 16 g saves 5.91 g
instead of 4.75 g. The warning means that cap (or the sensor-range ceiling)
stopped the raise: a reading before contact still reaches 80% of the saved
threshold, so ordinary homes can trigger on motion instead of the stop. The
warning gives the limit. The message also says whether the start-up jolt
or steady-travel vibration is larger, and gives both remedies when the smaller
steady-travel reading is too high as well. For the start-up jolt, lower
`homing_accel`. For steady travel, try a different `homing_speed` or the
[notch filter](../advanced/notch.md); the message names the motor full-step
frequency, the usual tone. Calibrate again after the change. See
[pre-contact margin](calibration.md#pre-contact-margin).

An axis calibrated before this rule keeps its saved threshold, which can sit
only 0.5 g above the tested value. If it triggers early without a warning in
its calibration, calibrate it again. What an ordinary home does with such a
trigger is under [a home triggers before the stop](#a-home-triggers-before-the-stop).

If the warning goes on with `... of the ten checks peaked at ... g or less and
... at ... g or more`, the weak hits are most likely the real contact with the
stop. Do not raise `x_threshold` or `y_threshold` by hand to get rid of them:
the motor then pushes on and
[loses steps before it triggers](#steps-lost-before-the-trigger). What to do
instead is under [pre-contact margin](calibration.md#pre-contact-margin).

**What you see:** a warning at start, `X threshold ... g, set by hand, is above
the weakest impact (... g) its calibration measured at the stop`.

A manual `x_threshold` in the config replaces the calibrated value, and the
calibration recorded at least one contact with the stop below it. A contact
that weak does not trigger, so the motor can push on and
[lose steps](#steps-lost-before-the-trigger) first. The value is still used as
set. Calibrate the axis again instead. Saving that calibration replaces the
manual value; with `NOTCH=AUTO SAVE_CONFIG=1`, remove the manual value first.
If calibration prints a margin warning, follow
[pre-contact margin](calibration.md#pre-contact-margin).

**What you see:** `cruise threshold dropped: start-up trigger at ... mm on the
normal ... g threshold`.

A cruise check home triggered before the cruise threshold became active, so
the normal threshold fired on the start-up jolt. The cruise value was not the
cause. The normal model is still saved and the axis is left unhomed. Lower
`homing_accel` and calibrate again.

**What you see:** `cruise threshold dropped: steady travel read ... g on this
home, which needs a cruise threshold of at least ... g`.

A cruise check home vibrated more during steady travel than the eleven homes
the candidate came from, so the candidate no longer has 1.5 times margin. The
normal model is still saved, without a cruise threshold, and the axis is left
unhomed. Calibrate again; if it repeats, the axis has a vibration spot that
does not show on every home.

**What you see:** a warning at start, `X cruise threshold is off: saved ... g
is below the ... g now required for the ... g steady travel of its
calibration`, or `ACCEL_HOMING_STATUS` shows `cruise threshold X off (saved
... g is below the ... g now required ...; calibrate X again)`.

The cruise threshold saved with the model has less than 1.5 times margin over
the steady-travel vibration its calibration recorded, usually because an
earlier version saved it with 1.2 times. It is ignored, so a mid-travel
vibration peak cannot trigger it; the axis homes with its normal threshold.
Calibrate the axis again to look for a new one.

**What you see:** calibration stops with `this is spread rejection 3 in this
run`.

The ten checks kept spreading more than 2 mm. The message gives the spread as
time at the homing speed: that much variation is usually detection timing, which
a higher threshold cannot reduce. Lower `homing_speed` and calibrate again.

**What you see:** `workflow home moved its full ... mm seek without a detected
impact`, followed by `No trigger on ... after full movement`.

Outside ordinary G28, a supervised home only seeks as far as the travel that
would be accepted, plus braking, so a missed contact cannot push far into the
stop. No impact was detected in that distance: the toolhead was not centred, or
the impact is too soft for the threshold. Klipper switches the motors off after
this error. Centre XY and check the threshold and homing speed.

**What you see:** calibration stops with `would exceed 16 g and the
accelerometer range is unknown`.

The sensor does not report its range, so calibration stops raising the
threshold at 16 g. Check centring and that the axis moves freely.

**What you see:** a gentle home or calibration refuses with `brakes over ... mm`.

At that speed and `homing_accel` the planned braking uses up the 2 mm centring
tolerance, and a contact during braking is rejected. Raise `homing_accel` to
the value in the message or lower `homing_speed`. See the
[gentle braking window](calibration.md#gentle-mode-braking-window).

### A home triggers before the stop

**What you see:** G28 touches a stop more than twice, and the console shows
`accel_homing: <AXIS> triggered away from the stop and was re-homed. Touches
travelled <t1>/<t2>/... mm; the last one repeated an earlier trigger from a
known distance, so the stop is confirmed there.`

The detector stops the move on one reading over the threshold. This time
vibration reached it before the stop did, and the
[confirmation touch](configuration.md#confirmation-touch) caught it: the home
is correct, except in the last two entries below. Before the confirmation
touch existed, that trigger was the origin.

The travels tell where it happened:

- A first travel of a few millimetres, then a long one (for example
  `1.20/160.00/10.00`): the start of the move. The acceleration ramp shook the
  sensor over the normal threshold. Lower `homing_accel` and calibrate the
  axis again.
- A first travel well into the move: steady travel. If the log line of that
  touch has `cruise threshold ... g`, the cruise threshold fired; see the next
  entry. Otherwise the normal threshold is too close to the travel vibration:
  try a different `homing_speed` or the [notch filter](../advanced/notch.md)
  and calibrate again.
- A short travel after the first touch (for example `150.00/1.20/10.00`, or
  `5.00/1.20/15.00` for a home that began 5 mm from the stop): the
  confirmation touch itself triggered as it started, and was repeated.
- Two short travels that agree (for example `150.00/7.00/7.10`): two touches
  from one start stopped at the same place, short of the trigger before them,
  and that place was taken as the stop. Either that earlier trigger was false,
  or something triggers at that position: check the home, and look for a
  cable that snags or a damaged rail if it repeats there. With a first travel
  just over the confirmation distance (for example `10.36/7.15/7.15`) it can
  also be a home that began at its stop and triggered that late: that home is
  correct.
- Travels a little short of a back-off that grew (for example
  `150.00/8.50/11.50`, with `back-off is 13.00 mm until restart` in the log):
  each touch stopped within the window of the one before, but together they
  put the stop more than 1.5 mm nearer than the first trigger. One of them
  came early: check the home.

It is occasional by nature: the reading only sometimes gets that high. If it
happens on most homes, calibrate the axis again. Calibration now saves a
threshold with more room over these readings and warns when it cannot; see
`calibration margin warning` above.

**What you see:** `accel_homing: <AXIS> needed <n> touches to confirm the stop.
Touches travelled <t1>/<t2>/... mm; ... Each touch after the first ran <a> to
<b> mm further than its back-off, more than the push after a trigger can
explain`.

The stop is confirmed. These touches were probably all at the stop, and the
motors lost steps on each of them before the trigger. The threshold may be too
high, rather than too close to the vibration. See
[steps lost before the trigger](#steps-lost-before-the-trigger).

**What you see:** `accel_homing: <AXIS> cruise threshold <C> g fired mid-travel
on a <R> g reading that the <T> g threshold would have ignored. Ordinary homes
of <AXIS> run without a cruise threshold until Klipper restarts`.

The touch that used the cruise threshold stopped away from the stop: the next
touch ran clearly past that place. The reading was below the normal threshold,
so only the cruise threshold can have fired. It stays off for that axis until
Klipper restarts, and `ACCEL_HOMING_STATUS` shows `off until restart, it fired
mid-travel`. Calibrate the axis again (no restart needed first), or set
`<axis>_cruise_threshold: 0`.

### `stop not confirmed`

**What you see:** G28 touches a stop six times and stops with
`accel_homing: <AXIS> stop not confirmed: 6 touches travelled <t1>/.../<t6> mm
and none repeated an earlier trigger from the <D> mm confirmation distance
within 1.5 mm at steady speed`. Klipper switches the motors off.

No touch repeated an earlier one within the window at steady speed. Read the
travels:

- Most of them a few millimetres: the axis triggers as nearly every move
  starts. The threshold is far too close to the start-up jolt. Lower
  `homing_accel` and calibrate again.
- Travels that keep changing: triggers at random places. The threshold is in
  the travel vibration. Calibrate again; try another `homing_speed` or the
  [notch filter](../advanced/notch.md).
- The same travel every time, longer than `<D>` by more than the window (for
  example `150.00/12.00/12.00/...`): steps are lost while each touch pushes
  into the stop. The window allows 1.5 mm plus the push after the trigger,
  3 mm at most. There are two causes. Take how much longer than `<D>` the
  travel is, and `post_trigger_mm` of the touch before it. That push explains
  itself plus 2 full steps (0.4 mm with a 1.8° motor and a 20-tooth GT2
  pulley) plus 4 ms of travel (0.2 mm at 50 mm/s, at least 0.1 mm):
  - No longer than that: lower `homing_speed`; see
    [the axis loses position or skips steps](#the-axis-loses-position-or-skips-steps-after-homing).
  - Longer: the motors probably pushed into the stop before the trigger as
    well. When this holds for every touch after the first and they agree
    within 0.5 mm, the error names it: `Each touch after the first ran <a> to
    <b> mm further than its back-off, more than the push after a trigger can
    explain`. See
    [steps lost before the trigger](#steps-lost-before-the-trigger). A lower
    `homing_speed` can hide it, because the loss then fits the window, but
    the steps are still lost.
- The same travel every time, about `<D>` (for example
  `150.00/25.00/25.00/...`): every touch found the stop while the move still
  accelerated, and the back-off had already grown five times. Raise
  `confirm_dist` or lower `homing_speed`.
- Travels that grow by the same step (for example
  `150.00/10.00/13.00/16.00/19.00/22.00`): every touch found the stop, but
  while the move still accelerated, and the back-off grew each time. The
  planner ramps much longer than estimated. The longer back-off is kept until
  Klipper restarts, so the next G28 usually confirms. To avoid the failed
  first home, set `confirm_dist` to the last travel plus a few millimetres,
  or lower `homing_speed`.

To home with a single, unconfirmed touch, set `confirm_dist: 0`. A false
trigger is then accepted as the origin.

**What you see:** `accel_homing: <AXIS> cannot be confirmed: this homing code
offers no home_rails to home the axis again`.

Something other than Klipper's or Kalico's own homing code homes this axis, and
the plugin has no way to home it again. Nothing moved. Report it; to use that
code, `confirm_dist: 0` and `min_home_dist: 0` accept a single touch.

### `homed after ... mm, less than min_home_dist ... times`

**What you see:** homing stops with an error, and the printer moved only a short
distance each time. This error needs `confirm_dist: 0` or a rail with
`homing_retract_dist` above zero; with the confirmation touch,
`min_home_dist` only lengthens its back-off.

The full error is `accel_homing: <AXIS> homed after <t1>/<t2>/<t3> mm, less than
min_home_dist <N> mm, 3 times. The stop was not confirmed, homing stopped`.

The min-home-distance check fired on three consecutive attempts before the
physical stop was reached. Each short home backed off and homed again, and the
command failed with homing stopped. The trigger repeatedly fired before the
physical stop, which points to stepper desync, a loose belt, or a motor that
snapped to a stop early.

Checks:

- Belts and motor synchronization: look for slipping, loose belts, or a stepper
  that skips steps.
- Threshold too low: a low accelerometer threshold lets noise or vibration
  trigger an early stop. Raise it only after the belts and motors check out.
- `min_home_dist` (or `<axis>_min_home_dist`) larger than the normal distance
  from the back-off position to the physical stop: the trigger fires on a valid
  home. Lower the value to match the real travel.

The travels in the message are the first approach of each home. With
`homing_retract_dist` above zero, the shorter second touch is not compared
with `min_home_dist`. Earlier versions compared the second touch, so every
G28 with `min_home_dist` above the retract distance plus 1.5 mm ended in
this error.

### The axis loses position or skips steps after homing

**What you see:** homing finishes, but the axis is off afterwards, prints are
shifted, or the motor clicks or grinds at the end of the home. Or the console
shows `accel_homing: <AXIS> pass <N>: after contact the motor was still
commanded <D> mm into the stop (about <T> ms at <S> mm/s). This is where steps
are lost. A lower homing_speed reduces it.`

The plugin detects the stop on the host, so the motor keeps being driven into
the stop for a moment after contact: until the sensor data arrives, the host
reacts and the stepper MCU stops. Whatever the belt does not absorb is lost as
skipped steps. Each line of `BEACON_ACCEL_HOMING_STATUS` and the `last` result
in the printer status show it:

- `post_trigger_mm` (`post-trigger ... mm` in the line): commanded travel
  between the first sample over the threshold and where the motors stopped.
- `stop_request_after_onset_ms` (`stop request ... ms after onset`): time from
  that sample to the host's stop request. The rest of the delay is the stepper
  MCU stopping. It is missing when the stop was not caused by an impact, or no
  comparable time was available.

The console line above appears once per homing move, only after an impact and
only when `post_trigger_mm` is above 1 mm. It is advice: the home and its
position are unchanged.

Checks:

- Lower `homing_speed` (or `second_homing_speed` for a second touch). The
  push is roughly speed times delay, so halving the speed halves it. Speeds
  below about 50 mm/s can be too soft to detect.
- A large `stop_request_after_onset_ms` points to a slow or batched sensor
  stream or a busy host; a large push with a small request delay points to the
  stepper MCU or its connection.
- An occasional home with a much larger push than the others, or an
  occasional `no fresh accelerometer data` while the sensor is fine, points
  to a pause of the host itself. Keep the
  [stall guard](configuration.md#stall-guard) on. A
  [push limit](configuration.md#push-limit) makes the stepper MCU stop such a
  home instead of pushing through the pause.
- On Kalico, check the X/Y TMC `home_current`. Installers before this version
  commented it out, so the motors home at `run_current` and push harder into
  the stop. Reinstalling prints a note for each such line; uncomment it by
  hand.

Lost steps also make a [confirmation touch](configuration.md#confirmation-touch)
travel longer than its back-off. Its window allows for the push of the touch
before it, up to 1.5 mm more.

**What you see:** `accel_homing: <AXIS> travelled ... mm further to the stop
than its position said ... N x 4 full steps of a motor is ... mm on this
axis`.

A home that starts from a known position should travel the distance that
position gives: a confirmation touch, or G28 on an axis that is still homed.
A motor that loses steps ends up whole electrical cycles away, 4 full steps
each. That is 0.8 mm with a 1.8° motor and a 20-tooth GT2 pulley, and half of
it per motor on CoreXY. When the travel is off by one to three of those,
within a fifth of one, the plugin says so. Nothing else changes: the home is
taken from its own trigger.

- On a confirmation touch, the touch before it lost them while it pushed
  into the stop. The last touch of a G28 pushes the same way, and nothing
  measures that one until the next home of the still-homed axis. Reduce the
  push as in the checks above, unless the notice says `more than the ... mm
  push after the trigger of the touch before explains`: see
  [steps lost before the trigger](#steps-lost-before-the-trigger).
- On a G28 of an axis that was still homed, they were lost since the last
  home: in its last push, or while printing.
- A trigger that came that much early looks the same, so the notice says
  `probably`.

`lost_steps` of each such home has the difference, the period and the count.
The check reads `microsteps` of the axis steppers and stays silent for a
period under 0.3 mm, which chance matches too often.

To see whether the position belief was wrong before the home, compare these
fields of the first pass. They are diagnostic only.

- `axis_was_homed`: the axis was homed before this home started.
- `believed_distance_to_stop_mm`: how far Klipper believed the stop was, from
  the position before homing. Empty for an unhomed axis.
- `believed_minus_trigger_travel_mm`: that distance minus the measured trigger
  travel. Near zero means the earlier position was right. A positive value
  means the trigger came before the believed stop: an early trigger, or the
  carriage was really closer to the stop than Klipper believed. A negative
  value means the carriage travelled further than Klipper believed.

`start_position_mm` and `expected_travel_mm` keep their old meaning: the
forced start position Klipper uses during homing, not the real one.

### Steps lost before the trigger

**What you see:** one of these after a G28:

- `Each touch after the first ran <a> to <b> mm further than its back-off, more
  than the push after a trigger can explain`, in the notice that the stop
  needed more touches or in `stop not confirmed`.
- `accel_homing: <AXIS> travelled ... more than the <P> mm push after the
  trigger of the touch before explains. Either ... or ...`. Once, this can also
  be a single trigger away from the stop, and needs nothing. If it repeats on
  every home, read on.
- `<N> mm further than its start position said, more than the push before
  explains` in the status line or `klippy.log`. A single confirmation touch
  that ran long by more than three periods, or not by a multiple of them,
  shows only there.

The sign is a short `post_trigger_mm`, a few tenths of a millimetre, with
0.8 mm or more lost on every touch. The likely cause: the first contact is weak
and stays under the threshold. The motors wind up against the stop until they
slip whole electrical cycles, and the jolt of that is what triggers. It often
saturates the sensor (`peak 16.01 g` on a ±16 g sensor), so the impact looks
strong. The plugin sees only the travels, not the contact itself, so this is a
probable cause, not a measured one.

What to do:

1. Do not raise the threshold by hand. Remove a manual `<axis>_threshold`.
2. Switch the motors off and move the axis by hand over the last millimetres.
   Feel what it touches first: a soft or loose part, a cable or a bent tab in
   front of the stop makes the first contact weak.
3. Keep `homing_speed` at 50 mm/s or more. A slower contact is weaker still.
4. If the jolt at the start of the move is what keeps a lower threshold from
   working, lower `homing_accel`.
5. Calibrate the axis again.
6. If calibration prints the same margin warning again, raise `homing_speed`
   (for example to 70 mm/s) or use the [notch filter](../advanced/notch.md),
   then calibrate again. A harder contact is easier to tell from vibration.
   The push after the trigger grows with the speed, so raise it no further
   than needed.

### Fast stop switched off

**What you see:** `accel_homing: <AXIS> fast stop switched off until Klipper
restarts: ...`, once, after a home.

The [fast stop](configuration.md#fast-stop) compares itself with the normal
detector on every impact. Here they disagreed: the raw path picked another
sample, missed the impact, or decided where the normal detector found none.
That home is unaffected when the message appears after the first impact since
start (nothing was sent early). The axis homes on the normal timer path until
Klipper restarts. Please report it with the sensor, the board it is on and the
Klipper or Kalico version; `fast_stop: False` turns the check off.

**What you see:** homing stops with `the batch detector found no impact where
the fast stop requested one`.

The fast stop had already been verified on this axis and stopped the move, but
the normal detector did not find an impact in the data that followed within
100 ms. The home is rejected, Klipper switches the motors off, and the fast
stop stays off for that axis until restart. Home again; report it as above if
it repeats.

### MCU trigger

Only with [`mcu_trigger`](../advanced/mcu-trigger.md).

**What you see:** Klipper does not start: `mcu_trigger needs accelerometer MCU
firmware with the accel_homing patch`.

The MCU the ADXL345 is wired to runs firmware without the patch, or was not
flashed after building. Build and flash it as described there, or remove
`mcu_trigger`.

**What you see:** homing stops with `the batch detector found no impact where
the accelerometer MCU stopped the move` or `the accelerometer MCU stopped the
move before the sample the batch detector triggered on`, and `MCU trigger
switched off until Klipper restarts` on the console.

The MCU stopped the move and the normal detector did not confirm it. That
home is rejected and nothing is homed. Homing continues through the host
until Klipper restarts. Home again, and please report it with the board, the
sensor and the Klipper or Kalico version.

**What you see:** `Communication timeout during homing`, new since
`mcu_trigger` was set.

With the accelerometer on another MCU than the steppers, the two must hear
from each other within 25 ms during a home. Look at the link of the
accelerometer's MCU (cable, CAN bus load), or set
[`max_push`](configuration.md#push-limit), which takes that timeout over.

### Interrupt pin

Only with [`interrupt_pin`](../advanced/interrupt-pin.md).

**What you see:** Klipper does not start, with a line that begins
`accel_homing: interrupt_pin`.

The line names the reason: the pin is used by another section or is on
another MCU than the ADXL345, the sensor is not an ADXL345, its `rate` is
not 3200, or `mcu_trigger` is set as well. Compare the pin with the
[board table](../advanced/interrupt-pin.md#boards), or remove
`interrupt_pin`.

**What you see:** `MCU trigger switched off until Klipper restarts`, and
homing goes on.

The console line names the reason, and homing continues through the host:

- `... reads high while the chip's interrupt is off`, `... does not follow
  the chip's interrupt output` or `... stays high after the chip's interrupt
  was cleared`: the [wiring check](../advanced/interrupt-pin.md#wiring-check)
  failed. That pin is not the chip's interrupt output on this board. Correct
  `interrupt_pin`, or comment it out.
- `... follows the chip's int2 output, not int1; set interrupt_output: int2`:
  set `interrupt_output` to the value it names.
- The chip reported a reading over its threshold while the toolhead was at
  rest, or one of its registers could not be written.

If the installer set the pin, please report it with the board and the
Klipper or Kalico version: it recognised the board wrongly.

The two rejected homes and the `Communication timeout during homing` under
[MCU trigger](#mcu-trigger) apply here in the same way.

### Push limit stopped or refused the home

Only with [`max_push`](configuration.md#push-limit).

**What you see:** homing stops with `the stepper MCU stopped the move because
no fresh accelerometer data reached it in time`.

Quiet data did not reach the stepper MCU for longer than `max_push` allows at
this speed, so it stopped the motor by itself. The toolhead may or may not
have reached the stop; no position is set. The data arrived late or the host
paused. The `push_limit` entry of that home in `ACCEL_HOMING_STATUS` has the
smallest headroom, negative when a renewal came too late, and the delivery
time measured before the move.

- Once, on a busy host: home again.
- Repeatedly: raise `max_push`, keep the
  [stall guard](configuration.md#stall-guard) and the
  [fast stop](configuration.md#fast-stop) on, and look for what loads the
  host or the link during homing.

**What you see:** `<AXIS> max_push ... allows ... ms without fresh data at
... mm/s, but data needed ... ms to arrive during the resting reading`, before
any motion.

The limit is shorter than the sensor data needs to arrive on this printer.
Use the value the message names, or lower the homing speed. `delivery of
accelerometer data could not be measured` means fewer than four batches
arrived during the resting reading; home again.

**What you see:** `<AXIS> push limit is ... mm for this home instead of ...
mm`.

Not an error. On the first home of an axis after a restart the fast stop is
only being checked, so only the slower timer path can keep the limit alive.
That home ran with the wider limit named in the message; later homes use
`max_push`.

**What you see:** `max_push cannot be used here` at start, or `max_push
cannot be used with this Klipper version` when homing starts.

The Klipper or Kalico version lacks the interface the limit needs, or starts
a homing move in a way the plugin does not know. Nothing moved. Remove
`max_push`, `x_max_push` and `y_max_push`, and report the version.

### Automatic mapping interruption

**What you see:** calibration stops during the first gentle strokes and names the
phase and cause of the interruption, or reports `Mapping cruise response is
unstable`. (Older versions: `automatic axis mapping was interrupted or its sensor
context changed`.) Mapping is how the plugin learns which
accelerometer direction matches the printer's X and Y.

Automatic mapping runs only when the selected sensor has no explicit
`accel_axes_map` (Beacon) or `axes_map` (other accelerometers). With an explicit
setting, calibration uses the already mapped X/Y channels and skips these
strokes. Fresh noise and threshold qualification still run and can report their
own acquisition faults. Only configure a map that matches the sensor's mounting;
the configured path trusts that orientation rather than measuring it.

For example, a Beacon mounted so positive machine X corresponds to positive
sensor Y, positive machine Y to negative sensor X, and machine Z to sensor Z
uses `accel_axes_map: y, -x, z` in its `[beacon]` section. After changing
the map, reload the configuration and calibrate X and Y for that mounting.
Thresholds are specific to the printer and axis.

The earlier message `automatic axis mapping was interrupted or its sensor
context changed` also covered sensor acquisition faults; it did not establish
that the configured axes map had changed. A retained fault from that failed,
closed stream could also reject the next calibration before fresh acquisition
started.

Mapping now reports the phase and specific interruption or sensor cause.
After an abort, collect the console output and `ACCEL_HOMING_STATUS` before
starting another command. Its `last_result.axis_mapping_diagnostics` retains
the first failure, including available sample-timing and window-fault details
before capture cleanup. A new calibration may start a fresh capture after a
closed-stream fault, but faults in its own reference or moving capture still
abort it. There is no automatic retry of a mapping movement. Manually prepare
and center XY again before retrying; an aborted stroke does not establish that
the toolhead returned to the center.

On Beacon, a small change in the sample period estimated from consecutive
packets can occur even when the next packet arrives on time. Calibration
allows a period change of up to 25% of the current packet's sample period,
with a 3 us minimum tolerance. A gap longer than five current sample periods
plus 3 us still invalidates the window. For a `sample_gap`, compare `gap_s`
with `gap_limit_s` and the two sample periods with `interval_change_limit_s`
when those fields are present.

If both strokes were captured but inference rejects the mapping, for example
`Mapping cruise response is unstable`, calibration exports an evidence bundle
after successful cleanup. The console prints its ZIP path, and STATUS retains
it under `last_result.axis_mapping_diagnostics.paths`. Share the ZIP from the
`axis_mapping_X_*` or `axis_mapping_Y_*` folder inside the charts directory.
No separate diagnostic command or extra movement is needed.

The bundle contains both full signed configured-stream XYZ captures in g,
stationary baselines, actual planner segments, sensor context and available
inference metrics in `mapping.json`, plus `mapping.png`. These are processed
sensor-stream samples, not native ADC counts. The plot shows acceleration and
an integrated velocity estimate; it does not verify physical speed or position.
JSON and the ZIP remain available if plotting fails; a ZIP failure leaves the
JSON path available. A cleanup failure skips export and reports that failure.

Automatic mapping checks the steady-speed part of each stroke. It averages
the signed XYZ velocity estimates in windows of up to 20 ms. The median of
those vectors must have a magnitude between 50% and 150% of commanded speed.
Both strokes must identify the same sensor channel and sign once their
opposite travel directions are accounted for.

Version 3 inference reports distinguish two ways a stroke can fail.

- `raw_coherent_cruise_time_fraction` measures how often the individual
  velocity estimates point along the selected channel with the expected sign.
  That channel must supply at least 85% of the vector magnitude for at least
  95% of cruise time. A low fraction points to conflicting direction evidence.
- `pooled_stable_cruise_fraction` measures how much cruise time the window
  averages spend aligned with that signed channel and within the speed band.
  The forward component must be 50% to 150% of the median speed for a window
  to count. At least 95% of cruise time must qualify, and every window must
  show at least 25% of the median speed in the forward direction. Compare
  `minimum_pooled_projection_mm_s`
  with `minimum_local_motion_mm_s` to identify a local slowdown or reversal.

Earlier reports counted individual samples meeting both direction and speed
criteria. That count alone cannot distinguish speed ripple from an ambiguous
direction. The signed captures in `mapping.json` allow the same stroke to be
evaluated with the updated checks.

The requirement that both X and Y be unhomed still applies. Running `G28`
before calibration homes those axes and therefore causes that separate
precondition error. The mapping routine only moves the selected X or Y axis.

### Noise on another accelerometer axis

**What you see:** the raw sensor data shows a large signal on a sensor axis
other than the one that moved.

A Y move can excite several configured sensor channels through the toolhead
and mount. New calibration uses an explicit sensor map or, if absent, learns
physical Y from gentle motion in both directions. It does not select the largest
endstop-impact peak. Subsequent Y homing compares only that mapped component
with its threshold. X does the same
with its own mapping. A gentle run retains only the mapped channel after
the mapping step. A large channel labelled X in a raw stream does not,
by itself, establish a physical X response or an `axes_map` error.

If mapping is ambiguous, check mounting, sensor configuration and the motion
response before recalibrating. Changing the sensor or axes map invalidates its
saved context. Older XYZ-magnitude models require a fresh calibration; do not
copy their threshold into a mapped model.

Compare the mapped signal during startup, steady travel and the impact in
the troubleshooting bundle from the affected axis. Stationary noise alone cannot
characterize vibration while moving. Keep speed, acceleration, sensor settings
and threshold recorded with the comparison. A filter or component weighting
changes the detector: it can attenuate an impact or delay the threshold crossing,
and the existing calibrated threshold would need qualification again. There is
a configurable [per-axis notch](../advanced/notch.md) on the test branch.

## Accuracy recovery and save errors

**What you see:** an early ACCURACY result (the result of the accuracy test
command), or a `save_failed` result after
calibration.

An early ACCURACY result does not always authorize an automatic return or
calibration. Current capture/halt evidence, unchanged motor/position context
and the confirmed center must survive through final PNG publication and
temporary cleanup. A failure at any of those stages stops recovery.

When recovery proceeds, its first candidate is the actual failed threshold
plus 0.25 g. Subsequent candidate changes use configured calibration_step.
It must complete normal calibration before saving. If native SAVE_CONFIG
reports a duplicate/include/write conflict, the result is `save_failed`;
persistence and restart are not confirmed. Resolve that exact save conflict
and preserve current files instead of editing the DO NOT EDIT block manually.

After a successful save/restart, prepare XY again and rerun the printed
accuracy command. Recovery never reruns accuracy automatically.

## Plots and cancellation

**What you see:** no chart appears in the console, or you need to stop a running
command quickly.

No inline preview does not necessarily mean no PNG: read the saved path.
Use formatted Mainsail output or the frontend file browser. Remote/header-only
authentication may not authorize a browser image GET. See [plot access](../advanced/plots.md).

Standard chart workflows save no partial PNG on failure, rejection or cancellation. Preserve the
console/status diagnostics, including the failed window, retries and cleanup
results. PNG export failures and unsupported output filesystem operations are
reported separately. An optional preview/link error after a successful saved
measurement is reported as `display_error`; its valid PNG remains available.

`ACCEL_HOMING_CANCEL` is not an immediate emergency stop. Use the accessible
[emergency stop](glossary.md#emergency-stop) for unexpected active movement. A shutdown/homing fault can
disable motors, including Z. Re-establish support and clearance before any
later operation.

## Uninstall or installation conflict

**What you see:** the installer or uninstaller refuses to continue because of a
backup, link or file conflict.

Installation and uninstall use current files, not backup history. There is no
need to repair or delete `.accel_homing_backups/` to proceed. Update the checkout
if an older installer still reports an installation-backup validation error.
Historical `--rollback` is no longer supported and exits without writes.

A current conflict can still indicate an ambiguous instance, a foreign module
link or file, a shared consumer, or a file edited while the operation was being
prepared. Inspect the specific path and resolve that current conflict before
retrying. Do not delete source checkouts to silence a link-ownership error.

Uninstall removes plugin virtual endstop options without restoring original
pins or homing settings. Configure physical X/Y endstops and review their
settings before restarting Klipper. See [uninstall](installation.md#uninstall).

## Reporting a problem

Ask on Discord first. Describe what you saw and paste the exact error text:
[Discord](https://discord.com/channels/1227971059764953230/1564459292113899632).
Someone there can often tell you the fix, or whether you have found a bug. Use
the bug report form on GitHub once the problem is confirmed as a bug.

For intermittent homing or repeatability problems, use the supervised
[`ACCEL_HOMING_TROUBLESHOOT`](../advanced/diagnostic-capture.md) command after the usual
manual preparation. It collects per-home timing, position/return metadata,
raw acceleration, environment information and graphs into one bundle. Preserve
the complete bundle even if a home fails or a graph cannot render. Diagnostic
collection does not recalibrate or save thresholds.

Include the plugin commit (`git -C ~/accel_homing rev-parse HEAD`), host/fork
version, selected sensor and mounting, relevant configuration with secrets
removed, exact command/error and STATUS output. For BETA, include the same
command's complete `Beta diagnostic` output and PNG. State what you physically
observed and whether a run was cancelled or interrupted; firmware step counts
alone do not prove carriage movement.

Back to [Documentation](../README.md)
