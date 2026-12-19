# Offline verification

[← Documentation](../README.md)

Run checks from the standalone repository root on a development machine.
The suite uses synthetic sensor/motion/service objects and temporary fixture
directories; it is not a request to operate a printer.

```bash
cd ~/accel_homing
python3 -B -m unittest discover -s tests -v
git diff --check
```

Use a development environment with the plotting dependencies required by the
rendering tests. A missing matplotlib stack, platform-specific symlink
permission or unavailable POSIX shell can affect results; record those facts
rather than presenting an unexecuted/skipped case as passing. Do not run the
installer against a real printer merely to satisfy an offline test.

## Focused checks

Select a group by behavior while developing. With `PYTHONPATH=tests`, unittest
loads only the named test modules; their fixture imports do not run the other
modules' test cases. These POSIX shell commands also work in WSL:

```bash
# Sensor motion proof, sample timing and stream guards.
PYTHONPATH=tests python3 -B -m unittest -v \
  test_backends test_motion_policy test_sample_age70 test_sample_age_removal \
  test_warmup_timing test_trigger test_fast_stop test_stall_guard test_push_limit \
  test_trigger_interpolation test_lost_steps test_mcu_trigger test_interrupt_pin

# Workflow return, cancellation and Beta capture/current contracts.
PYTHONPATH=tests python3 -B -m unittest -v \
  test_workflows test_calibration_auto_return test_calibration_limits \
  test_beta_calibration test_beta_capture_charts

# Axis size: simulated stops, then the real endstop module with a stubbed move.
PYTHONPATH=tests python3 -B -m unittest -v test_find_size test_find_size_core

# Installation/update transactions in disposable local directories.
PYTHONPATH=tests python3 -B -m unittest -v \
  test_installer test_installer_interrupt test_installer_split_rails test_updater \
  test_bootstrap_short
```

Use the full discovery command above before reporting the integrated result.
Keep stdout, stderr and exit status together when redirecting a run. For example:

```bash
python3 -B -m unittest discover -s tests -v > tests.log 2>&1
test_status=$?
cat tests.log
exit "$test_status"
```

Individual-file commands remain useful for a narrower change:

```bash
python3 -B -m unittest discover -s tests -p 'test_installer.py' -v
python3 -B -m unittest discover -s tests -p 'test_updater.py' -v
python3 -B -m unittest discover -s tests -p 'test_accuracy_recovery.py' -v
python3 -B -m unittest discover -s tests -p 'test_simple_calibration.py' -v
python3 -B -m unittest discover -s tests -p 'test_calibration_margin.py' -v
python3 -B -m unittest discover -s tests -p 'test_beta_calibration.py' -v
python3 -B -m unittest discover -s tests -p 'test_noise_recovery.py' -v
python3 -B -m unittest discover -s tests -p 'test_failed_chart_publication.py' -v
python3 -B -m unittest discover -s tests -p 'test_absolute_charts.py' -v
python3 -B -m unittest discover -s tests -p 'test_mapped_axis_charts.py' -v
python3 -B -m unittest discover -s tests -p 'test_sample_age*.py' -v
python3 -B -m unittest discover -s tests -p 'test_warmup_timing.py' -v
python3 -B -m unittest discover -s tests -p 'test_troubleshoot*.py' -v
```

The tests cover installation/ownership, current-edit preservation, backup-free
operation and recovery from write failures, adapter contracts and faults,
fresh references, legacy/vector detector behavior, single-pass homing/release,
the confirmation touch (scripted touches and a seeded simulation of a rail),
noise selection, calibration geometry/early returns/repeatability, accuracy
capture/recovery/statistics, PNG rendering and the isolated Beta experiment.
TROUBLESHOOT adds fixed-setting motion equivalence, passive stop ordering,
partial evidence retention, bounded collection and post-cleanup export checks.
A source test file's presence is not proof that it executed successfully.

Mapped-axis checks must exercise signed/permuted configured-stream channels,
ambiguous bidirectional motion, learned-channel noise selection, saved-map
context mismatch and old XYZ-model rejection. Chart checks verify that large
cross-axis signals remain visible diagnostics while the physical-axis peak and
threshold use only the learned component. Raw XYZ receipts must remain unchanged.
Installation/update packages include `accel_homing_axes.py`; git-only upgrades
must still import it from the resolved checkout with the older symlink layout.
These are synthetic checks; they do not establish physical mapping or contact.

EXPERIMENT checks must additionally cover frozen training/holdout separation,
startup negatives, raw bypass and two-sample weighted decisions, native-axis
mapping, stale input, exact sample provenance, cleanup after faults/cancellation,
GC restoration and unchanged ordinary homing. Run the actual symlink-upgrade
tests on Linux when Windows cannot create links. Render the phase comparison and
per-home weighted overlays with the plotting dependencies installed. Offline
replay establishes compatibility with recorded software trigger events; it does
not establish physical contact timing, force, stopping distance or missed steps.

For a reproducible report, retain the exact commit, command/working directory,
Python/platform/dependency versions, exit status, full test output and any
failures/skips. Grammar parsing, compilation, imports, real PNG rendering and a
full suite run establish different things; identify which were actually done.

Synthetic fixtures must provide the same inputs as their native counterparts:
baseline-noise policy tests select their original 20 ms / 3 mm startup settings
explicitly; Beta moving captures provide at least 50 changing samples; native
homing retains its session context through cancellation; direct accuracy-return
checks provide the home-start and generation context; and fake `manual_move`
accepts XY-only coordinates. Stock homing errors model `motor_off`, including Z
invalidation, while failed plugin returns preserve Z. These fixture corrections
retain the original assertions where the modeled native behavior is unchanged.
Current-default startup coverage remains in `test_motion_policy.py`.

Beta native-current checks require lowercase axis letters for both activation
and restoration, including partial activation and failed cleanup. The real
absolute-renderer check requires all four JSON result groups before checking
axis limits; a successful subprocess with truncated results cannot silently
skip a plot kind.

## Current behavior to verify

- Calibration discovers an impact after more than 20 mm inside the configured
  midpoint-to-stop band, excludes discovery and needs ten validation homes with
  max-minus-min travel at most 2.00 mm. A running spread above that rejects the
  candidate immediately. Only after qualification, the staged/saved threshold
  receives its margin once: 0.5 g, or up to 1.5 times the largest pre-contact
  reading when the weakest impact and sensor headroom allow. Trial thresholds
  stay unchanged; the value without that raise (0.5 g, or less under the 80%
  impact cap) must fit sensor headroom without clamping, and metadata reports
  that the higher value was not tested by those homes.
- Ordinary and Beta calibration have no total homing-attempt limit. Discovery
  and all ten validation checks can complete after more than 40 homes; the
  deprecated `calibration_max_attempts` option is consumed without numeric
  validation and ignored. Attempt counts remain diagnostic, with null limit
  and remaining fields. Cancellation, disconnects and faults still stop
  progression without partial qualification.
- Premature calibration returns reverse current signed start-to-halt commanded
  travel before the next candidate; faults/failed returns do not count as
  completed recovery.
- ACCURACY uses the active threshold and bounded in-memory capture receipts.
  Only a complete workflow publishes final summaries. Early-trigger recovery
  requires current evidence, reports failure without a PNG and completes cleanup,
  then starts standard calibration at the failed
  threshold plus exactly 0.25 g. Only successful calibration saves/restarts.
- TROUBLESHOOT keeps the active threshold, speed and acceleration fixed. It
  uses the same native homes and successful return/release sequence as ACCURACY,
  stops on a rejected home without recovery calibration, and retains available
  partial evidence. Diagnostic failures cannot suppress the stop request.
  Files and PNGs are exported after motion cleanup; rendering failure preserves
  the JSON and raw data. Retention limits and omissions are explicit.
- Stationary noise retries discard complete rejected windows, respect per-window
  and whole-session limits, and keep homing/Beta policies unchanged.
- Generic valid current-window data is accepted despite old sensor timestamps,
  including the reported 71.432/8.943 ms batch and 80 ms or longer delays.
  Tests distinguish advancing delayed receipts from real silence, exercise
  watchdog polls and a late post-arm hit, exclude pre-arm-only data from
  hit/liveness evidence, and retain future/continuity/error/overflow/frozen/rate
  guards. Reference arming, stationary windows and Beta use their receipt
  liveness; native Beacon's age protection remains. `max_sample_age` stays a
  nominal planning input, independently of the valid-receipt timeout.
- Failed standard chart measurements do not invoke final PNG publication. Every multi-axis
  image is rendered before publication; rollback removes only newly owned files.
- Capture, ACCURACY, stationary/post-calibration noise and Beta PNGs display
  absolute components after signed-reference subtraction. Acceleration limits,
  threshold lines and peak markers are nonnegative and include the full plotted
  range after autoscaling. Raw/reference signs, negative relative event times
  and the precise travel scale/statistics remain intact. Dense bipolar
  envelopes preserve signed extrema and absolute troughs within bounded
  primary/receipt sizes. Range notes count all displayed homes/windows, keep
  native marker and finite-rail totals separate, and disclose uncertain
  references without double counting; legacy provenance can be unavailable.
- Beta produces a labelled PNG only for a successful restored proposal; failures
  retain bounded console diagnostics without staging/saving thresholds/models
  or restarting. Its newest 16 diagnostic home captures retain real attempt
  numbers and report omitted/retained counts and ranges, including after more
  than 100 homes; qualification still uses every required trial record.
- Standalone installation uses a complete canonical native Git clone, root
  entrypoints and main/origin/main updater configuration. Legacy MISC ownership
  is not silently adopted; uninstall leaves source deletion to the operator.

These are software contracts, not physical measurements. A passing synthetic
suite cannot establish correct-stop contact, actual motor current, carriage
position, skipped-step absence or end-to-end stopping latency.

## Historical evidence

[Historical verification notes](historical-testing.md) preserve the earlier
dated narrative. The immutable [validation report](../../validation/VALIDATION.json)
and [test log](../../validation/tests.txt) describe an older package snapshot:
2026-10-27 UTC, Windows/CPython 3.13.5, 558 tests with one symlink-permission
skip. The report explicitly has `final_validation: false`.

Those source hashes, counts and timings do not validate this standalone
conversion or subsequent calibration/accuracy changes. Historical Python 3.8
grammar parsing is not execution on a Python 3.8 interpreter. Historical Beacon
printer reports do not validate the generic adapters or new workflows.

Repository migration itself does not add hardware validation. Any physical
qualification must be performed separately by an operator supervising the
printer and documented with the exact revision/configuration used.
