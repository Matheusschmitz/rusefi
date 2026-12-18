# Drag Race Sequencer

`DragSequencer` (`firmware/controllers/modules/drag_sequencer/`) tracks a drag run as
a state machine and publishes the time since launch. It is part of
`EFI_LAUNCH_CONTROL` and disabled unless `dragSequencerEnabled` is set; every
configuration field is zero-safe, so older tunes keep it off.

## States

`drag_state_e`, logged as `dragState`:

| Value | State | Meaning |
| --- | --- | --- |
| 0 | Normal | No run in progress. |
| 1 | Burnout | Burnout mode is active (see "Burnout mode" below); outside a run only. Ends to Normal, from where the launch input stages as usual. |
| 2 | Staged | Launch control is enabled, its activation input is held and latched (`isLaunchLatched`), and the speed is below the Launch speed threshold (`speedCondition`). |
| 3 | Rolling | Reserved, not implemented. |
| 4 | Run | From the detected launch (t = 0) to the end of run. |

The module runs in the fast callback after `LaunchControlBase::update()`, so
t = 0 has fast-callback resolution (about 5 ms), not an input-interrupt
timestamp. `[tag:drag_tc_order]` Burnout, the sequencer and the three traction
controls are updated by `EngineState::periodicFastCallback()` itself, between the
launch controller and the ignition calculation, not through `onFastCallback()`:
their timing and spark cut requests reach the spark of the same tick
(`DragTorqueOrderTest`).

## Launch detection

`launchDetectSource` (`launch_detect_source_e`):

- **Launch input release** (`SwitchRelease`): the launch activation input
  (button, clutch, brake or Lua trigger, per `launchActivationMode`) releases
  while Staged. t = 0 is the first released sample;
  `launchDetectDebounceMs` only validates it, so a shorter blip keeps Staged.
  A non-zero `launchDetectSpeed` adds a fallback: crossing that speed while the
  input is still held starts the run (stuck input).
- **Vehicle speed** (`VehicleSpeed`): vehicle speed rises through
  `launchDetectSpeed`.
- **Lua** (`Lua`): `setDragLaunch()` requests a launch on the next fast
  callback. The request is one-shot.

Prefer the input release when time-based functions matter (passive traction
control, the time-since-launch tables and blends): its t = 0 is late by at most
one fast callback period (5 ms). A speed threshold is crossed only after the car
has moved: at about 1 g, 3 km/h takes roughly 90 ms and 5 km/h roughly 150 ms,
plus the speed measurement delay, and that delay varies with grip. Every
time-based table is shifted by that error; a passive table running 60 ms late
lost about 15 ms of 60 ft in a launch simulation. Keep the speed crossing as the
stuck-input fallback.

Speed and Lua launches are accepted while Staged or up to 1 s
(`STAGED_HOLDOFF_S`) after leaving Staged, because the driver releases the
input before the car moves. `launchDetectAllowUnstaged` also accepts them
without staging; it is off by default to avoid street detections.

While Staged, a held input above the Launch speed threshold leaves Staged and
sets `stagedInputStuck`, unless the speed fallback started a run first.

## Confirmation and false start

With `launchConfirmSpeed` = 0 every detected launch is confirmed at once.
Otherwise vehicle speed must reach it within `launchConfirmWindowMs` after
t = 0; if not, the run ends with `falseStart`. When vehicle speed is invalid the
launch is accepted with `launchUnconfirmed`, or ends as a false start with
`launchRejectUnconfirmed`. `runCounter` increments once per accepted launch
(confirmed or unconfirmed), not for false starts.

## End of run

Whichever comes first: `runMaxTime` after t = 0, driver throttle intent below
`runEndTps` for `runEndTpsTimeMs`, the brake pedal with `runEndOnBrake`, an
engine stop, or disabling the sequencer. Zero disables the time and throttle
conditions. Engine stop keeps `runCounter`.

## Time since launch

`timeSinceLaunch` (seconds, 0 outside Run) is a log channel and the GPPWM
channel "Time since launch s" (`GPPWM_TimeSinceLaunch`). Any table or blend that
takes a `gppwm_channel_e` axis (GPPWM outputs, ignition/VE/boost blends, torque
reduction axes) can therefore be scheduled by time since launch. Because the
value is 0 outside a run, a blend whose zero-time bias is 0 has no effect off
the track.

## Burnout mode

`BurnoutController` (`firmware/controllers/modules/burnout/`, `[tag:burnout_mode]`,
overview in `burnout.h`) is independent of the sequencer; the sequencer only
shows its state. It is off unless `burnoutEnabled` is set (zero-safe).

- **Input**: `burnoutActivatePin` (Switch input) or `setBurnoutTrigger(bool)`
  (Lua, a level cleared on script reload). The ECU never drives a line lock
  solenoid.
- **Conditions**, checked continuously: coolant valid and at least
  `burnoutMinClt`; vehicle speed valid (unless `burnoutAllowWithoutVss`) and
  below `burnoutMaxSpeed` (0 = no limit); EGT 1 valid and below `burnoutMaxEgt`
  when that is set; RPM above zero.
- **While active**: every spark is cut from `burnoutRpm` until RPM falls below
  `burnoutRpm - burnoutRpmHysteresis` (hard limiter, `TorqueReductionOwner::Burnout`
  = 6, which wins ties); `burnoutTiming` is the absolute timing when
  `burnoutTimingEnabled` (it overrides launch and flat shift timing); fuel is
  multiplied by `1 + burnoutFuelAdderPercent / 100`; traction control timing
  drop, spark skip and ETB drop are zero; STFT is disabled
  (`stftDisabledBurnout` = 11) and LTFT learning paused.
- **Exit**: releasing the input ends burnout. Leaving through a failed
  condition, the speed limit or `burnoutMaxTime` latches `burnoutNeedsRelease`:
  burnout restarts only after the input is released. An input held at or above
  the speed limit is reported as `burnoutInputStuck` and never starts burnout.

Log channels: `burnoutActive`, `burnoutInput`, `burnoutCutActive`,
`burnoutTime` and one bit per refusal or exit reason. Settings: Burnout dialog
(menu next to Rolling Launch Control).

## Drag gear and per-gear controls

`dragGear` (`[tag:drag_gear]`, 0 = none) comes from `dragGearSource`:

- **Detected gear**: the gear detector (`DetectedGear`); a new value is used
  once it has been stable for `gearChangeConfirmTime`, measured from the first
  sample that shows it.
- **Shift counter**: during Run only, `1 + shiftCount`. A shift is the start of
  a flat shift (`shiftCountFlatShift`, using `isFlatShiftConditionSatisfied`) or
  RPM falling `shiftRpmDropPercent` below its peak since the last shift. Shifts
  closer than `shiftMinIntervalMs` (also counted from launch) are ignored and the
  count stops at `totalGearsCount` (6 when unset). The count restarts at each
  launch. The drop uses the cycle RPM, so set `shiftRpmDropPercent` between two
  logged values: above the RPM drop when a spinning tyre hooks up again (often
  10 to 15 %), which would otherwise count a false shift, and below the drop of
  a real shift (often 25 to 35 %); around 20 % is a common start. Detection then
  lags the start of the shift by about 60 ms with a sequential gearbox and
  150 to 200 ms with an automatic, whose drop is slower; set
  `engineAccelShiftBlanking` and the per-gear tables with that lag in mind. Set
  `shiftMinIntervalMs` longer than the spin-and-hook phase after launch. A flat
  shift input (`shiftCountFlatShift`) counts at the start of the shift.
- **Lua**: `setDragGear(n)` (0..6, other values are 0), cleared on script reload.

During Run, a source without a gear uses `dragGearFallback` and sets
`gearFallbackActive`. Outside Run an unknown gear stays 0, and with gear 0 or
the sequencer disabled the per-gear controls are neutral. Per gear:

- `dragGearRpmLimit` cuts every spark at and above the limit until RPM falls
  below it by `dragGearRpmLimitHyst` (hard limiter, `TorqueReductionOwner::Gear`
  = 7, `gearRpmLimitActive`); 0 disables the limit for that gear.
- `dragGearTimingAdder` is added to the running advance after traction control
  and reported as the Gear timing owner when it retards.
- `dragGearBoostTargetAdder` is added to the closed-loop boost target (after the
  Lua and temperature adjustments; launch boost target mode is not affected).

`dragGear` is also the GPPWM channel "Drag gear" (`GPPWM_DragGear`). Settings:
Drag Gear dialog (menu next to Burnout).

## Traction control by engine acceleration

`EngineAccelTractionControl` (`firmware/controllers/modules/engine_accel_tc/`,
`[tag:engine_accel_tc]`, overview in `engine_accel_tc.h`) limits how fast RPM
rises, without wheel speed sensors. It is off unless `engineAccelTcEnabled`.

- **Measurement**: `engineAccel` comes from the crank teeth (`onEnginePhase`,
  trigger context), not from the RPM sensor: `SensorType::Rpm` changes once per
  720 degrees, so its derivative at the fast callback rate is a staircase whose
  steps exceed any plausibility limit and whose zeros read as no acceleration.
  The time of the first tooth at or after every firing boundary
  (720 / `cylindersCount` degrees) is recorded; at each boundary the speed over
  the last window is compared with the window before it. Windows hold whole
  firings and start on the same tooth, so firing ripple and tooth geometry
  cancel. Even fire engines with an even cylinder count use 360 degrees; any
  non-zero `timing_offset_cylinder` or an odd cylinder count uses 720 degrees,
  because their pattern repeats only every cycle and a 360 degree window would
  read the difference between the two halves as acceleration (tens of
  thousands of rpm/s on a V-twin). A 360 degree window shorter than
  `engineAccelMinWindowMs` also switches to 720 degrees to reduce noise at high
  RPM. `engineAccelWindow` logs the window in use. The cost is latency: about
  one window (12 ms for 360 degrees at 5000 RPM).
- **Filtering and faults**: the fast callback low-pass filters the latest
  sample at `engineAccelFilterHz` (0 = raw). A sample above
  `engineAccelMaxPhysical` (0 = no check) is discarded
  (`engineAccelDiscardCount`); ten consecutive discards latch
  `engineAccelNoiseFault` until the engine stops. No sample for 100 ms (or
  invalid RPM) resets the measurement and releases the reduction.
- **Limit**: `engineAccelLimitTable`, by drag gear (`dragGearFallback` when the
  gear is unknown) and time since launch (`engineAccelLimit`).
- **Reduction** (`engineAccelTcReduction`, 0..200 %): `engineAccelTcP` times the
  excess in 1000 rpm/s plus an integral (`engineAccelTcI` per second) that grows
  above the limit, decays below it and does not wind up while saturated.
  0..100 % removes timing up to `engineAccelTcMaxRetard`; 100..200 % cuts sparks
  up to `engineAccelTcMaxCut` through the torque reduction arbiter
  (`TorqueReductionOwner::EngineAccel` = 8, on the limiter selected by
  `useHardSkipInTraction`, like slip traction control).
- **Gates**: armed only during Run unless `engineAccelTcOutsideRun`; never
  during burnout or with invalid RPM (`engineAccelRpmInvalid`, which also clears
  the derivative). A drag gear change or an active flat shift starts
  `engineAccelShiftBlanking`, during which the reduction is reset
  (`engineAccelTcBlanking`).

With a torque converter that is still slipping (launch and first gear of an
automatic), engine speed is set by the converter more than by the wheels: the
spin start shows as a rise in RPM, but a sustained spin at 100 % slip or more
can leave the engine acceleration near normal. Engine acceleration control is
then a first reaction only; it is effective with a locked driveline (manual
gearbox with the clutch engaged, converter lockup, direct drive), where engine
speed is wheel speed times the ratio. Combine it with passive or active
traction control on converter cars.

Setup: log a few good runs with P and I at 0, fill the limit table with the
logged `engineAccel` plus a margin, then raise P until spin is controlled
without bogging the launch. Settings: Traction Control by Engine Acceleration
(menu next to the slip traction control tables).

## Passive traction control

`PassiveTractionControl` (`firmware/controllers/modules/passive_tc/`,
`[tag:passive_tc]`, overview in `passive_tc.h`) applies a pre-calibrated profile
by time since launch, without comparing wheels. It is off unless
`passiveTcEnabled` and acts only during Run, because it needs t = 0; an
unconfirmed launch (`launchUnconfirmed`) still acts.

- **Tables**, by drag gear (`dragGearFallback` when unknown) and time since
  launch: `passiveTcTimingTable` (timing added; negative removes timing) and
  `passiveTcCutTable` (spark cut %).
- **Target curve** (`passiveTcSource`: Tables only, Engine RPM, Output shaft,
  Both): the speed is compared with `passiveTcCurveRpm` or `passiveTcCurveShaft`
  by time since launch. Above the curve plus `passiveTcBand`, the reduction is
  `passiveTcP` per 100 rpm of excess (Both: the larger excess,
  `passiveTcExcess`). It rises at once and returns at `passiveTcRecoveryRate`
  (%/s; 0 returns at once). 0..100 % removes timing up to `passiveTcMaxRetard`,
  100..200 % cuts sparks up to `passiveTcMaxCut`.
- An invalid output shaft speed disables the shaft curve and sets
  `passiveTcShaftInvalid`; with Both the engine RPM curve continues.
- The table and curve cuts are summed (up to 100 %) and go through the torque
  reduction arbiter (`TorqueReductionOwner::PassiveTraction` = 9, on the limiter
  selected by `useHardSkipInTraction`). A positive timing change
  (`passiveTcTiming`) is added to the running advance; a negative one competes
  with the other traction retards (below).

Boost and throttle by time since launch use the existing blends with the "Time
since launch" axis. The default curves are 25000 rpm, so selecting a curve
source reduces nothing until the curve is filled from a good run. Settings:
Passive Traction Control (by time), next to the other traction control entries.

## Active traction control

`ActiveTractionControl` (`firmware/controllers/modules/active_tc/`,
`[tag:active_tc]`, overview in `active_tc.h`) holds the wheel slip at a target.
It is off unless `activeTcEnabled`; while enabled it replaces the open loop
traction timing and spark skip tables (the ETB drop table stays).

- **Slip**: `activeTcSlip` = (ratio - 1) x 100 from `WheelSlipRatio`, or
  (1 / ratio - 1) x 100 with `activeTcSlipInverted` (ratio wired undriven /
  driven). An invalid or non-finite ratio, or 0 when inverted, sets
  `activeTcSlipInvalid` and disables the controller.
- **Target**: `activeTcTargetTable` by drag gear (`dragGearFallback` when
  unknown) and vehicle speed, scaled by the Lua knob `setTractionKnob(0..100)`
  (`activeTcKnob`, 100 after a script reload).
- **Reduction** (0..200 %): `activeTcP` x error + an integral (`activeTcI` per
  second, decays below the target, no wind-up while saturated) + `activeTcD` per
  100 %/s of slip rise. It rises at once and returns at `activeTcRecoveryRate`.
  0..100 % removes timing up to `activeTcMaxRetard`, 100..200 % cuts sparks up to
  `activeTcMaxCut` through the arbiter (`TorqueReductionOwner::ActiveTraction` =
  10, the limiter selected by `useHardSkipInTraction`).
- **Gates**: only during Run unless `activeTcOutsideRun`; never during burnout;
  vehicle speed must be valid and at least `activeTcMinSpeed`
  (`activeTcBelowMinSpeed`). Engine acceleration and passive traction control
  cover standstill and sensor faults; with them enabled the strongest request
  wins (see Combining the traction controls).

The vehicle speed used for the target axis and minimum speed is `VehicleSpeed`;
with a gearbox speed sensor on a rear-drive car that is a driven-wheel speed.
Fuel cut and throttle/boost steps of the intervention ladder are not
implemented. Settings: Active Traction Control (closed loop slip), next to the
other traction control entries.

## Combining the traction controls

Engine acceleration, passive and active traction control can be enabled
together; all three react to the same tyre spin, so the strongest wins
(`[tag:drag_traction_max]`, `torque_reduction_arbiter.h`): the spark cut is the
largest of the three requests and the timing retard the largest of the three
retards (a negative `passiveTcTiming` counts as a retard). Summing would cut
twice for one spin. The legacy slip-table traction control still adds on top.

The intended combination is passive plus active: the passive table removes
torque from t = 0, when wheel speeds cannot measure slip yet (below
`activeTcMinSpeed` the front wheel gives no useful speed, and the launch hit
spins the tyre in the first 0.1 s), and the closed loop corrects what the table
did not anticipate, such as a track with less grip than the calibration run.
Calibrate the passive table slightly early: it has to remove torque before the
spin it prevents, not when the spin of a reference run was seen.

## TunerStudio menu

`[tag:drag_menu]` The "Drag Race" menu (`top_level_menu.ini`, shown with
`ts_show_rolling_launch`) lists the run in the order the driver uses it:
Drag Dashboard (live gauges plus state, launch boost, gear limit and the owner
of the current spark cut and timing retard), Checklist and Faults, Run
Sequence, Burnout, Launch Control, Rolling Launch, the passive time tables,
Drag Gear, Flat Shift, the two closed-loop traction controls and Run Log. The
settings dialogs are defined once in `tunerstudio.template.ini` and stay
reachable from the Advanced and controller menus. `dragStateList` and
`torqueOwnerList` in the template must follow `drag_state_e` and
`TorqueReductionOwner`. The Run Sequence dialog is the only place the launch
detection, confirmation and run-end settings appear.

## Run log

With `sdLogDuringDragRun` the SD card logs from burnout to the end of the run,
whatever the conditional logging settings, at `sdCardDragLogFrequency` (default
100 Hz); see `[tag:sd_log_drag]` in `docs/AI/sd_card_logging.md`.

## Memory budget

[tag:drag_ccm_budget] On STM32F4 the settings container (`persistentState`) and `Engine`
(which holds every drag module) are placed in the 64 KB CCM by default (`CCM_OPTIONAL`,
`PERSISTENT_LOCATION`). Static data that does not fit makes the link fail at `.heap_ccm`.
Whatever static data leaves free in CCM and main SRAM becomes the Lua heap
(`luaHeapInit()`), so every byte the drag modules take is a byte less for Lua scripts. Keep
the drag state and settings small:

- `EngineAccelTractionControl::BoundarySample` stores the low 32 bits of the tick (8 bytes a
  sample); it is the largest part of the module state.
- Arrays (tables, curves, per-gear values) live in `persistent_config_s` through the
  `*_tables.txt` includes and are read as `config->`. Fields of `engine_configuration_s` have
  a second copy in main SRAM (`activeConfiguration`, used to detect hardware changes), so a
  table there costs its size twice.
- Drag time axes are bytes of 0.05 s (up to 12.75 s; later times hold the last column), the
  engine acceleration limit is a byte of 100 rpm/s and the passive RPM targets are bytes of
  100 rpm on 8 points.
- Module members are grouped by size to avoid alignment padding; intervals that are refreshed
  every update (passive and active TC `m_prevNt`) keep only the low 32 bits of the tick.

`EFI_DRAG_RACE` (default `TRUE`, needs `EFI_LAUNCH_CONTROL`) compiles the five drag modules
(burnout, sequencer, engine accel, passive and active TC) and their call sites in or out. It
also guards the Drag Race menu entries, the drag dialogs, indicators and gauge categories
(`@@if_EFI_DRAG_RACE`), so a board without the RAM declares `#define EFI_DRAG_RACE FALSE` in
its `prepend.txt`; `firmware/Makefile` (`INI_GUARD_FLAGS`) lifts it into DDEFS so the firmware
and the .ini agree. The settings stay in the configuration (same layout on every board);
launch control, rolling launch, flat shift, the launch cut modes and launch boost remain.
The Lua functions `setBurnoutTrigger`, `setDragGear`, `setTractionKnob` and `setDragLaunch`
are not registered without it.

## Tests

`unit_tests/tests/test_drag_sequencer.cpp` covers staging, release with and
without debounce, blips, confirmation, false start, invalid speed, the end-of-run
conditions, a stuck input and its speed fallback, the speed and Lua sources with
and without staging, engine stop and the GPPWM channel.
`unit_tests/tests/test_burnout.cpp` covers the RPM limiter and its hysteresis,
the refusals (coolant, speed, stuck input), the speed, time and EGT exits with
the release latch, timing/fuel/traction while active, the sequencer state and
the Lua reload. `unit_tests/tests/test_drag_gear.cpp` covers the detected-gear
confirmation, the shift counter (flat shift, RPM drop, interval, cap, Run only),
the fallback gear, the Lua source and reload, the per-gear RPM limit through the
arbiter, the timing and boost target adders and the GPPWM channel.
`unit_tests/tests/test_engine_accel_tc.cpp` covers the default, the Run gate,
retard then cut, the arbiter channels, the integral, the gear/time limit and
the fallback gear, shift blanking, the noise fault, invalid RPM and burnout.
`unit_tests/tests/test_passive_tc.cpp` covers the default, the Run gate, the
tables by gear and time with the fallback gear, the arbiter and timing, the
engine RPM curve and band, summed cuts, the recovery rate, the output shaft
curve with an invalid shaft, and an unconfirmed launch.
`unit_tests/tests/test_active_tc.cpp` covers the default, the Run gate, retard
then cut, the combination with passive traction control, the inverted ratio,
invalid slip and low or invalid speed, the target
by gear and speed with the Lua knob and reload, the integral and derivative,
the recovery rate, replacing the open loop tables through the arbiter, and
burnout.
