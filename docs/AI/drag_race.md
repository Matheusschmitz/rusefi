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
| 1 | Burnout | Reserved, not implemented. |
| 2 | Staged | Launch control is enabled, its activation input is held and latched (`isLaunchLatched`), and the speed is below the Launch speed threshold (`speedCondition`). |
| 3 | Rolling | Reserved, not implemented. |
| 4 | Run | From the detected launch (t = 0) to the end of run. |

The module runs in the fast callback after `LaunchControlBase::update()`, so
t = 0 has fast-callback resolution (about 5 ms), not an input-interrupt
timestamp.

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

## Tests

`unit_tests/tests/test_drag_sequencer.cpp` covers staging, release with and
without debounce, blips, confirmation, false start, invalid speed, the end-of-run
conditions, a stuck input and its speed fallback, the speed and Lua sources with
and without staging, engine stop and the GPPWM channel.
