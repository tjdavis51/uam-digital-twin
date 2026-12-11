# Adding and running trajectory sequences

One controller node, launch file, and runner serve both SITL and hardware. The numerical PD controller and trajectory mathematics remain in `uam_core`. The controller samples one active `Trajectory` at 50 Hz; Python requests segments and monitors progress.

## Choose the feedback owner

Every experiment requires one top-level setting:

```yaml
tracking_mode: px4_tracking
```

The launch file applies this to the controller and command adapter, and the runner checks both actual values before flight. Restart the launch when changing mode. `px4_tracking` forwards position, velocity, acceleration feedforward, yaw and yaw rate, leaving PX4 feedback active. `external_pd` uses our unchanged PD and forwards only acceleration/yaw. Do not place this selection inside `ros__parameters` or combine both feedback paths.

The supplied profiles now use `px4_tracking`. The C++ executables retain `external_pd` as their direct-start default for existing node-level tools, so always use the launch file and explicit profile for experiments. Old profiles need the top-level mode and the adapter battery settings shown in current profiles before the runner will accept them.

Hardware additionally requires `battery_id`, `battery_timeout_s`, and `minimum_battery_remaining` in command-adapter parameters. Current profiles use battery 1, a two-second timeout, and a 0.25 minimum remaining fraction. Missing/unknown charge, disconnected packs, active warnings, faults, or stale telemetry block preparation. During takeoff or tracking they request landing while respecting PX4/operator takeover. SITL does not require physical battery telemetry. These settings are screening thresholds, not evidence of sufficient battery current capability.

Messages changed in this revision: rebuild all project packages and restart all project nodes before testing. The implementation passed local checks and Ubuntu VM validation on November 12, including hold, X out-and-back, and XYZ out-and-back flights. Hardware validation remains pending.

## Make an experiment

Copy a profile for the intended vehicle, keep its gains, bounds, and adapter settings, and edit its top-level `segments` list:

```yaml
segments:
  - type: hold
    duration_s: 3.0
  - type: smooth_move
    displacement_m: [0.2, 0.1, 0.0]
    duration_s: 6.0
  - type: hold
    duration_s: 3.0
```

Displacements use the explicitly declared trajectory_frame, not aircraft-relative directions. Current profiles use lab_frd (lab X/Y, Z down). Each move starts at the preceding planned endpoint. All three axes share quintic timing, so a move is a straight line with zero starting and ending velocity and acceleration. Yaw remains the heading captured at the initial hold reference. A hold retains the preceding endpoint. Durations must be positive.

The runner establishes the existing PX4 position-controlled takeoff, captures an initial hold reference, then executes these segments. Before each segment and after its reference completes, it requires two continuous seconds within 0.15 m of the target and below 0.2 m/s. The controller keeps publishing the endpoint while the runner checks settling. These settling intervals add time beyond the segment durations. The runner then requests landing at the last endpoint; return-to-start must be an explicit move.

`experiment_runner.ros__parameters` contains `settling_timeout_s` and `maximum_tracking_error_m`. Controller parameters contain gains, not trajectory geometry. Sequence dictionaries live outside `ros__parameters`, because ROS parameters cannot represent a list of dictionaries. The launch file passes only the node parameters to ROS.

Legacy hold/smooth_axis profiles are translated into the same sequence execution path. Do not mix legacy geometry or initial/final hold settings with a new `segments` list. `/uam/controller/run` has been replaced by `/uam/controller/start_segment`.

## Validate and run

Check configuration without ROS or aircraft interaction:

```bash
python3 scripts/run_experiment.py --config experiments/sitl/06_move_xyz.yaml --check-config
```

This prints the segments and checks types, finite values, durations, vector peak speed, horizontal acceleration magnitude, and vertical acceleration. All absolute path endpoints are checked when the takeoff origin is known, before arming, and again when the hold reference is captured. Endpoint checks cover these straight paths; future curved paths need their own whole-path bounds validation.

After building and sourcing the appropriate ROS overlay, launch:

```bash
ros2 launch uam_control experiment.launch.py backend:=sitl \
  config:=$PWD/experiments/sitl/06_move_xyz.yaml enable_flight:=true
```

With the simulator and agent running as described in `VM_VALIDATION.md`, execute:

```bash
python3 scripts/run_experiment.py \
  --config experiments/sitl/06_move_xyz.yaml --execute-sitl
```

For hardware, use its separate build/message overlay and hardware profile, following `HARDWARE_VALIDATION.md`. The commissioning gate and explicit `--execute-hardware` flag remain required. This refactor has not itself commissioned a new physical flight.

Changing only `segments` does not require rebuilding or restarting the nodes. The runner sends the new geometry in service requests. Changing tracking mode, gains, limits, or adapter parameters requires restarting the launch; the runner verifies those running parameters before flight. Keep using the same profile for launch and runner to avoid confusion.

## What the ROS interface means

`/uam/controller/hold` captures the initial reference and rejects recapture while active. `/uam/controller/stop` stops command publication; it does not issue a landing command. The runner handles landing through the adapter separately.

`/uam/controller/start_segment` accepts a unique segment ID, `hold` or `smooth_move`, the current estimator frame epoch, an absolute endpoint, and a duration. The controller rejects an unfinished predecessor, invalid frame, unsettled aircraft, invalid endpoint, or excessive planned speed/acceleration. Rejection leaves the existing reference running. The runner treats rejection as an experiment failure and follows its existing abort path.

`/uam/reference` carries the segment ID, type, duration, elapsed time, and `segment_complete`. Completion means the reference finished, not that the aircraft arrived. A delayed reference from a different segment cannot complete the current segment. Frame resets, stale state, stale commands, and pilot takeover retain the existing fault behavior.

## Recordings and future extensions

Each run records its tracking mode and zero learned correction, and saves its input configuration, resolved absolute plan, source hashes, segment events, ROS bag, and tracking CSV under `~/bags/sitl` or `~/bags/hardware`. The bag provides reference segment IDs and exact message associations; the CSV remains a convenient sampled view.

A new experiment composed of existing segments needs only YAML and targeted validation. A new trajectory shape needs a `Trajectory` implementation, configuration validation, and a controller factory branch. Curves may need additional request fields and analytic path checks. Continuous moving transitions are not supported yet; represent a future blended path as one trajectory so C++ owns its timing rather than relying on Python service latency.

## Match testing to the change

```bash
./scripts/test_sequences.sh
```

This runs the core acceptance tests and ROS-free sequence tests (Python needs PyYAML). On Ubuntu, after sourcing the built project:

```bash
ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 python3 tests/test_ros_runtime.py
```

The ROS tests use synthetic state in an isolated domain and do not connect to an aircraft. They check segment transitions, rejection, endpoint continuity, and watchdog behavior. Configuration-only edits still need plan validation, a short SITL check, and normal hardware preflight. New trajectory math or interface/lifecycle changes need the relevant numerical and integration tests. Automated checks reduce repeated manual debugging; they do not establish physical flight readiness.

## Available experiment series

Matching profiles live in `experiments/sitl/` and `experiments/hardware/`. They share segment definitions, while keeping takeoff height, limits, and commissioning specific to the vehicle.

| Name | Outward displacement | Return |
|---|---|---|
| `01_hold.yaml` | none, hold 3 seconds | not needed |
| `02_move_x.yaml` | [0.2, 0, 0] m | reverse move |
| `03_move_y.yaml` | [0, 0.2, 0] m | reverse move |
| `04_move_z.yaml` | [0, 0, -0.1] m | reverse move |
| `05_move_xy.yaml` | [0.2, 0.1, 0] m | reverse move |
| `06_move_xyz.yaml` | [0.2, 0.1, -0.1] m | reverse move |

Each moving profile holds 3 seconds, moves for 6 seconds, holds 2 seconds, returns over 6 seconds, then holds 3 seconds. Settling checks add time. All new hardware profiles start uncommissioned; review them using `HARDWARE_VALIDATION.md` before flight. The 0.5 m hardware takeoff and 1 m SITL takeoff are relative rises, not absolute heights above the floor.

Prior sequence validation completed hold and XYZ out-and-back in the VM on November 10. Historical run IDs and original configurations remain in recordings; they are evidence, not current profile names.

In PX4 mode, `/uam/command/requested` and `/uam/command/limited` carry no messages. Inspect `/uam/reference` and `/uam/controller/diagnostics` instead. Diagnostic acceleration and CSV `ax/ay/az` represent trajectory feedforward in this mode, not PX4 feedback output or measured acceleration. Proportional/velocity-feedback terms are zero. The recorded `/fmu/in/trajectory_setpoint` is the actual forwarded NED setpoint; use the onboard ULog for PX4's internal feedback/thrust output. The reserved `learned_acceleration_correction` is explicitly zero; no learned-action subscriber or enabled learning mode exists yet.

## Local implementation checks

Run `./scripts/test_sequences.sh` from the repository root. It checks all six core tests, experiment planning/mode/battery configuration, and the ROS-free frame/reference/battery boundary helpers. Set `UAM_TEST_PYTHON` to a Python interpreter with PyYAML if needed. `python3 tests/test_plot_run.py` additionally exercises old and new CSV schemas and requires matplotlib.

The November 12 implementation passed these local checks, the existing mocap/plot-stream tests, the VM build of all four packages, four ROS runtime tests, and nine synthetic hardware-adapter tests. Hold, X out-and-back, and XYZ out-and-back also completed in SITL; see `VM_VALIDATION.md`. These results do not replace the PX4 1.16 build and disarmed validation on the Pi.

## Experiment coordinates

Current profiles explicitly set `trajectory_frame: lab_frd`. Displacements and workspace bounds in these YAML files use the lab's X/right-handed Y/Z-down axes. A positive X displacement follows the lab +X marking; positive Z moves downward. The Z and XYZ example flights use negative Z displacement to climb. `takeoff_height_m` remains a positive upward distance, independent of this coordinate choice.

The launch file and runner share one conversion helper. Internally, project ENU coordinates are `[lab_y, lab_x, -lab_z]`; `/uam/state`, `/uam/reference`, node parameters, and the existing tracking CSV/plots remain in that internal frame. The manifest records the input frame and includes `lab_start`/`lab_endpoint` beside every internal segment endpoint. Original YAML is saved with the run. `project_enu` remains available explicitly for older-style experiments; missing frame declarations are rejected.

Restart the launch after this update; no in-flight frame changes are supported. With output disabled, verify that a lab +X reference increases internal `/uam/reference.position.y`, lab +Y increases internal X, and upward motion increases internal Z. The physical workspace limits have not changed, although their YAML ordering and Z signs have. Direct segment-service requests still use project ENU.

To plot a saved run in lab coordinates, use `python3 analysis/plot_run.py <run-directory> --frame lab_frd`. This writes `tracking_lab.png` and `summary_lab.json` without modifying the recorded CSV or the default project-frame plot.

## Ground-start anchoring

For a measured fixed layout, opt in under `experiment_runner.ros__parameters`:

```yaml
sequence_anchor: ground_start
anchor_alignment_duration_s: 4.0
```

Without this setting, `sequence_anchor: hover` preserves the existing behavior.
Ground-start mode captures a fresh position while disarmed, landed and settled,
then validates all sequence endpoints relative to that position plus the requested
takeoff rise. Segment displacements are still relative to the previous endpoint;
they do not include the takeoff rise again. Coordinates still use the profile's
`trajectory_frame`, with the usual conversion to internal project ENU.

After takeoff, the controller's hold service captures the measured hover as before.
The runner uses an existing `smooth_move` to blend from that held reference back
to the planned takeoff point, then starts the configured sequence. This correction
can involve all three axes even when the experiment segments are single-axis.
The C++ controller checks its speed and acceleration limits and can reject a
correction that is too fast. The usual flight monitoring remains active.

For example, a requested rise of 0.50 m plus a segment rising 0.09624 m gives a
planned total rise of 0.59624 m, even if measured hover initially settles at 0.53 m.
This fixes reference geometry, not tracking accuracy. Existing 15 cm / 0.2 m/s
settling criteria are unchanged and are not a contact-alignment guarantee.

The adapter still captures its own takeoff target when `prepare` is called; this
runner-only change does not alter that service. Small differences between the
preflight capture and adapter capture are corrected by the alignment segment.
The existing adapter-to-measured-hold handover is unchanged; the new correction
itself uses the continuous quintic trajectory rather than jumping the endpoint.

The manifest records `ground_anchor`, its `frame_epoch`, the takeoff target,
`measured_handover_position`, and the resolved plan. A changed estimator frame
aborts the monitored sequence rather than rebasing the contact coordinates.
The anchor is translation-only: it does not track the target or rotate moves to
match a moved mat. Preserve target placement and heading between runs.

Local runner tests cover drift correction, configuration validation and reset
rejection. ROS/VM and disarmed hardware validation are still required. The token
placement draft opts in, but remains incomplete and uncommissioned; bounded
contact timing and heading checks are separate work.


## Battery charge warning policy

The no-contact demo sets `abort_on_battery_charge_warning: false` and
`minimum_battery_remaining: 0.15`. PX4 charge warnings 1, 2 and 3 are advisory
in our runner and command adapter; reported remaining charge below 15% still
requests landing. This threshold uses PX4's charge estimate, so it does not
remove the effect of voltage sag or estimation errors on that estimate.

Missing/stale telemetry, invalid voltage or charge, disconnected or powering-off
packs, battery faults, and failed/unhealthy/unknown warning codes remain abort
conditions. PX4's own failsafe parameters are unchanged.

The new option defaults to true for other profiles. The older
`abort_on_low_battery_warning` option still exempts only warning 1 when false.
Restart the controller launch after changing policy parameters; both the runner
and adapter must load the same settings.
