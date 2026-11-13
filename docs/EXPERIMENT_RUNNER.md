# Adding and running trajectory sequences

One controller node, launch file, and runner serve both SITL and hardware. The numerical PD controller and trajectory mathematics remain in `uam_core`. The controller samples one active `Trajectory` at 50 Hz; Python requests segments and monitors progress.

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

Displacements are world-frame ENU meters, not aircraft-relative directions. Each move starts at the preceding planned endpoint. All three axes share quintic timing, so a move is a straight line with zero starting and ending velocity and acceleration. Yaw remains the heading captured at the initial PD hold. A hold retains the preceding endpoint. Durations must be positive.

The runner establishes the existing PX4 position-controlled takeoff, captures an initial PD hold, then executes these segments. Before each segment and after its reference completes, it requires two continuous seconds within 0.15 m of the target and below 0.2 m/s. The controller keeps publishing the endpoint while the runner checks settling. These settling intervals add time beyond the segment durations. The runner then requests landing at the last endpoint; return-to-start must be an explicit move.

`experiment_runner.ros__parameters` contains `settling_timeout_s` and `maximum_tracking_error_m`. Controller parameters contain gains, not trajectory geometry. Sequence dictionaries live outside `ros__parameters`, because ROS parameters cannot represent a list of dictionaries. The launch file passes only the node parameters to ROS.

Legacy hold/smooth_axis profiles are translated into the same sequence execution path. Do not mix legacy geometry or initial/final hold settings with a new `segments` list. `/uam/controller/run` has been replaced by `/uam/controller/start_segment`.

## Validate and run

Check configuration without ROS or aircraft interaction:

```bash
python3 scripts/run_experiment.py --config experiments/sitl/06_move_xyz.yaml --check-config
```

This prints the segments and checks types, finite values, durations, vector peak speed, horizontal acceleration magnitude, and vertical acceleration. All absolute path endpoints are checked when the takeoff origin is known, before arming, and again when the PD hold is captured. Endpoint checks cover these straight paths; future curved paths need their own whole-path bounds validation.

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

Changing only `segments` does not require rebuilding or restarting the nodes. The runner sends the new geometry in service requests. Changing gains, limits, or adapter parameters requires restarting the launch; the runner verifies those running parameters before flight. Keep using the same profile for launch and runner to avoid confusion.

## What the ROS interface means

`/uam/controller/hold` captures the initial reference and rejects recapture while active. `/uam/controller/stop` stops command publication; it does not issue a landing command. The runner handles landing through the adapter separately.

`/uam/controller/start_segment` accepts a unique segment ID, `hold` or `smooth_move`, the current estimator frame epoch, an absolute endpoint, and a duration. The controller rejects an unfinished predecessor, invalid frame, unsettled aircraft, invalid endpoint, or excessive planned speed/acceleration. Rejection leaves the existing reference running. The runner treats rejection as an experiment failure and follows its existing abort path.

`/uam/reference` carries the segment ID, type, duration, elapsed time, and `segment_complete`. Completion means the reference finished, not that the aircraft arrived. A delayed reference from a different segment cannot complete the current segment. Frame resets, stale state, stale commands, and pilot takeover retain the existing fault behavior.

## Recordings and future extensions

Each run saves its input configuration, resolved absolute plan, source hashes, segment events, ROS bag, and tracking CSV under `~/bags/sitl` or `~/bags/hardware`. The bag provides reference segment IDs and exact message associations; the CSV remains a convenient sampled view.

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
| `04_move_z.yaml` | [0, 0, 0.1] m | reverse move |
| `05_move_xy.yaml` | [0.2, 0.1, 0] m | reverse move |
| `06_move_xyz.yaml` | [0.2, 0.1, 0.1] m | reverse move |

Each moving profile holds 3 seconds, moves for 6 seconds, holds 2 seconds, returns over 6 seconds, then holds 3 seconds. Settling checks add time. All new hardware profiles start uncommissioned; review them using `HARDWARE_VALIDATION.md` before flight. The 0.5 m hardware takeoff and 1 m SITL takeoff are relative rises, not absolute heights above the floor.

Prior sequence validation completed hold and XYZ out-and-back in the VM on November 10. Historical run IDs and original configurations remain in recordings; they are evidence, not current profile names.
