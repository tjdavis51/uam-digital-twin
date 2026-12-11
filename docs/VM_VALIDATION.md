# Validate the shared runner in the Ubuntu VM

Run these two experiments yourself: first the hold regression, then the XYZ out-and-back sequence. These tests validate sequencing and integration with PX4. The X500 is a temporary fixture, not a physical model of the UAM.

The current VM is `tj-davis@192.168.64.3`. The updated project is `~/dev/uam-runtime-test`, not the older `~/dev/UAM_Digital_Twin` folder. Open the five terminals below inside the VM. Terminal 2 must be a VM desktop terminal so Gazebo can show its window.

Keep the physical UAM flight stack stopped during these tests. Do not source the hardware PX4 1.16 overlay in the VM. These commands use the simulator's `~/ros2_px4_ws` overlay.

## Build and check the configurations

The project was built after syncing. After further edits, rebuild while no experiment is running:

```bash
cd ~/dev/uam-runtime-test
./scripts/build_project.sh
python3 scripts/run_experiment.py --config experiments/sitl/01_hold.yaml --check-config
python3 scripts/run_experiment.py --config experiments/sitl/06_move_xyz.yaml --check-config
```

Both checks should report a valid SITL configuration. They do not start ROS nodes or fly anything. Before starting, close old simulation/control processes rather than launching duplicates.

## Terminal 1 — PX4/ROS communication

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
./scripts/run_dds_agent.sh
```

Leave it running. This agent uses UDP port 8888 for SITL; do not use the physical aircraft's serial-agent command.

## Terminal 2 — visible PX4/Gazebo simulation

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
unset HEADLESS
./scripts/run_px4_sitl.sh
```

Wait for Gazebo and the PX4 `pxh>` prompt. Keep the simulation playing at normal speed. In the PX4 prompt, enter these previously tested X500 settings individually:

```text
param set COM_OBL_RC_ACT 4
param set COM_RCL_EXCEPT 4
param set COM_OF_LOSS_T 1
param set MPC_THR_HOVER 0.727
```

These settings are only for this simulator. They allow operation without a physical RC and select landing on Offboard loss. The hover-thrust value belongs to this VM's X500; never copy it to the physical UAM.

## Terminal 3 — simulated ground-station heartbeat

Keep QGroundControl closed for this walkthrough so it does not compete for the same MAVLink port.

```bash
cd ~/dev/uam-runtime-test
~/venvs/px4/bin/python tests/sitl_ground_station.py
```

Expect `Headless SITL GCS heartbeat active`. This program supplies presence only; it does not arm or fly the vehicle.

## Terminal 4 — controller stack for the hold regression

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
source install/project/setup.bash
ros2 launch uam_control experiment.launch.py \
  backend:=sitl \
  config:=$PWD/experiments/sitl/01_hold.yaml \
  enable_flight:=true
```

This starts the state adapter, controller and SITL command adapter. The adapter permits commands but waits idle until the runner begins. Leave this terminal running.

## Terminal 5 — run the hold regression

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
source install/project/setup.bash
python3 scripts/run_experiment.py \
  --config experiments/sitl/01_hold.yaml \
  --execute-sitl
```

This initiates the simulated flight. Expect a rise of approximately 1 m relative to the starting position, two seconds of settled PX4 position hover, a three-second trajectory hold plus segment settling intervals, then landing and disarming. Watch for:

```text
plan_validated
PX4 position hover established
px4_hover_settled
segment_started: 1 hold ...
segment_reference_complete: 1
segment_settled: 1
landing_requested
landed_and_disarmed
```

Service-response messages appear between these events. The runner prints the saved run directory when it finishes. Do not continue to the moving test if this run aborts or the trajectory tracking visibly behaves poorly; save the error and run directory first.

## Switch to XYZ sequence validation

After touchdown, disarming and runner exit, keep terminals 1–4 running. The numbered SITL profiles share node parameters, so switching their segment lists needs no restart. If you change gains, limits, or other node parameters, restart terminal 4 with the matching profile first.

In terminal 5:

```bash
python3 scripts/run_experiment.py \
  --config experiments/sitl/06_move_xyz.yaml \
  --execute-sitl
```

The runner verifies node parameters against the chosen profile. Segment geometry is sent in requests, so it does not have to match the file originally used to launch the nodes.

Expect the same 1 m takeoff, then a 3-second hold, a `[0.2, 0.1, 0.1]` m move over 6 seconds, a 2-second hold, the reverse move over 6 seconds, and a 3-second final hold. Settling checks add time between segments. It lands near the initial hold location.

World XYZ uses the normalized ENU frame. Each move is relative to the preceding planned endpoint, not a fresh measured position. Look for `segment_started`, `segment_reference_complete`, and `segment_settled` for each of the five segments. Position and velocity must settle before the next begins.

Only vehicle/node settings require restarting terminal 4. Later edits to just `segments` can be tested by rerunning terminal 5 after landing; the runner sends geometry through the new service. Rebuild and restart all project nodes once for this interface migration, since `TrajectoryReference` has new fields and `StartSegment` is a new service.

## What counts as a successful validation

Both runs should finish with `landed_and_disarmed` and `"outcome": "completed"` in their manifests. There should be no unexpected mode changes, estimator-reset faults, reference timeouts or recording failures. The moving run should visibly progress smoothly, hold its endpoint and land there.

The full ROS bag is the timing/sequence record. `tracking.csv` is a convenient sampled view: `x/y/z` are estimated position, `rx/ry/rz` are reference position, and `saturated` indicates acceleration limiting. For the moving run, reference XYZ should change by `[0.2, 0.1, 0.1]` m and then return. Compare actual/reference curves and look for persistent error or saturation; merely finishing without an abort is not proof of good tracking. The default SITL abort threshold is 0.5 m, so it is not a stringent tracking score for a 0.2 m move.

Each attempt is saved under `~/bags/sitl/<run_id>/` with the configuration, manifest, CSV, recorder log and bag. Keep both run folders and any video. The test does not validate physical thrust calibration, RC takeover or the real aircraft's stability.

## Stop, abort or report a problem

During a simulated run, Ctrl+C in terminal 5 enters its landing cleanup. Keep terminals 1–4 running while it attempts to land. If the runner reports a fault, preserve the traceback and run directory; do not immediately retry or disable checks to make it proceed.

Once landed and disarmed, stop terminals 4, 3, 2 and 1 with Ctrl+C. A fresh simulation restart is appropriate after a failed attempt. Do not restart the controller stack while the simulated vehicle is airborne.

To copy recordings onto the Mac, run this in a Mac terminal outside SSH:

```bash
mkdir -p ~/Lab/UAM_Digital_Twin/bags/vm-validation
rsync -av tj-davis@192.168.64.3:bags/sitl/ ~/Lab/UAM_Digital_Twin/bags/vm-validation/
```

The `bags` folder is ignored by Git. Supply the two run directory names and any fault messages when reviewing results before moving to disarmed Pi validation.

## Tracking-mode regression checks before simulated flight

Rebuild all project packages because the project reference and diagnostic messages changed. Keep PX4/agent stopped for these synthetic tests; they do not use a plant:

```bash
ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 python3 tests/test_ros_runtime.py
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 python3 tests/test_hardware_adapter.py
```

These exercise both feedback modes, nonzero reference derivatives, frame conversion, mode mismatch, stale references, invalid bounds, frame resets, battery loss/warnings and pilot takeover. Then use the normal simulator workflow above, first `01_hold.yaml`, then `02_move_x.yaml`. Confirm adapter phase `tracking`, finite PX4 position/velocity/acceleration setpoints and `OffboardControlMode.position=true`. There should be no external PD command samples in this mode. Inspect desired versus actual position and the final run outcome before advancing. Local Mac checks do not replace these ROS executable tests.

## November 12 PX4 tracking validation

All four packages built successfully. The six numerical tests, runner/helper checks, four ROS runtime tests, and nine synthetic hardware-adapter tests passed. The latter exercise software with synthetic telemetry; they do not validate the physical aircraft.

Headless X500 flights used the existing PX4 settings, with isolated ROS domain 96 and DDS port 8896. All three completed landing and disarming:

| Experiment | Run ID | RMS tracking error X / Y / Z |
| --- | --- | --- |
| hold | `20261112_200254_93158141` | 1.06 / 0.98 / 0.74 cm |
| X out-and-back | `20261112_200341_7a7f4105` | 1.53 / 1.19 / 0.69 cm |
| XYZ out-and-back | `20261112_200709_b1e09694` | 1.26 / 1.59 / 1.98 cm |

These are quick latest-sample CSV tracking metrics, not publication-grade synchronized analysis. Recorded tracking intervals had finite position, velocity, and acceleration setpoints, position-mode heartbeats, and zero external-PD command messages. Battery telemetry was recorded.

The initial XYZ attempt, `20261112_200504_e7f4bf59`, was rejected before arming because PX4 reported an unhealthy simulated battery after the earlier runs. Restarting the simulator restored the simulated battery and the retry passed. Keep readiness checks enabled; restart a depleted simulation rather than bypassing them.

Recordings are saved under `~/bags/px4-tracking-validation` in the VM and `bags/px4-tracking-validation` in the Mac repository. The VM battery topic selection and a synthetic-test callback backlog were corrected during validation. Hardware sync, its PX4 1.16 build, disarmed checks, and flight validation are the next stage.

## Experiment coordinates

Current profiles explicitly set `trajectory_frame: lab_frd`. Displacements and workspace bounds in these YAML files use the lab's X/right-handed Y/Z-down axes. A positive X displacement follows the lab +X marking; positive Z moves downward. The Z and XYZ example flights use negative Z displacement to climb. `takeoff_height_m` remains a positive upward distance, independent of this coordinate choice.

The launch file and runner share one conversion helper. Internally, project ENU coordinates are `[lab_y, lab_x, -lab_z]`; `/uam/state`, `/uam/reference`, node parameters, and the existing tracking CSV/plots remain in that internal frame. The manifest records the input frame and includes `lab_start`/`lab_endpoint` beside every internal segment endpoint. Original YAML is saved with the run. `project_enu` remains available explicitly for older-style experiments; missing frame declarations are rejected.

Restart the launch after this update; no in-flight frame changes are supported. With output disabled, verify that a lab +X reference increases internal `/uam/reference.position.y`, lab +Y increases internal X, and upward motion increases internal Z. The physical workspace limits have not changed, although their YAML ordering and Z signs have. Direct segment-service requests still use project ENU.
