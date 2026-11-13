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

This initiates the simulated flight. Expect a rise of approximately 1 m relative to the starting position, two seconds of settled PX4 position hover, three seconds of PD hold, then landing and disarming. Watch for:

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

Service-response messages appear between these events. The runner prints the saved run directory when it finishes. Do not continue to the moving test if this run aborts or the transition into PD visibly behaves poorly; save the error and run directory first.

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
