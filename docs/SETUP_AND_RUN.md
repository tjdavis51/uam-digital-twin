# Setup and running experiments

Run the simulation inside the Ubuntu VM. The current working copy is
`~/dev/uam-runtime-test`; the older `~/dev/UAM_Digital_Twin` folder is not the
updated testing copy. The Mac copy is `/Users/tjdavis/Lab/UAM_Digital_Twin`.

The instructions below use the existing VM. If you installed the project
elsewhere, replace the project path in each terminal command.

## Build before running

From a VM terminal:

```bash
cd ~/dev/uam-runtime-test
./scripts/build_project.sh
```

This builds the project packages into `install/project`. Run it after changing
C++ code, message definitions, or the experiment YAML. It does not rebuild PX4.

## Start the five terminals

Start one copy of each program, in this order. Leave each terminal running.
Use a normal VM desktop terminal for Terminal 2 so Gazebo can display its window.

### Terminal 1 — communication bridge

```bash
cd ~/dev/uam-runtime-test
./scripts/run_dds_agent.sh
```

This starts the Micro XRCE-DDS Agent on UDP port 8888. It carries telemetry and
commands between PX4 and ROS 2. It does not calculate control commands.

### Terminal 2 — PX4 and Gazebo

Close any old simulation instance first.

```bash
cd ~/dev/uam-runtime-test
unset HEADLESS
./scripts/run_px4_sitl.sh
```

PX4 runs the flight-controller software; Gazebo simulates the X500 aircraft and
its sensors. The Gazebo window should open. Keep the simulation playing at
normal speed.

In this terminal, wait for the `pxh>` prompt. Press Enter if log output has
hidden it, then enter these commands one at a time:

```text
param set COM_OBL_RC_ACT 4
param set COM_RCL_EXCEPT 4
param set COM_OF_LOSS_T 1
param set MPC_THR_HOVER 0.727
```

These are PX4 console commands, not Linux commands. They select landing after
offboard loss, allow offboard operation without an RC connection, and set the
tested one-second offboard-loss timeout.

The hover value is calibrated for this VM's X500. Its original 0.60 setting
caused descent when switching to acceleration control. Do not copy 0.727 to
the real UAM or add gravity to the PD output to compensate.

### Terminal 3 — ground-station presence

Keep QGroundControl closed for this walkthrough.

```bash
cd ~/dev/uam-runtime-test
~/venvs/px4/bin/python tests/sitl_ground_station.py
```

Wait for `Headless SITL GCS heartbeat active`. This small program supplies the
MAVLink ground-station heartbeat expected by PX4's preflight checks. It never
arms or commands the drone. “Headless” describes this program, not the Gazebo
window. It uses localhost UDP 14550; do not run another program on that port.

### Terminal 4 — your controller and adapters

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
source install/project/setup.bash
ros2 launch uam_control experiment.launch.py enable_flight:=true
```

The three source commands make ROS, the PX4 message packages, and this project
available in this terminal. The launch starts three nodes:

- The state adapter validates PX4 telemetry and converts it to project conventions
- The controller samples your trajectory and computes PD acceleration
- The command adapter checks and converts commands before forwarding them to PX4

Starting these nodes does not arm the drone. Omitting `enable_flight:=true`
leaves flight output disabled.

### Terminal 5 — execute and record a flight

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
source install/project/setup.bash
python3 scripts/run_experiment.py --execute-sitl --hold-only
```

Watch Gazebo. The drone should arm, rise about one meter using PX4 position
control, switch to your PD controller, verify a settled hold, then land and
disarm. Wait for `Landed and disarmed`.

To run the moving trajectory, leave Terminals 1–4 running and enter this in
Terminal 5:

```bash
python3 scripts/run_experiment.py --execute-sitl
```

This adds a 0.5-meter move along the ENU x axis over six seconds, followed by
endpoint settling and landing. Zoom the camera toward the drone to see the
small movement. The Python script coordinates these steps and starts recording;
the C++ controller calculates the continuous control commands.

## Stop or repeat

After `Landed and disarmed`, you can run another experiment in Terminal 5.
To finish, press Ctrl+C in Terminals 4, 3, 2, and 1.

During a run, Ctrl+C in Terminal 5 enters the runner's landing cleanup path.
Leave PX4 and the other processes running while it attempts to confirm landing.
From another terminal with the same three ROS setups sourced, an explicit
landing request is:

```bash
ros2 service call /uam/adapter/land std_srvs/srv/Trigger '{}'
```

A successful service response means the request was accepted, not that the
aircraft has already landed. If a node faults, inspect its log and confirm
landing before restarting Terminal 4.

## Change the experiment

Edit `experiments/sitl_x500.yaml`. The main settings are `kp`, `kv`, `axis`,
`displacement_m`, and `duration_s`. Axis 0 is x, 1 is y, and 2 is z. The file also
contains workspace bounds, acceleration limits, and timeouts.

Rebuild with `./scripts/build_project.sh`, then restart Terminal 4. The runner
compares the actual node settings with its YAML and refuses a mismatch.

For a separate configuration, supply the same absolute filename to both:

```bash
ros2 launch uam_control experiment.launch.py enable_flight:=true config:=/absolute/path/experiment.yaml
python3 scripts/run_experiment.py --execute-sitl --config /absolute/path/experiment.yaml
```

## Inspect results and check the system

Each attempt prints its saved directory under `~/bags`. It contains the ROS
bag, configuration, manifest, events, recorder log, and tracking CSV. A PX4
parameter snapshot is copied when available. PX4 ULogs remain under
`~/dev/PX4-Autopilot/build/px4_sitl_default/rootfs/log`.

Replace RUN_ID with the directory name printed by the runner:

```bash
python3 analysis/plot_run.py ~/bags/RUN_ID
ros2 bag info ~/bags/RUN_ID/bag
```

The plot command creates `tracking.png` and `summary.json`. The CSV uses latest
received samples for quick inspection; use the bag's sequence identifiers for
precise analysis.

Useful commands in a sourced ROS terminal:

```bash
ros2 node list
ros2 topic echo /uam/adapter/status --once
ros2 topic echo /uam/controller/status --once
ros2 topic echo /uam/state --once
```

For automated checks:

```bash
./scripts/test_workbench.sh -DUAM_REQUIRE_ALGORITHMS=ON
cmake -S tests -B build/runtime-tests
cmake --build build/runtime-tests
ctest --test-dir build/runtime-tests --output-on-failure
ROS_DOMAIN_ID=93 python3 tests/test_ros_runtime.py
```

The first two suites also work on the Mac. The ROS tests require the VM and
sourced overlays; domain 93 isolates their synthetic messages from the normal
domain 0 simulation.

If a package is missing, check that you are in the updated project folder and
have sourced all three setup files. If Gazebo does not appear, check that
`HEADLESS` is unset and that no old headless instance is still running.
If arming fails, inspect PX4's console and the ground-station heartbeat rather
than disabling preflight checks.

## Setup on a fresh Ubuntu machine

Skip this section on the existing VM. On Ubuntu 24.04, place a checkout of this
repository in your chosen project folder and run these commands from its root:

```bash
./setup/bootstrap_ubuntu.sh
./scripts/build_all.sh
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
sudo apt-get install -y python3-matplotlib
./scripts/build_project.sh
./scripts/validate_static.sh
```

Bootstrap installs the platform dependencies and pinned third-party sources.
If it changes group membership, log out and back in before building.
`build_all.sh` builds the support workspace and PX4; `build_project.sh` builds
our own packages. Default dependency paths and revision pins live in
`config/versions.env`. Use those pins rather than mixing arbitrary PX4 and
message-package versions.
