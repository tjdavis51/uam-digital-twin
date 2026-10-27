# UAM Digital Twin

A C++ PD controller and trajectory generator, connected to PX4 through ROS 2.
The current experiments use PX4 SITL and Gazebo's X500 as a temporary test
aircraft. The real UAM is the intended hardware target; hardware integration
and Simcenter integration remain future work.

[Setup and run guide](docs/SETUP_AND_RUN.md) · [System conventions and interfaces](docs/SYSTEM.md)

## Run on the existing Ubuntu VM

Use `~/dev/uam-runtime-test`, the updated VM copy. Build once before starting:

```bash
cd ~/dev/uam-runtime-test
./scripts/build_project.sh
```

Open five VM terminals and leave each running. Start only one simulation.

**Terminal 1 — PX4/ROS communication**

```bash
cd ~/dev/uam-runtime-test
./scripts/run_dds_agent.sh
```

**Terminal 2 — PX4 and the visible Gazebo simulation**

```bash
cd ~/dev/uam-runtime-test
unset HEADLESS
./scripts/run_px4_sitl.sh
```

At the `pxh>` prompt, enter these tested X500 settings individually:

```text
param set COM_OBL_RC_ACT 4
param set COM_RCL_EXCEPT 4
param set COM_OF_LOSS_T 1
param set MPC_THR_HOVER 0.727
```

Keep Gazebo playing at normal speed. These settings are for this simulator,
not the real aircraft.

**Terminal 3 — ground-station heartbeat**

Keep QGroundControl closed while using this fixture:

```bash
cd ~/dev/uam-runtime-test
~/venvs/px4/bin/python tests/sitl_ground_station.py
```

**Terminal 4 — controller and adapters**

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
source install/project/setup.bash
ros2 launch uam_control experiment.launch.py enable_flight:=true
```

**Terminal 5 — run the experiment**

```bash
cd ~/dev/uam-runtime-test
export ROS_DOMAIN_ID=0
source /opt/ros/jazzy/setup.bash
source ~/ros2_px4_ws/install/setup.bash
source install/project/setup.bash
python3 scripts/run_experiment.py --execute-sitl --hold-only
```

The drone takes off, verifies PD hold, then lands. Wait for `Landed and disarmed`.
To add the configured 0.5 m, 6 s trajectory, run:

```bash
python3 scripts/run_experiment.py --execute-sitl
```

Results are saved under `~/bags`. After landing and disarming, stop Terminals
4, 3, 2, and 1 with Ctrl+C. See the run guide for fresh-machine setup, changing
the trajectory, plotting results, and troubleshooting.
