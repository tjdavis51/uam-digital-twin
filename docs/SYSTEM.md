# System conventions and interfaces

The trajectory generator supplies desired position, velocity, acceleration, yaw, and yaw rate. In default `px4_tracking` mode the adapter forwards this complete reference and PX4 closes position, velocity, attitude and rate feedback. In optional `external_pd` mode our PD computes acceleration and PX4 retains the downstream attitude/rate loops. Gazebo's X500 is a temporary integration fixture, not a validated UAM model. Simcenter is not integrated yet.

## Versions and build environments

| Component | Current environment |
|---|---|
| Pi and VM | Ubuntu 24.04, ROS 2 Jazzy |
| Numerical and ROS control code | C++17 |
| Runner, mocap bridge, plotting sender | Python 3; system Python on Ubuntu |
| VM PX4/messages | Pinned 1.17 baseline in `config/versions.env` |
| Physical Pixhawk 6C | PX4 1.16.1, observed firmware commit `94cb2012792b2ae89f0b147cfee53ee31ae550be` |
| Hardware messages | `px4_msgs` commit `392e831c1f659429ca83902e66820d7094591410` |
| Simulator | Gazebo Harmonic / Sim 8, X500 |
| Mocap PC | Motive Tracker 2.2, VRPN port 3883 |
| Transport | Micro XRCE-DDS Agent, pinned 2.4.3 baseline |

VM support overlay: `~/ros2_px4_ws/install/setup.bash`; project overlay: `install/project/setup.bash`. Pi support overlay: `~/uam_px4_116_ws/install/setup.bash`; project overlay: `install/hardware/setup.bash`. Do not mix these. Build scripts check their configured dependencies. Changing a ROS message/service requires rebuilding dependent packages and restarting their processes.

Fresh-environment provisioning scripts live in `setup/`; exact simulator pins are in [versions.env](../config/versions.env), [workspace.repos](../setup/workspace.repos), and the PX4 Python dependency snapshot in `config/`. These are compatibility baselines, not instructions to upgrade the physical flight controller.

## Frames, units, and timing

| Quantity | Convention |
|---|---|
| Project world | `odom`, ENU |
| Project body | `base_link`, FLU |
| PX4 world/body | NED / FRD |
| Position, velocity, acceleration | m, m/s, m/s² |
| Yaw and yaw rate | radians, radians/s |
| Acceleration request | Net translational acceleration, without added gravity |
| ROS time | System time; `use_sim_time=false` |
| Controller sampling | 50 Hz, monotonic elapsed segment time |

NED to ENU maps `[north, east, down]` to `[east, north, -down]`. FRD to FLU maps `[forward, right, down]` to `[forward, -right, -down]`. Orientation requires both basis conversions. ENU yaw maps to `pi/2 - yaw`, wrapped, and yaw rate changes sign.

The DDS setup translates PX4 timestamps into the system clock domain. Receipt-age and timestamp checks reject stale data; clock jumps and estimator frame resets stop active control. Use normal-speed simulation. The reference frame epoch ties planned motion to a continuous estimator frame.

Mocap configuration lives in `config/mocap/bridge.yaml` and `preview.yaml`. The current rigid body is `TJ_aerial_manipulator`, streamed Z-up. The existing 37 mm pivot correction is provisional and explicitly acknowledged in the bridge command. Do not also apply the same correction in PX4. Plot names `bridge_frd_*` and `px4_ned_*` retain their native conventions, not project ENU.

## Main connections

| Source → destination | Interface |
|---|---|
| Motive → VRPN client on Pi | VRPN network stream, port 3883 |
| VRPN → mocap bridge | `/vrpn_mocap/TJ_aerial_manipulator/pose` |
| Mocap bridge → PX4 | `/fmu/in/vehicle_visual_odometry` |
| PX4 → state adapter | Odometry, local position, status, synchronization/health telemetry |
| State adapter → controller and command adapter | `/uam/state` (`EstimatedState`) |
| Controller → recorder/runner | `/uam/reference`, `/uam/controller/diagnostics`, `/uam/controller/status` |
| Controller → command adapter | `/uam/reference` in PX4 mode; `/uam/command/limited` in external PD mode |
| Controller → recorder | `/uam/command/requested`, before acceleration limits, external PD only |
| PX4 → adapter and runner | `/fmu/out/battery_status`, hardware battery readiness and in-flight monitoring |
| Command adapter → PX4 | `/fmu/in/trajectory_setpoint`, `/fmu/in/offboard_control_mode`, `/fmu/in/vehicle_command` |
| Plot sender → native Mac PlotJuggler | UDP JSON, port 9870 |

Physical DDS transport is GPIO `/dev/ttyAMA0` to TELEM2 at 2,000,000 baud. SITL uses UDP, normally port 8888. Hardware local-position telemetry is `/fmu/out/vehicle_local_position`; the VM baseline uses `/fmu/out/vehicle_local_position_v1`. Both use `/fmu/out/vehicle_status_v1` in the current project. Battery telemetry is `/fmu/out/battery_status` on hardware and `/fmu/out/battery_status_v1` on the pinned VM baseline; the adapter and runner select this by backend.

## Lifecycle and limits

The runner verifies loaded parameters, telemetry, recording, and the planned path before requesting Offboard and arming. Takeoff uses a position setpoint relative to the starting estimate, not `NAV_TAKEOFF`. After settling, the controller captures an initial hold reference. Subsequent segments start at planned endpoints and keep the captured yaw. Landing is requested through PX4.

`/uam/controller/hold` and `/uam/controller/stop` use `std_srvs/srv/Trigger`. `/uam/controller/start_segment` uses `StartSegment`: ID, type, frame epoch, absolute endpoint, and duration. Reference messages report ID and completion; the runner checks measured settling separately. `/uam/adapter/lease`, `prepare`, `offboard`, `arm`, `track`, `acceleration`, and `land` use Trigger services.

External PD limits horizontal acceleration magnitude and vertical acceleration separately. PX4 mode validates position, velocity and acceleration as a complete reference without clipping them independently. `/uam/adapter/track` accepts only PX4-mode references; `/uam/adapter/acceleration` accepts only external PD commands. References and diagnostics identify their tracking mode. The mode parameter is read-only until restart. The command adapter checks freshness, frame consistency, measured bounds/speed, and supervisor lease. It relinquishes on pilot mode takeover. Hardware output requires both the commissioning setting and explicit launch enabling. These checks do not replace aircraft-specific tuning, RC takeover, or preflight checks.

`build/`, `install/`, and `log/` contain generated local products. `bags/` contains recorded evidence, including old-schema runs that must retain their original configuration. Neither is a source of current experiment instructions. See [EXPERIMENT_RUNNER.md](EXPERIMENT_RUNNER.md) for the configuration format and extension points.

Hardware output also requires fresh healthy battery telemetry for the configured primary battery. The runner records initial battery readings and monitors health during takeoff and tracking; the adapter checks independently. Battery failure requests landing without overriding an existing pilot/PX4 mode change. A warning-only PX4 battery setting is not a substitute for reviewing the aircraft failsafe configuration.

## Experiment coordinates

Current profiles explicitly set `trajectory_frame: lab_frd`. Displacements and workspace bounds in these YAML files use the lab's X/right-handed Y/Z-down axes. A positive X displacement follows the lab +X marking; positive Z moves downward. The Z and XYZ example flights use negative Z displacement to climb. `takeoff_height_m` remains a positive upward distance, independent of this coordinate choice.

The launch file and runner share one conversion helper. Internally, project ENU coordinates are `[lab_y, lab_x, -lab_z]`; `/uam/state`, `/uam/reference`, node parameters, and the existing tracking CSV/plots remain in that internal frame. The manifest records the input frame and includes `lab_start`/`lab_endpoint` beside every internal segment endpoint. Original YAML is saved with the run. `project_enu` remains available explicitly for older-style experiments; missing frame declarations are rejected.

Restart the launch after this update; no in-flight frame changes are supported. With output disabled, verify that a lab +X reference increases internal `/uam/reference.position.y`, lab +Y increases internal X, and upward motion increases internal Z. The physical workspace limits have not changed, although their YAML ordering and Z signs have. Direct segment-service requests still use project ENU.
