# System conventions and interfaces

The trajectory generator supplies desired position, velocity, acceleration, yaw, and yaw rate. The PD controller combines feedforward with position and velocity feedback. PX4 receives acceleration/yaw requests and retains thrust/attitude conversion, attitude/rate control, estimation, and flight management. Gazebo's X500 is a temporary integration fixture, not a validated UAM model. Simcenter is not integrated yet.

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
| Controller → command adapter | `/uam/command/limited` (`AccelerationYawCommand`) |
| Controller → recorder | `/uam/command/requested`, before acceleration limits |
| Command adapter → PX4 | `/fmu/in/trajectory_setpoint`, `/fmu/in/offboard_control_mode`, `/fmu/in/vehicle_command` |
| Plot sender → native Mac PlotJuggler | UDP JSON, port 9870 |

Physical DDS transport is GPIO `/dev/ttyAMA0` to TELEM2 at 2,000,000 baud. SITL uses UDP, normally port 8888. Hardware local-position telemetry is `/fmu/out/vehicle_local_position`; the VM baseline uses `/fmu/out/vehicle_local_position_v1`. Both use `/fmu/out/vehicle_status_v1` in the current project.

## Lifecycle and limits

The runner verifies loaded parameters, telemetry, recording, and the planned path before requesting Offboard and arming. Takeoff uses a position setpoint relative to the starting estimate, not `NAV_TAKEOFF`. After settling, the controller captures a PD hold. Subsequent segments start at planned endpoints and keep the captured yaw. Landing is requested through PX4.

`/uam/controller/hold` and `/uam/controller/stop` use `std_srvs/srv/Trigger`. `/uam/controller/start_segment` uses `StartSegment`: ID, type, frame epoch, absolute endpoint, and duration. Reference messages report ID and completion; the runner checks measured settling separately. `/uam/adapter/lease`, `prepare`, `offboard`, `arm`, `acceleration`, and `land` use Trigger services.

The controller limits horizontal acceleration magnitude and vertical acceleration separately. The command adapter checks freshness, frame consistency, measured bounds/speed, and supervisor lease. It relinquishes on pilot mode takeover. Hardware output requires both the commissioning setting and explicit launch enabling. These checks do not replace aircraft-specific tuning, RC takeover, or preflight checks.

`build/`, `install/`, and `log/` contain generated local products. `bags/` contains recorded evidence, including old-schema runs that must retain their original configuration. Neither is a source of current experiment instructions. See [EXPERIMENT_RUNNER.md](EXPERIMENT_RUNNER.md) for the configuration format and extension points.
