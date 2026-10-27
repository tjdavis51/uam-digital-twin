# System conventions and interfaces

The project runs a numerical PD position/velocity controller through ROS 2 and
PX4. The working experiment target is PX4 SITL with Gazebo's X500. Gazebo is a
temporary integration fixture, not a representative model of the UAM.

The numerical controller and trajectory classes do not depend on ROS or Gazebo.
Hardware deployment still needs a flight-controller/interface audit and an
aircraft-specific profile. The current command adapter only permits enabled
flight for the SITL backend. PX4 SITL with Simcenter is a future path subject to
feasibility, not an implemented backend.

## Technologies and versions

| Technology | Project baseline | Purpose |
| --- | --- | --- |
| Ubuntu | 24.04 | Simulation and ROS host |
| ROS 2 | Jazzy | Messages, services, launch, and recording |
| Gazebo | Harmonic / Gazebo Sim 8 | Temporary X500 plant |
| PX4 | v1.17.0, pinned commit | Estimation and flight control |
| px4_msgs | v1.17.0, pinned commit | ROS definitions matching PX4 |
| Micro XRCE-DDS Agent | v2.4.3, pinned commit | PX4/ROS transport |
| C++ | C++17 | Numerical library and ROS nodes |
| Python | Python 3; Ubuntu 24.04 system Python 3.12 | Experiment runner and analysis |
| CMake / ament / colcon | Platform packages | Build and install |
| rosbag2 | ROS Jazzy packages | Record original ROS messages |

Exact PX4, px4_msgs, and agent commits are in [versions.env](../config/versions.env).
Support repositories are also listed in [workspace.repos](../setup/workspace.repos).
The PX4 Python environment has a [dependency snapshot](../config/px4-venv-requirements.lock).
The ROS runner uses system Python; the MAVLink heartbeat fixture uses the PX4
virtual environment. These are project baseline versions, not recommendations
to upgrade the real aircraft without checking compatibility.

## Coordinates, units, and time

| Quantity | Convention |
| --- | --- |
| Project world frame | `odom`, ENU: east, north, up |
| Project body frame | `base_link`, FLU: forward, left, up |
| PX4 world/body conventions | NED and FRD |
| Position, velocity, acceleration | m, m/s, m/s² |
| Heading and angular rate | radians and radians/s |
| Project acceleration command | Net translational acceleration, without added gravity |
| Quaternion helper order | Hamilton w,x,y,z; ROS fields are assigned by name |
| Time | System/ROS time, `use_sim_time=false` |

NED to ENU maps `[north, east, down]` to `[east, north, -down]`.
FRD to FLU maps `[forward, right, down]` to `[forward, -right, -down]`.
Orientation conversion changes both the world and body bases. ENU yaw maps to
NED yaw as `pi/2 - yaw`, wrapped to an equivalent angle; yaw rate changes sign.

The pinned DDS setup translates PX4 timestamps to the system clock domain.
The adapter checks that assumption rather than applying another offset.
Use normal-speed simulation; paused or accelerated physics is not supported
by this first runtime. Monotonic clocks measure receipt age and trajectory
elapsed time. System-time discontinuities interrupt active control.

The controller and active command stream run at 50 Hz. Normalized state is
published when odometry arrives. Default state and command timeouts are 0.25 s
and 0.15 s. Health metadata has a 2 s allowance in the YAML; landing-status
receipt has a 2 s allowance. The supervisor lease expires after 1 s.

## Numerical interface

The controller node owns the following ordinary C++ objects; they are not ROS
nodes themselves:

| Call | Inputs | Output |
| --- | --- | --- |
| `PdController::compute` | `TranslationalState` and `TrajectorySample` | `Result<PdOutput>` |
| `HoldTrajectory::sample` | Elapsed seconds | `Result<TrajectorySample>` |
| `SmoothAxisTrajectory::sample` | Elapsed seconds | `Result<TrajectorySample>` |

A translational state contains position and velocity. A trajectory sample
contains desired position, velocity, acceleration, yaw, and yaw rate. PD computes
`a = a_reference + kp * position_error + kv * velocity_error` per axis.
The output includes the individual terms for diagnostics. A failed result has
no usable value; callers must not replace failure with a zero command.

## Project ROS topics

Types below belong to `uam_interfaces/msg` unless stated otherwise. The recorder
subscribes to all the listed topics.

| Topic | Publisher → consumer | Type and contents |
| --- | --- | --- |
| `/uam/state` | State adapter → controller, command adapter, runner | `EstimatedState`: pose, velocities, timestamps, validity, reset metadata |
| `/uam/reference` | Controller → runner | `TrajectoryReference`: desired motion and trajectory time |
| `/uam/command/requested` | Controller → recorder | `AccelerationYawCommand`: PD output before acceleration limits |
| `/uam/command/limited` | Controller → command adapter | `AccelerationYawCommand`: bounded acceleration, yaw, yaw rate |
| `/uam/controller/diagnostics` | Controller → runner | `ControllerDiagnostics`: errors, PD terms, limits, validity and rejection reason |
| `/uam/controller/status` | Controller → runner | `std_msgs/msg/String`: phase or fault |
| `/uam/adapter/status` | Command adapter → runner | `std_msgs/msg/String`: phase or fault |

Commands carry generation/expiry times and state/reference sequence IDs.
References and commands carry a frame epoch. Estimator resets change that epoch
so old targets cannot silently continue in a changed coordinate frame. Consumers
must check validity flags even when numerical fields are present.

## PX4 transport and topics

PX4's uXRCE-DDS client communicates through the agent, currently using UDP 8888.
ROS nodes use DDS on domain 0. PX4 telemetry subscriptions use best-effort
sensor-data QoS; project streams use the default reliable QoS with depth 10.

Types below are in `px4_msgs/msg`. The bag records these topics too.

| Topic | Type | Use |
| --- | --- | --- |
| `/fmu/out/vehicle_odometry` | `VehicleOdometry` | State adapter: pose, velocity, orientation, angular velocity |
| `/fmu/out/vehicle_local_position_v1` | `VehicleLocalPosition` | State adapter: validity and reset counters |
| `/fmu/out/failsafe_flags` | `FailsafeFlags` | State adapter: health evidence |
| `/fmu/out/timesync_status` | `TimesyncStatus` | State adapter: synchronization evidence |
| `/fmu/out/vehicle_status_v1` | `VehicleStatus` | Adapter and runner: mode, arming, preflight, failsafe |
| `/fmu/out/vehicle_land_detected` | `VehicleLandDetected` | Adapter and runner: landing state |
| `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` | Adapter: request acknowledgment |
| `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` | Adapter → PX4: position or acceleration setpoint |
| `/fmu/in/offboard_control_mode` | `OffboardControlMode` | Adapter → PX4: heartbeat and selected control level |
| `/fmu/in/vehicle_command` | `VehicleCommand` | Adapter → PX4: mode, arm, and land requests |

Takeoff uses PX4 position control. In project PD mode, position and velocity
setpoints are NaN so PX4 uses the acceleration command. PX4 still converts
acceleration to attitude/thrust and runs attitude/rate control. Its hover-thrust
calibration therefore matters. The project never adds gravity to its command.

The separate localhost UDP 14550 connection uses MAVLink for the test GCS
heartbeat. It does not carry the project's PD commands.

## Services and configuration

The runner calls the following `std_srvs/srv/Trigger` services. Requests are empty;
responses contain a success flag and message.

| Service | Action |
| --- | --- |
| `/uam/controller/hold` | Capture current estimated position and yaw |
| `/uam/controller/run` | Start the configured single-axis trajectory |
| `/uam/controller/stop` | Stop controller publication |
| `/uam/adapter/lease` | Renew supervisor presence |
| `/uam/adapter/prepare` | Prepare takeoff and start position streaming |
| `/uam/adapter/offboard` | Request offboard mode |
| `/uam/adapter/arm` | Request normal arming after readiness checks |
| `/uam/adapter/acceleration` | Forward the project's acceleration commands |
| `/uam/adapter/land` | Request landing |

A service response confirms the request, not completed flight behavior. The
runner waits for telemetry to confirm mode, arming, settling, and landing.
It also uses standard ROS `GetParameters` services to compare running settings
against `experiments/sitl_x500.yaml`. Trajectory parameters come from that YAML;
the runner does not transmit a waypoint list.

Stale state, expired commands, reset epochs, lost leases, and clock jumps stop
offboard output and request landing. Operator mode changes and PX4 failsafes
relinquish control. No airborne force-disarm is issued. If the adapter itself
stops, PX4's configured offboard-loss action provides the fallback.

Recording includes original messages and a convenient latest-sample CSV.
Mocap recording and real-UAM deployment are not yet integrated. When added,
record raw mocap separately from PX4's estimate, preserving frame and timestamp
information. Keep bags, ULogs, and generated builds out of ordinary Git history.
