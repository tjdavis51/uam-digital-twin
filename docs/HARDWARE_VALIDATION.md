# Validate and fly the physical UAM

Use this guide on the Pi, starting with the aircraft disarmed and propellers removed for bench checks. The previous hold flight succeeded, but the new sequence runner still needs physical validation. All profiles in this new validation series start with `commissioning_complete: false`. That does not erase the earlier results; it prevents a new profile from silently inheriting flight approval.

The Mac runs SSH, QGroundControl, and native PlotJuggler. It does not need ROS. The Pi runs the flight software and records the experiment. Do not run the simulator stack on the aircraft's ROS network.

## Prepare and build

Connect the Pi, Mac, and Motive PC to the lab router. Confirm the Pi's current IP rather than relying on an old address. From the Mac:

```bash
ssh riselab@<PI_IP>
```

After syncing the current project to `~/dev/UAM_Digital_Twin`, build while grounded. These interface changes require rebuilding all project packages, not just the controller:

```bash
cd ~/dev/UAM_Digital_Twin
bash scripts/hardware/build.sh
./scripts/test_sequences.sh
```

The hardware build checks the pinned PX4 1.16 message workspace. Use fresh terminals with this environment, not the simulator overlay or the old `~/ros2_ws`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/uam_px4_116_ws/install/setup.bash
source ~/dev/UAM_Digital_Twin/install/hardware/setup.bash
export ROS_DOMAIN_ID=0
cd ~/dev/UAM_Digital_Twin
```

Run the isolated software tests before starting the live processes:

```bash
ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 python3 tests/test_ros_runtime.py
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 python3 tests/test_hardware_adapter.py
```

Check for leftovers before opening the six terminals:

```bash
pgrep -af 'MicroXRCEAgent|vrpn_mocap|mocap_bridge.py|plotjuggler_stream.py|controller_node|command_adapter_node|state_adapter_node|run_experiment.py'
```

Stop identified old instances while disarmed. Do not start duplicates.

## Terminal 1 — flight-controller transport

Open an SSH session to the Pi:

```bash
export ROS_DOMAIN_ID=0
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 2000000 -v 3
```

This is the GPIO UART wired to TELEM2, not the FTDI USB device. In QGC's MAVLink Console, `uxrce_dds_client status` should report connected and eventually `timesync converged: true`.

## Terminal 2 — receive Motive

In Motive, verify that `TJ_aerial_manipulator` is tracked, VRPN streaming is enabled, and streaming Up Axis is Z Up. Preserve the calibrated rigid-body pivot. The previously used PC address is `192.168.1.6`; replace it if necessary.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch vrpn_mocap client.launch.yaml server:=192.168.1.6 port:=3883
```

## Terminal 3 — feed mocap to PX4

Source the hardware environment shown above, then:

```bash
python3 scripts/mocap_bridge.py --config config/mocap/bridge.yaml \
  --enable-px4 --rc-flight --accept-estimated-offset
```

Start this while disarmed. This mode keeps supplying valid poses through arming; it does not itself arm or command flight. The offset acknowledgment preserves the existing provisional 37 mm enclosure-center correction, not a precise IMU calibration. Do not use bench-only publishing mode for a flight, restart the bridge while airborne, or apply the same offset again in PX4.

## Terminal 4 — native PlotJuggler

Source the hardware environment, then send to the Mac's current Wi-Fi IP:

```bash
python3 scripts/plotjuggler_stream.py --host <MAC_WIFI_IP> --port 9870 --px4
```

On the Mac, `ipconfig getifaddr en0` usually gives the Wi-Fi address; verify the interface if it does not. In PlotJuggler, select UDP Server, address `0.0.0.0`, port `9870`, JSON, and timestamp field `timestamp`.

| Panel | Mocap-derived position | PX4 position |
|---|---|---|
| X | `bridge_frd_x` | `px4_ned_x` |
| Y | `bridge_frd_y` | `px4_ned_y` |
| Z | `bridge_frd_z` | `px4_ned_z` |

These are down-positive plots. They compare aiding input and estimator output, not desired reference position or independent ground truth. The runner's bag and CSV contain desired/actual control trajectories.

Check `bridge_fresh`, `px4_stream_fresh`, `px4_flags_stream_fresh`, and `bridge_status_stream_fresh`. With the configured fusion active, `px4_cs_ev_pos`, `px4_cs_ev_hgt`, and `px4_cs_ev_yaw` should be 1; `px4_cs_ev_yaw_fault` should be 0. External velocity fusion is not expected because the bridge supplies pose only. `bridge_bench_ready` is not a readiness flag in RC-flight mode.

## Terminal 5 — controller with flight output disabled

Source the hardware environment, then:

```bash
ros2 launch uam_control experiment.launch.py backend:=hardware \
  config:=$PWD/experiments/hardware/01_hold.yaml
```

Expect **Flight output DISABLED**. Keep this setting throughout the following disarmed tests. Internal `/uam/command` messages may be calculated, but the adapter must not forward flight setpoints.

## Terminal 6 — disarmed validation

Source the hardware environment. First inspect the streams:

```bash
ros2 topic echo /uam/mocap/bridge_status std_msgs/msg/String --once --full-length
ros2 topic echo /uam/state uam_interfaces/msg/EstimatedState --once
ros2 topic echo /fmu/out/vehicle_status_v1 px4_msgs/msg/VehicleStatus --once --qos-reliability best_effort
ros2 param get /command_adapter enable_flight
```

Confirm fresh mocap, increasing accepted/published counts, `started_disarmed: true`, valid normalized state flags, no ongoing estimator resets, and `enable_flight: false`. Confirm disarming in QGC too. Slowly translate and rotate the aircraft by hand to recheck directions and orientation. Normalized `/uam/state` is ENU: its x/y ordering differs from the PX4 plots. Do not infer project +X from the drone's heading.

Set the aircraft down and let the estimate settle. Capture a reference:

```bash
ros2 service call /uam/controller/hold std_srvs/srv/Trigger '{}'
ros2 topic echo /uam/reference uam_interfaces/msg/TrajectoryReference --once
ros2 topic echo /uam/controller/diagnostics uam_interfaces/msg/ControllerDiagnostics --once
```

For a hold in PX4 mode, reference velocity and acceleration should be zero, diagnostics should say `tracking_mode: px4_tracking`, and learned correction should be zero. The position remains the captured hold target. After at least two seconds, test the new segment service. From the reference output, copy its exact `frame_epoch` and position. Replace the placeholders below; they are not literal shell commands:

```bash
ros2 service call /uam/controller/start_segment uam_interfaces/srv/StartSegment \
  '{segment_id: "bench_hold_1", trajectory_type: "hold", frame_epoch: <EPOCH>, endpoint: {x: <X>, y: <Y>, z: <Z>}, duration_s: 2.0}'
ros2 topic echo /uam/reference uam_interfaces/msg/TrajectoryReference --once
```

Confirm the ID changes to `bench_hold_1`. After two seconds, `segment_complete` becomes true and references continue at the same endpoint. A second request while that segment is running should be rejected without interrupting it.

For a small XYZ calculation check, use a new ID and `trajectory_type: "smooth_move"`, duration 6.0, and an endpoint 0.02 m above each of the captured X/Y/Z values. Keep the aircraft stationary and **output disabled**. Watch the reference change smoothly and then hold the endpoint. In PX4 mode the reference acceleration follows the planned polynomial; external PD would additionally respond to the stationary aircraft's tracking error. Neither mode forwards flight commands with output disabled. This is a software/coordinate check, not flight validation. Finish with:

```bash
ros2 service call /uam/controller/stop std_srvs/srv/Trigger '{}'
```

Finally, reinitialize a hold and briefly occlude tracking with the aircraft grounded and propellers removed. Verify bridge freshness responds and pose publication is not replayed. The normalized estimate may remain valid briefly while PX4 propagates it; do not expect an instantaneous controller fault. When required state becomes invalid or stale, controller command publication must stop. Restore tracking, inspect recovery and reset counters, then stop the controller. Do not run the experiment runner as a bench test: it initiates the full flight lifecycle.

## Before enabling a flight

With the experienced pilot, confirm current RC link, actual kill-switch operation and reliable mode/stick takeover, using props-off checks first. Review the actual PX4 Offboard-loss, RC-loss, position-loss, and battery responses. Kill stops motors; it is not a landing command. Do not copy simulator failsafe or hover-thrust parameters to the UAM.

Export QGC parameters and retain the PX4 ULog. Verify the current battery/payload balance, thrust configuration, healthy mocap fusion, and stable Position-mode behavior. Confirm battery power without the Mac USB tether. Review the configuration's absolute ENU bounds against the actual clear volume; the shipped ±5 m bounds are placeholders. Check clearance for the arm, vehicle, and 0.5 m relative takeoff rise. Keep the arm in the reviewed parked configuration for this series.

Only after these checks and pilot review, set `commissioning_complete: true` in the specific profile being tested. The flag records the review; it does not perform it. New profiles all start false. Do not weaken arming, validity, tracking, or bounds checks to force a run.

## Flight progression — after VM and bench validation

Use this order, inspecting each recording before advancing:

| Profile | Motion after takeoff |
|---|---|
| `01_hold.yaml` | 3-second trajectory hold |
| `02_move_x.yaml` | +0.2 m X, hold, return |
| `03_move_y.yaml` | +0.2 m Y, hold, return |
| `04_move_z.yaml` | +0.1 m Z, hold, return |
| `05_move_xy.yaml` | +[0.2, 0.1, 0] m, hold, return |
| `06_move_xyz.yaml` | +[0.2, 0.1, 0.1] m, hold, return |

Each move takes 6 seconds. Moving experiments include initial/intermediate/final holds and settling intervals. They land near the initial hold location. These are candidate test amplitudes, not clearance approval.

While disarmed, stop terminal 5 and restart with the reviewed profile and explicit enabling:

```bash
ros2 launch uam_control experiment.launch.py backend:=hardware \
  config:=$PWD/experiments/hardware/01_hold.yaml enable_flight:=true
```

In terminal 6:

```bash
python3 scripts/run_experiment.py --config experiments/hardware/01_hold.yaml --check-config
python3 scripts/run_experiment.py --config experiments/hardware/01_hold.yaml --execute-hardware
```

**The second command initiates arming and flight.** Keep the pilot ready and all aiding processes running. Expect takeoff, trajectory segment events, landing, and `landed_and_disarmed`. `segment_reference_complete` means the reference ended; `segment_settled` means measured settling passed. A landing request alone is not proof of landing.

Repeat with the next reviewed filename only after touchdown, confirmed disarming, and inspection of the prior result. Segment-only changes do not require rebuilding or restarting nodes. Changes to gains, limits, commissioning, or other node parameters require restarting terminal 5. Using the exact reviewed profile in both commands is the clearest practice.

If anything fails, keep the agent and mocap running through recovery. Ctrl+C in the runner attempts landing; the pilot's verified takeover is the immediate recovery path. Never restart the experiment in the air or treat killing the SSH session as an emergency stop.

## Save and stop

Runs are saved under `~/bags/hardware/<run_id>` with configuration, resolved plan, events, CSV, and ROS bag. Compare desired/actual paths, overshoot, settling, saturation, and any faults. Preserve failed attempts too.

On the Mac, outside SSH:

```bash
mkdir -p ~/Lab/UAM_Digital_Twin/bags/hardware
rsync -av riselab@<PI_IP>:bags/hardware/ ~/Lab/UAM_Digital_Twin/bags/hardware/
```

After landing and disarming, stop terminal 5, then 3, 4, 2, and 1. Shut down the Pi with `sudo shutdown -h now` before removing power.

For the new tracking mode, verify `/controller` and `/command_adapter` both report `tracking_mode = px4_tracking`. A disarmed hold should produce references and diagnostics with that mode, zero learned correction, and no `/uam/command/limited` data. Hardware battery telemetry must be fresh, connected, warning-free and above the configured minimum before flight. Updated messages require a full project rebuild and node restart.

## November 12 Pi bench validation

The PX4-tracking implementation was synced to `~/dev/UAM_Digital_Twin` and all four packages built against the pinned PX4 1.16 messages. The six numerical tests, 11 runner tests, native runtime contract, four ROS runtime tests, nine synthetic hardware-adapter tests, and mocap regression tests passed. Synthetic ROS tests used isolated localhost domains, separate from the aircraft.

The real GPIO serial link decoded vehicle status, battery status, and time synchronization. With flight output disabled, both controller and adapter reported `px4_tracking`; a six-second observation saw zero vehicle commands, trajectory setpoints, or Offboard heartbeats, and all received statuses were disarmed. Attitude and time sync were valid. Position and velocity were invalid without mocap, and the battery reported disconnected under USB-only power. These are bench results, not flight clearance.

The next step is the studio procedure above: restore mocap, verify frame alignment and valid state, check battery readiness on flight power, exercise references with output disabled, and review commissioning before a hold flight. The new profiles remain uncommissioned.

Build/test logs are in `bags/pi-validation-20261112` on the Mac and Pi. The previous Pi source was backed up to `~/backups/uam-before-px4-tracking-20261112.tgz`. Optional saved-flight plotting is available through `~/venvs/uam-analysis/bin/python analysis/plot_run.py <run-directory>`; matplotlib was installed in this separate environment and its regression test passed.

## Experiment coordinates

Current profiles explicitly set `trajectory_frame: lab_frd`. Displacements and workspace bounds in these YAML files use the lab's X/right-handed Y/Z-down axes. A positive X displacement follows the lab +X marking; positive Z moves downward. The Z and XYZ example flights use negative Z displacement to climb. `takeoff_height_m` remains a positive upward distance, independent of this coordinate choice.

The launch file and runner share one conversion helper. Internally, project ENU coordinates are `[lab_y, lab_x, -lab_z]`; `/uam/state`, `/uam/reference`, node parameters, and the existing tracking CSV/plots remain in that internal frame. The manifest records the input frame and includes `lab_start`/`lab_endpoint` beside every internal segment endpoint. Original YAML is saved with the run. `project_enu` remains available explicitly for older-style experiments; missing frame declarations are rejected.

Restart the launch after this update; no in-flight frame changes are supported. With output disabled, verify that a lab +X reference increases internal `/uam/reference.position.y`, lab +Y increases internal X, and upward motion increases internal Z. The physical workspace limits have not changed, although their YAML ordering and Z signs have. Direct segment-service requests still use project ENU.
