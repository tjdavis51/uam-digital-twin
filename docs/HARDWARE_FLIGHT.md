# Physical flight — takeoff, trajectory hold, land

Assume each terminal is already SSHed into the Pi. Start one copy of each process. If terminals 1–4 are already running correctly, leave them running rather than starting duplicates. This is the flight runbook; use [HARDWARE_VALIDATION.md](HARDWARE_VALIDATION.md) for the preceding disarmed tests.

This revision defaults to `tracking_mode: px4_tracking`. Rebuild the project and complete VM → Pi/disarmed validation before using this flight runbook. Changing mode requires restarting the launch.

## Preflight checklist

- Complete the disarmed state/frame, stationary reference, and timed segment-service checks with flight output disabled
- Verify actual RC takeover and kill-switch operation with propellers removed; have an experienced pilot ready for recovery during flight
- Review PX4's actual Offboard-loss, RC-loss, position-loss, and battery responses; kill stops motors, it does not land
- Confirm the current battery/payload is secure and balanced, the arm is parked, and the aircraft runs on battery without the Mac USB tether
- Complete propeller installation/inspection with motors unable to start, then clear people and loose items from the flight area
- Place the aircraft level, facing the pilot-friendly direction; yaw is captured after takeoff and held
- Confirm Motive tracks `TJ_aerial_manipulator`, VRPN is enabled, streaming is Z Up, and the pivot/offset is unchanged
- Review `experiments/hardware/01_hold.yaml`: takeoff is a **0.5 m relative rise**, not an absolute floor height; bounds must fit the actual clear room volume
- After starting terminals 1–4, verify live mocap/PX4 agreement, healthy fusion and stable reset counters; turn on the RC and confirm QGC readiness with no unresolved preflight failures
- Keep the aircraft disarmed until the runner initiates the reviewed flight

After completing the checks, review the profile in a spare Pi shell:

```bash
cd ~/dev/UAM_Digital_Twin
nano experiments/hardware/01_hold.yaml
```

Set `commissioning_complete: true` only after that review. Save with Ctrl+O, Enter; exit with Ctrl+X. This records your approval of the profile; it does not perform the checks. No rebuild is needed for YAML edits. Start/restart terminal 5 afterward so it loads the reviewed settings.

## Terminal 1 — PX4 serial transport

```bash
source /opt/ros/jazzy/setup.bash
source ~/uam_px4_116_ws/install/setup.bash
export ROS_DOMAIN_ID=0
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 2000000 -v 3
```

Leave running. The connection is GPIO UART to TELEM2. QGC's `uxrce_dds_client status` should report connected with time sync converged.

## Terminal 2 — Motive receiver

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch vrpn_mocap client.launch.yaml server:=192.168.1.6 port:=3883
```

`192.168.1.6` is the Motive PC, not the Mac. Expect discovery of `TJ_aerial_manipulator`. Leave running.

## Terminal 3 — mocap to PX4

```bash
source /opt/ros/jazzy/setup.bash
source ~/uam_px4_116_ws/install/setup.bash
source ~/dev/UAM_Digital_Twin/install/hardware/setup.bash
export ROS_DOMAIN_ID=0
cd ~/dev/UAM_Digital_Twin
python3 scripts/mocap_bridge.py --config config/mocap/bridge.yaml \
  --enable-px4 --rc-flight --accept-estimated-offset
```

Start while disarmed and leave running through flight and landing. This acknowledges the existing provisional 37 mm offset. Do not use bench-only mode for flight; do not restart the bridge in the air.

## Terminal 4 — PlotJuggler sender

```bash
source /opt/ros/jazzy/setup.bash
source ~/uam_px4_116_ws/install/setup.bash
source ~/dev/UAM_Digital_Twin/install/hardware/setup.bash
export ROS_DOMAIN_ID=0
cd ~/dev/UAM_Digital_Twin
python3 scripts/plotjuggler_stream.py --host 192.168.1.2 --port 9870 --px4
```

`192.168.1.2` is the Mac's current address; replace it if it changes. In native PlotJuggler use UDP Server, `0.0.0.0`, port `9870`, JSON, and timestamp field `timestamp`. Overlay `bridge_frd_x/y/z` with corresponding `px4_ned_x/y/z`; orientation pairs use `bridge_frd_qw/qx/qy/qz` and `px4_qw/qx/qy/qz`. These position plots are down-positive, not controller ENU. Leave running.

## Terminal 5 — enable the reviewed controller stack

Stop any old disabled controller launch in this terminal while disarmed. Only proceed after the checklist and commissioning review above.

```bash
source /opt/ros/jazzy/setup.bash
source ~/uam_px4_116_ws/install/setup.bash
source ~/dev/UAM_Digital_Twin/install/hardware/setup.bash
export ROS_DOMAIN_ID=0
cd ~/dev/UAM_Digital_Twin
EXPERIMENT=experiments/hardware/01_hold.yaml
ros2 launch uam_control experiment.launch.py backend:=hardware \
  config:=$PWD/$EXPERIMENT enable_flight:=true
```

This permits flight commands but waits idle; it does not initiate takeoff. Leave running.

## Terminal 6 — final readback, then execute

```bash
source /opt/ros/jazzy/setup.bash
source ~/uam_px4_116_ws/install/setup.bash
source ~/dev/UAM_Digital_Twin/install/hardware/setup.bash
export ROS_DOMAIN_ID=0
cd ~/dev/UAM_Digital_Twin
EXPERIMENT=experiments/hardware/01_hold.yaml

python3 scripts/run_experiment.py --config "$EXPERIMENT" --check-config
ros2 topic echo /uam/mocap/bridge_status std_msgs/msg/String --once --full-length
ros2 topic echo /uam/state uam_interfaces/msg/EstimatedState --once
ros2 topic echo /fmu/out/vehicle_status_v1 px4_msgs/msg/VehicleStatus --once --qos-reliability best_effort
ros2 topic echo /fmu/out/battery_status px4_msgs/msg/BatteryStatus --once --qos-reliability best_effort
```

Confirm battery 1 is connected, warning/faults are zero, voltage is plausible, and remaining charge exceeds the configured minimum (0.25 by default). Unknown charge is rejected. Confirm fresh bridge data with `started_disarmed: true`, valid state flags, PX4 disarmed, no failsafe, and passing preflight checks. If anything is unresolved, stop here.

**The next command initiates arming and flight. Run it only when the pilot and space are ready.**

```bash
python3 scripts/run_experiment.py --config "$EXPERIMENT" \
  --output "$HOME/bags/hardware" --execute-hardware
```

Expect position-controlled takeoff, settled hover, PX4 trajectory tracking, then landing and disarming. The adapter reports `tracking`, with no acceleration-only handover. The configured trajectory segment lasts 3 seconds; takeoff and settling add time. Look for `segment_started`, `segment_reference_complete`, `segment_settled`, and finally `landed_and_disarmed`.

For a later reviewed experiment, change `EXPERIMENT=...` in terminals 5 and 6 to the matching numbered filename. Finish and inspect the hold flight before advancing to axis or diagonal moves. Do not edit or switch profiles while airborne.

## Recovery and shutdown

The pilot uses the verified takeover controls if behavior is unexpected. Ctrl+C in terminal 6 attempts landing; it is not an emergency motor stop. Keep terminals 1–3 and 5 running through recovery and landing. Do not bypass checks or restart the runner in the air.

After touchdown, stopped motors, confirmed disarming, and runner exit, save the run directory printed under `~/bags/hardware`. Retain its configuration, manifest, CSV, bag, and corresponding PX4 ULog. Stop terminal 5, then 3, 4, 2, and 1. Shut down the Pi before removing power:

```bash
sudo shutdown -h now
```

## Experiment coordinates

Current profiles explicitly set `trajectory_frame: lab_frd`. Displacements and workspace bounds in these YAML files use the lab's X/right-handed Y/Z-down axes. A positive X displacement follows the lab +X marking; positive Z moves downward. The Z and XYZ example flights use negative Z displacement to climb. `takeoff_height_m` remains a positive upward distance, independent of this coordinate choice.

The launch file and runner share one conversion helper. Internally, project ENU coordinates are `[lab_y, lab_x, -lab_z]`; `/uam/state`, `/uam/reference`, node parameters, and the existing tracking CSV/plots remain in that internal frame. The manifest records the input frame and includes `lab_start`/`lab_endpoint` beside every internal segment endpoint. Original YAML is saved with the run. `project_enu` remains available explicitly for older-style experiments; missing frame declarations are rejected.

Restart the launch after this update; no in-flight frame changes are supported. With output disabled, verify that a lab +X reference increases internal `/uam/reference.position.y`, lab +Y increases internal X, and upward motion increases internal Z. The physical workspace limits have not changed, although their YAML ordering and Z signs have. Direct segment-service requests still use project ENU.
