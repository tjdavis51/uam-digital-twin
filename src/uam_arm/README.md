# Arm sweep

The arm runs as a separate ROS node. The bench and hover demos use the same
AX-12A driver and measured-settling checks. Existing flight profiles do not
start or require an arm node.

## Bench on ROS Jazzy

Build the arm and interface packages into the intended overlay. The Python
interpreter used by the arm node needs the ROBOTIS `dynamixel-sdk` package
and its serial dependency. Connect the supported TTL adapter and the servo
power supply, secure the arm, and use a ROS domain separate from flight.

In the arm terminal, source Jazzy and the overlay, then run from the repo root:

```bash
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run uam_arm arm_node --ros-args --params-file src/uam_arm/config/ax12a.yaml \
  -p device:=/path/to/verified/serial/device
```

In another terminal with the same overlay and ROS domain:

```bash
ros2 topic echo /uam/arm/status --once
python3 scripts/run_experiment.py --config experiments/demo/02_arm_sweep.yaml --execute-arm-bench
```

The bench command connects only to arm endpoints. It moves once toward the
positive extreme, once toward the negative extreme, then back to center.
Confirm which direction those poses represent on the assembled arm. The
provisional range comes from the old script's approximately 60–240 servo
degrees, referenced to raw center 512. It is a starting sweep range to verify
on the bench. The driver checks the stored servo limits but cannot measure
mechanical clearance.

The node reads the servo identity and EEPROM limits at startup. On the first
motion it preloads measured positions and sets a nonzero joint-mode speed
before enabling torque. Timeout, abort, and clean node shutdown attempt to
hold the measured position. Torque stays enabled until the operator safely
powers down. A USB, process, or power failure can prevent a hold command from
reaching the servos. See the [ROBOTIS AX-12A control table](https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/).

## Hover demo

`experiments/demo/02_arm_sweep.yaml` is a separate hardware profile with
flight commissioning disabled by default. It takes off, settles into hover,
runs a three-second hold, and keeps that reference during each arm move.
The runner supervises aircraft health and the arm's measured feedback, records
`/uam/arm/status`, and waits for the aircraft to settle before landing.

After the physical bench checks, verify the workspace and commission that
profile. Start the arm node separately in the flight ROS domain, using the
same calibration and rate as the profile. The flight preflight compares those
parameters against the running arm node. Use the regular hardware launch
and runner with the arm profile in both terminals.

## Local checks

```bash
PYTHONPATH=src/uam_arm python3 -m unittest discover -s src/uam_arm/test -v
```

The mock arm node remains available with `src/uam_arm/config/arm.yaml`.
