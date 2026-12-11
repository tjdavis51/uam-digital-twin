# UAM Digital Twin

A C++ trajectory library connected to PX4 through ROS 2. The default `px4_tracking` mode lets PX4 track position, velocity, and acceleration feedforward; `external_pd` retains our PD baseline. The physical UAM and temporary PX4/Gazebo X500 fixture share the trajectory generator and experiment runner. Simcenter integration remains future work.

The physical hold has flown successfully. The new sequence interface has passed VM tests; its physical validation is the next step.

- [VM setup and validation](docs/VM_VALIDATION.md)
- [Concise hardware flight commands](docs/HARDWARE_FLIGHT.md)
- [Hardware setup, disarmed checks, and flight progression](docs/HARDWARE_VALIDATION.md)
- [Adding experiments and testing changes](docs/EXPERIMENT_RUNNER.md)
- [Versions, conventions, and interfaces](docs/SYSTEM.md)
- [Arm-control skeleton and mock testing](src/uam_arm/README.md)

Choose a numbered profile under `experiments/sitl` or `experiments/hardware`. Matching filenames describe matching trajectory segments; vehicle limits and takeoff heights remain backend-specific. Start with `01_hold.yaml`, then progress through the axis and diagonal cases.

On the existing VM, build from `~/dev/uam-runtime-test` with `./scripts/build_project.sh`. On the Pi, build from `~/dev/UAM_Digital_Twin` with `bash scripts/hardware/build.sh`. Follow the relevant validation guide for the required terminals and ROS overlays.

After starting the simulator and controller stack as documented, this command initiates the simulated flight:

```bash
python3 scripts/run_experiment.py --config experiments/sitl/01_hold.yaml --execute-sitl
```

Use `--check-config` instead to inspect a plan without ROS or flight actions. Recordings stay under `~/bags/<backend>` and are not source files. Routine numerical and planning checks run with `./scripts/test_sequences.sh` (Python requires PyYAML).
