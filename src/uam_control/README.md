# uam_control

`controller_node` wraps the backend-independent `uam_core` library in ROS 2.
It receives normalized state, samples a hold or smooth-axis trajectory, computes
PD acceleration, applies limits, and publishes commands and diagnostics at 50 Hz.

Read `src/controller_node.cpp` starting at the constructor, then `tick()`. The
constructor creates subscriptions, publishers, and three Trigger services:

- `/uam/controller/hold`: capture current position and yaw as a hold reference.
- `/uam/controller/run`: start the configured single-axis move from that hold.
- `/uam/controller/stop`: stop command publication.

The node never arms PX4. The experiment runner and command adapter handle flight
lifecycle. See [the runtime guide](../../docs/EXPERIMENT_RUNNER.md) for build and execution
instructions. This package installs the combined launch file and default YAML.
The empty include/test folders are reserved for future extraction; no separate
class header is required for this executable-only implementation.
