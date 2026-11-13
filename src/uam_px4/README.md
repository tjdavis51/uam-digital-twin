# uam_px4

`state_adapter_node` converts PX4 telemetry into `/uam/state` in ENU/FLU,
including freshness, estimator validity, quaternion conversion, and reset epochs.
It never commands the aircraft.

`command_adapter_node` translates normalized acceleration/yaw to PX4 setpoints
and owns the offboard heartbeat, lifecycle services, and watchdogs. Flight output
is disabled by default. This first release enables actuation only for SITL.

`frame_conversions.cpp` contains the independently tested coordinate mathematics.
The classes live in their executable source files; the reusable conversion
functions have a header under `include/uam_px4`.

See [the runtime guide](../../docs/EXPERIMENT_RUNNER.md) for exact topic names, services,
parameter conventions, build steps, and the tested simulation sequence. The
pinned `px4_msgs` support workspace must be sourced for the build. Hardware
compatibility and flight approval remain separate work.
