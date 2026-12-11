# uam_px4

`state_adapter_node` converts PX4 telemetry into normalized ENU/FLU state,
including freshness, estimator validity, quaternion conversion, and reset epochs.
It never commands the aircraft.

`command_adapter_node` owns the flight lifecycle, Offboard heartbeat and final
command checks. It forwards a complete trajectory reference in `px4_tracking`
mode or acceleration/yaw in `external_pd` mode. It never combines the two sources.
Flight output is disabled by default. `hardware_command_adapter_node` uses the
same implementation with an explicit hardware commissioning gate and battery checks.

`frame_conversions.cpp` contains the coordinate mathematics. `command_checks.hpp`
contains ROS-free reference-limit and battery checks, tested on the Mac. ROS
lifecycle tests run separately in the VM before flight validation.

See [system conventions](../../docs/SYSTEM.md) and
[experiment configuration](../../docs/EXPERIMENT_RUNNER.md). Rebuild and restart
all project nodes after the reference/diagnostic message changes; keep the
hardware and simulator PX4 message overlays separate.
