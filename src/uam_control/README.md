# uam_control

`controller_node` samples the shared hold and smooth XYZ trajectories at 50 Hz.
In `px4_tracking` mode it publishes references for PX4 feedback. In `external_pd`
mode it also computes and limits acceleration using the unchanged `uam_core` PD.

The initial hold captures position and yaw. `start_segment` accepts the next
planned endpoint and duration. `stop` stops references and commands; the runner
requests landing separately. Read the constructor, `start_segment()`, and `tick()`
in `src/controller_node.cpp` to follow the implementation.

The combined launch file distributes one experiment's `tracking_mode` to both
controller and adapter. See [experiment configuration](../../docs/EXPERIMENT_RUNNER.md)
for modes, services, recording semantics, and validation steps.
