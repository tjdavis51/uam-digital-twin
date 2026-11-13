#!/usr/bin/env python3
"""Run a configured trajectory sequence using PX4 and the C++ controller.

The same configuration must be supplied to launch and this runner. Flight requires
an explicit backend-specific execution flag; --check-config does not load ROS.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid


# sequence data lives outside ros__parameters because ROS parameters cannot hold lists of mappings
# old profiles are translated here so there is only one execution path
LEGACY_TRAJECTORY_PARAMETERS = {'axis', 'displacement_m', 'duration_s'}


def experiment_segments(config):
    experiment = config['experiment_runner']['ros__parameters']
    if 'segments' in config:
        if any(key in experiment for key in ['experiment_type', 'initial_hold_s', 'final_hold_s']):
            raise ValueError('Do not mix segments with legacy experiment settings')
        if LEGACY_TRAJECTORY_PARAMETERS.intersection(config['controller']['ros__parameters']):
            raise ValueError('Trajectory settings belong in segments, not controller parameters')
        segments = config['segments']
        if not isinstance(segments, list) or not segments:
            raise ValueError('segments must be a nonempty list')
        return segments
    kind = experiment.get('experiment_type')
    if kind not in ('hold', 'smooth_axis'):
        raise ValueError('Provide segments or a valid legacy experiment_type')
    segments = []
    for key in ['initial_hold_s', 'final_hold_s']:
        value = experiment.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            raise ValueError(f'{key} must be finite and nonnegative')
    if kind == 'hold' and experiment['final_hold_s'] != 0:
        raise ValueError('Legacy hold requires final_hold_s = 0')
    if experiment['initial_hold_s'] > 0:
        segments.append({'type': 'hold', 'duration_s': experiment['initial_hold_s']})
    if kind == 'smooth_axis':
        control = config['controller']['ros__parameters']
        axis = control.get('axis')
        if type(axis) is not int or axis not in (0, 1, 2):
            raise ValueError('axis must be 0, 1, or 2')
        displacement = [0.0, 0.0, 0.0]
        displacement[axis] = control.get('displacement_m')
        segments.append({'type': 'smooth_move', 'duration_s': control.get('duration_s'),
                         'displacement_m': displacement})
    if experiment['final_hold_s'] > 0:
        segments.append({'type': 'hold', 'duration_s': experiment['final_hold_s']})
    if not segments:
        raise ValueError('Experiment must contain at least one segment')
    return segments


def resolve_plan(start, config):
    # each endpoint follows the preceding planned endpoint, never a noisy measured position
    common = config['/**']['ros__parameters']
    def check(point):
        if len(point) != 3 or any(not math.isfinite(x) or x < lo or x > hi for x, lo, hi in
                zip(point, common['minimum_position_m'], common['maximum_position_m'])):
            raise ValueError('Planned takeoff or trajectory endpoint outside configured bounds')
    check(start)
    point = list(start)
    plan = []
    for index, segment in enumerate(experiment_segments(config)):
        end = [x + d for x, d in zip(point, segment.get('displacement_m', [0, 0, 0]))]
        try:
            check(end)
        except ValueError as error:
            raise ValueError(f'Segment {index + 1}: {error}') from error
        plan.append(dict(segment, start=list(point), endpoint=end))
        point = end
    return plan


# keep configuration checks independent of ROS so we can exercise them on the Mac
def validate_config(config):
    if not isinstance(config, dict):
        raise ValueError('Configuration must be a mapping')
    sections = {}
    for name in ['/**', 'state_adapter', 'controller', 'command_adapter', 'experiment_runner']:
        try:
            values = config[name]['ros__parameters']
        except (KeyError, TypeError) as error:
            raise ValueError(f'Missing {name}.ros__parameters') from error
        if not isinstance(values, dict):
            raise ValueError(f'{name}.ros__parameters must be a mapping')
        sections[name] = values
    common = sections['/**']
    control = sections['controller']
    adapter = sections['command_adapter']
    experiment = sections['experiment_runner']
    if adapter.get('backend') not in ('sitl', 'hardware'):
        raise ValueError('backend must be sitl or hardware')
    def number(values, name, positive=False):
        value = values.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{name} must be a finite number')
        if value < 0 or (positive and value == 0):
            raise ValueError(f'{name} must be {"positive" if positive else "nonnegative"}')
        return value

    for name in ['settling_timeout_s', 'maximum_tracking_error_m']:
        number(experiment, name, positive=True)
    if experiment['settling_timeout_s'] <= 2.0:
        raise ValueError('settling_timeout_s must exceed the two-second settling interval')
    for name in ['maximum_speed_m_s', 'horizontal_acceleration_m_s2', 'vertical_acceleration_m_s2',
                 'state_timeout_s', 'command_timeout_s']:
        number(common, name, positive=True)
    number(adapter, 'takeoff_height_m', positive=True)
    for name in ['minimum_position_m', 'maximum_position_m']:
        value = common.get(name)
        if not isinstance(value, list) or len(value) != 3 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value):
            raise ValueError(f'{name} must contain three finite numbers')
    if any(lo >= hi for lo, hi in zip(common['minimum_position_m'], common['maximum_position_m'])):
        raise ValueError('Minimum bounds must be below maximum bounds')
    for index, segment in enumerate(experiment_segments(config)):
        label = f'segment {index + 1}'
        if not isinstance(segment, dict) or segment.get('type') not in ('hold', 'smooth_move'):
            raise ValueError(f'{label}: type must be hold or smooth_move')
        allowed = {'type', 'duration_s', 'displacement_m'} if segment['type'] == 'smooth_move' else {'type', 'duration_s'}
        if set(segment) - allowed:
            raise ValueError(f'{label}: unexpected fields {set(segment) - allowed}')
        duration = number(segment, 'duration_s', positive=True)
        displacement = segment.get('displacement_m', [0.0, 0.0, 0.0])
        if segment['type'] == 'smooth_move' and 'displacement_m' not in segment:
            raise ValueError(f'{label}: displacement_m is required')
        if not isinstance(displacement, list) or len(displacement) != 3 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in displacement):
            raise ValueError(f'{label}: displacement_m must contain three finite numbers')
        peak_speed = 1.875 * math.hypot(*displacement) / duration
        factor = (10 * math.sqrt(3) / 3) / duration / duration
        horizontal = factor * math.hypot(*displacement[:2])
        vertical = factor * abs(displacement[2])
        if (not all(math.isfinite(x) for x in [peak_speed, horizontal, vertical]) or
                peak_speed > common['maximum_speed_m_s'] or
                horizontal >= common['horizontal_acceleration_m_s2'] or
                vertical >= common['vertical_acceleration_m_s2']):
            raise ValueError(f'{label}: trajectory exceeds speed or acceleration limits')
    return adapter['backend'], experiment


def load_and_validate_config(path):
    import yaml
    try:
        config = yaml.safe_load(path.read_text())
    except yaml.YAMLError as error:
        raise ValueError(f'Invalid YAML in {path}: {error}') from error
    validate_config(config)
    return config


def validate_execution(config, selected_backend):
    backend, _ = validate_config(config)
    if selected_backend != backend:
        raise ValueError('Execution flag does not match the configuration backend')
    if backend == 'hardware' and config['command_adapter']['ros__parameters'].get('commissioning_complete') is not True:
        raise ValueError('Complete hardware commissioning before flight')


def checked_endpoint(start, config, include_move=True):
    if include_move:
        return resolve_plan(start, config)[-1]['endpoint']
    common = config['/**']['ros__parameters']
    if len(start) != 3 or any(not math.isfinite(x) or x < lo or x > hi for x, lo, hi in
            zip(start, common['minimum_position_m'], common['maximum_position_m'])):
        raise ValueError('Planned takeoff outside configured bounds')
    return list(start)


def reference_is_new(reference, previous_sequence, epoch, after_ns):
    # generation time distinguishes a new trajectory from delayed messages of the old hold
    return (reference is not None and reference.sequence_id > previous_sequence and
            reference.frame_epoch == epoch and
            reference.header.stamp.sec * 1_000_000_000 + reference.header.stamp.nanosec >= after_ns)


def run_selected_experiment(runner, config, hold_target, event):
    experiment = config['experiment_runner']['ros__parameters']
    for index, segment in enumerate(resolve_plan(hold_target, config)):
        runner.wait_settled(segment['start'], experiment['settling_timeout_s'])
        segment_id = runner.start_segment(segment, index)
        event(f'segment_started: {index + 1} {segment["type"]} {segment_id}')
        runner.wait(lambda: runner.reference.segment_id == segment_id and runner.reference.segment_complete,
                    segment['duration_s'] + 5.0, f'Segment {index + 1} did not finish')
        event(f'segment_reference_complete: {index + 1}')
        runner.wait_settled(segment['endpoint'], experiment['settling_timeout_s'])
        event(f'segment_settled: {index + 1}')


# this script supervises a flight, the C++ node still calculates every PD command
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--execute-hardware', action='store_true')
    action.add_argument('--execute-sitl', action='store_true')
    action.add_argument('--check-config', action='store_true')
    args = parser.parse_args()
    try:
        config = load_and_validate_config(args.config)
        backend, experiment = validate_config(config)
        if args.check_config:
            print(f'Valid {backend} configuration; no ROS or flight actions started')
            print(json.dumps(experiment_segments(config), indent=2))
            print('Absolute workspace bounds are checked after the takeoff origin is known')
            return
        validate_execution(config, 'hardware' if args.execute_hardware else 'sitl')
    except (ValueError, OSError) as error:
        parser.error(str(error))
    hardware = backend == 'hardware'
    if args.output is None:
        args.output = Path.home() / 'bags' / backend
    common = config['/**']['ros__parameters']
    control = config['controller']['ros__parameters']
    adapter = config['command_adapter']['ros__parameters']

    # import ROS only after validating the plan and explicit execution choice
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import Parameter as ParameterMessage
    from std_srvs.srv import Trigger
    from std_msgs.msg import String
    from px4_msgs.msg import VehicleStatus, VehicleLandDetected
    from uam_interfaces.srv import StartSegment
    from uam_interfaces.msg import EstimatedState, TrajectoryReference, ControllerDiagnostics
    from rclpy.qos import qos_profile_sensor_data

    # give every attempt its own folder, including failed experiments
    run_id = time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8]
    directory = args.output / run_id
    directory.mkdir(parents=True)
    (directory / 'experiment.yaml').write_text(args.config.read_text())

    # keep a readable record of configuration, events, and the final outcome
    manifest = {'run_id': run_id, 'backend': backend, 'plant': 'physical_uam' if hardware else 'gz_x500', 'arm': 'record physical configuration' if hardware else 'none (stock X500)',
                'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                'experiment_type': 'sequence', 'configuration': config, 'outcome': 'running', 'events': []}
    repo = Path(__file__).resolve().parents[1]

    # record git identity if this copy has repository metadata
    for name, command in [('git_commit', ['git', 'rev-parse', 'HEAD']),
                          ('git_status', ['git', 'status', '--short'])]:
        manifest[name] = subprocess.run(command, cwd=repo, capture_output=True, text=True).stdout.strip()
    # capture actual PX4 source identity and full parameter file after the run
    px4 = Path(os.environ.get('UAM_PX4_DIR', str(Path.home() / 'dev/PX4-Autopilot')))
    manifest['px4_commit'] = subprocess.run(['git', '-C', str(px4), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    manifest['px4_parameters'] = 'See parameters.bson copy if available; verify running source matches this checkout'
    manifest['hardware_ready'] = False
    if hardware:
        manifest['px4_commit'] = 'verify with QGC ver all; local SITL checkout is not hardware evidence'
        manifest['px4_parameters'] = 'export actual flight-controller parameters from QGC before flight'

    import hashlib

    # source hashes still identify files when the VM copy has no git directory
    manifest['source_sha256'] = {str(p.relative_to(repo)): hashlib.sha256(p.read_bytes()).hexdigest()
                                 for p in list(repo.glob('src/**/*')) + list(repo.glob('scripts/**/*.py')) if p.is_file()}
    rclpy.init()


    # this node sends service requests and observes progress
    # it never calculates or publishes acceleration commands
    class Runner(Node):

        # create the subscriptions, service clients, lease timer, and CSV output
        def __init__(self):
            super().__init__('experiment_runner')

            # none means this type of telemetry has not arrived yet
            self.state = self.vehicle = self.landed = self.reference = None
            self.adapter_phase = ''
            self.controller_phase = ''
            self.state_received = self.vehicle_received = self.land_received = self.reference_received = 0.0

            # a periodic lease lets the adapter detect a missing or stalled supervisor
            self.lease_client = self.create_client(Trigger, '/uam/adapter/lease')
            self.lease_future = None
            self.service_clients = {}
            self.segment_client = self.create_client(StartSegment, '/uam/controller/start_segment')
            self.aborting = False
            self.monitor_tracking = False

            # the callbacks below save the latest messages for the sequence to inspect
            self.create_subscription(EstimatedState, '/uam/state', self.on_state, 10)
            self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_vehicle, qos_profile_sensor_data)
            self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected', self.on_land, qos_profile_sensor_data)
            self.create_subscription(TrajectoryReference, '/uam/reference', self.on_reference, 10)
            self.create_subscription(String, '/uam/adapter/status', self.on_adapter, 10)
            self.create_subscription(String, '/uam/controller/status', self.on_controller, 10)
            self.timer = self.create_timer(0.2, self.keep_alive)
            self.csv = (directory / 'tracking.csv').open('w')
            self.csv.write('time,x,y,z,rx,ry,rz,vx,vy,vz,ax,ay,az,lax,lay,laz,saturated,segment_id\n')
            self.create_subscription(ControllerDiagnostics, '/uam/controller/diagnostics', self.on_diagnostics, 10)


        # save both the normalized estimate and its local arrival time
        def on_state(self, message):
            self.state = message
            self.state_received = time.monotonic()


        # cache PX4 arming and navigation status for transition confirmation
        def on_vehicle(self, message):
            self.vehicle = message
            self.vehicle_received = time.monotonic()


        # touchdown and disarming are separate facts, we check both at the end
        def on_land(self, message):
            self.landed = message
            self.land_received = time.monotonic()


        # cache the desired motion for settling checks and plotting
        def on_reference(self, message):
            self.reference = message
            self.reference_received = time.monotonic()


        # save the adapter phase or fault description
        def on_adapter(self, message):
            self.adapter_phase = message.data


        # save whether the controller is holding, moving, idle, or faulted
        def on_controller(self, message):
            self.controller_phase = message.data


        # write quick-view samples only during the PD portion of this experiment
        def on_diagnostics(self, d):
            # the bag is authoritative. This CSV is a convenient sampled view;
            # exact state/reference association uses sequence IDs in the bag
            if not self.monitor_tracking or not d.command_valid or self.state is None or self.reference is None:
                return
            p, r, v = self.state.position, self.reference.position, self.state.velocity
            a, limited = d.requested_acceleration, d.limited_acceleration
            values = [d.header.stamp.sec + d.header.stamp.nanosec * 1e-9,
                      p.x, p.y, p.z, r.x, r.y, r.z, v.x, v.y, v.z,
                      a.x, a.y, a.z, limited.x, limited.y, limited.z,
                      int(d.horizontal_acceleration_limited or d.vertical_acceleration_limited),
                      self.reference.segment_id]
            self.csv.write(','.join(str(x) for x in values) + '\n')


        # do not stack up lease requests if the previous response is delayed
        def keep_alive(self):
            if self.lease_client.service_is_ready() and (self.lease_future is None or self.lease_future.done()):
                self.lease_future = self.lease_client.call_async(Trigger.Request())


        # give ROS an opportunity to dispatch a callback while we wait
        def spin_once(self):
            rclpy.spin_once(self, timeout_sec=0.05)


        # wait with a deadline while still processing incoming messages
        # normal flight waits also check runtime faults, tracking, and recording health
        def wait(self, predicate, seconds, description, monitor=True):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                self.spin_once()
                if monitor and (self.adapter_phase.startswith('fault') or self.controller_phase.startswith('fault')):
                    raise RuntimeError(f'Runtime fault: {self.adapter_phase}; {self.controller_phase}')

                # a running process is not proof that the aircraft is tracking its reference
                if monitor and self.monitor_tracking:
                    if not self.valid_state() or time.monotonic() - self.vehicle_received >= 1.0:
                        raise RuntimeError('State or vehicle status expired during PD experiment')
                    if self.reference is None or time.monotonic() - self.reference_received > common['command_timeout_s']:
                        raise RuntimeError('Trajectory reference expired during PD experiment')
                    if self.vehicle.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                        raise RuntimeError('PX4 left Offboard; do not resume experiment')
                    p, r = self.state.position, self.reference.position
                    limit = experiment['maximum_tracking_error_m']
                    if math.dist([p.x, p.y, p.z], [r.x, r.y, r.z]) > limit:
                        raise RuntimeError(f'PD tracking error exceeded {limit} m')
                    if self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                        raise RuntimeError('Aircraft disarmed during PD experiment')
                if not self.aborting and recorder.poll() is not None:
                    raise RuntimeError('Recorder stopped unexpectedly')
                if predicate():
                    return
            raise TimeoutError(description)


        def wait_interval(self, duration, description):
            # use the normal monitored wait so subscriptions and the lease stay alive
            start = time.monotonic()
            self.wait(lambda: time.monotonic() - start >= duration,
                      duration + 5.0, description + ' timed out')


        def start_reference(self, service):
            # require a sample generated after the service response, not a queued old hold
            previous_sequence = self.reference.sequence_id if self.reference is not None else -1
            self.call(service)
            after = self.get_clock().now().nanoseconds
            epoch = self.state.frame_epoch
            def updated():
                return reference_is_new(self.reference, previous_sequence, epoch, after)
            self.wait(updated, 5.0, 'No fresh reference after ' + service)


        def start_segment(self, segment, index):
            # unique ids prevent delayed references from satisfying the next segment's wait
            request = StartSegment.Request()
            request.segment_id = f'{run_id}:{index + 1}'
            request.trajectory_type = segment['type']
            request.frame_epoch = self.state.frame_epoch
            request.endpoint.x, request.endpoint.y, request.endpoint.z = map(float, segment['endpoint'])
            request.duration_s = float(segment['duration_s'])
            self.wait(self.segment_client.service_is_ready, 5, 'Segment service unavailable')
            future = self.segment_client.call_async(request)
            self.wait(future.done, 5, 'Segment request timed out')
            response = future.result()
            if response is None or not response.success:
                raise RuntimeError(f'Segment rejected: {response.message if response else "no response"}')
            self.wait(lambda: self.reference is not None and
                      self.reference.segment_id == request.segment_id and
                      self.reference.frame_epoch == request.frame_epoch,
                      5, 'No reference for accepted segment')
            return request.segment_id


        # reuse service clients and wait for a bounded response
        # a successful request still needs telemetry confirmation of the actual action
        def call(self, name):
            if name not in self.service_clients:
                self.service_clients[name] = self.create_client(Trigger, name)
            client = self.service_clients[name]
            self.wait(client.service_is_ready, 10, f'Service unavailable: {name}', monitor=False)
            future = client.call_async(Trigger.Request())
            self.wait(future.done, 5, f'Service timeout: {name}', monitor=False)
            response = future.result()
            if response is None or not response.success:
                raise RuntimeError(f'{name}: {response.message if response else "no response"}')
            event(name + ': ' + response.message)


        # require recent receipt and all flags needed by translational control
        def valid_state(self):
            s = self.state
            return s is not None and time.monotonic() - self.state_received < common['state_timeout_s'] and all([
                s.time_sync_valid, s.attitude_valid, s.position_xy_valid, s.position_z_valid,
                s.velocity_xy_valid, s.velocity_z_valid])


        # being close to a target is not sufficient if we are still moving through it
        def settled(self, target):
            if not self.valid_state():
                return False
            p, v = self.state.position, self.state.velocity
            return math.dist([p.x, p.y, p.z], target) < 0.15 and math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z) < 0.2


        # require two continuous seconds near the target at low speed
        # leaving tolerance resets the timer rather than accumulating separate visits
        def wait_settled(self, target, timeout):
            since = None

            # nonlocal lets this nested callback update the timer in wait_settled
            def stable():
                nonlocal since
                if not self.settled(target):
                    since = None
                    return False
                if since is None:
                    since = time.monotonic()
                return time.monotonic() - since >= 2.0
            self.wait(stable, timeout, 'Aircraft did not settle at target')


        # compare what the nodes loaded against the intended experiment configuration
        def verify_parameters(self):
            # record and compare actual node settings. A YAML file on disk alone
            # is not proof that the running nodes are using it
            actual = {}
            for node_name in ['state_adapter', 'controller', 'command_adapter']:

                # shared YAML values apply across nodes, but each node only declares what it uses
                expected = dict(common)
                if node_name == 'state_adapter':
                    expected = {key: common[key] for key in ['use_sim_time', 'state_timeout_s']}
                expected.update(config[node_name]['ros__parameters'])
                if node_name == 'controller':
                    for key in LEGACY_TRAJECTORY_PARAMETERS:
                        expected.pop(key, None)
                if node_name == 'command_adapter':
                    expected['enable_flight'] = True
                client = self.create_client(GetParameters, f'/{node_name}/get_parameters')
                self.wait(client.service_is_ready, 10, 'Parameter service unavailable', monitor=False)

                # read the actual values through the standard ROS parameter service
                request = GetParameters.Request()
                request.names = list(expected)
                future = client.call_async(request)
                self.wait(future.done, 5, 'Parameter read timed out', monitor=False)
                result = future.result()
                if result is None or len(result.values) != len(request.names):
                    raise RuntimeError(f'Incomplete parameter response from {node_name}')
                actual[node_name] = {}
                for name, value in zip(request.names, result.values):
                    # some shared YAML entries are deliberately unused by a node
                    if value.type == 0:
                        raise RuntimeError(f'Undeclared required parameter: {node_name}.{name}')
                    observed = Parameter.from_parameter_msg(ParameterMessage(name=name, value=value)).value
                    if isinstance(expected[name], list):
                        observed = list(observed)
                    actual[node_name][name] = observed
                    if observed != expected[name]:
                        raise RuntimeError(f'Running parameter mismatch: {node_name}.{name}')
            manifest['actual_parameters'] = actual


    # save progress immediately so interrupted runs still have useful evidence
    def event(message):
        print(message, flush=True)
        manifest['events'].append({'time': time.time(), 'message': message})
        (directory / 'manifest.json').write_text(json.dumps(manifest, indent=2))


    # record the normalized control loop and the PX4 messages needed to explain it
    topics = ['/uam/state', '/uam/reference', '/uam/command/requested', '/uam/command/limited',
              '/uam/controller/diagnostics', '/uam/controller/status', '/uam/adapter/status',
              '/fmu/in/trajectory_setpoint', '/fmu/in/offboard_control_mode', '/fmu/in/vehicle_command',
              '/fmu/out/vehicle_odometry', '/fmu/out/vehicle_local_position_v1', '/fmu/out/vehicle_status_v1',
              '/fmu/out/vehicle_command_ack', '/fmu/out/vehicle_land_detected', '/fmu/out/failsafe_flags',
              '/fmu/out/timesync_status']
    if hardware:
        topics = [t.replace('/vehicle_local_position_v1', '/vehicle_local_position') for t in topics]
        topics += ['/fmu/in/vehicle_visual_odometry', '/fmu/out/estimator_status_flags',
                   '/uam/mocap/bridge_status', '/uam/mocap/px4_pose_preview',
                   '/vrpn_mocap/TJ_aerial_manipulator/pose']
    bag_log = (directory / 'recorder.log').open('w')
    runner = Runner()

    # run rosbag as a separate process with its console output saved in the run folder
    recorder = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(directory / 'bag'), '--topics', *topics],
                                stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True)

    # remember whether an exception should trigger an attempt to land
    flight_started = False
    try:
        event('Waiting for nodes and valid state')
        runner.verify_parameters()
        if hardware:
            for topic in ['/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint']:
                if runner.count_publishers(topic) != 1:
                    raise RuntimeError(f'Expected exactly one command publisher: {topic}')
        runner.wait(lambda: runner.valid_state() and runner.vehicle is not None and runner.landed is not None,
                    30, 'No valid state/status/land telemetry')

        # require a continuous interval of valid state before preparing flight
        ready_since = None

        # restart the readiness timer if any required validity flag drops
        def stable_readiness():
            nonlocal ready_since
            if not runner.valid_state():
                ready_since = None
                return False
            if ready_since is None:
                ready_since = time.monotonic()
            return time.monotonic() - ready_since >= 2.0
        runner.wait(stable_readiness, 15, 'State did not remain valid for two seconds')
        # confirm the recorder has actually discovered critical sources before arming

        # do not arm until the recorder discovers the essential streams
        critical_topics = ['/uam/state', '/uam/reference', '/uam/command/limited',
                           '/uam/controller/diagnostics', '/fmu/out/vehicle_status_v1']

        # look for actual subscription confirmations in the recorder log
        def recorder_ready():
            lines = (directory / 'recorder.log').read_text().splitlines()
            return all(any('Subscribed to topic' in line and topic in line for line in lines)
                       for topic in critical_topics)
        runner.wait(recorder_ready, 15, 'Recorder did not subscribe to required topics')

        # takeoff is relative to the current estimate, positive ENU z means up
        initial = runner.state.position
        hover_target = [initial.x, initial.y, initial.z + adapter['takeoff_height_m']]
        checked_endpoint([initial.x, initial.y, initial.z], config, include_move=False)
        checked_endpoint(hover_target, config)
        event('plan_validated')

        # clear any controller activity remaining from a previous experiment
        runner.call('/uam/controller/stop')
        runner.call('/uam/adapter/lease')
        runner.call('/uam/adapter/prepare')
        flight_started = True
        start = time.monotonic()
        runner.wait(lambda: time.monotonic() - start > 1.5, 3, 'Prestream timeout')

        # request offboard and arming in order, then confirm each through telemetry
        runner.call('/uam/adapter/offboard')
        runner.wait(lambda: runner.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD,
                    10, 'Offboard mode not confirmed')
        runner.call('/uam/adapter/arm')
        runner.wait(lambda: runner.vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED,
                    10, 'Arming not confirmed')
        event('takeoff_started')
        runner.wait_settled(hover_target, experiment['settling_timeout_s'])
        event('PX4 position hover established')
        event('px4_hover_settled')
        runner.start_reference('/uam/controller/hold')
        hold_position = runner.reference.position
        hold_target = [hold_position.x, hold_position.y, hold_position.z]
        manifest['resolved_plan'] = resolve_plan(hold_target, config)
        runner.call('/uam/adapter/acceleration')
        runner.monitor_tracking = True
        runner.wait(lambda: runner.adapter_phase == 'acceleration', 5, 'Acceleration forwarding not confirmed')
        run_selected_experiment(runner, config, hold_target, event)

        # handoff landing to PX4 and stop project controller publication
        event('landing_requested')
        runner.monitor_tracking = False
        runner.call('/uam/adapter/land')
        runner.call('/uam/controller/stop')
        runner.wait(lambda: time.monotonic()-runner.land_received<2 and time.monotonic()-runner.vehicle_received<1 and
                    runner.landed.landed and runner.vehicle.arming_state==VehicleStatus.ARMING_STATE_DISARMED,
                    45, 'Landing/disarming not confirmed', monitor=False)
        manifest['outcome'] = 'completed'
        event('landed_and_disarmed')

    # include Ctrl+C in the cleanup path so interrupted flights can attempt landing
    # record cleanup errors separately from the original failure
    except BaseException as error:
        runner.aborting = True
        manifest['outcome'] = 'failed'
        event(f'Experiment failed: {error}')
        if flight_started:
            try:
                runner.call('/uam/adapter/land')
                runner.call('/uam/controller/stop')
                runner.wait(lambda: runner.landed is not None and runner.vehicle is not None and
                            time.monotonic()-runner.land_received<2 and time.monotonic()-runner.vehicle_received<1 and
                            runner.landed.landed and runner.vehicle.arming_state==VehicleStatus.ARMING_STATE_DISARMED,
                            45, 'Abort landing not confirmed', monitor=False)
                event('Abort landing confirmed')
            except BaseException as cleanup_error:
                event(f'Landing not confirmed; inspect PX4/operator: {cleanup_error}')
        raise

    # sigint lets rosbag finish its files before we save metadata and shut ROS down
    finally:
        recorder.send_signal(signal.SIGINT)
        try:
            recorder.wait(timeout=15)
        except subprocess.TimeoutExpired:
            recorder.terminate()
            recorder.wait(timeout=5)
        runner.csv.close()
        bag_log.close()
        import shutil
        for candidate in ([] if hardware else px4.glob('build/px4_sitl_default/rootfs/parameters.bson')):
            shutil.copy2(candidate, directory / 'parameters.bson')
        manifest['recording_returncode'] = recorder.returncode
        manifest['finished_utc'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        (directory / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        runner.destroy_node()
        rclpy.shutdown()
        print(f'Run saved in {directory}')


# importing this file does not start a flight
if __name__ == '__main__':
    main()
