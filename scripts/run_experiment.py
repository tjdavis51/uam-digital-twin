#!/usr/bin/env python3
"""One explicit SITL experiment: PX4 hold -> our PD -> smooth move -> land.

Start the nodes with the SAME YAML file before running this script. Nothing
arms on import. Flight requires both the adapter flag and --execute-sitl.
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


# this script supervises a flight, the C++ node still calculates every PD command
def main():

    # require an explicit flight option and allow a shorter hold-only experiment
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path(__file__).resolve().parents[1] / 'experiments/sitl_x500.yaml')
    parser.add_argument('--output', type=Path, default=Path.home() / 'bags')
    parser.add_argument('--execute-sitl', action='store_true')
    parser.add_argument('--hold-only', action='store_true')
    args = parser.parse_args()
    if not args.execute_sitl:
        parser.error('Explicit --execute-sitl is required; this runner does not authorize hardware flight')

    # import ROS here so --help also works on a machine without ROS installed
    import yaml
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import Parameter as ParameterMessage
    from std_srvs.srv import Trigger
    from std_msgs.msg import String
    from px4_msgs.msg import VehicleStatus, VehicleLandDetected
    from uam_interfaces.msg import EstimatedState, TrajectoryReference, ControllerDiagnostics
    from rclpy.qos import qos_profile_sensor_data


    # read the same YAML used by launch, then later check actual node parameters
    config = yaml.safe_load(args.config.read_text())
    common = config['/**']['ros__parameters']
    control = config['controller']['ros__parameters']
    adapter = config['command_adapter']['ros__parameters']
    if adapter['backend'] != 'sitl':
        raise ValueError('This runner is only for the SITL profile')

    # give every attempt its own folder, including failed experiments
    run_id = time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8]
    directory = args.output / run_id
    directory.mkdir(parents=True)
    (directory / 'experiment.yaml').write_text(args.config.read_text())

    # keep a readable record of configuration, events, and the final outcome
    manifest = {'run_id': run_id, 'backend': 'sitl', 'plant': 'gz_x500', 'arm': 'none (stock X500)',
                'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                'configuration': config, 'outcome': 'running', 'events': []}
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

    import hashlib

    # source hashes still identify files when the VM copy has no git directory
    manifest['source_sha256'] = {str(p.relative_to(repo)): hashlib.sha256(p.read_bytes()).hexdigest()
                                 for p in repo.glob('src/**/*') if p.is_file()}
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
            self.state_received = self.vehicle_received = self.land_received = 0.0

            # a periodic lease lets the adapter detect a missing or stalled supervisor
            self.lease_client = self.create_client(Trigger, '/uam/adapter/lease')
            self.lease_future = None
            self.service_clients = {}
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
            self.csv.write('time,x,y,z,rx,ry,rz,vx,vy,vz,ax,ay,az,lax,lay,laz,saturated\n')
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
                      int(d.horizontal_acceleration_limited or d.vertical_acceleration_limited)]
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
                if monitor and self.monitor_tracking and self.valid_state() and self.reference is not None:
                    p, r = self.state.position, self.reference.position
                    if math.dist([p.x, p.y, p.z], [r.x, r.y, r.z]) > 0.5:
                        raise RuntimeError('PD tracking error exceeded 0.5 m')
                    if self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                        raise RuntimeError('Aircraft disarmed during PD experiment')
                if not self.aborting and recorder.poll() is not None:
                    raise RuntimeError('Recorder stopped unexpectedly')
                if predicate():
                    return
            raise TimeoutError(description)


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
            return s is not None and time.monotonic() - self.state_received < 0.25 and all([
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
        runner.wait_settled(hover_target, 30)
        event('PX4 position hover established')
        runner.call('/uam/controller/hold')
        # discard a reference left over from an earlier experiment. Wait for
        # the next publication from the newly initialized hold
        runner.reference = None
        runner.wait(lambda: runner.reference is not None, 5, 'No controller reference')

        # save the newly initialized hold target rather than an old experiment reference
        hold_position = runner.reference.position
        hold_target = [hold_position.x, hold_position.y, hold_position.z]
        runner.call('/uam/adapter/acceleration')
        runner.monitor_tracking = True
        runner.wait(lambda: runner.adapter_phase == 'acceleration', 5, 'Acceleration forwarding not confirmed')
        start = time.monotonic()
        runner.wait(lambda: time.monotonic() - start > 3.0, 5, 'PD hold interval failed')
        runner.wait_settled(hold_target, 10)
        event('PD hold tracking confirmed')

        # only begin the configured move after the PD hold has settled
        if not args.hold_only:
            reference = runner.reference.position
            endpoint = [reference.x, reference.y, reference.z]
            endpoint[control['axis']] += control['displacement_m']
            runner.call('/uam/controller/run')
            runner.wait(lambda: runner.reference.trajectory_time_s >= control['duration_s'],
                        control['duration_s'] + 5, 'Trajectory did not finish')
            runner.wait_settled(endpoint, 20)

        # handoff landing to PX4 and stop project controller publication
        runner.call('/uam/adapter/land')
        runner.call('/uam/controller/stop')
        runner.wait(lambda: time.monotonic()-runner.land_received<2 and time.monotonic()-runner.vehicle_received<1 and
                    runner.landed.landed and runner.vehicle.arming_state==VehicleStatus.ARMING_STATE_DISARMED,
                    45, 'Landing/disarming not confirmed', monitor=False)
        manifest['outcome'] = 'completed'
        event('Landed and disarmed')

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
        for candidate in px4.glob('build/px4_sitl_default/rootfs/parameters.bson'):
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
