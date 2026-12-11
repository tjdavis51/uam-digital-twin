"""Launch the shared controller stack for SITL or hardware, with output disabled by default."""
from pathlib import Path

import sys

# this helper is installed alongside the launch file
sys.path.insert(0, str(Path(__file__).resolve().parent))
from experiment_frames import normalize_experiment

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def make_nodes(context):
    # launch arguments only become ordinary strings once launch has a context
    backend = LaunchConfiguration('backend').perform(context)
    if backend not in ('sitl', 'hardware'):
        raise ValueError('backend must be sitl or hardware')

    # an explicit configuration takes precedence over the backend's default file
    requested_config = LaunchConfiguration('config').perform(context).strip()
    if requested_config:
        config_path = Path(requested_config).expanduser().resolve()
    else:
        package = Path(get_package_share_directory('uam_control'))
        filename = f'{backend}/01_hold.yaml'
        config_path = package / 'config' / filename

    # catch a wrong profile before starting any nodes
    # node-specific settings override the shared wildcard values below
    with config_path.open() as stream:
        config = normalize_experiment(yaml.safe_load(stream))
    try:
        configured_backend = config['command_adapter']['ros__parameters']['backend']
    except (KeyError, TypeError) as error:
        raise ValueError(f'{config_path}: command_adapter.ros__parameters.backend is required') from error
    if configured_backend != backend:
        raise ValueError(
            f'backend={backend} does not match configuration backend={configured_backend}: {config_path}')

    # select the feedback owner once for both nodes, never independently
    tracking_mode = config.get('tracking_mode')
    if tracking_mode not in ('px4_tracking', 'external_pd'):
        raise ValueError('tracking_mode must be px4_tracking or external_pd')
    for name in ['/**', 'controller', 'command_adapter']:
        if 'tracking_mode' in config[name]['ros__parameters']:
            raise ValueError('tracking_mode belongs at the top level of the experiment')

    # the two PX4 versions expose different local-position topic names
    # only the hardware adapter executable permits the hardware commissioning profile
    executable = 'command_adapter_node'
    remappings = []
    if backend == 'hardware':
        executable = 'hardware_command_adapter_node'
        remappings = [('/fmu/out/vehicle_local_position_v1', '/fmu/out/vehicle_local_position')]

    enabled = ParameterValue(LaunchConfiguration('enable_flight'), value_type=bool)
    # pass only actual node parameters, keeping experiment sequences out of the ROS YAML parser
    common = config['/**']['ros__parameters']
    def parameters(name):
        values = dict(common)
        values.update(config[name]['ros__parameters'])
        if name in ('controller', 'command_adapter'):
            values['tracking_mode'] = tracking_mode
        if name == 'controller':
            for key in ['axis', 'displacement_m', 'duration_s']:
                values.pop(key, None)
        return values
    return [
        Node(package='uam_px4', executable='state_adapter_node', name='state_adapter',
             parameters=[parameters('state_adapter')], remappings=remappings, output='screen'),
        Node(package='uam_control', executable='controller_node', name='controller',
             parameters=[parameters('controller')], output='screen'),
        Node(package='uam_px4', executable=executable, name='command_adapter',
             parameters=[parameters('command_adapter'), {'enable_flight': enabled}], output='screen'),
    ]


def generate_launch_description():
    # preserve the existing simulation default, but require an explicit hardware selection
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='sitl', choices=['sitl', 'hardware']),
        DeclareLaunchArgument('config', default_value='',
                              description='ROS parameter file; empty selects the backend default'),
        DeclareLaunchArgument('enable_flight', default_value='false'),
        OpaqueFunction(function=make_nodes),
    ])
