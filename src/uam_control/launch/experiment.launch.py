"""Start our three nodes. PX4 and the DDS agent are started separately."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ros launch calls this function to assemble the processes and arguments
def generate_launch_description():

    # find the installed configuration without depending on the current directory
    default = str(Path(get_package_share_directory("uam_control")) / "config" / "sitl_x500.yaml")

    # launch substitutions are resolved when the launch actually runs
    config = LaunchConfiguration("config")

    # interpret the argument as a boolean, not a string containing true or false
    enabled = ParameterValue(LaunchConfiguration("enable_flight"), value_type=bool)

    # start the three nodes with one shared configuration
    # flight output remains disabled unless explicitly enabled
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        DeclareLaunchArgument("enable_flight", default_value="false"),
        Node(package="uam_px4", executable="state_adapter_node", name="state_adapter", parameters=[config], output="screen"),
        Node(package="uam_control", executable="controller_node", name="controller", parameters=[config], output="screen"),
        Node(package="uam_px4", executable="command_adapter_node", name="command_adapter",
             parameters=[config, {"enable_flight": enabled}], output="screen"),
    ])
