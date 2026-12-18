"""Four-arm sorting cell: own planning, scheduling and control (no cuRobo)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = {
    'belt_speed': ('0.15', float, 'belt speed, m/s'),
    'spawn_period_s': ('1.5', float, 'seconds between two items'),
    'seed': ('7', int, 'random seed of the feeder'),
    'bin_exchange': ('true', bool, 'items stay in the bins; a full bin is swapped for an empty one'),
    'bin_capacity': ('6', int, 'items a bin holds, 2..6 (more heaps up above the rim)'),
    'run_seconds': ('0.0', float, 'stop after this simulated time; 0 runs until closed'),
    'headless': ('false', bool, 'run without a window'),
    'record_directory': ('', str, 'write events.jsonl, signals.csv and summary.json here'),
}


def generate_launch_description():
    scene = os.path.join(get_package_share_directory('dual_arm_mujoco'), 'models', 'conveyor_scene_bins.xml')
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=kind) for name, (_, kind, _) in ARGUMENTS.items()}
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value, description=text) for name, (value, _, text) in ARGUMENTS.items()]
        + [Node(package='four_arm_sorting', executable='sorting_node', output='screen', parameters=[{'scene_path': scene, **parameters}])])
