"""Coupled 12-joint control with continuous native C++ signal recording."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    output = LaunchConfiguration("output_dir")
    simulator = Node(package="dual_arm_mujoco", executable="mujoco_viewer", name="dual_arm_mujoco", output="screen",
                     parameters=[{"paused": False, "control_enabled": True, "parallel_control": True,
                                  "headless": ParameterValue(LaunchConfiguration("headless"), value_type=bool),
                                  "record_directory": output, "require_nvidia": True}],
                     additional_env={"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"})
    planner = Node(package="dual_arm_mujoco", executable="parallel_pick_place.py", name="parallel_pick_place", output="screen",
                   parameters=[{"report_path": PathJoinSubstitution([output, "report.json"]),
                                "pair_limit": ParameterValue(LaunchConfiguration("pair_limit"), value_type=int)}])

    def exited(event, context):
        if event.returncode != 0:
            raise RuntimeError(f"Parallel experiment failed (exit {event.returncode}); inspect the saved run data")
        if LaunchConfiguration("exit_when_done").perform(context).lower() == "true":
            return [Shutdown(reason="Parallel experiment and recording completed")]
        return [LogInfo(msg="Parallel pick and place completed; signal data and plots saved. MuJoCo remains open.")]

    return LaunchDescription([
        DeclareLaunchArgument("output_dir"), DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("pair_limit", default_value="0"), DeclareLaunchArgument("exit_when_done", default_value="false"),
        simulator, planner,
        RegisterEventHandler(OnProcessExit(target_action=planner, on_exit=exited)),
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[Shutdown(reason="MuJoCo closed")])),
    ])
