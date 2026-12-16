"""Start C++ MuJoCo execution and the cuRoboV2 sequential task coordinator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulator = Node(
        package="dual_arm_mujoco", executable="mujoco_viewer", name="dual_arm_mujoco", output="screen",
        parameters=[{"paused": False, "control_enabled": True,
                     "headless": ParameterValue(LaunchConfiguration("headless"), value_type=bool),
                     "require_nvidia": True}],
        additional_env={"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"},
    )
    planner = Node(
        package="dual_arm_mujoco", executable="sequential_pick_place.py", name="sequential_pick_place", output="screen",
        parameters=[{"report_path": LaunchConfiguration("report_path"), "arm": LaunchConfiguration("arm"),
                     "task_limit": ParameterValue(LaunchConfiguration("task_limit"), value_type=int)}],
    )

    def planner_exited(event, context):
        if event.returncode != 0 or LaunchConfiguration("exit_when_done").perform(context).lower() == "true":
            return [Shutdown(reason=f"Sequential planner exited with code {event.returncode}")]
        return [LogInfo(msg="Pick-and-place completed; MuJoCo remains open. Close the window or press Ctrl+C to exit.")]

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("arm", default_value="both", choices=["both", "left", "right"]),
        DeclareLaunchArgument("task_limit", default_value="0"),
        DeclareLaunchArgument("exit_when_done", default_value="false"),
        DeclareLaunchArgument("report_path", default_value="/tmp/dual_arm_pick_place_report.json"),
        simulator, planner,
        RegisterEventHandler(OnProcessExit(target_action=planner, on_exit=planner_exited)),
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[Shutdown(reason="MuJoCo closed")])),
    ])
