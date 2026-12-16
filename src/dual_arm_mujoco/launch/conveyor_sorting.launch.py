"""Four-arm conveyor sorting: MuJoCo (belt + SMC on 24 joints) and the asynchronous sorting node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    output = LaunchConfiguration("output_dir")
    scene = PathJoinSubstitution([FindPackageShare("dual_arm_mujoco"), "models", "conveyor_scene.xml"])
    number = lambda name: ParameterValue(LaunchConfiguration(name), value_type=float)  # noqa: E731
    simulator = Node(package="dual_arm_mujoco", executable="mujoco_viewer", name="dual_arm_mujoco", output="screen",
                     parameters=[{"scene_path": scene, "paused": False, "control_enabled": True, "parallel_control": True,
                                  "concurrent_gripper": True, "joint_controller": "smc",
                                  "headless": ParameterValue(LaunchConfiguration("headless"), value_type=bool),
                                  "belt_speed": number("belt_speed"), "spawn_period_s": number("spawn_period_s"),
                                  "record_directory": output}],
                     additional_env={"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"})
    sorter = Node(package="dual_arm_mujoco", executable="conveyor_sorting.py", name="conveyor_sorting", output="screen",
                  parameters=[{"scene_path": scene, "report_path": PathJoinSubstitution([output, "report.json"]),
                               "run_seconds": number("run_seconds"), "min_sorted": ParameterValue(
                                   LaunchConfiguration("min_sorted"), value_type=int)}])

    def exited(event, context):
        if event.returncode != 0:
            raise RuntimeError(f"Conveyor sorting failed (exit {event.returncode}); inspect report.json")
        if LaunchConfiguration("exit_when_done").perform(context).lower() == "true":
            return [Shutdown(reason="Conveyor sorting run completed")]
        return [LogInfo(msg="Conveyor sorting run completed; MuJoCo remains open.")]

    return LaunchDescription([
        DeclareLaunchArgument("output_dir"), DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("belt_speed", default_value="0.10"), DeclareLaunchArgument("spawn_period_s", default_value="3.0"),
        DeclareLaunchArgument("run_seconds", default_value="180.0"),
        DeclareLaunchArgument("min_sorted", default_value="1"),
        DeclareLaunchArgument("exit_when_done", default_value="false"),
        simulator, sorter,
        RegisterEventHandler(OnProcessExit(target_action=sorter, on_exit=exited)),
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[Shutdown(reason="MuJoCo closed")])),
    ])
