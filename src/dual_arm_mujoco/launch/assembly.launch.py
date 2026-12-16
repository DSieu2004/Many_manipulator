"""Dual UR10e assembly cell with physical bolt grasps and analytic thread guides."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from pathlib import Path


def generate_launch_description():
    models=Path(get_package_share_directory('dual_arm_mujoco'))/'models'
    output=LaunchConfiguration('output_dir')
    cooperative=PythonExpression(["'",LaunchConfiguration('workflow'),"' == 'cooperative'"])
    scene=PythonExpression(["'",str(models),"/' + ('cooperative_scene.xml' if ",cooperative," else 'assembly_scene.xml')"])
    tasks=PythonExpression(["'",str(models),"/' + ('cooperative_tasks.json' if ",cooperative," else 'assembly_tasks.json')"])
    executable=PythonExpression(["'cooperative_assembly.py' if ",cooperative," else 'assembly.py'"])
    speed=ParameterValue(LaunchConfiguration('speed_scale'),value_type=float)
    simulator=Node(package='dual_arm_mujoco',executable='mujoco_viewer',name='dual_arm_mujoco',output='screen',
        parameters=[{'scene_path':scene,'paused':False,'control_enabled':True,
            'parallel_control':True,'assembly_enabled':True,'require_nvidia':True,'record_directory':output,
            'motion_speed_scale':speed,'tile_window':ParameterValue(LaunchConfiguration('live_plot'),value_type=bool),
            'joint_controller':LaunchConfiguration('controller'),
            'smc_lambda':ParameterValue(LaunchConfiguration('smc_lambda'),value_type=float),
            'smc_ks':ParameterValue(LaunchConfiguration('smc_ks'),value_type=float),
            'smc_kr':ParameterValue(LaunchConfiguration('smc_kr'),value_type=float),
            'smc_phi':ParameterValue(LaunchConfiguration('smc_phi'),value_type=float),
            'headless':ParameterValue(LaunchConfiguration('headless'),value_type=bool)}],
        additional_env={'__NV_PRIME_RENDER_OFFLOAD':'1','__GLX_VENDOR_LIBRARY_NAME':'nvidia'})
    planner=Node(package='dual_arm_mujoco',executable=executable,name='assembly',output='screen',
        parameters=[{'scene_path':scene,'task_path':tasks,
            'report_path':PathJoinSubstitution([output,'report.json']),
            'motion_speed_scale':speed,
            'controller_label':LaunchConfiguration('controller'),
            'use_cuda_graph':True,
            'offline_plots':ParameterValue(LaunchConfiguration('offline_plots'),value_type=bool),
            'job_limit':ParameterValue(LaunchConfiguration('job_limit'),value_type=int),
            'pair_limit':ParameterValue(LaunchConfiguration('pair_limit'),value_type=int)}])
    monitor=ExecuteProcess(cmd=[str(Path(get_package_prefix('dual_arm_mujoco'))/'lib/dual_arm_mujoco/realtime_plot.py'),
        '--directory',output],name='realtime_plot',output='screen',condition=IfCondition(LaunchConfiguration('live_plot')))
    def exited(event,context):
        if event.returncode!=0:raise RuntimeError(f'Assembly failed (exit {event.returncode}); inspect report.json')
        if LaunchConfiguration('exit_when_done').perform(context).lower()=='true':return [Shutdown(reason='Assembly completed')]
        return [LogInfo(msg='Assembly completed; live monitor and MuJoCo remain open. Full 500 Hz data saved.')]
    return LaunchDescription([DeclareLaunchArgument('output_dir'),DeclareLaunchArgument('headless',default_value='false'),
        DeclareLaunchArgument('workflow',default_value='cooperative',choices=['cooperative','paired']),
        DeclareLaunchArgument('job_limit',default_value='0'),DeclareLaunchArgument('pair_limit',default_value='0'),DeclareLaunchArgument('exit_when_done',default_value='false'),
        DeclareLaunchArgument('speed_scale',default_value='2.0'),
        DeclareLaunchArgument('controller',default_value='smc'),
        DeclareLaunchArgument('smc_lambda',default_value='16.0'),
        DeclareLaunchArgument('smc_ks',default_value='12.0'),
        DeclareLaunchArgument('smc_kr',default_value='8.0'),
        DeclareLaunchArgument('smc_phi',default_value='0.04'),
        DeclareLaunchArgument('live_plot',default_value=PythonExpression(["'",LaunchConfiguration('headless'),"' != 'true'"])),
        DeclareLaunchArgument('offline_plots',default_value='false'),
        monitor,simulator,planner,RegisterEventHandler(OnProcessExit(target_action=planner,on_exit=exited)),
        RegisterEventHandler(OnProcessExit(target_action=simulator,on_exit=[Shutdown(reason='MuJoCo closed')]))])
