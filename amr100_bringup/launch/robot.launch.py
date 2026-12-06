"""AMR100 real-robot bringup (ros2_control + diff_drive_controller).

Real drive on CAN:      ros2 launch amr100_bringup robot.launch.py
Desk test, no hardware: ros2 launch amr100_bringup robot.launch.py use_mock_hardware:=true
Against Gazebo via simport (vcan0): ros2 launch amr100_simport hwsim.launch.py

Topics: /cmd_vel (Twist in) -> diff_drive_controller, /wheel/odom (out), /joint_states
Teleop: ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context):
    pkg = get_package_share_directory('amr100_bringup')
    use_mock = LaunchConfiguration('use_mock_hardware').perform(context)
    can_if = LaunchConfiguration('can_interface').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    odom_tf = LaunchConfiguration('odom_tf').perform(context) == 'true'

    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(pkg, 'urdf', 'amr100_robot.urdf.xacro'),
        f' use_mock_hardware:={use_mock} can_interface:={can_if}']), value_type=str)
    controllers = os.path.join(pkg, 'config', 'controllers.yaml')

    # per-launch overrides (later param file wins)
    override = tempfile.NamedTemporaryFile('w', prefix='amr100_ctrl_', suffix='.yaml', delete=False)
    override.write(
        'diff_drive_controller:\n  ros__parameters:\n'
        f'    enable_odom_tf: {"true" if odom_tf else "false"}\n')
    override.close()

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
               output='screen')

    control = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time},
                    controllers, override.name],
        remappings=[('/diff_drive_controller/cmd_vel_unstamped', '/cmd_vel'),
                    ('/diff_drive_controller/odom', '/wheel/odom')],
        output='screen')

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])
    ddc = Node(package='controller_manager', executable='spawner',
               arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'])

    return [rsp, control, jsb, RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_mock_hardware', default_value='false'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='false when VSLAM / EKF publishes odom -> base_footprint'),
        OpaqueFunction(function=_setup),
    ])
