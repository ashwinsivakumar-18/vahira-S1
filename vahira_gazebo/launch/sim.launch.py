"""Vahira-S1 in Gazebo Fortress.

ros2 launch vahira_gazebo sim.launch.py              # world + robot + bridge + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard # drive (publishes /cmd_vel)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('vahira_gazebo')
    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')

    drive = LaunchConfiguration('drive')
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'vahira_gazebo.urdf.xacro'), ' drive:=', drive]),
        value_type=str)
    hwsim = PythonExpression(["'", drive, "' == 'joint_velocity'"])

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 3 ', LaunchConfiguration('gz_extra'), ' ', world]}.items())

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'vahira_world.sdf')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gz_extra', default_value='', description="extra gz sim args, e.g. '-s' = headless server"),
        # diff_drive: Gazebo drives the robot from /cmd_vel.
        # joint_velocity: real ros2_control + vahira_hardware drive it through simport (vahira_simport).
        DeclareLaunchArgument('drive', default_value='diff_drive'),
        # true: wheel odometry provides odom -> base_footprint (sim without VSLAM).
        # VSLAM launch sets this false: visual odometry owns that TF.
        DeclareLaunchArgument('wheel_odom_tf', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gz,

        # in hwsim mode the real bringup runs its own robot_state_publisher; this one only feeds the spawner
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             remappings=[('/joint_states', '/sim/joint_states'), ('/tf', '/sim/tf'), ('/tf_static', '/sim/tf_static'),
                         ('/robot_description', '/sim/robot_description')],
             condition=IfCondition(hwsim), output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             condition=UnlessCondition(hwsim), output='screen'),

        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'vahira', '-topic',
                        PythonExpression(["'/sim/robot_description' if ", hwsim, " else 'robot_description'"]),
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-z', '0.01', '-Y', LaunchConfiguration('yaw')],
             output='screen'),

        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                          'use_sim_time': True}],
             condition=UnlessCondition(hwsim), output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge_hwsim.yaml'),
                          'use_sim_time': True}],
             condition=IfCondition(hwsim), output='screen'),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='wheel_tf_bridge',
             arguments=['/wheel/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
             remappings=[('/wheel/tf', '/tf')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('wheel_odom_tf'), "' == 'true' and not ", hwsim]))),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'sim.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(rviz)),
    ])
