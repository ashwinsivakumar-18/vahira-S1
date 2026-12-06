"""Hardware-in-the-loop sim: the REAL AMR100 driver stack against Gazebo, through simport.

  Gazebo (drive:=joint_velocity)
     ^ /sim/<wheel>/cmd_vel      | /sim/joint_states
  amr100_drive_sim.py  (CiA 402 drive behaviour)
     ^ simport service/topics
  simport device  amr100_drive_canopen.yaml   <== CANopen frames on vcan0 ==>
  amr100_bringup robot.launch.py  (ros2_control + amr100_hardware plugin, unmodified)
     ^ /cmd_vel

  IMU (imu:=true): Gazebo /imu -> simport BNO055 example on pty /tmp/simport/bno055
                   -> unmodified `bno055` driver (UART) -> /bno055/imu

Prerequisite (once per boot):  ros2 run amr100_bringup setup_can.sh vcan0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _share(pkg):
    return get_package_share_directory(pkg)


def _setup(context):
    can_if = LaunchConfiguration('can_interface').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    imu = LaunchConfiguration('imu').perform(context) == 'true'
    odom_tf = LaunchConfiguration('odom_tf').perform(context)

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(_share('amr100_gazebo'), 'launch', 'sim.launch.py')),
            launch_arguments={'drive': 'joint_velocity', 'rviz': rviz}.items()),

        # simulated CANopen drive on the virtual bus
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(_share('simport_ros'), 'launch', 'device.launch.py')),
            launch_arguments={
                'config_file': os.path.join(_share('amr100_simport'), 'config', 'amr100_drive_canopen.yaml'),
                'use_sim_time': 'true'}.items()),
        Node(package='amr100_simport', executable='amr100_drive_sim.py', name='amr100_drive_sim',
             parameters=[{'node_id': 1, 'encoder_counts_per_rev': 4096.0, 'gear_ratio': 1.0,
                          'heartbeat_timeout_ms': 200}],
             output='screen'),

        # real robot stack, unmodified, on vcan0 - started after the simulated drive is listening
        TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(_share('amr100_bringup'), 'launch', 'robot.launch.py')),
            launch_arguments={'can_interface': can_if, 'use_sim_time': 'true',
                              'odom_tf': odom_tf}.items())]),
    ]

    if imu:
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(_share('simport_examples'), 'launch', 'example.launch.py')),
                launch_arguments={'example': 'bno055', 'use_sim_time': 'true'}.items()),
            TimerAction(period=3.0, actions=[Node(
                package='bno055', executable='bno055', name='bno055',
                parameters=[{'connection_type': 'uart', 'uart_port': '/tmp/simport/bno055',
                             'uart_baudrate': 115200, 'frame_id': 'imu_link'}],
                output='screen')]),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='vcan0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('odom_tf', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
