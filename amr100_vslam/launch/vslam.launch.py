"""RTAB-Map RGB-D VSLAM for AMR100.

Sim  (starts Gazebo too):  ros2 launch amr100_vslam vslam.launch.py
Real robot (camera running): ros2 launch amr100_vslam vslam.launch.py sim:=false
Localize in a saved map:     ros2 launch amr100_vslam vslam.launch.py localization:=true
Database: ~/.ros/amr100_rtabmap.db (wiped on start unless localization:=true)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    sim = LaunchConfiguration('sim').perform(context) == 'true'
    loc = LaunchConfiguration('localization').perform(context) == 'true'
    cam = LaunchConfiguration('camera').perform(context)
    db = os.path.expanduser(LaunchConfiguration('database').perform(context))
    cfg = os.path.join(get_package_share_directory('amr100_vslam'), 'config', 'rtabmap.yaml')

    common = {'use_sim_time': sim}
    remaps = [
        ('rgb/image', f'/{cam}/color/image_raw'),
        ('rgb/camera_info', f'/{cam}/color/camera_info'),
        # sim publishes depth in the colour frame; on the D435i use aligned depth
        ('depth/image', f'/{cam}/depth/image_raw' if sim
         else f'/{cam}/aligned_depth_to_color/image_raw'),
        ('imu', LaunchConfiguration('imu_topic').perform(context)),
        ('odom', '/odom'),
    ]

    slam_params = {'database_path': db,
                   'Mem/IncrementalMemory': 'false' if loc else 'true',
                   'Mem/InitWMWithAllNodes': 'true' if loc else 'false'}

    return [
        Node(package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
             parameters=[cfg, common], remappings=remaps, output='screen'),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap',
             parameters=[cfg, common, slam_params], remappings=remaps,
             arguments=[] if loc else ['-d'], output='screen'),
        Node(package='rtabmap_viz', executable='rtabmap_viz', name='rtabmap_viz',
             parameters=[cfg, common], remappings=remaps,
             condition=IfCondition(LaunchConfiguration('rtabmap_viz')), output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(get_package_share_directory('amr100_vslam'),
                                           'rviz', 'vslam.rviz')],
             parameters=[common], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr100_gazebo'), 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': 'false', 'wheel_odom_tf': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('sim')))

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('camera', default_value='front_camera'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('database', default_value='~/.ros/amr100_rtabmap.db'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rtabmap_viz', default_value='false'),
        sim_launch,
        OpaqueFunction(function=_nodes),
    ])
