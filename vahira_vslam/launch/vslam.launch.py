"""RTAB-Map RGB-D VSLAM for Vahira-S1 (building block - normally started by
`ros2 launch vahira_bringup vahira.launch.py mode:=sim vslam:=true`).

sim:=true uses sim time + Gazebo topics; localization:=true re-uses the saved map.
Database: ~/.ros/vahira_rtabmap.db (wiped on start unless localization:=true)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    sim = LaunchConfiguration('sim').perform(context) == 'true'
    loc = LaunchConfiguration('localization').perform(context) == 'true'
    cam = LaunchConfiguration('camera').perform(context)
    db = os.path.expanduser(LaunchConfiguration('database').perform(context))
    cfg = os.path.join(get_package_share_directory('vahira_vslam'), 'config', 'rtabmap.yaml')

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
             arguments=['-d', os.path.join(get_package_share_directory('vahira_vslam'),
                                           'rviz', 'vslam.rviz')],
             parameters=[common], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('camera', default_value='front_camera'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('database', default_value='~/.ros/vahira_rtabmap.db'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rtabmap_viz', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
