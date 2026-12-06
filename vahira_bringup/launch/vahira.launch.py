"""Vahira-S1 - single entry point.

  ros2 launch vahira_bringup vahira.launch.py mode:=<mode> [vslam:=true] [rviz:=false]

  mode:=view    URDF in RViz with joint sliders (no sim, no hardware)
  mode:=sim     Gazebo, Gazebo drives the wheels from /cmd_vel                    (default)
  mode:=mock    ros2_control + diff_drive_controller with mock hardware (desk test)
  mode:=hwsim   Gazebo driven by the REAL hardware interface over vcan0 via simport
  mode:=real    real robot: ros2_control + vahira_hardware on can_interface (can0)

  vslam:=true   add RTAB-Map VSLAM (VSLAM then owns odom -> base_footprint)
  Drive: ros2 run teleop_twist_keyboard teleop_twist_keyboard   (/cmd_vel)
Building blocks: vahira_gazebo/sim.launch.py, vahira_vslam/vslam.launch.py
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, \
    RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MODES = ('view', 'sim', 'mock', 'hwsim', 'real')


def _share(pkg):
    return get_package_share_directory(pkg)


def _include(pkg, file, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(_share(pkg), 'launch', file)),
        launch_arguments={k: str(v) for k, v in args.items()}.items())


def _rviz(config, sim_time):
    return Node(package='rviz2', executable='rviz2', arguments=['-d', config],
                parameters=[{'use_sim_time': sim_time}])


def _robot_core(use_mock, can_if, sim_time, odom_tf):
    """robot_state_publisher + ros2_control_node + joint_state_broadcaster + diff_drive_controller."""
    pkg = _share('vahira_bringup')
    description = ParameterValue(Command([
        'xacro ', os.path.join(pkg, 'urdf', 'vahira_robot.urdf.xacro'),
        f' use_mock_hardware:={str(use_mock).lower()} can_interface:={can_if}']), value_type=str)
    # controller params are read from param files keyed by node name -> per-launch override file
    override = tempfile.NamedTemporaryFile('w', prefix='vahira_ctrl_', suffix='.yaml', delete=False)
    override.write('diff_drive_controller:\n  ros__parameters:\n'
                   f'    enable_odom_tf: {str(odom_tf).lower()}\n')
    override.close()
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])
    ddc = Node(package='controller_manager', executable='spawner',
               arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'])
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': sim_time}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[{'robot_description': description, 'use_sim_time': sim_time},
                         os.path.join(pkg, 'config', 'controllers.yaml'), override.name],
             remappings=[('/diff_drive_controller/cmd_vel_unstamped', '/cmd_vel'),
                         ('/diff_drive_controller/odom', '/wheel/odom')]),
        jsb,
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
    ]


def _setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in MODES:
        raise RuntimeError(f"mode:={mode} - use one of {MODES}")
    vslam = LaunchConfiguration('vslam').perform(context) == 'true'
    rviz = LaunchConfiguration('rviz').perform(context) == 'true'
    can_if = LaunchConfiguration('can_interface').perform(context)
    sim_time = mode in ('sim', 'hwsim')
    a = []

    if mode == 'view':
        desc = _share('vahira_description')
        a += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(Command(
                     ['xacro ', os.path.join(desc, 'urdf', 'vahira.urdf.xacro')]), value_type=str)}]),
            Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
            _rviz(os.path.join(desc, 'rviz', 'vahira.rviz'), False),
        ]
        return a

    if mode == 'sim':
        a.append(_include('vahira_gazebo', 'sim.launch.py', drive='diff_drive',
                          wheel_odom_tf=str(not vslam).lower(), rviz=str(rviz and not vslam).lower()))

    if mode == 'hwsim':
        can_if = 'vcan0'
        a.append(_include('vahira_gazebo', 'sim.launch.py', drive='joint_velocity',
                          rviz=str(rviz and not vslam).lower()))
        simport = _share('vahira_simport')
        a += [
            _include('simport_ros', 'device.launch.py', use_sim_time='true',
                     config_file=os.path.join(simport, 'config', 'vahira_drive_canopen.yaml')),
            Node(package='vahira_simport', executable='vahira_drive_sim.py', output='screen',
                 parameters=[{'node_id': 1, 'encoder_counts_per_rev': 4096.0, 'gear_ratio': 1.0}]),
        ]
        if LaunchConfiguration('imu').perform(context) == 'true':
            a += [
                _include('simport_examples', 'example.launch.py', example='bno055', use_sim_time='true'),
                TimerAction(period=3.0, actions=[Node(
                    package='bno055', executable='bno055', output='screen',
                    parameters=[{'connection_type': 'uart', 'uart_port': '/tmp/simport/bno055',
                                 'uart_baudrate': 115200, 'frame_id': 'imu_link'}])]),
            ]

    if mode in ('mock', 'hwsim', 'real'):
        core = _robot_core(use_mock=(mode == 'mock'), can_if=can_if, sim_time=sim_time,
                           odom_tf=not vslam)
        # hwsim: start after the simulated drive is listening on vcan0
        a += [TimerAction(period=5.0, actions=core)] if mode == 'hwsim' else core
        if rviz and not vslam and mode != 'hwsim':
            a.append(_rviz(os.path.join(_share('vahira_description'), 'rviz', 'vahira.rviz'), sim_time))

    if vslam:
        imu = {'sim': '/imu/data', 'hwsim': '/bno055/imu'}.get(mode, '/imu/data')
        a.append(_include('vahira_vslam', 'vslam.launch.py', sim=str(sim_time).lower(),
                          imu_topic=imu, rviz=str(rviz).lower()))
    return a


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', description='|'.join(MODES)),
        DeclareLaunchArgument('vslam', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('can_interface', default_value='can0', description='mode:=real'),
        DeclareLaunchArgument('imu', default_value='true', description='mode:=hwsim: BNO055 via simport'),
        OpaqueFunction(function=_setup),
    ])
