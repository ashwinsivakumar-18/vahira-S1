# amr100_bringup

Single entry point `launch/amr100.launch.py` (`mode:=view|sim|mock|hwsim|real`, `vslam:=true`) — see the root README.
Real/mock/hwsim modes run `robot_state_publisher` + `ros2_control_node` (amr100_hardware or mock) + `joint_state_broadcaster` + `diff_drive_controller`.

```bash
ros2 run amr100_bringup setup_can.sh can0 500000       # CAN up (bitrate TODO from drive) / vcan0 for tests
ros2 launch amr100_bringup amr100.launch.py mode:=real
ros2 launch amr100_bringup amr100.launch.py mode:=mock
```
`/cmd_vel` (Twist) → controller; odometry `/wheel/odom`; `odom → base_footprint` TF off when `vslam:=true`.
Limits in `config/controllers.yaml` (1.0 m/s, 0.5 m/s²). ros2_control params: `urdf/amr100.ros2_control.xacro`.
