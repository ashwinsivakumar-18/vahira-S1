# amr100_simport

Runs the real AMR100 drivers against Gazebo with [simport](https://github.com/karon-kali/simport): the drivers talk their
real protocol on virtual CAN / ptys, simport turns it into ROS topics/services.

| Device | Port | Real driver (unmodified) | Sim side |
|---|---|---|---|
| CiA 402 dual-axis drive, node 1 | `vcan0` (`amr100_drive_canopen.yaml`) | `amr100_hardware` via `amr100_bringup` | `amr100_drive_sim.py` ↔ `/sim/<wheel>/cmd_vel`, `/sim/joint_states` |
| IMU (BNO055 placeholder) | pty `/tmp/simport/bno055` | `bno055` (UART) | simport example ← Gazebo `/imu` |

```bash
# once: build simport from source into this workspace (officially Jazzy / 24.04; verify on Humble)
git clone https://github.com/karon-kali/simport.git src_ext/simport && colcon build
ros2 run simport_ros simport_check $(ros2 pkg prefix amr100_simport)/share/amr100_simport/config/amr100_drive_canopen.yaml
ros2 run amr100_bringup setup_can.sh vcan0
ros2 launch amr100_bringup amr100.launch.py mode:=hwsim   # Gazebo + simport + real ros2_control stack
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Real robot ttys / CAN names: `udev/99-amr100.rules` (fill the TODO vendor/product ids).
