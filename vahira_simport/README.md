# vahira_simport

Runs the real Vahira-S1 drivers against Gazebo with [simport](https://github.com/karon-kali/simport): the drivers talk their
real protocol on virtual CAN / ptys, simport turns it into ROS topics/services.

| Device | Port | Real driver (unmodified) | Sim side |
|---|---|---|---|
| CiA 402 dual-axis drive, node 1 | `vcan0` (`vahira_drive_canopen.yaml`) | `vahira_hardware` via `vahira_bringup` | `vahira_drive_sim.py` ↔ `/sim/<wheel>/cmd_vel`, `/sim/joint_states` |
| IMU (BNO055 placeholder) | pty `/tmp/simport/bno055` | `bno055` (UART) | simport example ← Gazebo `/imu` |

```bash
# once: build simport from source into this workspace (officially Jazzy / 24.04; verify on Humble)
git clone https://github.com/karon-kali/simport.git src_ext/simport && colcon build
ros2 run simport_ros simport_check $(ros2 pkg prefix vahira_simport)/share/vahira_simport/config/vahira_drive_canopen.yaml
ros2 run vahira_bringup setup_can.sh vcan0
ros2 launch vahira_bringup vahira.launch.py mode:=hwsim   # Gazebo + simport + real ros2_control stack
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Real robot ttys / CAN names: `udev/99-vahira.rules` (fill the TODO vendor/product ids).
