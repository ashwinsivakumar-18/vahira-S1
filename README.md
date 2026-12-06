# vahira-S1 — AMR100 kitting AMR

<p align="center">
  <a href="https://www.buymeacoffee.com/ashwinsivakumar18" target="_blank">
    <img src="https://cdn.buymeacoffee.com/buttons/v2/default-yellow.png" alt="Buy Me A Coffee" height="50">
  </a>
</p>
<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">
  <img src="https://img.shields.io/badge/Gazebo-Fortress-F58113" alt="Gazebo Fortress">
  <img src="https://img.shields.io/badge/version-0.1.0-blue" alt="v0.1.0">
  <img src="https://img.shields.io/badge/license-Apache%202.0-green" alt="Apache 2.0">
</p>

Differential-drive kitting AMR (3 × 600×400 ESD trays) — ROS 2 **Humble**, Ubuntu 22.04.
This repo is a colcon workspace: `colcon build` at the repo root (`build/ install/ log/` are git-ignored).

| Package | What it is |
|---|---|
| `amr100_description` | URDF/xacro (base + kitting rack + sensors), RViz display |
| `amr100_hardware` | **ros2_control hardware interface** (C++): CiA 402 servo drive over CANopen / SocketCAN |
| `amr100_bringup` | Real-robot bringup: ros2_control, `diff_drive_controller`, CAN setup |
| `amr100_gazebo` | Gazebo Fortress sim (sensors, test world, ros_gz bridge) |
| `amr100_simport` | Run the **real** drivers against Gazebo via [simport](https://github.com/karon-kali/simport) (CAN + UART emulation) |
| `amr100_vslam` | RTAB-Map RGB-D VSLAM (sim + real) |
| `cad/` | FreeCAD model `AMR100_Kitting.FCStd`, STEP, BOM |

## Robot
| Item | Value |
|---|---|
| Footprint / height | 724 × 524 mm (with bumper) / 1177 mm |
| Drive | 2 hub motors Ø150 mm, track 410 mm, dual-axis CANopen (CiA 402) drive |
| Sensors | 2× RealSense D435i (front/rear, 8° down), 2× 275° safety lidar (FR + RL diagonal, scan plane 170 mm), 9-DoF IMU, 2 ToF (FL/RR), 2 cliff, floor DataMatrix camera, PU bumper |
| Compute | Jetson Orin NX |

## Setup
```bash
sudo apt install ros-humble-ros-gz ros-humble-rtabmap-ros ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-teleop-twist-keyboard ros-humble-bno055 can-utils
cd ~/Desktop/Ashwin/vahira-S1
rosdep install --from-paths . -iy --skip-keys "simport_ros simport_msgs simport_examples"
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select amr100_hardware && colcon test-result --verbose
```

## Run — one launch file
```bash
ros2 launch amr100_bringup amr100.launch.py mode:=<mode> [vslam:=true] [rviz:=false]
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # drive (/cmd_vel)
```
| mode | What runs |
|---|---|
| `view` | URDF in RViz with joint sliders |
| `sim` (default) | Gazebo; Gazebo drives the wheels |
| `mock` | ros2_control + diff_drive_controller, mock hardware (desk test) |
| `hwsim` | Gazebo driven by the **real** hardware interface over `vcan0` via simport (`setup_can.sh vcan0` first) |
| `real` | Real robot on `can_interface` (default `can0`; `setup_can.sh can0 500000` first) |

`vslam:=true` adds RTAB-Map (any mode except `view`). Re-localize in the saved map: `ros2 launch amr100_vslam vslam.launch.py localization:=true sim:=…`.
Hardware interface test without Gazebo: `ros2 run amr100_hardware fake_cia402_drive.py --iface vcan0` + `mode:=real can_interface:=vcan0`.
Full self-check: `bash tools/check_all.sh` → `log/check_report.txt`.

Launch files: `amr100_bringup/launch/amr100.launch.py` (entry point) → building blocks `amr100_gazebo/launch/sim.launch.py`, `amr100_vslam/launch/vslam.launch.py`.

## Architecture
```
/cmd_vel ─► diff_drive_controller ─► amr100_hardware ══ CANopen (SocketCAN) ══► servo drive (real)
                 │ /wheel/odom          (ros2_control)        │ vcan0
                 ▼                                              └─► simport ─► amr100_drive_sim ─► Gazebo (hwsim)
          robot_localization / VSLAM ─► map → odom → base_footprint
```
TF: `map → odom → base_footprint → base_link → {wheels, casters, cameras, lidar_fr/rl, imu, tof, cliff, floor_camera, rack}`

| Topic | Type | Source |
|---|---|---|
| `/cmd_vel` | Twist | teleop / Nav2 |
| `/wheel/odom` | Odometry | diff_drive_controller (real) / Gazebo (sim) |
| `/joint_states` | JointState | joint_state_broadcaster / Gazebo |
| `/front_camera/color/*`, `/front_camera/depth/image_raw` (+rear) | RGB-D | RealSense / Gazebo |
| `/lidar_fr/scan`, `/lidar_rl/scan` | LaserScan 275° | lidar driver / Gazebo |
| `/imu/data` (sim) · `/bno055/imu` (hwsim) | Imu | Gazebo / bno055 driver |
| `/odom`, `/map`, `/cloud_map` | VSLAM | RTAB-Map |
| `/ground_truth/odom` | Odometry | Gazebo (evaluation) |

## Hardware interface (amr100_hardware)
- CANopen master in the plugin: NMT, SDO download, PDO mapping on activate, SYNC-driven RPDO/TPDO at the controller rate (100 Hz).
- Per wheel: RPDO = controlword + target velocity (0x60FF); TPDO = statusword + position actual; TPDO = velocity actual.
- CiA 402 state machine to *Operation Enabled*; drive faults logged, optional auto reset (off by default).
- Safety: host heartbeat + drive heartbeat consumer (0x1016) + abort-connection option (0x6007 = quick stop) — the drive stops if the PC / process dies. `cmd_vel_timeout` 0.5 s in the controller. E-stop / STO stays hard-wired through the safety controller.
- Defaults = dual-axis drive on node 1 (axis B objects +0x800). All parameters: `amr100_hardware/config/drive_defaults.yaml`; values marked **TODO** must come from the drive manual (encoder counts, velocity unit, bitrate, accelerations).

## simport (real drivers vs simulation)
- `amr100_simport/config/amr100_drive_canopen.yaml` emulates the drive on `vcan0`; `amr100_drive_sim.py` runs the CiA 402 behaviour and moves the Gazebo wheels. The C++ hardware interface runs **unchanged**.
- IMU: simport's BNO055 example serves a pty at `/tmp/simport/bno055`; the unmodified `bno055` UART driver opens it.
- Real robot ttys: `amr100_simport/udev/99-amr100.rules` → `/dev/amr100_imu`, `/dev/amr100_aux`, CAN adapter → `can0`.
- **simport officially targets ROS 2 Jazzy / Ubuntu 24.04.** On Humble build it from source into this workspace and check `simport_check`; if it does not build, run it in a Jazzy container with `--network host -v /tmp/simport:/tmp/simport`.

## Status (v0.1.0)
- Sim, VSLAM, URDF: written against CAD; first Gazebo run pending.
- Hardware interface: CANopen core unit-tested; not yet run on the real drive.
- TODO before first drive power-up: drive model parameters, CAN bitrate, wheel direction check with wheels off the ground, lidar model + driver, IMU model, sensor extrinsic calibration.

## Support
If this project helps you, you can [buy me a coffee](https://www.buymeacoffee.com/ashwinsivakumar18) ☕
