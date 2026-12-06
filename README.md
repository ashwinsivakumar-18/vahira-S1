# vahira-S1

AMR100 differential-drive AMR. This repo is a colcon workspace (`build/ install/ log/` are git-ignored).

| Path | Contents |
|---|---|
| `cad/` | CAD: `AMR100_Kitting.FCStd` (base + kitting rack), STEP, BOM |
| `amr100_description/` | URDF (xacro) + RViz2 bringup |
| `amr100_gazebo/` | Gazebo Fortress sim: sensors, world, ros_gz bridge |
| `amr100_vslam/` | RTAB-Map RGB-D VSLAM (sim + real robot) |

## Setup (ROS 2 Humble, Ubuntu 22.04)
```bash
sudo apt install ros-humble-rtabmap-ros ros-humble-ros-gz ros-humble-teleop-twist-keyboard
cd ~/Desktop/Ashwin/vahira-S1
rosdep install --from-paths . -iy
colcon build --symlink-install
source install/setup.bash
```

## Run
```bash
# 1. URDF only
ros2 launch amr100_description display.launch.py

# 2. Gazebo (wheel odometry TF)
ros2 launch amr100_gazebo sim.launch.py

# 3. Gazebo + VSLAM (visual odometry owns odom -> base_footprint, RTAB-Map owns map -> odom)
ros2 launch amr100_vslam vslam.launch.py
# second terminal - drive slowly (<= 0.3 m/s, <= 0.5 rad/s) through the world
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 4. Re-localize in the saved map (~/.ros/amr100_rtabmap.db)
ros2 launch amr100_vslam vslam.launch.py localization:=true
```

## TF tree
`map → odom → base_footprint → base_link → {wheels, casters, front/rear_camera_link, imu_link, rack_link, lidar_fr/rl_link, tof_fl/rr_link, cliff_*_link, floor_camera_link}`
- `map → odom`: rtabmap
- `odom → base_footprint`: rgbd_odometry (VSLAM) or Gazebo wheel odom (`sim.launch.py` alone)

## Topics (sim)
| Topic | Type |
|---|---|
| `/cmd_vel` | Twist (in) |
| `/front_camera/color/{image_raw,camera_info}`, `/front_camera/depth/image_raw` | RGB-D (also `rear_camera`) |
| `/imu/data` | Imu |
| `/lidar_fr/scan`, `/lidar_rl/scan` | LaserScan (275°) |
| `/wheel/odom`, `/ground_truth/odom` | Odometry (ground truth in `world` frame, for VSLAM error) |
| `/odom`, `/map`, `/cloud_map`, `/mapPath` | VSLAM outputs |

## Real robot notes
- D435i: `realsense2_camera` with `camera_namespace:='' camera_name:=front_camera align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2`,
  then `imu_filter_madgwick` → `/imu/data` (RTAB-Map needs IMU orientation). Run `vslam.launch.py sim:=false`.
- Sensor extrinsics in the URDF are CAD-nominal: calibrate before use.
- Jetson target: cuVSLAM (Isaac ROS) can replace RTAB-Map odometry later with the same frames.
