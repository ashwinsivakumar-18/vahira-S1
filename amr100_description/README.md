# amr100_description

URDF + RViz2 bringup for AMR100 (vahira-S1). Geometry is primitive boxes/cylinders from `cad/AMR100_Kitting.FCStd`.

```bash
# vahira-S1 is itself the colcon workspace (build/ install/ log/ are git-ignored)
cd ~/Desktop/Ashwin/vahira-S1
rosdep install --from-paths . -iy && colcon build --symlink-install
source install/setup.bash
ros2 launch amr100_bringup amr100.launch.py mode:=view
```

Frames: `base_footprint → base_link` (drive-axle centre, z = 0.075) → `left/right_wheel_link`,
`caster_{fl,fr,rl,rr}_link`, `front_camera_link`, `rear_camera_link`, `imu_link`, `rack_link` (masts, 3 trays, HMI),
`lidar_fr_link`, `lidar_rl_link`, `tof_fl_link`, `tof_rr_link`, `cliff_{fl,fr}_link`, `floor_camera_link`.

Camera links follow realsense-ros naming: run `realsense2_camera` with `camera_name:=front_camera` / `rear_camera`
and `publish_tf:=true` so the driver adds the optical frames. Sensor poses are CAD-nominal; calibrate before VSLAM.
