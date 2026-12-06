# amr100_description

URDF + RViz2 bringup for AMR100 (vahira-S1). Geometry is primitive boxes/cylinders from `AMR100/AMR100_layout_BOM.csv`.

```bash
mkdir -p ~/amr_ws/src && ln -s ~/Desktop/Ashwin/vahira-S1 ~/amr_ws/src/vahira-S1
cd ~/amr_ws && rosdep install --from-paths src -iy && colcon build --symlink-install
source install/setup.bash
ros2 launch amr100_description display.launch.py
```

Frames: `base_footprint → base_link` (drive-axle centre, z = 0.075) → `left/right_wheel_link`,
`caster_{fl,fr,rl,rr}_link`, `front_camera_link`, `rear_camera_link`, `lidar_fl_link`, `lidar_rr_link`, `imu_link`.

Camera links follow realsense-ros naming: run `realsense2_camera` with `camera_name:=front_camera` / `rear_camera`
and `publish_tf:=true` so the driver adds the optical frames. Sensor poses are CAD-nominal; calibrate before VSLAM.
