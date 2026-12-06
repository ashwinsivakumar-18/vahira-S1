# Changelog

## 0.1.0 — 2026-12-06
First version.
- One launch entry point: `vahira_bringup/launch/vahira.launch.py mode:=view|sim|mock|hwsim|real vslam:=true`.
- `vahira_description`: URDF from `cad/Vahira_S1_Kitting.FCStd` — base, kitting rack (3 trays, masts, HMI), bumper, D435i ×2 (8° pitch), FR/RL 275° lidars, IMU, ToF FL/RR, cliff ×2, floor camera.
- `vahira_hardware`: ros2_control SystemInterface for a CiA 402 dual-axis servo drive over CANopen/SocketCAN (PDO mapping, SYNC, heartbeat watchdog, fault handling); unit tests; `fake_cia402_drive.py` for vcan tests.
- `vahira_bringup`: ros2_control + diff_drive_controller bringup, mock hardware mode, CAN setup script.
- `vahira_gazebo`: Gazebo Fortress sim, test world, bridge; `drive:=joint_velocity` mode for hardware-in-the-loop.
- `vahira_simport`: simport CANopen drive emulation + behaviour node, BNO055 UART via pty, udev rules for the real robot.
- `vahira_vslam`: RTAB-Map RGB-D VSLAM (sim / real / localization).
- CAD: diagonal FR/RL lidars, 20 mm scan slot, LED band lowered, camera brackets fixed.
