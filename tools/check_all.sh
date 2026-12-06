#!/usr/bin/env bash
# Build + test + headless smoke tests. Report -> log/check_report.txt (git-ignored).
#   bash tools/check_all.sh            # all steps
#   bash tools/check_all.sh 5 6        # only some steps
# Runs isolated (own ROS_DOMAIN_ID + Gazebo partition) so other running sims don't mix in.
set -u
STEPS="${*:-1 2 3 4 5 6}"
want(){ [[ " $STEPS " == *" $1 "* ]]; }
export ROS_DOMAIN_ID=77
export IGN_PARTITION="amr100_check_$$"
export GZ_PARTITION="$IGN_PARTITION"
WS="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$WS/log/check_report.txt"
mkdir -p "$WS/log"; : > "$OUT"
say(){ echo "$*" | tee -a "$OUT"; }
run(){ say "\$ $*"; timeout "${T:-120}" bash -c "$*" >>"$OUT" 2>&1; local rc=$?; say "-> rc=$rc"; return $rc; }

cd "$WS"
set +u; source /opt/ros/humble/setup.bash; set -u
say "=== $(date)  $(git -C "$WS" rev-parse --abbrev-ref HEAD 2>/dev/null)"

if want 1; then say "=== 1. build"
T=900 run "colcon build --symlink-install --event-handlers console_direct- 2>&1 | tail -60"
set +u; source "$WS/install/setup.bash"; set -u
fi
set +u; source "$WS/install/setup.bash"; set -u

if want 2; then say "=== 2. unit tests"
T=300 run "colcon test --packages-select amr100_hardware && colcon test-result --verbose | tail -20"

fi
if want 3; then say "=== 3. URDF"
for x in amr100_description/urdf/amr100.urdf.xacro amr100_gazebo/urdf/amr100_gazebo.urdf.xacro \
         "amr100_bringup/urdf/amr100_robot.urdf.xacro use_mock_hardware:=true"; do
  run "xacro $x > /tmp/amr100_check.urdf && check_urdf /tmp/amr100_check.urdf | head -3"
done

fi
if want 4; then say "=== 4. mock hardware: ros2_control + diff_drive"
ros2 launch amr100_bringup amr100.launch.py mode:=mock rviz:=false > "$WS/log/check_mock.log" 2>&1 &
P=$!; sleep 12
run "ros2 control list_controllers"
run "ros2 control list_hardware_interfaces"
T=10 run "ros2 topic pub -t 20 -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}'"
T=10 run "ros2 topic echo --once /wheel/odom --field pose.pose.position"
kill -INT $P; sleep 3; kill -9 $P 2>/dev/null
say "--- mock log errors:"; grep -iE "error|fatal|exception" "$WS/log/check_mock.log" | head -20 >> "$OUT"

fi
if want 5; then say "=== 5. real hardware interface on vcan0 + fake drive"
if ip link show vcan0 &>/dev/null; then
  python3 -u "$WS/amr100_hardware/scripts/fake_cia402_drive.py" --iface vcan0 > "$WS/log/check_fakedrive.log" 2>&1 &
  F=$!; sleep 1
  ros2 launch amr100_bringup amr100.launch.py mode:=real can_interface:=vcan0 rviz:=false > "$WS/log/check_vcan.log" 2>&1 &
  P=$!; sleep 12
  run "ros2 control list_controllers"
  T=10 run "ros2 topic pub -t 30 -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}'"
  T=10 run "ros2 topic echo --once /wheel/odom --field pose.pose.position"
  T=10 run "ros2 topic echo --once /joint_states"
  kill -INT $P; sleep 3; kill -9 $P $F 2>/dev/null
  say "--- vcan log:"; grep -iE "amr100|error|warn|enabled" "$WS/log/check_vcan.log" | head -40 >> "$OUT"
  say "--- fake drive log:"; head -20 "$WS/log/check_fakedrive.log" >> "$OUT"
else
  say "vcan0 missing - run: ros2 run amr100_bringup setup_can.sh vcan0   (needs sudo), then rerun"
fi

fi
if want 6; then say "=== 6. Gazebo headless drive test"
OTHER=$(pgrep -fa "ign gazebo|gz sim" | grep -v pgrep); [ -n "$OTHER" ] && say "NOTE other Gazebo running (isolated by partition): $OTHER"
ros2 launch amr100_gazebo sim.launch.py rviz:=false gz_extra:=-s > "$WS/log/check_gz.log" 2>&1 &
P=$!; sleep 25
T=10 run "ros2 topic echo --once /ground_truth/odom --field pose.pose.position"
T=10 run "ros2 topic pub -t 30 -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}'"
T=10 run "ros2 topic echo --once /ground_truth/odom --field pose.pose"
T=10 run "ros2 topic echo --once /wheel/odom --field pose.pose"
T=10 run "ros2 topic pub -t 30 -r 10 /cmd_vel geometry_msgs/msg/Twist '{angular: {z: 0.5}}'"
T=10 run "ros2 topic echo --once /ground_truth/odom --field pose.pose"
T=15 run "ros2 topic hz /lidar_fr/scan --window 20 & sleep 6; kill %1"
T=15 run "ros2 topic hz /front_camera/color/image_raw --window 20 & sleep 6; kill %1"
kill -INT $P; sleep 5; kill -9 $P 2>/dev/null
say "--- gz log errors:"; grep -iE "error|fatal|exception" "$WS/log/check_gz.log" | head -30 >> "$OUT"

fi
say "=== done -> $OUT"
