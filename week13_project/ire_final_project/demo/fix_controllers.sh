#!/usr/bin/env bash
# Turn on the controllers that the bringup spawners left off (12-09: twice the Pi was slow or Wi-Fi
# dropped, the spawners timed out and gripper/IMU or wheels/arm stayed unconfigured or unloaded).
# Same steps as the spawner: load if missing, configure, activate. Does not command any motion.
# Usage: bash field_run.bash fix
set -e
host=${IRE_PI_HOST:-mapping-robot}
remote=$(cat <<'EOF'
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash 2>/dev/null || true
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
want="joint_state_broadcaster diff_drive_controller arm_controller gripper_controller imu_broadcaster"
list=$(ros2 control list_controllers 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g')
if [ -z "$list" ]; then echo "controller_manager 응답 없음 → ① 브링업이 떠 있는지 확인"; exit 1; fi
for c in $want; do
  state=$(echo "$list" | awk -v c="$c" '$1==c {print $3}')
  case "$state" in
    active) echo "[ OK ] $c active"; continue ;;
    "") echo "[....] $c 로드 안 됨 → load"; ros2 control load_controller "$c" >/dev/null ;;
  esac
  if [ "$state" != inactive ]; then
    echo "[....] $c configure"; ros2 control set_controller_state "$c" inactive >/dev/null
  fi
  echo "[....] $c activate"; ros2 control set_controller_state "$c" active >/dev/null
done
echo "--- 결과"
ros2 control list_controllers 2>/dev/null
EOF
)
echo ">>> Pi 컨트롤러 복구 (로봇은 움직이지 않음, 약 30~60초)"
ssh -o ConnectTimeout=5 "$host" "bash -s" <<<"$remote"
