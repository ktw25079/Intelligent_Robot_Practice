#!/usr/bin/env bash
# Pane 2: Pi camera at 15 fps (12-07: CPU 60 % → 27 %) with node time stamps (12-06: sensor time
# ran 0.6 s ahead). Start it only after the 5 controllers of pane 1 are active.
set -e
host=${IRE_PI_HOST:-mapping-robot}
cmd='source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0 && '\
'exec ros2 run camera_ros camera_node --ros-args -r __ns:=/ktw_sam2_bench -p format:=RGB888 '\
'-p width:=320 -p height:=240 -p use_node_time:=true '\
'-p camera_info_url:=file:///home/ubuntu/pi_camera_320x240.yaml '\
'-p FrameDurationLimits:="[66666,66666]"'
# 12-09 user asked for the live picture. Off by default: every laptop subscriber makes the Pi send the
# stream once more over Wi-Fi; with the window joint/odom fell from 2.5-2.8 Hz to 1.0-1.5 Hz and Nav2 C
# crawled into a 120 s timeout (12:41). IRE_VIEW=1 turns it on (setup / marker check, not for runs).
if [[ "${IRE_VIEW:-0}" == 1 ]]; then
  here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
  pkill -f "$here/camera_view.py" 2>/dev/null || true
  ( source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0 &&
    exec setsid /usr/bin/python3 "$here/camera_view.py" ) >/tmp/ire_camera_view.log 2>&1 &
fi
exec ssh -t -o ConnectTimeout=5 "$host" \
  "tmux new-session -A -s ire_camera $(printf '%q' "$cmd") \; set status off \; set prefix C-a"
