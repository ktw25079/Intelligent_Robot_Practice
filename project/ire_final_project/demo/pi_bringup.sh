#!/usr/bin/env bash
# Pane 1: Pi bringup inside a tmux session on the Pi, so it keeps running if the hotspot drops SSH.
# Running this again re-attaches to the same session. Ctrl+C in the session stops bringup
# (hold the arm first: it falls when the controllers stop).
set -e
host=${IRE_PI_HOST:-mapping-robot}
cmd='bash ~/lecture05-setup/preflight-robot.sh; '\
'echo; echo "▶ preflight 결과를 확인했으면 5초 뒤 bringup을 시작합니다 (Ctrl+C로 취소)"; sleep 5; '\
'source /opt/ros/humble/setup.bash && source ~/turtlebot3_ws/install/setup.bash && '\
'source ~/lecture05-repair_ws/install/setup.bash && '\
'export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0 TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-01 && '\
'exec ros2 launch turtlebot3_manipulation_bringup hardware.launch.py start_rviz:=false'
# Inner tmux: no status bar and a different prefix (Ctrl+A), so it does not clash with the laptop screen.
exec ssh -t -o ConnectTimeout=5 "$host" \
  "tmux new-session -A -s ire_bringup $(printf '%q' "$cmd") \; set status off \; set prefix C-a"
