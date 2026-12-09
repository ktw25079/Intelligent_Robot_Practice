#!/usr/bin/env bash
# Green banner and the one thing to do in this pane. Usage: banner.sh 1|2|3|4 [A]
g='\033[1;32m'; d='\033[0;32m'; w='\033[1;37m'; r='\033[0m'
mode=${2:-A}
clear
case "$1" in
  1) printf "${g}"; cat <<'EOF'
 ┌─[ 01 :: PI BRINGUP ]──────────────────────────────
 │  ssh mapping-robot → preflight → hardware.launch
EOF
     printf "${d} │  · 팔 주변 30 cm 비우기 (bringup 때 팔이 접힌 자세로 움직임)\n"
     printf " │  · 'M4_DIAG … torque_all=1', 전압 11.5 V 이상 확인\n"
     printf " │  · 컨트롤러 5개 active 뒤 ②로 (끌 때는 팔을 받치고 Ctrl+C)\n"
     printf " │  · ④ 점검에 컨트롤러 FAIL이면 ④에서: bash field_run.bash fix\n"
     printf " │  · SSH가 끊겨도 Pi에서 계속 돎. 다시 Enter하면 다시 붙음\n"
     printf "${g} └─▶ ${w}Enter${r}\n";;
  2) printf "${g}"; cat <<'EOF'
 ┌─[ 02 :: PI CAMERA ]───────────────────────────────
 │  camera_ros 320x240 · 15 fps · use_node_time
EOF
     printf "${d} │  · ①의 컨트롤러 5개가 active가 된 다음 켠다\n"
     printf " │  · 켠 뒤 Pi 저전압이면 ④ 점검에서 FAIL로 보임\n"
     printf " │  · 영상 창은 기본 꺼짐(와이파이 부담). 점검용: IRE_VIEW=1 bash demo/pi_camera.sh\n"
     printf "${g} └─▶ ${w}Enter${r}\n";;
  3) printf "${g}"; cat <<'EOF'
 ┌─[ 03 :: NAV2 · MOVEIT · RVIZ ]────────────────────
 │  12:58:40 map · field_team_125840_candidate.yaml
EOF
     printf "${d} │  · RViz가 뜨면 ${w}2D Pose Estimate${d}로 Start 자세 지정\n"
     printf " │  · 'Managed nodes are active' 2번 나올 때까지 기다림\n"
     printf "${g} └─▶ ${w}Enter${r}\n";;
  4) printf "${g}"; cat <<'EOF'
   ██╗██████╗ ███████╗    HOME-SERVICE CHALLENGE
   ██║██╔══██╗██╔════╝    A ▸ PICK ▸ C ▸ PLACE
   ██║██████╔╝█████╗      ArUco · LiDAR · MoveIt · LLM
   ██║██╔══██╗██╔══╝
   ██║██║  ██║███████╗
   ╚═╝╚═╝  ╚═╝╚══════╝
 ┌─[ 04 :: START ]───────────────────────────────────
EOF
     printf "${d} │  · 시작 전 점검 → 빨간 [FAIL] 없으면 바로 진행 (노란 [주의]는 괜찮음)\n"
     if [[ "$mode" == A ]]; then
       printf " │  · 입력 1: ${w}A 지점으로 가${d}   입력 2: ${w}C 지점으로 가${d} → 출발\n"
     else
       printf " │  · ${w}B 지점으로 가${d} → SAM 창 클릭 → 집은 뒤 ${w}C 지점으로 가${d}\n"
     fi
     printf "${g} └─▶ ${w}Enter${r}\n";;
esac
