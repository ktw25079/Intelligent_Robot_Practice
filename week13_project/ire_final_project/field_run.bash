#!/usr/bin/env bash
# Team kit. "check" reads local files only. "stack" and "start" are separate.
set -e -o pipefail
usage() {
  echo '사용법: bash field_run.bash check|stack|start B|bench bottle|cup [벤치 마커 ID]'
  echo '        bash field_run.bash check|stack|start A [direct]   (start A: LLM "A 지점으로 가" → "C 지점으로 가")'
  echo '        bash field_run.bash panes [A | B bottle|cup]        (시연 화면 4분할: ①브링업 ②카메라 ③스택 ④시작)'
  echo '        bash field_run.bash fix                             (브링업 뒤 꺼진 컨트롤러만 다시 켬, 로봇은 안 움직임)'
  echo '  start는 먼저 시작 전 점검(Pi 저전압·컨트롤러·수신율·초기 자세 등)을 한다. 건너뛰기: IRE_SKIP_CHECK=1'
}
action=${1:-help}
case "$action" in
  help|-h|--help) usage; exit 0 ;;
  check|stack|start) ;;
  panes) exec bash "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/demo/panes.sh" "${@:2}" ;;
  fix) exec bash "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/demo/fix_controllers.sh" ;;
  *) usage >&2; exit 2 ;;
esac
pkg=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
profile="$pkg/../docs/project-prep/field_team_125840_candidate.yaml"
mode=${2:-}
target=${3:-}
marker=${4:-}
case "$mode" in
  A)
    [[ $# == 2 || ( $# == 3 && "$target" == direct ) ]] || { usage >&2; exit 2; }
    start_args=(A)
    ;;
  bench|B)
    [[ $# -le 4 && ( "$target" == bottle || "$target" == cup ) ]] || { usage >&2; exit 2; }
    start_args=(B --vision sam --target "$target")
    if [[ "$mode" == bench ]]; then
      profile="$pkg/../docs/project-prep/field_team_measured.yaml"
      start_args+=(--at-b)
    fi
    if [[ $# == 4 ]]; then
      [[ "$mode" == bench && "$marker" =~ ^[0-9]+$ ]] || { usage >&2; exit 2; }
      start_args+=(--bench-marker "$marker")
    fi
    ;;
  *) usage >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
source "$HOME/ire_ws/install/setup.bash"
source "$pkg/install/setup.bash"
if [[ "$action" == check || "$action" == start ]]; then
  ros2 run ire_final_project start "${start_args[@]}" --check-profile "$profile"
  [[ "$action" == start ]] || exit 0
fi

# Only explicit real operations below this point use the hardware domain.
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL=waffle_pi
ai_env="${IRE_AI_ENV:-$HOME/Desktop/mission4/week12_env.bash}"
if [[ "$action" == start && "$mode" != bench && "${IRE_SKIP_CHECK:-0}" != 1 ]]; then
  # 12-07 user: at the demo, check what broke real runs before the commands.
  if ! /usr/bin/python3 "$pkg/tools/demo_check.py" --profile "$profile"; then
    read -r -p $'\033[1;33mFAIL 항목이 있습니다(미션 실패 가능). 그래도 시작할까요? [y/N] \033[0m' answer
    [[ "$answer" == y || "$answer" == Y ]] || { echo '시작하지 않았습니다. 고친 뒤 같은 명령을 다시 실행하세요.'; exit 1; }
  fi
fi
if [[ "$action" == start ]]; then
  if [[ "$mode" == B ]]; then
    source "$ai_env"
    exec python "$pkg/ai/command.py" --text-route --target "$target" --vision sam --expect-start B
  fi
  if [[ "$mode" == A && "$target" != direct ]]; then
    # 12-07 user: A by the local LLM too (bonus); "start A direct" keeps the old start without the LLM.
    source "$ai_env"
    exec python "$pkg/ai/command.py" --text-route --expect-start A
  fi
  exec ros2 run ire_final_project start "${start_args[@]}"
fi
launch_args=(arena:="$profile" rviz:=true)
if [[ "$mode" == bench ]]; then
  launch_args+=(at_b:=true)
fi
if [[ "$mode" == A ]]; then
  exec ros2 launch ire_final_project project.launch.py "${launch_args[@]}"
fi
info=$(/usr/bin/python3 -c 'from ire_final_project.mission import load_profile; import sys; print(load_profile(sys.argv[1])["camera_info"])' "$profile")
(
  source "$ai_env"
  exec python "$pkg/ai/vision.py" --image-topic "${info%/*}/image_raw/compressed"
) &
vision_pid=$!
trap 'kill -TERM "$vision_pid" 2>/dev/null || true; wait "$vision_pid" 2>/dev/null || true' EXIT
ros2 launch ire_final_project project.launch.py "${launch_args[@]}"
