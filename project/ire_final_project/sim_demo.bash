#!/usr/bin/env bash
# Run from a Bash terminal on the course laptop. Ctrl+C closes this demo.
set -e -o pipefail
usage() { echo '사용법: bash sim_demo.bash A [--text-route] | B [bottle|cup] [sam|hybrid|yolo] [--text-route | --voice | --text "명령" | --audio 파일] [--guided | --mixed]'; }
room=${1:-A}
if (( $# )); then shift; fi
case "$room" in A|B) ;; *) usage; exit 2;; esac
target=bottle
vision=
guided=false
mixed=false
source_args=()
if [[ "$room" == B ]]; then
    case "${1:-}" in bottle|cup) target=$1; shift;; esac
    case "${1:-}" in hybrid|sam|yolo) vision=$1; shift;; esac
    while (( $# )); do
        case "$1" in
            --guided) guided=true; shift;;
            --mixed) guided=true; mixed=true; shift;;
            --text-route) (( ${#source_args[@]} == 0 )) || { usage; exit 2; }; source_args=(--text-route); shift;;
            --voice|--mic) (( ${#source_args[@]} == 0 )) || { usage; exit 2; }; source_args=(--mic); shift;;
            --text|--audio) (( $# >= 2 && ${#source_args[@]} == 0 )) || { usage; exit 2; }; source_args=("$1" "$2"); shift 2;;
            *) usage; exit 2;;
        esac
    done
    if [[ "$mixed" == true && "${source_args[0]:-}" != --text ]]; then
        echo "--mixed는 첫 번째 글 명령을 --text 로 입력하세요." >&2; exit 2
    fi
    if (( ! ${#source_args[@]} )) && [[ "$guided" == false && "$vision" != yolo ]]; then
        source_args=(--text-route)
    elif (( ! ${#source_args[@]} )); then
        word=물병; if [[ "$target" == cup ]]; then word=컵; fi
        source_args=(--text "B 지점에서 ${word}을 찾아줘")
    fi
    if [[ "${source_args[0]}" == --text-route ]]; then
        [[ "$guided" == false ]] || { usage; exit 2; }
        vision=${vision:-sam}
    else
        vision=${vision:-hybrid}
    fi
elif [[ "${1:-}" == --text-route && $# == 1 ]]; then
    # 12-07 user: A by the LLM too — type "A 지점으로 가", then "C 지점으로 가" (may be typed at once).
    source_args=(--text-route); shift
elif (( $# )); then usage; exit 2; fi
pkg=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
work=${IRE_DEMO_WS:-/tmp/ire_final_demo_${UID}}
runs=${IRE_DEMO_RUNS:-$pkg/log/demo}
mkdir -p "$work" "$runs"
run_dir=$(mktemp -d "$runs/$(date +%Y%m%d_%H%M%S)_${room}_XXXX")
echo "실행 기록  $run_dir"
if (( ${CONDA_SHLVL:-0} > 0 )); then
    source "$HOME/miniconda3/etc/profile.d/conda.sh"
    while (( ${CONDA_SHLVL:-0} > 0 )); do conda deactivate; done
fi
source /opt/ros/humble/setup.bash
source "$HOME/ire_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${IRE_DEMO_DOMAIN:-83}
export GAZEBO_MASTER_URI="http://127.0.0.1:${IRE_DEMO_PORT:-11467}"
export ROS_LOG_DIR="$run_dir/ros" TURTLEBOT3_MODEL=waffle_pi GAZEBO_MODEL_DATABASE_URI=''
mkdir -p "$ROS_LOG_DIR"
exec 9>"${TMPDIR:-/tmp}/ire_final_demo_${UID}_domain_${ROS_DOMAIN_ID}.lock"
if ! flock -n 9; then echo "이미 ROS 도메인 $ROS_DOMAIN_ID 에서 시뮬레이션 중입니다. 열린 시도에서 Ctrl+C로 종료하세요." >&2; exit 1; fi
if timeout 1 bash -c 'exec 3<>/dev/tcp/127.0.0.1/"$1"' _ "${IRE_DEMO_PORT:-11467}" 2>/dev/null; then
    echo "Gazebo 포트 ${IRE_DEMO_PORT:-11467}에 이미 실행 중인 시뮬레이터가 있습니다." >&2; exit 1
fi
/usr/bin/colcon --log-base "$work/log" build --base-paths "$pkg" --build-base "$work/build" \
    --install-base "$work/install" --symlink-install
source "$work/install/setup.bash"
pids=()
cleanup() {
    local status=$?
    if (( status != 0 && status != 130 )); then
        echo "중단된 실행 기록  $run_dir" >&2
        for log in stack vision start-command; do
            if [[ -s "$run_dir/$log.log" ]]; then
                grep -Ei 'final_mission|\berror\b|exception|timed out|Traceback|not sent' "$run_dir/$log.log" | tail -5 >&2 || true
            fi
        done
    fi
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    # The Humble Nav2 component container can outlive ros2 launch after SIGINT.
    # Wait for the process groups created by this demo, then reap its children.
    for signal in TERM KILL; do
        for ((i=0; i<20; i++)); do
            alive=false
            for pid in "${pids[@]}"; do
                if kill -0 -- "-$pid" 2>/dev/null; then alive=true; break; fi
            done
            if [[ $alive == false ]]; then break; fi
            sleep .15
        done
        for pid in "${pids[@]}"; do kill -"$signal" -- "-$pid" 2>/dev/null || true; done
    done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
arena=${IRE_DEMO_ARENA:-classroom}
if [[ -z "${IRE_DEMO_ARENA:-}" && -n "${IRE_DEMO_MAP:-}" ]]; then arena=sim; fi
case "$arena" in sim|classroom|classroom_wall|field_125840) ;; *) echo 'Simulation arena must be classroom, classroom_wall, field_125840 or sim' >&2; exit 2;; esac
if [[ "$arena" == field_125840 && "$ROS_DOMAIN_ID" != 83 ]]; then
    echo '실물 재현 시뮬레이션은 ROS 도메인 83에서 실행하세요.' >&2; exit 2
fi
draw=$(/usr/bin/python3 "$pkg/sim/draw_layout.py" "$arena")
read -r seed pick_shift place_shift swap b_left b_right slots <<< "$draw"
layout="배치 seed=$seed  장애물=${slots:-없음}  A=${pick_shift}m  C=${place_shift}m  B_좌우교환=$swap"
if [[ "$room" == B && "$arena" != sim ]]; then
    layout+="  B_왼쪽=${b_left}m  B_오른쪽=${b_right}m"
fi
# Simulator stress test: "scale near_bias sigma", e.g. "0.05 0 0" (sim/lidar_error.py).
if [[ -n "${IRE_DEMO_LIDAR_ERROR:-}" ]]; then
    read -r lidar_scale lidar_bias lidar_sigma <<< "$IRE_DEMO_LIDAR_ERROR"
    layout+="  미션_LiDAR_오차=scale ${lidar_scale} near ${lidar_bias:-0} sigma ${lidar_sigma:-0}"
fi
if [[ "$arena" != classroom ]]; then layout+="  경기장=$arena"; fi
object=final_A
if [[ "$room" == B ]]; then
    case "$target" in bottle) object=final_B_target;; cup) object=final_B_other;; esac
fi
if [[ "$arena" == field_125840 ]]; then layout+="  model=$object"; fi
echo "$layout" | tee "$run_dir/layout.txt"
echo 'Gazebo, Nav2, MoveIt 시작 중 …'
launch_args=(arena:="$arena" gui:="${IRE_DEMO_GUI:-true}" pick_shift:="$pick_shift" place_shift:="$place_shift")
if [[ "$arena" == field_125840 ]]; then launch_args+=(world_snapshot:="$run_dir/project.world"); fi
if [[ -n "${IRE_DEMO_LIDAR_ERROR:-}" ]]; then launch_args+=(mission_scan:=/scan_error); fi
if [[ "$arena" != sim ]]; then
    launch_args+=(practice_room:="$room" practice_swap:="$swap" b_left:="$b_left" b_right:="$b_right")
    if [[ -n "$slots" ]]; then launch_args+=(practice_sites:="$slots"); fi
fi
if [[ -n "${IRE_DEMO_MAP:-}" ]]; then launch_args+=(map:="$IRE_DEMO_MAP"); fi
setsid ros2 launch ire_final_project project.launch.py "${launch_args[@]}" > "$run_dir/stack.log" 2>&1 &
pids+=("$!")
stack_pid=$!
if [[ -n "${IRE_DEMO_LIDAR_ERROR:-}" ]]; then
    setsid /usr/bin/python3 "$pkg/sim/lidar_error.py" --scale "$lidar_scale" --near-bias "${lidar_bias:-0}" \
        --sigma "${lidar_sigma:-0}" > "$run_dir/lidar_error.log" 2>&1 &
    pids+=("$!")
fi
wait_active() {
    local deadline=$((SECONDS+95))
    while (( SECONDS < deadline )); do
        if ! kill -0 "$stack_pid" 2>/dev/null; then echo 'Gazebo/ROS launch가 종료됐습니다.' >&2; return 1; fi
        if timeout 5s ros2 lifecycle get "$1" --no-daemon --spin-time 1 2>/dev/null | grep -q '^active'; then return; fi
        sleep 1
    done
    echo "$1 did not activate; see $run_dir/stack.log" >&2
    return 1
}
wait_active /amcl
initial_pose=$(/usr/bin/python3 - "$arena" <<'PY'
import json
import math
import sys
from ire_final_project.mission import load_profile
x, y, yaw = load_profile(sys.argv[1]).get('start', [0., 0., 0.])
print(json.dumps({'pose': {'header': {'frame_id': 'map'}, 'pose': {'pose': {
    'position': {'x': x, 'y': y}, 'orientation': {'z': math.sin(yaw/2), 'w': math.cos(yaw/2)}}}}}))
PY
)
localized=false
for attempt in 1 2 3; do
    if timeout 9s ros2 service call /set_initial_pose nav2_msgs/srv/SetInitialPose \
        "$initial_pose" >> "$run_dir/localization.log"; then
        localized=true
        break
    fi
done
if [[ "$localized" != true ]]; then echo "AMCL did not confirm the initial pose; see $run_dir/localization.log" >&2; exit 1; fi
wait_active /bt_navigator
if [[ "$arena" == sim ]]; then
    fixtures=(--fresh-world --room "$room" --arena "$arena" --pick-shift "$pick_shift")
    if [[ "$room" == B && "$swap" == 1 ]]; then fixtures+=(--swap); fi
    if [[ -n "$slots" ]]; then
        read -r -a sites <<< "$slots"
        fixtures+=(--obstacles "${sites[@]}")
    fi
    /usr/bin/python3 "$pkg/sim/fixtures.py" "${fixtures[@]}"
fi
observer_args=("$object" "$run_dir/object.csv")
if [[ "$arena" != sim ]]; then
    observer_args+=(--classroom-place-shift "$place_shift" --pick-shift "$pick_shift" --arena "$arena")
fi
setsid /usr/bin/python3 "$pkg/sim/observe.py" "${observer_args[@]}" > >(tee "$run_dir/observer.log") &
observer=$!
pids+=("$observer")
if [[ "$room" == A && "${source_args[0]:-}" != --text-route ]]; then
    ros2 run ire_final_project start A
else
    source "$HOME/miniconda3/etc/profile.d/conda.sh"
    conda activate ire_ai
    ollama_url=http://127.0.0.1:11434/api/tags
    if ! curl --noproxy '*' --fail --silent --max-time 2 "$ollama_url" >/dev/null; then
        setsid env OLLAMA_HOST=127.0.0.1:11434 ollama serve > "$run_dir/ollama.log" 2>&1 &
        pids+=("$!")
        for ((i=0; i<20; i++)); do
            if curl --noproxy '*' --fail --silent --max-time 1 "$ollama_url" >/dev/null; then break; fi
            sleep 0.5
        done
    fi
    if [[ "$room" == A ]]; then
        python -u "$pkg/ai/command.py" --text-route --expect-start A 2>&1 | tee "$run_dir/start-command.log"
    else
        vision_args=(--evidence-dir "$run_dir")
        if [[ "${IRE_DEMO_VISION_HEADLESS:-0}" == 1 ]]; then vision_args+=(--headless); fi
        setsid python "$pkg/ai/vision.py" "${vision_args[@]}" > "$run_dir/vision.log" 2>&1 &
        pids+=("$!")
        command_args=(--expect-start B --target "$target" --vision "$vision")
        if [[ "$guided" == true ]]; then command_args+=(--guided --follow); fi
        if [[ "$mixed" == true ]]; then command_args+=(--mixed); fi
        echo "B 도착 후 final_vision 창에 보이는 지정 물체($target)를 한 번 클릭하세요 (YOLO 전용 모드는 자동)."
        python -u "$pkg/ai/command.py" "${source_args[@]}" "${command_args[@]}" 2>&1 | tee "$run_dir/start-command.log"
    fi
fi
outcome=0
wait "$observer" || outcome=$?
grep '\[final_mission\]' "$run_dir/stack.log" | tail -10 || true
exit "$outcome"
