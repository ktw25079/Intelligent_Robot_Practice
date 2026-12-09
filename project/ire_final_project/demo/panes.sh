#!/usr/bin/env bash
# One screen, four panes (black/green). Each pane gets its command typed but NOT run:
# press Enter in ① → ② → ③ → ④ order. Mouse click selects a pane.
#   ┌──────────────┬──────────────┐
#   │ ① Pi bringup │ ② Pi camera  │
#   ├──────────────┼──────────────┤
#   │ ③ stack/RViz │ ④ start      │
#   └──────────────┴──────────────┘
# Usage: bash field_run.bash panes [A | B bottle | B cup]
set -e
pkg=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
mode=${1:-A}
target=${2:-}
case "$mode" in
  A) run_args="A" ;;
  B) [[ "$target" == bottle || "$target" == cup ]] || { echo '사용법: panes [A | B bottle | B cup]' >&2; exit 2; }
     run_args="B $target" ;;
  *) echo '사용법: panes [A | B bottle | B cup]' >&2; exit 2 ;;
esac
if ! command -v tmux >/dev/null; then
  echo 'tmux가 없습니다. 먼저 설치하세요:  sudo apt install -y tmux' >&2
  exit 1
fi
t=(tmux -L ire_demo -f "$pkg/demo/hacker.tmux.conf")
if "${t[@]}" has-session -t ire 2>/dev/null; then
  echo '이미 열린 시연 화면에 다시 붙습니다. (새로 만들려면: tmux -L ire_demo kill-server)'
  TMUX= exec "${t[@]}" attach -t ire
fi
cols=$(tput cols 2>/dev/null || echo 200); lines=$(tput lines 2>/dev/null || echo 50)
"${t[@]}" new-session -d -s ire -x "$cols" -y "$lines" -c "$pkg"
"${t[@]}" split-window -h -t ire:1.1 -c "$pkg"   # 1 left, 2 right
"${t[@]}" split-window -v -t ire:1.1 -c "$pkg"   # 1 top-left, 2 bottom-left, 3 right
"${t[@]}" split-window -v -t ire:1.3 -c "$pkg"   # 3 top-right, 4 bottom-right
declare -A title=([1]='① PI BRINGUP' [3]='② PI CAMERA' [2]='③ NAV2·MOVEIT·RVIZ' [4]='④ START')
declare -A step=([1]=1 [3]=2 [2]=3 [4]=4)
declare -A cmd=([1]='bash demo/pi_bringup.sh' [3]='bash demo/pi_camera.sh'
                [2]="bash field_run.bash stack $run_args" [4]="bash field_run.bash start $run_args")
for p in 1 2 3 4; do
  "${t[@]}" select-pane -t "ire:1.$p" -T "${title[$p]}"
  "${t[@]}" send-keys -t "ire:1.$p" "export PS1='\[\e[1;32m\]${title[$p]:0:1} \[\e[0;32m\]\W \[\e[1;32m\]❯\[\e[0m\] '; bash demo/banner.sh ${step[$p]} $mode" Enter
  "${t[@]}" send-keys -t "ire:1.$p" "${cmd[$p]}"          # typed, not run
done
"${t[@]}" select-pane -t ire:1.1
TMUX= exec "${t[@]}" attach -t ire
