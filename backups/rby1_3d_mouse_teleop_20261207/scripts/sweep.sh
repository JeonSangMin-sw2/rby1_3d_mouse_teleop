#!/usr/bin/env bash
# replay_input.py를 같은 설정으로 N번 돌리고, 기록마다 "라벨:경로"를 목록 파일에 덧붙인다.
#   scripts/sweep.sh 목록.txt 라벨 5 [replay_input.py 인자...]
#   예: scripts/sweep.sh runs.txt acc 5 --set ik_acceleration_in_solver=true
# 목록은 scripts/reversal_metrics.py $(cat 목록.txt)로 본다. 한 번이라도 실패하면 멈춘다.
set -euo pipefail

list=$1
label=$2
count=$3
shift 3
root=$(cd "$(dirname "$0")/.." && pwd)

for run in $(seq 1 "$count"); do
    output=$("$root/.venv/bin/python" "$root/scripts/replay_input.py" "$@" 2>&1) || {
        echo "$output" | tail -20
        echo "$label $run/$count 실패"
        exit 1
    }
    path=$(echo "$output" | sed -n 's/^실행 기록: //p')
    echo "$label:$path" >> "$list"
    echo "$label $run/$count $path"
done
