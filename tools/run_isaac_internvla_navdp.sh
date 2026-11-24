#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
trial_root="$PWD"
instruction="${1:-}"
if [ "$#" -gt 0 ]; then shift; fi
if [ -z "$instruction" ]; then
    read -r -p "输入导航指令： " instruction
fi
if [ -z "$instruction" ]; then
    echo "需要一条导航指令" >&2
    exit 2
fi

port=8892
if ss -H -ltn "sport = :$port" | grep -q .; then
    echo "System 2 port $port is already in use" >&2
    exit 1
fi
run_id="internvla-scene4-$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p logs
system2_log="$trial_root/logs/$run_id-system2.log"
system2_args=(
    --weights "$trial_root/weights/internvla-n1-system2" --port "$port"
)
system2_pythonpath="$trial_root/.internvla-deps${PYTHONPATH:+:$PYTHONPATH}"
PYTHONPATH="$system2_pythonpath" "$trial_root/.isaac62/bin/python" -u "$trial_root/internvla_n1_system2.py" "${system2_args[@]}" > "$system2_log" 2>&1 &
system2=$!
trap 'kill "$system2" 2>/dev/null || true' EXIT
deadline=$((SECONDS + 240))
until curl -fsS --max-time 1 "http://127.0.0.1:$port/health" >/dev/null 2>&1; do
    if ! kill -0 "$system2" 2>/dev/null || [ "$SECONDS" -ge "$deadline" ]; then
        tail -n 22 "$system2_log" >&2
        exit 3
    fi
    sleep 1
done

scene_args=(
    --robot "$trial_root/t1-isaac-wheels/t1-wheels/t1-wheels.usda"
    --t1-wheels --scene "$trial_root/scenes/scene-n1-demo/isaac-scene4/scene.usda"
    --static-mesh-root /Scan --scan-floor-z .01 --start -.30 .20 .735 --heading 120
    --observer -1.30 -1.55 3.05 60 52 --follow-observer
    --instruction "$instruction" --system2 "http://127.0.0.1:$port"
    --speed .32 --max-plans 90 --output "$trial_root/logs/$run_id"
)
bash "$trial_root/run-isaac62-trial.sh" "${scene_args[@]}" "$@"
