#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
trial_root="$PWD"
instruction="${1:?Pass a navigation instruction as the first argument}"
shift

port=8893
run_id="lightnav-scene4-$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p logs
server_log="$trial_root/logs/$run_id-server.log"
ready_file="$trial_root/logs/$run_id.ready"
if ss -H -ltn "sport = :$port" | grep -q .; then
    echo "LightNav port $port is already in use" >&2
    exit 1
fi
"$trial_root/.lightnav/bin/lightnav-serve" --task vln \
    --backend hf --model_path "$trial_root/weights/lightnav-0" \
    --host 127.0.0.1 --port "$port" --ready_file "$ready_file" > "$server_log" 2>&1 &
server=$!
trap 'kill "$server" 2>/dev/null || true; wait "$server" 2>/dev/null || true' EXIT

deadline=$((SECONDS + 180))
until [ -f "$ready_file" ]; do
    if ! kill -0 "$server" 2>/dev/null || [ "$SECONDS" -ge "$deadline" ]; then
        tail -n 28 "$server_log" >&2
        exit 3
    fi
    sleep 1
done

export OMNI_KIT_ACCEPT_EULA=YES
export OMNI_TELEMETRY_DISABLED=1
export LD_LIBRARY_PATH="$trial_root/runtime-compat${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ulimit -c 0
"$trial_root/.isaac62/bin/python" -u "$trial_root/isaac_navdp_trial.py" \
    --robot "$trial_root/t1-isaac-wheels/t1-wheels/t1-wheels.usda" \
    --t1-wheels --scene "$trial_root/scenes/scene-n1-demo/isaac-scene4/scene.usda" \
    --static-mesh-root /Scan --scan-floor-z .01 --start -.30 .20 .735 --heading 120 \
    --observer -1.30 -1.55 3.05 60 52 --follow-observer \
    --instruction "$instruction" --lightnav "ws://127.0.0.1:$port" \
    --speed .32 --max-plans 90 --record-wall-clock --output "$trial_root/logs/$run_id" "$@"
