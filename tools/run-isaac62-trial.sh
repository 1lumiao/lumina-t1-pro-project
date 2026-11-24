#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
trial_root="$PWD"
log_dir="$trial_root/logs/trial-server"
mkdir -p "$log_dir"
port=8891
if ss -H -ltn "sport = :$port" | grep -q .; then
    printf 'NavDP trial port already in use: %s\n' "$port" >&2
    exit 1
fi
(
    cd "$log_dir"
    exec "$trial_root/.navdp/bin/python" -u "$trial_root/NavDP/baselines/navdp/navdp_server.py" \
        --port "$port" --checkpoint "$trial_root/weights/navdp_pretrain.ckpt"
) > "$log_dir/server.log" 2>&1 &
server=$!
trap 'kill "$server" 2>/dev/null || true' EXIT
for attempt in {1..20}; do
    if curl -s -I --connect-timeout 1 "http://127.0.0.1:$port/" >/dev/null; then break; fi
    kill -0 "$server" || exit 2
    sleep 1
done
export OMNI_KIT_ACCEPT_EULA=YES
export OMNI_TELEMETRY_DISABLED=1
export LD_LIBRARY_PATH="$trial_root/runtime-compat:${LD_LIBRARY_PATH:-}"
ulimit -c 0
"$trial_root/.isaac62/bin/python" -u "$trial_root/isaac_navdp_trial.py" \
    --robot "$trial_root/NavDP/assets/robots/dingo.usd" --server "http://127.0.0.1:$port" "$@"
