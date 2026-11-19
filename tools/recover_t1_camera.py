"""Explicitly recover the two T1 camera apps and attempt one fresh RGB-D capture."""

import argparse
import hashlib
import json
import shlex
from types import SimpleNamespace

from ssh_readonly import DEFAULT_STORE, ROOT, connect_target, save
from ssh_rgbd_capture import FACTORY_DDS, capture, verified_inventory_target
from lumina.platform.ssh_delivery import SETUP_FILES, execute_capture, validate_run_id


RECOVER_APPS = r"""
set -euo pipefail
state=$(timeout 8 ros2 topic echo --once --qos-reliability best_effort --qos-durability volatile \
    /aima/mc/common/state aimdk_msgs/msg/McCommonState | grep -E '^(is_moving|is_fallen):')
printf '%s\n' "$state"
grep -qx 'is_moving: false' <<< "$state"
grep -qx 'is_fallen: false' <<< "$state"

for app in hal_camera percep; do
    old_pid=$(pgrep -x "$app" || true)
    if [[ -n $old_pid ]]; then
        printf 'Stopping %s (PID %s)\n' "$app" "$old_pid"
        timeout 15 /usr/local/bin/yamo em stop-app "$app"
        for _ in {1..60}; do
            if ! pgrep -x "$app" >/dev/null; then break; fi
            sleep 0.5
        done
        if pgrep -x "$app" >/dev/null; then
            printf '%s still running after stop-app\n' "$app" >&2
            exit 1
        fi
    fi
    printf 'Starting %s\n' "$app"
    timeout 12 /usr/local/bin/yamo em start-app "$app"
    for _ in {1..20}; do
        new_pid=$(pgrep -x "$app" || true)
        if [[ $new_pid =~ ^[0-9]+$ && $new_pid != "$old_pid" ]]; then break; fi
        sleep 0.5
    done
    [[ $new_pid =~ ^[0-9]+$ && $new_pid != "$old_pid" ]]
    printf 'Started %s (PID %s)\n' "$app" "$new_pid"
    sleep 5
    [[ $(pgrep -x "$app") == "$new_pid" ]]
done
"""


def recover(inventory_run, run_id):
    validate_run_id(run_id)
    previous, target = verified_inventory_target(inventory_run, "brain")
    output = ROOT / "runs" / f"{run_id}_recovery"
    if (ROOT / "runs" / run_id).exists():
        raise ValueError("choose a new capture run ID")
    output.mkdir(parents=True, exist_ok=False)
    result = {"status": "pending", "capture_run": run_id, "parent_inventory_run": inventory_run,
              "motion_commands_sent": False, "factory_configuration_changed": False,
              "recovery_sha256": hashlib.sha256(RECOVER_APPS.encode()).hexdigest()}
    result_path = output / "result.json"
    save(result_path, result)
    args = SimpleNamespace(credentials=DEFAULT_STORE, board="brain",
                           via_motion_control=previous.get("via_motion_control", False))
    setup = " && ".join("source " + shlex.quote(path) + " >/dev/null 2>&1" for path in SETUP_FILES)
    setup += f" && export FASTRTPS_DEFAULT_PROFILES_FILE={shlex.quote(FACTORY_DDS)} ROS_LOCALHOST_ONLY=0"
    command = setup + " && flock -n /tmp/lumina-camera-recovery.lock bash -c " + shlex.quote(RECOVER_APPS)
    client = gateway = None
    try:
        try:
            client, gateway = connect_target(args, target)
            result["factory_recovery"] = execute_capture(
                client, "bash --noprofile --norc -c " + shlex.quote(command), timeout=175)
        finally:
            if client is not None:
                client.close()
            if gateway is not None:
                gateway.close()
        if result["factory_recovery"]["exit_code"] != 0:
            result["status"] = "recovery_failed"
            return result
        result["status"] = "modules_restarted"
        save(result_path, result)
        transfer = capture(inventory_run, run_id, "brain", factory_dds=True)
        result["capture_receipt"] = f"runs/{run_id}/transfer.json"
        if transfer.get("exit_code") == 0 and set(transfer["files"]) == {"capture.json", "image.bin", "cloud.bin"}:
            result["status"] = "rgbd_recovered"
        else:
            result["status"] = "capture_failed_after_restart"
    except (OSError, ValueError, RuntimeError) as error:
        result.update(error_type=type(error).__name__, error=str(error))
    finally:
        save(result_path, result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inventory-run", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--confirm-stationary", action="store_true", required=True,
                        help="operator confirmed the robot is stationary for camera recovery")
    args = parser.parse_args()
    result = recover(args.inventory_run, args.run_id)
    print(json.dumps(result, ensure_ascii=True))
    return 0 if result["status"] == "rgbd_recovered" else 1


if __name__ == "__main__":
    raise SystemExit(main())
