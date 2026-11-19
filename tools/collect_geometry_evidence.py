"""Read fixed factory calibration files and bounded log excerpts to stdout.

Run with Python on the brain board; no ROS calls, writes or control commands.
The caller saves stdout in a new local run directory.
"""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


CONFIGS = (
    "/robot/protected/camera/sensor_calib_params.yaml",
    "/robot/software/algorithm/perception/config/sensor_extrinsics_T.yaml",
)
LOGS = (
    "/robot/persist/log/percep/percep.log",
    "/robot/persist/log/perception/perception.log",
)
PATTERNS = (
    "Stereo calibration", "Rectification", "StereoPublish",
    "Obstacle fusion stereo extrinsic", "robot_form", "form=",
)


def read_evidence(path, *, tail=False):
    result = {"path": str(path), "kind": "log_excerpt" if tail else "full_config"}
    limit = 2 * 1024 * 1024
    try:
        with path.open("rb") as stream:
            before = path.stat()
            if not tail and before.st_size > limit:
                return dict(result, status="rejected_oversize", size_bytes=before.st_size)
            offset = max(0, before.st_size - limit) if tail else 0
            stream.seek(offset)
            raw = stream.read(limit + 1)
            after = path.stat()
        if len(raw) > limit:
            return dict(result, status="changed_or_oversize")
        result.update(size_bytes=before.st_size, mtime_ns=before.st_mtime_ns,
                      read_offset=offset, sampled_bytes=len(raw),
                      sampled_sha256=hashlib.sha256(raw).hexdigest(),
                      changed_during_read=(before.st_size, before.st_mtime_ns) !=
                      (after.st_size, after.st_mtime_ns))
        if tail:
            lines = raw.decode("utf-8", errors="replace").splitlines()
            if offset:
                lines = lines[1:]  # May begin in the middle of a line.
            matches = [line for line in lines if any(p in line for p in PATTERNS)]
            result.update(lines=matches[-100:], matched_lines=len(matches),
                          hash_scope="sampled_tail_before_filtering")
        else:
            result.update(text=raw.decode("utf-8"), hash_scope="full_file")
        result["status"] = "changed_during_read" if result["changed_during_read"] else "read"
    except (OSError, UnicodeError) as exc:
        result.update(status="unavailable", error_type=type(exc).__name__)
    return result


def main():
    start = datetime.now(timezone.utc).isoformat()
    files = [read_evidence(Path(p)) for p in CONFIGS]
    files += [read_evidence(Path(p), tail=True) for p in LOGS]
    print(json.dumps({"schema_version": 1, "started_utc": start,
                      "finished_utc": datetime.now(timezone.utc).isoformat(),
                      "mode": "read_only_files_no_ros", "motion_commands_sent": False,
                      "factory_configuration_changed": False, "files": files},
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
