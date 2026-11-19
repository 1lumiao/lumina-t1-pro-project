"""Run the bounded T1 RGB-D collector on a previously inventoried board."""
import argparse
import hashlib
import json
import posixpath
import shlex
import stat
from types import SimpleNamespace

from ssh_readonly import ROOT, DEFAULT_STORE, connect_target, save
from lumina.platform.ssh_delivery import SETUP_FILES, execute_capture, target_info, validate_run_id

FACTORY_DDS = "/robot/software/entry/cfg/standard/ros_dds_configuration.xml"


def verified_inventory_target(inventory_run, board):
    validate_run_id(inventory_run)
    inventory = ROOT / "runs" / inventory_run / "boards" / board
    previous = json.loads((inventory / "transfer.json").read_bytes())
    graph = json.loads((inventory / "capture/graph.json").read_bytes())["topics"]
    topics = {"/percep/stereo/right": ["sensor_msgs/msg/Image"], "/percep/cloud": ["sensor_msgs/msg/PointCloud2"]}
    if previous.get("exit_code") != 0 or previous.get("mode") != "inventory" or any(
            graph.get(name) != kind for name, kind in topics.items()):
        raise ValueError("a successful board inventory with the reviewed image/cloud topics is required")
    target = target_info(DEFAULT_STORE, board)
    if target["blockers"] or any(previous.get(key) != target[key] for key in ("host", "port", "host_key_sha256")):
        raise ValueError("the board configuration differs from the successful inventory")
    return previous, target


def capture(inventory_run, run_id, board, factory_dds=False, *, calibration=False, local_output=None):
    validate_run_id(run_id)
    previous, target = verified_inventory_target(inventory_run, board)
    args = SimpleNamespace(credentials=DEFAULT_STORE, board=board,
                           via_motion_control=previous.get("via_motion_control", False))
    runs = (ROOT / "runs").resolve()
    output = (runs / run_id if local_output is None else local_output).resolve()
    if output == runs or not output.is_relative_to(runs):
        raise ValueError("capture output must be under runs")
    output.mkdir(parents=True, exist_ok=False)
    source = (ROOT / "tools/collect_t1_rgbd.py").read_bytes()
    receipt = {"board": board, "parent_inventory_run": inventory_run,
               "collector_sha256": hashlib.sha256(source).hexdigest(), "files": {},
               "dds_profile": FACTORY_DDS if factory_dds else None,
               "motion_commands_sent": False}
    client = gateway = sftp = None
    try:
        client, gateway = connect_target(args, target)
        sftp = client.open_sftp()
        sftp.get_channel().settimeout(20)
        parent = posixpath.join(sftp.normalize("."), ".lumina-readonly",
                                f"{inventory_run}-{board}-{previous['bundle_sha256'][:12]}")
        if parent != previous["remote_directory"] or not stat.S_ISDIR(sftp.lstat(parent).st_mode):
            raise ValueError("the prior inventory directory could not be verified")
        remote = posixpath.join(parent, run_id)
        sftp.mkdir(remote, mode=0o700)
        receipt["remote_directory"] = remote
        save(output / "transfer.json", receipt)
        entry = posixpath.join(remote, "collect.py")
        with sftp.open(entry, "wx") as stream:
            stream.write(source)
        with sftp.open(entry, "rb") as stream:
            if stream.read(len(source) + 1) != source:
                raise RuntimeError("collector readback mismatch")
        setup = " && ".join("source " + shlex.quote(path) + " >/dev/null 2>&1" for path in SETUP_FILES)
        if factory_dds:
            profile = shlex.quote(FACTORY_DDS)
            setup += f" && test -r {profile} && export FASTRTPS_DEFAULT_PROFILES_FILE={profile} ROS_LOCALHOST_ONLY=0"
        shell = "umask 077; " + setup + " && cd " + shlex.quote(remote) + " && python3 collect.py capture"
        if calibration:
            shell += " --calibration"
        receipt.update(execute_capture(client, "bash --noprofile --norc -c " + shlex.quote(shell), timeout=35))
        for name, limit in (("capture.json", 131072 if calibration else 16384), ("image.bin", 24 << 20), ("cloud.bin", 24 << 20)):
            path = posixpath.join(remote, "capture", name)
            try:
                attrs = sftp.lstat(path)
            except FileNotFoundError:
                continue
            if not stat.S_ISREG(attrs.st_mode) or not 0 < attrs.st_size <= limit:
                raise ValueError("invalid RGB-D capture member")
            with sftp.open(path, "rb") as stream:
                raw = stream.read(limit + 1)
            if len(raw) != attrs.st_size:
                raise ValueError("RGB-D capture member length changed")
            (output / name).write_bytes(raw)
            receipt["files"][name] = {"bytes": len(raw), "sha256": hashlib.sha256(raw).hexdigest()}
        if calibration and "capture.json" in receipt["files"]:
            try:
                for name in receipt["files"]:
                    sftp.remove(posixpath.join(remote, "capture", name))
                sftp.rmdir(posixpath.join(remote, "capture"))
                sftp.remove(entry)
                sftp.rmdir(remote)
            except OSError as error:
                receipt["temporary_cleanup_error"] = type(error).__name__
    except Exception as error:
        receipt["error_type"] = type(error).__name__
    finally:
        if sftp is not None:
            sftp.close()
        if client is not None:
            client.close()
        if gateway is not None:
            gateway.close()
        save(output / "transfer.json", receipt)
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inventory-run", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--board", choices=("brain", "motion_control"), required=True)
    parser.add_argument("--factory-dds", action="store_true",
                        help="use the verified factory standard profile for this collector process")
    args = parser.parse_args()
    result = capture(args.inventory_run, args.run_id, args.board, args.factory_dds)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result.get("exit_code") == 0 and len(result["files"]) == 3 else 1


if __name__ == "__main__":
    raise SystemExit(main())
