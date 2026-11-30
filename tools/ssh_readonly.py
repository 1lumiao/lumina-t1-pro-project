"""Configure SSH access, or run and retrieve the read-only collector."""
from __future__ import annotations

import argparse
from getpass import GetPassWarning, getpass
import hashlib
from ipaddress import IPv4Address
import json
import os
import posixpath
import re
import shlex
import socket
import sys
from pathlib import Path
import warnings

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.platform.credentials import encrypt_secure_string, read_login, read_store
from lumina.platform.ssh_delivery import (SETUP_FILES, command_for, connect_pinned, download_capture,
                                          execute_capture, target_info, upload_sources, validate_bundle, validate_run_id)

DEFAULT_STORE = ROOT / ".private/robot-access.dpapi.json"
DEFAULT_DELIVERY = ROOT / "configs/readonly_delivery.json"
MOTION_MDNS = ROOT / "configs/t1_motion_mdns.json"


def save(path, value):
    temporary = path.with_suffix(path.suffix + ".partial")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def inputs(args):
    delivery_path = (args.delivery or DEFAULT_DELIVERY).resolve()
    if not delivery_path.is_relative_to(ROOT):
        raise ValueError("Delivery metadata must remain in the project")
    delivery = json.loads(delivery_path.read_text(encoding="utf-8"))
    package = (ROOT / delivery["package"]).resolve()
    if not package.is_relative_to(ROOT):
        raise ValueError("Package path escapes the project")
    if args.delivery is None and not package.exists():
        from build_readonly_bundle import build_bytes

        package, metadata = build_bytes(ROOT)
        delivery = {"sha256": metadata["sha256"], "bundle_source": "workspace_sources"}
    else:
        delivery["bundle_source"] = "configured_archive"
    members = validate_bundle(package, delivery["sha256"])
    expected = None
    if args.expected_map:
        expected = json.loads(args.expected_map.read_text(encoding="utf-8-sig"))
        if not isinstance(expected, dict) or not isinstance(expected.get("map_id"), str) or not expected["map_id"]:
            raise ValueError("Expected map needs an independently verified map_id")
    if args.mode == "localization" and expected is None:
        raise ValueError("Localization requires --expected-map")
    if not 3 <= args.duration <= 30:
        raise ValueError("Duration must be 3–30 seconds")
    try:
        target = target_info(args.credentials, args.board)
    except FileNotFoundError:
        if args.operation != "plan":
            raise ValueError("此电脑尚未录入板卡凭据，见 docs/WINDOWS_SSH.md") from None
        target = {"board": args.board, "blockers": ["local_ssh_configuration_missing"],
                  "setup_help": "docs/WINDOWS_SSH.md"}
    return delivery, members, expected, target


def connect_target(args, target):
    use_gateway = getattr(args, "via_motion_control", False)
    if use_gateway and args.board != "brain":
        raise ValueError("The motion-control gateway is only for the brain board")
    gateway = sock = None
    try:
        if use_gateway:
            gateway_target = target_info(args.credentials, "motion_control")
            if gateway_target["blockers"]:
                raise ValueError("The motion-control gateway configuration is incomplete")
            gateway_login = read_login(args.credentials, "motion_control")
            try:
                gateway = connect_pinned(gateway_target, gateway_login)
            finally:
                gateway_login.password = ""
            sock = gateway.get_transport().open_channel(
                "direct-tcpip", (target["host"], target["port"]), ("127.0.0.1", 0), timeout=10)
        login = read_login(args.credentials, args.board)
        try:
            return connect_pinned(target, login, sock=sock, compress=getattr(args, "compress", False)), gateway
        finally:
            login.password = ""
    except Exception:
        if sock is not None:
            sock.close()
        if gateway is not None:
            gateway.close()
        raise


def capture(args):
    delivery, members, expected, target = inputs(args)
    validate_run_id(args.run_id)
    if target["blockers"]:
        raise ValueError("Target incomplete: " + ", ".join(target["blockers"]))
    directory = ROOT / "runs" / args.run_id / "boards" / args.board
    if directory.exists():
        raise ValueError("Run already exists; use fetch to recover it rather than rerunning")
    directory.mkdir(parents=True, exist_ok=False)
    receipt_path = directory / "transfer.json"
    receipt = {"schema_version": 1, "run_id": args.run_id, "board": args.board,
               "host": target["host"], "port": target["port"], "host_key_sha256": target["host_key_sha256"],
               "bundle_sha256": delivery["sha256"], "mode": args.mode, "phase": "prepared",
               "via_motion_control": getattr(args, "via_motion_control", False),
               "remote_directory": None, "motion_commands_sent": False}
    save(receipt_path, receipt)
    client = sftp = gateway = None
    try:
        client, gateway = connect_target(args, target)
        receipt["phase"] = "connected"; save(receipt_path, receipt)
        sftp = client.open_sftp(); sftp.get_channel().settimeout(15)

        def record_directory(path):
            receipt.update(remote_directory=path, phase="uploading")
            save(receipt_path, receipt)

        remote = upload_sources(sftp, args.run_id, args.board, delivery["sha256"], members,
                                expected_map=expected, on_directory=record_directory)
        receipt["phase"] = "uploaded_verified"; save(receipt_path, receipt)
        command = command_for(remote, args.board, args.mode, expected is not None, args.duration)
        receipt["phase"] = "running_readonly"; save(receipt_path, receipt)
        execution = execute_capture(client, command)
        # These streams come only from the fixed collector; setup script output is suppressed.
        (directory / "console.stdout.txt").write_text(execution.pop("stdout"), encoding="utf-8")
        (directory / "console.stderr.txt").write_text(execution.pop("stderr"), encoding="utf-8")
        receipt.update(execution, phase="remote_finished"); save(receipt_path, receipt)
        files = download_capture(sftp, remote, directory / "capture")
        receipt.update(files=files, phase="downloaded", collector_exit_success=receipt["exit_code"] == 0)
        save(receipt_path, receipt)
        return {"phase": receipt["phase"], "collector_exit_code": receipt["exit_code"],
                "files": len(files), "local_directory": str(directory), "motion_commands_sent": False}
    except Exception as error:
        receipt.update(phase="incomplete_requires_recovery", error_type=type(error).__name__)
        save(receipt_path, receipt)
        # Do not copy SSH exception text into logs: it may originate from authentication.
        raise RuntimeError("Capture incomplete (" + type(error).__name__ + "); transfer.json records recovery state") from None
    finally:
        if sftp is not None:
            sftp.close()
        if client is not None:
            client.close()
        if gateway is not None:
            gateway.close()


def fetch(args):
    validate_run_id(args.run_id)
    directory = ROOT / "runs" / args.run_id / "boards" / args.board
    receipt_path = directory / "transfer.json"
    receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    target = target_info(args.credentials, args.board)
    if target["blockers"] or any(receipt[key] != target[key] for key in ("host", "port", "host_key_sha256")):
        raise ValueError("Target no longer matches this saved run")
    if receipt.get("via_motion_control", False) != getattr(args, "via_motion_control", False):
        raise ValueError("Connection route differs from the saved run")
    if not isinstance(receipt.get("remote_directory"), str):
        raise ValueError("Run has no remote application directory to recover")
    client = sftp = gateway = None
    try:
        client, gateway = connect_target(args, target)
        sftp = client.open_sftp(); sftp.get_channel().settimeout(15)
        home = sftp.normalize(".")
        expected = posixpath.join(home, ".lumina-readonly", f"{args.run_id}-{args.board}-{receipt['bundle_sha256'][:12]}")
        if receipt["remote_directory"] != expected:
            raise ValueError("Saved remote directory is not this run's application directory")
        files = download_capture(sftp, expected, directory / "capture")
        receipt.update(files=files, phase="downloaded_after_recovery")
        save(receipt_path, receipt)
        return {"phase": receipt["phase"], "files": len(files), "motion_commands_sent": False}
    except Exception as error:
        raise RuntimeError("Result recovery failed (" + type(error).__name__ + "); no capture was restarted") from None
    finally:
        if sftp is not None: sftp.close()
        if client is not None: client.close()
        if gateway is not None: gateway.close()


def configure(args):
    """Update target metadata and optionally enroll the password on this Windows account."""
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.:-]{0,252}", args.host) or not 1 <= args.port <= 65535:
        raise ValueError("Invalid target host or port")
    if not re.fullmatch(r"SHA256:[A-Za-z0-9+/]{43}", args.host_key_sha256):
        raise ValueError("A verified OpenSSH SHA256 host fingerprint is required")
    set_password = getattr(args, "set_password", False)
    via_motion = getattr(args, "via_motion_control", None)
    if via_motion is not None and args.board != "brain":
        raise ValueError("连接方式仅用于大脑板")
    try:
        value = read_store(args.credentials)
    except FileNotFoundError:
        value = {"schema_version": 1, "protection": "Windows DPAPI CurrentUser", "boards": {}}
    entry = value["boards"].setdefault(args.board, {})
    if set_password:
        if os.name != "nt":
            raise ValueError("请在使用工作台的 Windows 账号下录入板卡密码")
        with warnings.catch_warnings():
            warnings.simplefilter("error", GetPassWarning)
            try:
                password = getpass(f"请输入 {args.board} 板卡的 SSH 密码（输入不显示）: ")
            except (EOFError, GetPassWarning):
                raise ValueError("请在 PowerShell 终端中交互输入板卡密码") from None
        if not password:
            raise ValueError("板卡密码不能为空")
        entry.update(username="run", password_dpapi=encrypt_secure_string(password))
    elif not entry.get("password_dpapi"):
        raise ValueError("该板卡尚未录入密码，请加 --set-password")
    entry.update(host=args.host, port=args.port, host_key_sha256=args.host_key_sha256)
    if via_motion is not None:
        entry["via_motion_control"] = via_motion
    args.credentials.parent.mkdir(parents=True, exist_ok=True)
    save(args.credentials, value)
    return {"configured": args.board, "connected": False, "password_changed": set_password}


def setup_motion_mdns(args):
    """Install the Wi-Fi name and migrate Windows only after pinned SSH succeeds."""
    config = json.loads(MOTION_MDNS.read_text(encoding="utf-8"))
    host = config["hostname"]
    name = re.fullmatch(r"([a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?)\.local", host)
    interface = config["interface"]
    if name is None or not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", interface):
        raise ValueError("运控板的 mDNS 主机名或 Wi-Fi 接口名称无效")
    avahi_config = config["avahi_config"]
    systemd_unit = config["systemd_unit"]
    if (not re.fullmatch(r"/etc/lumina-[a-z0-9-]+\.conf", avahi_config)
            or not re.fullmatch(r"/etc/systemd/system/lumina-[a-z0-9-]+\.service", systemd_unit)):
        raise ValueError("运控板的 mDNS 服务路径无效")
    script = f"""set -eu
avahi_config={shlex.quote(avahi_config)}
systemd_unit={shlex.quote(systemd_unit)}
unit="${{systemd_unit##*/}}"
test -x /usr/sbin/avahi-daemon
tmp_dir=$(mktemp -d)
trap 'rm -f "$tmp_dir/avahi.conf" "$tmp_dir/avahi.service"; rmdir "$tmp_dir"' EXIT
cat > "$tmp_dir/avahi.conf" <<'LUMINA_AVAHI'
[server]
host-name={name[1]}
allow-interfaces={interface}
use-ipv4=yes
use-ipv6=no
enable-dbus=no
[wide-area]
enable-wide-area=no
[publish]
publish-addresses=yes
publish-aaaa-on-ipv4=no
LUMINA_AVAHI
cat > "$tmp_dir/avahi.service" <<'LUMINA_SYSTEMD'
[Unit]
Description=Lumina motion board Wi-Fi hostname
After=network.target
[Service]
Type=exec
ExecStart=/usr/sbin/avahi-daemon --file={avahi_config}
Restart=on-failure
[Install]
WantedBy=multi-user.target
LUMINA_SYSTEMD
if cmp -s "$tmp_dir/avahi.conf" "$avahi_config" && cmp -s "$tmp_dir/avahi.service" "$systemd_unit"; then
    systemctl enable --now "$unit"
else
    install -m 0644 "$tmp_dir/avahi.conf" "$avahi_config"
    install -m 0644 "$tmp_dir/avahi.service" "$systemd_unit"
    systemctl enable "$unit"
    systemctl restart "$unit"
fi
systemctl is-active "$unit"
systemctl is-enabled "$unit"
"""
    target = target_info(args.credentials, args.board)
    bootstrap = {**target, "host": str(args.bootstrap_address)} if args.bootstrap_address else target
    client, _ = connect_target(args, bootstrap)
    try:
        result = execute_capture(client, "sudo -n /bin/bash -s", input_text=script, timeout=30,
                                 bounded_handshake=True)
    finally:
        client.close()
    if result["exit_code"]:
        detail = (result["stderr"].strip() or result["stdout"].strip()).splitlines()
        raise RuntimeError("运控板 mDNS 服务启用失败" + (f" · {detail[-1]}" if detail else ""))

    try:
        client, _ = connect_target(args, {**target, "host": host})
    except socket.gaierror as error:
        raise RuntimeError(f"Windows 暂时无法解析 {host}，本机保留原 SSH 地址") from error
    client.close()
    store = read_store(args.credentials)
    entry = store["boards"][args.board]
    if any(entry.get(key, 22 if key == "port" else None) != target[key]
           for key in ("host", "port", "host_key_sha256", "username")):
        raise RuntimeError("验证期间运控板凭据配置已变更，请重新核对")
    if host != target["host"]:
        entry["host"] = host
        save(args.credentials, store)
    return {"configured": args.board, "host": host, "previous_host": target["host"],
            "systemd_status": result["stdout"].splitlines(), "connected": True,
            "motion_commands_sent": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="operation", required=True)
    for operation in ("plan", "capture", "fetch", "configure"):
        sub = subparsers.add_parser(operation)
        sub.add_argument("--board", required=True, choices=("brain", "motion_control"))
        sub.add_argument("--credentials", type=Path, default=DEFAULT_STORE)
        if operation in ("plan", "capture"):
            sub.add_argument("--delivery", type=Path)
            sub.add_argument("--mode", choices=("inventory", "localization"), default="inventory")
            sub.add_argument("--expected-map", type=Path)
            sub.add_argument("--duration", type=float, default=8.0)
        if operation in ("capture", "fetch"):
            sub.add_argument("--run-id", required=True)
            sub.add_argument("--via-motion-control", action="store_true")
        if operation == "configure":
            sub.add_argument("--host", required=True)
            sub.add_argument("--port", type=int, default=22)
            sub.add_argument("--host-key-sha256", required=True)
            sub.add_argument("--set-password", action="store_true", help="Prompt and save with Windows DPAPI")
            route = sub.add_mutually_exclusive_group()
            route.add_argument("--via-motion-control", action="store_true", default=None,
                               help="Reach the brain through the motion-control board")
            route.add_argument("--direct", dest="via_motion_control", action="store_false",
                               help="Reach the brain directly")
    mdns = subparsers.add_parser("setup-motion-mdns", help="Install and verify the motion board Wi-Fi hostname")
    mdns.add_argument("--credentials", type=Path, default=DEFAULT_STORE)
    mdns.add_argument("--bootstrap-address", type=IPv4Address,
                      help="Verified current IPv4 address used only to install or repair the name")
    mdns.set_defaults(board="motion_control")
    args = parser.parse_args()
    try:
        if args.operation == "plan":
            delivery, members, expected, target = inputs(args)
            result = {"operation": "offline_plan", "target": target, "bundle_sha256": delivery["sha256"],
                      "bundle_source": delivery["bundle_source"],
                      "source_files": len(members), "mode": args.mode, "ready_to_connect": not target["blockers"],
                      "password_decrypted": False, "connected": False, "motion_commands_sent": False}
        elif args.operation == "configure": result = configure(args)
        elif args.operation == "setup-motion-mdns": result = setup_motion_mdns(args)
        elif args.operation == "capture": result = capture(args)
        else: result = fetch(args)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 1 if args.operation == "capture" and result.get("collector_exit_code") != 0 else 0
    except Exception as error:
        # Configuration/validation messages are authored locally; other exceptions expose type only.
        message = str(error) if type(error) in (ValueError, RuntimeError) else "Operation failed: " + type(error).__name__
        print(json.dumps({"error": message, "motion_commands_sent": False}, ensure_ascii=False))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
