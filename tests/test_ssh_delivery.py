"""Offline SSH/SFTP fakes. These tests never connect to any host."""
import base64
import copy
import hashlib
import importlib.util
import io
import json
import os
import shlex
import stat
import sys
import types
import unittest
import uuid
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))
from build_readonly_bundle import build
from lumina.platform.credentials import Login, decrypt_secure_string
from lumina.platform.ssh_delivery import (SOURCE_FILES, command_for, connect_pinned, download_capture,
    channel_handshake, execute_capture, target_info, upload_sources, validate_bundle, validate_run_id)


def workdir():
    directory = ROOT / "runs/20261105_p1_ssh_001/tests" / uuid.uuid4().hex
    directory.mkdir(parents=True)
    return directory


class MemoryFile(io.BytesIO):
    def __init__(self, initial=b"", save=None):
        super().__init__(initial); self.save = save

    def close(self):
        if not self.closed and self.save:
            self.save(self.getvalue())
        super().close()


class FakeSFTP:
    def __init__(self):
        self.directories = {"/home/run"}
        self.files = {}
        self.links = set()
        self.open_modes = []

    def normalize(self, path):
        return "/home/run"

    def lstat(self, path):
        if path in self.links: return types.SimpleNamespace(st_mode=stat.S_IFLNK)
        if path in self.directories: return types.SimpleNamespace(st_mode=stat.S_IFDIR)
        if path in self.files: return types.SimpleNamespace(st_mode=stat.S_IFREG)
        raise FileNotFoundError(2, "not found")

    def mkdir(self, path, mode):
        if path in self.directories or path in self.files: raise FileExistsError(path)
        self.directories.add(path)

    def open(self, path, mode):
        self.open_modes.append(mode)
        if "x" in mode:
            if "w" not in mode: raise AssertionError("Paramiko requires explicit write mode")
            if path in self.files: raise FileExistsError(path)
            self.files[path] = b""
            return MemoryFile(save=lambda data: self.files.__setitem__(path, data))
        return MemoryFile(self.files[path])

    def listdir_attr(self, path):
        prefix = path + "/"
        return [types.SimpleNamespace(filename=name[len(prefix):], st_mode=stat.S_IFREG, st_size=len(body))
                for name, body in self.files.items() if name.startswith(prefix)]

    def get_channel(self): return types.SimpleNamespace(settimeout=lambda value: None)
    def close(self): pass


def fake_members():
    return {name: ("synthetic source: " + name).encode() for name in SOURCE_FILES}


class SSHDeliveryTests(unittest.TestCase):
    def test_bundle_hash_checked_before_member_processing(self):
        directory = workdir(); package = directory / "reader.zip"
        metadata = build(package)
        self.assertEqual(set(validate_bundle(package, metadata["sha256"])), SOURCE_FILES)
        with self.assertRaises(ValueError): validate_bundle(package, "0" * 64)

    def test_upload_exclusive_and_every_file_read_back(self):
        sftp = FakeSFTP(); noted = []
        destination = upload_sources(sftp, "synthetic001", "brain", "a" * 64, fake_members(), on_directory=noted.append)
        self.assertEqual(noted, [destination])
        for name, value in fake_members().items(): self.assertEqual(sftp.files[destination + "/" + name], value)
        self.assertIn("wxb", sftp.open_modes)
        with self.assertRaises(FileExistsError):
            upload_sources(sftp, "synthetic001", "brain", "a" * 64, fake_members())

    def test_remote_application_symlink_not_followed(self):
        sftp = FakeSFTP(); sftp.links.add("/home/run/.lumina-readonly")
        with self.assertRaises(ValueError): upload_sources(sftp, "synthetic", "brain", "a" * 64, fake_members())

    def test_result_retrieval_is_repeatable_but_cannot_overwrite_different_data(self):
        sftp = FakeSFTP(); destination = workdir()
        sftp.files["/run/capture/metadata.json"] = b'{"synthetic":true}'
        first = download_capture(sftp, "/run", destination)
        self.assertEqual(first, download_capture(sftp, "/run", destination))
        (destination / "metadata.json").write_bytes(b"different")
        with self.assertRaises(ValueError): download_capture(sftp, "/run", destination)

    def test_unexpected_result_path_is_not_downloaded(self):
        sftp = FakeSFTP(); destination = workdir()
        sftp.files["/run/capture/../../.private/secret.json"] = b"synthetic"
        with self.assertRaises(ValueError): download_capture(sftp, "/run", destination)
        self.assertEqual(list(destination.iterdir()), [])

    def test_command_is_fixed_reader_and_quotes_directory(self):
        directory = "/home/run/path with $(unwanted_command)"
        command = command_for(directory, "brain", "inventory")
        args = shlex.split(command)
        self.assertEqual(args[:4], ["bash", "--noprofile", "--norc", "-c"])
        self.assertIn("cd " + shlex.quote(directory), args[4])
        self.assertIn("exec python3 tools/collect_platform_readonly.py inventory", args[4])
        for invalid in ("../outside", "bad;command", "a\ncommand"):
            with self.assertRaises(ValueError): validate_run_id(invalid)
        with self.assertRaises(ValueError): command_for("/home/run/app", "brain", "move")
        with self.assertRaises(ValueError): command_for("/home/run/app", "brain", "localization")

    def test_missing_target_is_reported_without_decrypting(self):
        directory = workdir(); store = directory / "synthetic-store.json"
        store.write_text(json.dumps({"schema_version": 1, "protection": "Windows DPAPI CurrentUser", "boards": {
            "brain": {"username": "run", "host": None, "password_dpapi": "not decrypted"}}}), encoding="utf-8")
        with patch("lumina.platform.credentials.decrypt_secure_string", side_effect=AssertionError("must not decrypt")):
            result = target_info(store, "brain")
        self.assertIn("host_not_configured_or_invalid", result["blockers"])
        self.assertNotIn("password_dpapi", json.dumps(result))

    def test_login_representation_hides_password(self):
        secret = "synthetic-password-for-test"
        self.assertNotIn(secret, repr(Login("run", secret)))

    def test_pinned_host_key_checked_and_agent_keys_disabled(self):
        try:
            import paramiko
        except ImportError:
            self.skipTest("Optional Windows SSH library is not installed")
        key = types.SimpleNamespace(asbytes=lambda: b"synthetic-host-key")
        pin = "SHA256:" + base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")

        class Client:
            def __init__(self): self.closed = False; self.arguments = None
            def set_missing_host_key_policy(self, policy): self.policy = policy
            def connect(self, **kwargs):
                self.arguments = kwargs; self.policy.missing_host_key(self, kwargs["hostname"], key)
            def close(self): self.closed = True

        target = {"host": "synthetic.invalid", "port": 22, "host_key_sha256": pin, "blockers": []}
        client = Client()
        connect_pinned(target, Login("run", "synthetic"), lambda: client, compress=True)
        self.assertFalse(client.arguments["allow_agent"])
        self.assertFalse(client.arguments["look_for_keys"])
        self.assertTrue(client.arguments["compress"])
        wrong = Client(); target["host_key_sha256"] = "SHA256:" + "A" * 43
        with self.assertRaises(paramiko.SSHException): connect_pinned(target, Login("run", "synthetic"), lambda: wrong)
        self.assertTrue(wrong.closed)

    def test_remote_timeout_closes_channel_and_does_not_restart(self):
        channel = types.SimpleNamespace(recv_ready=lambda: False, recv_stderr_ready=lambda: False,
            exit_status_ready=lambda: False, close=lambda: closed.append(True))
        closed = []
        calls = []
        class Client:
            def exec_command(self, command, **kwargs):
                calls.append(command)
                return types.SimpleNamespace(close=lambda: None), types.SimpleNamespace(channel=channel), None
        with self.assertRaises(TimeoutError): execute_capture(Client(), "synthetic readonly command", timeout=0)
        self.assertEqual(len(calls), 1)
        self.assertEqual(closed, [True])

    def test_unanswered_paramiko_handshake_closes_only_its_channel(self):
        import paramiko

        transport = types.SimpleNamespace(get_log_channel=lambda: 'test.channel', get_exception=lambda: None,
            _sanitize_packet_size=lambda size: size, _send_user_message=lambda _message: None)
        stalled, other = paramiko.Channel(1), paramiko.Channel(2)
        for channel in (stalled, other):
            channel._set_transport(transport)
            channel._set_remote_channel(channel.chanid, 65536, 32768)
        with self.assertRaisesRegex(TimeoutError, '文件握手'):
            channel_handshake(stalled, lambda: stalled.invoke_subsystem('sftp'), .02, '文件握手')
        self.assertTrue(stalled.closed)
        self.assertFalse(other.closed)

    def test_remote_no_deadline_waits_for_completion_after_long_idle(self):
        ready = iter([False, False, True])
        channel = types.SimpleNamespace(recv_ready=lambda: False, recv_stderr_ready=lambda: False,
            exit_status_ready=lambda: next(ready), recv_exit_status=lambda: 0,
            close=lambda: self.fail('Unlimited wait must not close the command early'))
        client = types.SimpleNamespace(exec_command=lambda *args, **kwargs:
            (types.SimpleNamespace(close=lambda: None), types.SimpleNamespace(channel=channel), None))
        with patch('lumina.platform.ssh_delivery.time.sleep'), \
             patch('lumina.platform.ssh_delivery.time.monotonic', side_effect=[0, 10000, 20000]):
            self.assertEqual(execute_capture(client, 'synthetic', timeout=None)['exit_code'], 0)

    def test_timeout_receipt_allows_fetch_without_another_execution(self):
        spec = importlib.util.spec_from_file_location("lumina_ssh_recovery_test", ROOT / "tools/ssh_readonly.py")
        cli = importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
        directory = workdir(); sftp = FakeSFTP()
        client = types.SimpleNamespace(open_sftp=lambda: sftp, close=lambda: None)
        target = {"host": "synthetic.invalid", "port": 22, "host_key_sha256": "SHA256:" + "A"*43, "blockers": []}
        args = types.SimpleNamespace(board="brain", run_id="synthetic002", mode="inventory", duration=8., credentials=directory / "unused")
        with patch.object(cli, "ROOT", directory), patch.object(cli, "inputs", return_value=({"sha256": "a"*64}, fake_members(), None, target)), \
             patch.object(cli, "read_login", side_effect=lambda *a: Login("run", "synthetic")), \
             patch.object(cli, "connect_pinned", return_value=client), \
             patch.object(cli, "execute_capture", side_effect=TimeoutError("synthetic timeout")):
            with self.assertRaises(RuntimeError): cli.capture(args)
        receipt_path = directory / "runs/synthetic002/boards/brain/transfer.json"
        receipt = json.loads(receipt_path.read_text())
        self.assertEqual(receipt["phase"], "incomplete_requires_recovery")
        self.assertIsNotNone(receipt["remote_directory"])
        sftp.files[receipt["remote_directory"] + "/capture/metadata.json"] = b'{"synthetic":true}'
        with patch.object(cli, "ROOT", directory), patch.object(cli, "target_info", return_value=target), \
             patch.object(cli, "read_login", side_effect=lambda *a: Login("run", "synthetic")), \
             patch.object(cli, "connect_pinned", return_value=client), \
             patch.object(cli, "execute_capture", side_effect=AssertionError("must not rerun collector")):
            result = cli.fetch(args)
        self.assertEqual(result["phase"], "downloaded_after_recovery")

    def test_changed_host_cannot_recover_an_old_run(self):
        spec = importlib.util.spec_from_file_location("lumina_ssh_wrong_host_test", ROOT / "tools/ssh_readonly.py")
        cli = importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
        directory = workdir(); saved = directory / "runs/synthetic003/boards/brain"; saved.mkdir(parents=True)
        (saved / "transfer.json").write_text(json.dumps({"host": "original.invalid", "port": 22, "host_key_sha256": "pin"}))
        args = types.SimpleNamespace(board="brain", run_id="synthetic003", credentials=directory / "unused")
        target = {"host": "changed.invalid", "port": 22, "host_key_sha256": "pin", "blockers": []}
        with patch.object(cli, "ROOT", directory), patch.object(cli, "target_info", return_value=target), \
             patch.object(cli, "read_login", side_effect=AssertionError("do not decrypt")):
            with self.assertRaises(ValueError): cli.fetch(args)

    def test_decryption_rejects_non_dpapi_format(self):
        with self.assertRaises((ValueError, RuntimeError)):
            decrypt_secure_string("not-a-protected-hex-string")

    def test_collector_failure_still_downloads_record_and_keeps_exit_code(self):
        spec = importlib.util.spec_from_file_location("lumina_ssh_cli_test", ROOT / "tools/ssh_readonly.py")
        cli = importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
        directory = workdir(); sftp = FakeSFTP()
        client = types.SimpleNamespace(open_sftp=lambda: sftp, close=lambda: None)
        target = {"host": "synthetic.invalid", "port": 22, "host_key_sha256": "SHA256:" + "A" * 43, "blockers": []}
        args = types.SimpleNamespace(board="brain", run_id="synthetic001", mode="inventory", duration=8., credentials=directory / "unused")
        def execution(client, command):
            remote = next(path.rsplit("/", 1)[0] for path in sftp.files if path.endswith("/deployment.json"))
            sftp.files[remote + "/capture/metadata.json"] = b'{"synthetic":true,"errors":["missing ROS"]}'
            return {"exit_code": 2, "stdout": "", "stderr": "synthetic collector error"}
        with patch.object(cli, "ROOT", directory), patch.object(cli, "inputs", return_value=({"sha256": "a"*64}, fake_members(), None, target)), \
             patch.object(cli, "read_login", return_value=Login("run", "synthetic")), \
             patch.object(cli, "connect_pinned", return_value=client), patch.object(cli, "execute_capture", side_effect=execution):
            result = cli.capture(args)
        self.assertEqual(result["collector_exit_code"], 2)
        receipt = json.loads((directory / "runs/synthetic001/boards/brain/transfer.json").read_text())
        self.assertFalse(receipt["collector_exit_success"])
        self.assertEqual(receipt["phase"], "downloaded")
        self.assertNotIn("password", json.dumps(receipt))


if __name__ == "__main__":
    unittest.main()
