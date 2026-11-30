"""Regression coverage for the workbench's only production control entry."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import patch
from uuid import uuid4

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import t1_control as control
from teach_t1_board import BoardWorkbench
from lumina.t1_dialogue_model import write_packet


def test_workbench_send_creates_a_live_request_without_board_selection(tmp_path):
    (tmp_path / "runs").mkdir()
    result = {}
    def launch(job, action, *, notify_codex):
        assert job == "control" and notify_codex
        result.update(action())
    ui = SimpleNamespace(control_text=SimpleNamespace(get=lambda: " 说你好 "), launch=launch)
    with patch.object(control, "ROOT", tmp_path):
        BoardWorkbench.send_control(ui)
        request = control.request_record(control.folder_for(result["run_id"]))
    assert request["cue"] == "说你好"
    assert request["mode"] == "live" and request["execute"] is True
    assert request["board"] == "auto"


def test_auto_dispatch_selects_board_before_opening_and_preserves_revision(tmp_path):
    (tmp_path / "runs").mkdir()
    created, commands = [], []

    class Remote:
        def __init__(self, context):
            created.append(context)
        def request(self, command):
            commands.append(command)
            return {"status": "tool_received", "revision": 2}
        def close(self):
            pass

    with patch.object(control, "ROOT", tmp_path), patch.object(control, "SSHSession", Remote):
        handle = control.prepare_live("动作")
        run = handle["run_id"]
        folder = control.folder_for(run)
        changes = control.control_request(run, {"action": "modify", "id": uuid4().hex, "cue": "改后的动作"})
        assert changes["revision"] == 2
        relay = control.ControlRelay(folder)
        try:
            dispatch = {"action": "dispatch", "id": uuid4().hex, "revision": 2, "tool": "upper_joint",
                        "parameters": {"joint": "FR_KNEE_Joint", "delta_rad": .1, "max_velocity_rad_s": .1}}
            assert relay.run(dispatch)["status"] == "tool_received"
            assert created[0]["board"] == "motion_control"
            assert created[0]["revision"] == 2 and created[0]["cue"] == "改后的动作"
            assert commands[0] == dispatch
            relay.run({"action": "open"})
            assert len(created) == 1
        finally:
            relay.close()


def test_observation_route_uses_brain_and_old_terminal_cannot_reopen(tmp_path):
    (tmp_path / "runs").mkdir()
    opened = []
    class Remote:
        def __init__(self, context):
            opened.append(context)
        def request(self, command):
            return {"status": "awaiting_decision"}
        def close(self):
            pass

    with patch.object(control, "ROOT", tmp_path), patch.object(control, "SSHSession", Remote):
        request = control.prepare_live("观察")
        folder = control.folder_for(request["run_id"])
        relay = control.ControlRelay(folder)
        try:
            relay.run({"action": "open", "preferred_tool": "observe"})
            assert opened[0]["board"] == "brain"
        finally:
            relay.close()
        status = {"status": "cancelled", "mode": "simulation"}
        write_packet(folder / "terminal.json", status)
        assert control.control_request(request["run_id"], {"action": "open"}) == status
        assert len(opened) == 1


@pytest.mark.parametrize("dynamic_keepout", [False, True])
@pytest.mark.parametrize("wanted, refresh", [
    ("lumina-site-map.timer other.service", True), ("lumina-site-map.service", True),
    ("lumina-camera-ready.service other-lumina-site-map.timer", False), ("", False),
])
def test_release_uses_both_boards_with_a_non_motion_smoke_check(dynamic_keepout, wanted, refresh):
    import t1_agent_remote as remote
    checks = []

    class Connection:
        def __enter__(self):
            self.brain = self.board("brain")
            return self
        def __exit__(self, *args):
            pass
        def board(self, role):
            def run(arguments):
                checks.append((role, arguments))
                if arguments == ["site-map", "enable-boot"]:
                    return {"status": "enabled"}
                return {"status": "ready", "motion_commands_sent": False}
            return SimpleNamespace(release="/home/run/.lumina-agent/releases/candidate", run=run, client=role)
        def motion_board(self):
            return self.board("motion_control")

    with (patch.object(remote, "TeachingConnection", Connection),
          patch.object(remote, "configure_upper_peer", return_value={"status": "ready", "motion_commands_sent": False}),
          patch.object(remote, "execute_capture", return_value={"exit_code": 0, "stdout": wanted}) as query,
          patch.object(remote, "configure_factory_keepout", return_value=[])):
        receipt = remote.deploy_direct_control(dynamic_keepout=dynamic_keepout)
    query.assert_called_once_with("brain", "systemctl --user show default.target -p Wants --value", timeout=5)
    assert receipt["status"] == "deployed"
    assert list(receipt["boards"]) == ["brain", "motion_control"]
    assert receipt["upper_peer"]["motion_commands_sent"] is False
    expected = [("brain", ["control-check"]), ("motion_control", ["control-check"])]
    if refresh:
        expected.append(("brain", ["site-map", "enable-boot"]))
        assert receipt["boards"]["brain"]["site_map_boot"] == {"status": "enabled"}
    assert checks == expected
    if dynamic_keepout:
        assert receipt["factory_keepout_runtime_verified"] is False


@pytest.mark.parametrize("query_ok", [False, True])
def test_deploy_reports_boot_query_or_refresh_failure(query_ok):
    import t1_agent_remote as remote
    from unittest.mock import MagicMock, call

    connection = MagicMock()
    brain, motion = connection.brain, connection.motion_board.return_value
    brain.release = motion.release = "/releases/candidate"
    ready = {"status": "ready", "motion_commands_sent": False}
    brain.run.side_effect = [ready, {"status": "blocked"}]
    motion.run.return_value = ready
    query = {"exit_code": 0 if query_ok else 1, "stdout": "lumina-site-map.timer", "stderr": "bus unavailable"}
    with (patch.object(remote, "TeachingConnection") as connect,
          patch.object(remote, "configure_upper_peer", return_value=ready),
          patch.object(remote, "execute_capture", return_value=query)):
        connect.return_value.__enter__.return_value = connection
        with pytest.raises(RuntimeError, match="未确认刷新" if query_ok else "bus unavailable"):
            remote.deploy_direct_control()
    expected = [call(["control-check"])]
    if query_ok:
        expected.append(call(["site-map", "enable-boot"]))
    assert brain.run.call_args_list == expected
    motion.run.assert_called_once_with(["control-check"])


@pytest.mark.parametrize("running_release, expect_restart", [
    ("/home/run/.lumina-agent/releases/old-release", True),
    ("/home/run/.lumina-agent/releases/new-release", False),
])
def test_configure_upper_peer_restarts_stale_running_release_when_files_unchanged(running_release, expect_restart):
    import io
    import t1_agent_remote as remote

    class FakeSftp:
        def __init__(self, files):
            self.files = files
        def normalize(self, path):
            return "/home/run"
        def open(self, path, mode="rb"):
            if "r" in mode:
                if path not in self.files:
                    raise FileNotFoundError(path)
                return io.BytesIO(self.files[path])
            raise AssertionError(f"unexpected write to {path}")

    release = "/home/run/.lumina-agent/releases/new-release"
    base = "/home/run/.lumina-agent"
    pubkey = b"ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAITest lumina-brain-upper-peer\n"
    gateway = f"{base}/upper-peer-gate.sh"
    launcher = f"{base}/upper-peer-server.sh"
    unit_path = "/home/run/.config/systemd/user/lumina-upper-peer.service"
    motion_cmd = f"python3 {release}/tools/t1_agent.py upper-peer-server"
    brain_files = {
        f"{base}/upper-peer-key.pub": pubkey,
        f"{base}/upper-peer-known-hosts": b"10.1.1.100 ssh-ed25519 HOSTKEY\n",
        f"{base}/upper-peer-client.json": b'{"target": "run@10.1.1.100"}',
    }
    motion_files = {
        gateway: f"#!/bin/bash\nexec python3 {release}/tools/t1_upper_peer_gate.py {base}/upper-peer.sock\n".encode(),
        launcher: f"#!/bin/bash\nexec {motion_cmd}\n".encode(),
        unit_path: (
            "[Unit]\nDescription=Lumina upper control peer\n"
            "[Service]\nType=notify\nUMask=0077\nRestart=on-failure\n"
            f'ExecStart=/bin/bash "{launcher}"\n'
            "[Install]\nWantedBy=default.target\n"
        ).encode(),
        "/home/run/.ssh/authorized_keys": f'restrict,from="10.1.1.101",command="/bin/bash {gateway}" '.encode() + pubkey.strip() + b"\n",
    }
    host_key = SimpleNamespace(get_name=lambda: "ssh-ed25519", get_base64=lambda: "HOSTKEY")
    transport = SimpleNamespace(get_remote_server_key=lambda: host_key, get_username=lambda: "run")
    brain = SimpleNamespace(
        base=base, release=release, client="brain", sftp=FakeSftp(brain_files),
        run=lambda args, timeout=20: {"status": "ready", "motion_commands_sent": False},
    )
    motion = SimpleNamespace(
        base=base, release=release, client=SimpleNamespace(get_transport=lambda: transport),
        sftp=FakeSftp(motion_files), command=lambda args: motion_cmd,
    )
    commands = []

    def fake_exec(client, cmd, timeout=25):
        commands.append(cmd)
        if "MainPID" in cmd:
            return {"exit_code": 0, "stdout": f"python3 {running_release}/tools/t1_agent.py upper-peer-server", "stderr": ""}
        return {"exit_code": 0, "stdout": "", "stderr": ""}

    with patch.object(remote, "execute_capture", side_effect=fake_exec):
        receipt = remote.configure_upper_peer(brain, motion)
    assert receipt == {"status": "ready", "motion_commands_sent": False}
    restarted = any("systemctl --user restart lumina-upper-peer.service" in c for c in commands)
    assert restarted is expect_restart


def test_startup_reader_allows_a_longer_first_packet_then_restores_running_timeout():
    timeouts = []
    reader = SimpleNamespace(
        channel=SimpleNamespace(settimeout=timeouts.append),
        readline=lambda: b'{"control":{"status":"awaiting_decision"}}\n',
    )

    assert control.SSHSession.receive(reader, timeout=25)["status"] == "awaiting_decision"
    assert 20 < timeouts[0] <= 25
    assert timeouts[-1] == 8


def test_stop_during_connection_preempts_first_dispatch(tmp_path):
    (tmp_path / "runs").mkdir()
    connecting, connected = threading.Event(), threading.Event()
    commands, results = [], []

    class Remote:
        def __init__(self, context):
            connecting.set()
            assert connected.wait(3)
        def request(self, command):
            commands.append(command)
            return {"status": "stopping"}
        def close(self):
            pass

    with patch.object(control, "ROOT", tmp_path), patch.object(control, "SSHSession", Remote):
        run = control.prepare_live("动作")["run_id"]
        relay = control.ControlRelay(control.folder_for(run))
        dispatch = {"action": "dispatch", "id": uuid4().hex, "revision": 1, "tool": "speak",
                    "parameters": {"text": "hello"}}
        thread = threading.Thread(target=lambda: results.append(relay.run(dispatch)))
        try:
            thread.start()
            assert connecting.wait(1)
            stop = {"action": "stop", "id": uuid4().hex}
            assert control.control_request(run, stop)["status"] == "stopping"
            connected.set()
            thread.join(3)
            assert results[-1]["status"] == "stopping"
            assert commands[0] == stop and all(item != dispatch for item in commands)
        finally:
            connected.set()
            thread.join(3)
            relay.close()


def test_accept_acknowledges_ticket_and_returns_status_in_one_command(tmp_path, monkeypatch, capsys):
    import json
    from t1_codex_trigger import trigger

    (tmp_path / "runs").mkdir()
    monkeypatch.setattr(control, "ROOT", tmp_path)
    monkeypatch.setenv("CODEX_THREAD_ID", "target-chat")
    run = control.prepare_live("做任务")["run_id"]
    folder = control.folder_for(run)
    receipt = trigger(folder, run, "control", {"thread_id": "target-chat"},
                      sender=lambda *_: {"status": "submitted"})
    assert control.main(["accept", run, "--ticket", receipt["ticket_id"]]) == 0
    packet = json.loads(capsys.readouterr().out)
    assert packet["status"] == "awaiting_decision" and packet["cue"] == "做任务"
    assert packet["revision"] == 1
    assert packet["tools"] == json.loads(json.dumps(control.DIRECT_TOOLS, ensure_ascii=False))
    assert "hold_s" in packet["tools"]["upper_pose"]["parameters"]
    assert control.read(folder / "codex-trigger.json")["received_thread_id"] == "target-chat"
    assert not (folder / "control-claimed.json").exists()
    control.write_packet(folder / "terminal.json", {"status": "cancelled", "run_id": run, "revision": 1})
    assert control.main(["accept", run, "--ticket", receipt["ticket_id"]]) == 0
    assert json.loads(capsys.readouterr().out) == {"status": "cancelled", "run_id": run, "revision": 1}


@pytest.mark.parametrize("places,expected", [
    (["实验室门口"], "matched"),
    (["实验室门口", "茶水间门口"], "ambiguous"),
])
def test_destination_ticket_routes_to_saved_map_before_opening_direct_tools(tmp_path, monkeypatch, capsys,
                                                                           places, expected):
    import json
    from t1_codex_trigger import trigger

    (tmp_path / "runs").mkdir()
    monkeypatch.setattr(control, "ROOT", tmp_path)
    monkeypatch.setenv("CODEX_THREAD_ID", "target-chat")
    landmarks = [{"id": str(index), "name": name, "pose": {"x_m": index, "y_m": 1., "yaw_rad": 0.}}
                 for index, name in enumerate(places)]
    monkeypatch.setattr("t1_chat_task.task_targets",
                        lambda: {"map_id": "3", "version": "map-version", "landmarks": landmarks})
    monkeypatch.setattr(control, "relay_request", lambda *_: pytest.fail("opened the wrong execution entry"))
    run = control.prepare_live("到门口去")["run_id"]
    folder = control.folder_for(run)
    ticket = trigger(folder, run, "control", {"thread_id": "target-chat"},
                     sender=lambda *_: {"status": "submitted"})
    assert control.main(["accept", run, "--ticket", ticket["ticket_id"]]) == 0
    result = json.loads(capsys.readouterr().out)
    route = result["map_navigation"]
    assert route["status"] == expected and route["version"] == "map-version"
    if expected == "matched":
        assert route["landmark"] == landmarks[0]
    else:
        assert route["candidates"] == places
    for tool in ("observe", "move_base"):
        rejected = control.control_request(run, {"action": "dispatch", "revision": 1, "tool": tool})
        assert rejected["status"] == "rejected" and rejected["map_navigation"] == route
    assert not (folder / "control-claimed.json").exists()


def test_inline_dispatch_waits_for_the_receipt_without_another_dispatch(tmp_path, capsys):
    import json

    accepted = {"status": "tool_received"}
    end = {"status": "awaiting_decision", "last_action": {"status": "verified"}}
    command_id = uuid4().hex
    run = "20261119_124158_teaching_7326233e"
    with patch.object(control, "ROOT", tmp_path), patch.object(control, "control_request", return_value=accepted) as send, \
            patch.object(control, "run_status", return_value=end):
        assert control.main(["dispatch", run, "--revision", "1", "--id", command_id, "--tool", "speak",
                             "--parameters-json", '{"text":"你好"}', "--reason", "播报", "--wait", "1"]) == 0
    send.assert_called_once_with(run, {"action": "dispatch", "id": command_id, "revision": 1, "tool": "speak",
                                       "parameters": {"text": "你好"}, "reason": "播报"})
    assert json.loads(capsys.readouterr().out) == end


def test_chat_pose_leaves_in_flight_map_sample_on_same_link():
    from t1_chat_task import LiveRobot
    from t1_map_workbench import MapSamplePending

    robot = LiveRobot.__new__(LiveRobot)
    tracking = {"status": "tracking"}
    with patch.object(robot, "link", create=True) as link:
        link.call.side_effect = [MapSamplePending("partial"), tracking]
        assert robot.pose({"map_id": "3"}, 0) == tracking
        assert link.call.call_count == 2
        link.close.assert_not_called()


def test_chat_pose_rejects_a_delayed_complete_frame_like_the_map_workbench():
    from t1_chat_task import LiveRobot

    robot = LiveRobot.__new__(LiveRobot)
    with patch.object(robot, "link", create=True) as link:
        link.call.return_value = {"status": "tracking", "stream_timing": {"request_ms": 4100}}
        result = robot.pose({"map_id": "3"}, 0)
    assert result == {"status": "waiting", "detail": "定位帧传输延迟 · 等待当前位姿"}
@pytest.mark.parametrize("plugin_loads", [False, True])
def test_dynamic_costmap_deploy_prechecks_plugin_before_configuring_factory(tmp_path, monkeypatch, plugin_loads):
    import t1_agent_remote as remote

    class LocalSftp:
        def path(self, name):
            return tmp_path / name.lstrip("/")

        def lstat(self, name):
            return self.path(name).lstat()

        def mkdir(self, name, mode):
            self.path(name).mkdir(mode=mode)

        def open(self, name, mode):
            return self.path(name).open(mode)

        def putfo(self, stream, name, **kwargs):
            self.path(name).write_bytes(stream.read())

        def chmod(self, name, mode):
            self.path(name).chmod(mode)

        def posix_rename(self, source, target):
            self.path(source).replace(self.path(target))

        rename = posix_rename

        def remove(self, name):
            self.path(name).unlink()

    sftp = LocalSftp()
    algorithm = "/robot/software/algorithm"
    package = f"{algorithm}/nav2_costmap_2d"
    index = sftp.path(package + "/share/ament_index/resource_index/nav2_costmap_2d__pluginlib__plugin/nav2_costmap_2d")
    index.parent.mkdir(parents=True)
    index.write_bytes(b"share/nav2_costmap_2d/costmap_plugins.xml\n")
    (tmp_path / package.lstrip("/") / "lib").mkdir()
    (tmp_path / package.lstrip("/") / "share/nav2_costmap_2d").mkdir()
    config = tmp_path / algorithm.lstrip("/") / "nav2_bringup/share/nav2_bringup/config"
    config.mkdir(parents=True)
    profiles = [config / f"nav2_t1_{scope}.yaml" for scope in ("dog", "wheel")]
    original = b"".join(f"{scope}_costmap:\n  {scope}_costmap:\n    ros__parameters:\n"
                        "      global_frame: map\n      plugins: [obstacle_layer, inflation_layer]\n".encode()
                        for scope in ("global", "local"))
    for path in profiles:
        path.write_bytes(original)
    sftp.path("/agent").mkdir()
    compiled = sftp.path("/agent/factory-nav2-build-release/liblumina_t1_costmap.so")
    monkeypatch.setattr(remote, "factory_nav2_sdk_packages", lambda: [("sdk.deb", b"development headers")])

    def execute(client, command, **kwargs):
        assert all(path.read_bytes() == original for path in profiles)
        if "--build" in command:
            assert "dpkg-deb" in command
            compiled.parent.mkdir()
            compiled.write_bytes(b"\x7fELF test artifact")
            return {"exit_code": 0, "stdout": f"=> {package}/lib/libnav2_costmap_2d_core.so", "stderr": ""}
        assert "check_lumina_plugin" in command and b"lumina_t1_costmap_" in index.read_bytes()
        return {"exit_code": 0 if plugin_loads else 1, "stdout": "", "stderr": ""}

    monkeypatch.setattr(remote, "execute_capture", execute)
    board = SimpleNamespace(base="/agent", release="/agent/releases/release", client=None, sftp=sftp)
    if plugin_loads:
        assert all(item["changed"] for item in remote.configure_factory_keepout(board))
        assert all(b"lumina::DynamicKeepout" in path.read_bytes() for path in profiles)
    else:
        with pytest.raises(RuntimeError, match="加载预检"):
            remote.configure_factory_keepout(board)
        assert all(path.read_bytes() == original for path in profiles)
        assert index.read_bytes() == b"share/nav2_costmap_2d/costmap_plugins.xml\n"




def test_terminal_control_without_a_guard_does_not_wait_for_remote_process_exit():
    from contextlib import ExitStack
    from t1_control import SSHSession

    session = SSHSession.__new__(SSHSession)
    closed = []
    session.resources = ExitStack()
    session.resources.callback(closed.append, "resources")
    session.writer = SimpleNamespace(channel=SimpleNamespace(shutdown_write=lambda: closed.append("eof")))
    session.reader = SimpleNamespace(channel=SimpleNamespace(exit_status_ready=lambda: pytest.fail("terminal receipt already received")))
    session.guard_write = None
    session.acknowledged_terminal = True
    session.close()
    assert closed == ["eof", "resources"]
