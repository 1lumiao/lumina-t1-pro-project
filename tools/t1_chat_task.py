"""Persistent map tasks for chat_t1; one task may own several native runs."""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import time

from paramiko import SSHException

from chat_t1 import collect_observation, use_existing_release
from ssh_readonly import save
from t1_agent_remote import ROOT, TeachingConnection, new_session_id
from lumina.t1_decision_loop import metric_values
from lumina.t1_map_extension import PoseGate, PoseSample, same_pose_solution
from lumina.t1_map_workspace import Geometry, MapWorkspace, site_map_identity, site_navigation_payload
from lumina.t1_teaching_capture import SESSION_ID


POSE_FIELDS = ("x_m", "y_m", "yaw_rad")
LIVE_ERRORS = (OSError, EOFError, SSHException, RuntimeError, ValueError, KeyError, TypeError)
PHASES = {
    "checking_localization": "正在核对地图和定位",
    "planning": "原厂正在规划",
    "planning_with_footprint": "正在按机身足迹重算同一目标",
    "waiting_for_clear_path": "当前路线不可通行，等待代价图更新",
    "checking_body_state": "正在核对机身状态",
    "waiting_for_dispatch_pose": "等待新鲜同图位姿",
    "submitting": "等待原厂受理",
    "waiting_for_follow_cancel": "正在等待本次路径受理或取消终态",
    "executing": "原厂正在导航",
    "settling": "正在核对停稳与到位",
}
LABELS = {
    "ready": "已建立任务", "dispatching": "正在提交导航", "running": "原厂任务执行中",
    "dispatch_unknown": "提交回执未确认", "stopping": "已请求停止，等待回执",
    "stop_unconfirmed": "停止尚未确认", "paused": "已暂停", "stopped": "已停止",
    "taken_over": "已交回控制", "arrived": "已到位并停稳", "blocked": "当前目标未完成",
    "waiting_replacement": "旧目标已结束，等待对话提交新目标",
    "localization_stopping": "定位异常，正在确认停稳",
    "waiting_localization": "定位异常，等待恢复",
}
WATCH_STATES = ("running", "stopping", "localization_stopping", "dispatching", "dispatch_unknown")
RECEIPT_STATES = (*WATCH_STATES, "stop_unconfirmed")
ACTIVE_STATES = (*RECEIPT_STATES, "paused", "waiting_localization")
LEGACY_LOCALIZATION = ("定位解与开始时不一致", "原厂正在重定位", "原厂定位与导航 TF 不一致",
                       "原厂地图到机身的 TF 已过期", "原厂地图到机身的 TF 时间超前")


class LiveRobot:
    replay = False

    def __init__(self):
        from t1_map_workbench import MapConnection

        self.link = MapConnection(self.connect_release)

    @staticmethod
    def connect_release():
        class ExistingRelease(TeachingConnection):
            def __enter__(self):
                super().__enter__()
                try:
                    use_existing_release(self.brain)
                except BaseException:
                    self.close()
                    raise
                return self

        return ExistingRelease(publish=False)

    def close(self):
        self.link.close()

    def pose(self, identity, attempt):
        from t1_map_workbench import POSE_DISPLAY_TIMEOUT_S, MapSamplePending

        # The stream owns the overall timeout. Keep its partial frame when it
        # reports an interim wait rather than reopening the SSH session.
        while True:
            try:
                report = self.link.call("pose", **identity)
            except MapSamplePending:
                continue
            if (report.get("stream_timing") or {}).get("request_ms", 0) > POSE_DISPLAY_TIMEOUT_S * 1000:
                return {"status": "waiting", "detail": "定位帧传输延迟 · 等待当前位姿"}
            return report

    def run_id(self, attempt):
        return new_session_id()

    def navigation(self, action, attempt, **payload):
        try:
            self.link.connect()
            return self.link.navigation_request("navigation-" + action, session=attempt["run_id"], **payload)
        except LIVE_ERRORS:
            connection = self.link.connection
            transport = connection and connection.brain.client.get_transport()
            if not transport or not transport.is_active():
                self.link.close()
            raise

    def observe(self, attempt, folder):
        brain = self.link.connect()
        run_id = new_session_id()
        result = brain.run(["chat-observe", "--run-id", run_id], timeout=45, checked=False)
        collect_observation(brain, run_id, result, folder / run_id)
        if result.get("status") == "observed" and not all(
                (folder / run_id / name).is_file() for name in ("current-rgb.png", "current-depth.png")):
            raise RuntimeError("板端观察缺少 RGB 或深度文件")
        return result


class ArchiveRobot:
    """Use original receipts, with explicit replay boundaries for operator input."""

    replay = True

    def __init__(self, paths):
        self.paths = [Path(path) for path in paths]
        self.receipts = [json.loads(path.read_bytes()) for path in self.paths]

    def close(self):
        pass

    def run_id(self, attempt):
        try:
            return self.receipts[attempt]["run_id"]
        except IndexError:
            raise ValueError("没有下一次导航的历史回执") from None

    def pose(self, identity, attempt):
        result = self.receipts[attempt]
        pose = result["start_pose"]
        return {"status": "tracking", "map_id": result["map_id"], "boot_id": result["boot_id"],
                "pose": pose, "now_ns": pose["stamp_ns"]}

    def navigation(self, action, attempt, **payload):
        index = attempt["number"]
        result = self.receipts[index]
        if action == "start":
            goal = payload["goal"]
            if any(goal[key] != result[key] for key in ("boot_id", "map_id", "version", "frame", "goal")):
                raise ValueError("当前目标或地图身份与原始导航回执不符")
            return {"status": "launched", "replay": True}
        if action == "stop":
            return {"status": "cancel_requested", "replay": True}
        if not attempt.get("polled") and result.get("start_attempted"):
            attempt["polled"] = True
            return {**{key: result[key] for key in ("run_id", "map_id", "version", "boot_id", "goal", "frame")},
                    "status": "running", "phase": result["phase"], "archive": str(self.paths[index]),
                    "replay_from_terminal": True}
        return {**result, "archive": str(self.paths[index])}

    def observe(self, attempt, folder):
        return {"status": "blocked", "error": "这些地图回执未归档与到位对应的 RGB-D 观察"}


class ChatTask:
    def __init__(self, state, row, robot, folder):
        self.state = state
        self.row = row
        self.robot = robot
        self.folder = folder
        self.task_id = folder.name.removeprefix("chat-task_")

    def persist(self):
        save(self.folder / "task.json", self.state)

    def event(self, kind, **detail):
        event = {"event": kind, "task_id": self.task_id, "mode": self.state["mode"],
                 "time_ns": time.time_ns(), **detail}
        with (self.folder / "events.jsonl").open("a", encoding="utf-8") as output:
            output.write(json.dumps(event, ensure_ascii=False) + "\n")

    def summary(self):
        state = self.state
        status = state["status"]
        label = LABELS[status]
        if status == "running":
            label = PHASES.get(state.get("phase"), label)
        if state.get("stop_confirmed") is True:
            label = {"waiting_localization": "定位异常 · 已停稳 · 等待恢复",
                     "localization_stopping": "定位异常 · 已停稳 · 正在回收执行回执",
                     "paused": "已暂停 · 已停稳", "stopped": "已停止 · 已停稳",
                     "taken_over": "已停稳 · 已交回控制"}.get(status, label)
        receipt = state.get("receipt", {})
        feedback = receipt.get("feedback", {})
        controller = feedback.get("controller_result", {})
        if controller.get("cancel_requested"):
            outcome = {
                "arrived": LABELS["arrived"] if receipt.get("status") == "arrived" else "原厂报告到达",
                "cancelled": "原厂动作已取消",
                "failed": feedback.get("factory_description") or "原厂路径跟踪未完成",
            }.get(feedback.get("factory_state"))
            if outcome and status == "stopped":
                label = outcome
            elif outcome and status in ("taken_over", "paused", "waiting_replacement"):
                label += " · " + outcome
            accepted = controller.get("cancel_accepted")
            label += " · 已请求取消，" + {True: "原厂接受取消", False: "原厂拒绝取消",
                                          None: "原厂取消答复未确认"}[accepted]
        result = {key: state[key] for key in ("task", "status", "goal", "mode", "version", "notes")}
        result.update(task_id=self.task_id, message=label, run_id=(state.get("attempt") or {}).get("run_id"))
        for key in ("error", "phase", "receipt", "observation", "stop_confirmed", "localization_fault"):
            if key in state:
                result[key] = state[key]
        return result

    def tracking(self, index, *, recovery=False):
        state = self.state
        identity = site_map_identity(self.row)
        gate = PoseGate()
        after_ns = (state.get("attempt") or {}).get("stopped_ns") or 0
        # A new SSH/TF stream can take longer to open than the localization
        # wait itself. Start that wait once the stream returns its first report.
        deadline = None
        detail = None
        while True:
            report = self.robot.pose(identity, index)
            if deadline is None:
                deadline = time.monotonic() + 5
            if report.get("detail"):
                detail = report["detail"]
            if report.get("boot_id") and state.get("boot_id") not in (None, report["boot_id"]):
                raise ValueError("元仔已重启，需要重新核对地图及任务")
            if report.get("status") == "tracking" and report.get("map_id") == identity["map_id"]:
                sample = PoseSample(**report["pose"])
                if sample.stamp_ns > after_ns:
                    if not recovery or gate.check(sample, now_ns=report["now_ns"], matching_map=True,
                                                  tracking=True) == "localized":
                        return report["boot_id"], sample
            elif report.get("status") != "unchanged":
                gate = PoseGate()
            if time.monotonic() >= deadline:
                raise RuntimeError(detail or "等待连续的新鲜同图位姿")
            time.sleep(.07)

    def dispatch(self, *, recovery=False):
        state = self.state
        previous = state.get("attempt")
        index = previous["number"] + 1 if previous else 0
        run_id = self.robot.run_id(index)
        boot, pose = self.tracking(index, recovery=recovery)
        if previous and not recovery and not self.robot.replay:
            reference = PoseSample(**previous["reference_pose"])
            if not same_pose_solution(reference, pose):
                state.update(status="waiting_localization",
                             localization_fault={"detail": "停稳后定位解已变化", "reference_pose": vars(reference),
                                                 "trigger": {"pose": vars(pose)}})
                state.pop("intent", None)
                return
        payload = site_navigation_payload(self.row, boot, pose, state["goal"])
        attempt = {"number": index, "run_id": run_id, "goal": state["goal"], "reference_pose": vars(pose)}
        for key in ("intent", "error", "receipt", "phase", "observation", "localization_fault", "stop_confirmed"):
            state.pop(key, None)
        state.update(boot_id=boot, attempt=attempt, status="dispatching", auto_observe_attempted=False)
        self.persist()
        self.event("navigation_requested", run_id=run_id, payload=payload)
        try:
            ack = self.robot.navigation("start", attempt, goal=payload)
        except LIVE_ERRORS:
            state["status"] = "dispatch_unknown"
            raise
        state["status"] = "running" if ack["status"] in ("launched", "attached") else "dispatch_unknown"
        self.event("submission_reply", run_id=run_id, reply=ack)

    def request_stop(self, intent):
        state = self.state
        if state["status"] in ("running", "dispatching", "dispatch_unknown", "stopping",
                              "stop_unconfirmed", "localization_stopping"):
            state.update(intent=intent, status="stopping", stop_confirmed=False)
            self.persist()
            self.event("stop_requested", run_id=state["attempt"]["run_id"], intent=intent)
            reply = self.robot.navigation("stop", state["attempt"])
            if reply.get("status") != "cancel_requested":
                raise RuntimeError(reply.get("error") or "停止请求未获确认")
            self.event("cancel_reply", reply=reply)
        elif intent in ("stop", "takeover", "pause"):
            state.pop("intent", None)
            state["status"] = {"stop": "stopped", "takeover": "taken_over", "pause": "paused"}[intent]
            self.event("operator_state", intent=intent, stop_confirmed=state.get("stop_confirmed"))

    def poll(self):
        if self.state["status"] not in RECEIPT_STATES:
            return
        receipt = self.robot.navigation("status", self.state["attempt"])
        self.apply_navigation_receipt(receipt)

    def apply_navigation_receipt(self, receipt, *, display_only=False):
        state = self.state
        attempt = state["attempt"]
        expected = {"run_id": attempt["run_id"], "map_id": self.row["metadata"]["map_id"],
                    "version": self.row["id"], "boot_id": state["boot_id"], "frame": "map", "goal": attempt["goal"]}
        if any(receipt[key] != value for key, value in expected.items() if key in receipt):
            state["status"] = "stop_unconfirmed"
            raise ValueError("导航回执与本次目标或地图身份不符")
        status = receipt["status"]
        fault = receipt.get("localization_fault")
        reason = receipt.get("error", "")
        if fault is None and any(text in reason for text in LEGACY_LOCALIZATION):
            fault = {"detail": reason, "reference_pose": receipt.get("start_pose"), "trigger": None}
        if fault:
            state["localization_fault"] = fault
        phase = receipt.get("phase")
        if status in ("running", "starting"):
            if fault:
                feedback = receipt.get("feedback", {})
                stopped = all(key in receipt for key in expected) and feedback.get("stop_confirmed") is True
                state.update(status="localization_stopping", stop_confirmed=stopped)
            elif state.get("intent"):
                state["status"] = "stopping"
            else:
                state["status"] = "running"
            if phase != state.get("phase"):
                state["phase"] = phase
                if not display_only:
                    self.event("progress", phase=phase, run_id=attempt["run_id"], archive=receipt.get("archive"),
                               replay_from_terminal=receipt.get("replay_from_terminal", False))
            return

        path = self.folder / (attempt["run_id"] + "-receipt.json")
        if not display_only:
            save(path, receipt)
        feedback = receipt.get("feedback", {})
        correlated = all(key in receipt for key in expected)
        stopped_ns = feedback.get("stopped_ns")
        has_stop_time = type(stopped_ns) is int and stopped_ns > attempt["reference_pose"]["stamp_ns"]
        confirmed = correlated and feedback.get("stop_confirmed") is not False and (
            has_stop_time or feedback.get("stop_confirmed") is True or receipt.get("stop_confirmed") is True)
        never_started = (receipt.get("start_attempted") is False and phase != "submitting"
                         and status != "not_found" and "进程已退出" not in reason)
        safe = confirmed or never_started
        state["stop_confirmed"] = confirmed
        if confirmed and has_stop_time:
            attempt["stopped_ns"] = stopped_ns
        state["receipt"] = {"result": str(path), "status": status, "source": receipt.get("archive"),
                            "goal": attempt["goal"], "feedback": feedback, "no_motion_dispatched": never_started}
        if state.get("intent"):
            state["receipt"]["operator_intent"] = state["intent"]
        if not display_only:
            self.event("receipt", run_id=attempt["run_id"], **state["receipt"])
        intent = state.pop("intent", None) if safe else state.get("intent")
        if reason:
            state["error"] = reason
        if not safe:
            state.update(status="stop_unconfirmed", error=reason or "缺少本次导航的停稳证据")
        elif intent in ("stop", "takeover"):
            state["status"] = "stopped" if intent == "stop" else "taken_over"
        elif state.get("localization_fault"):
            state["status"] = "waiting_localization"
        elif intent == "replace" and display_only:
            state["status"] = "waiting_replacement"
        elif intent == "replace":
            # The operator already requested the changed goal. A failure to
            # get a fresh pose leaves the task paused with that same goal.
            state["status"] = "paused"
            self.dispatch()
        elif intent == "pause":
            state["status"] = "paused"
        elif status == "arrived" and confirmed and feedback.get("verified") is True:
            state["status"] = "arrived"
        else:
            state["status"] = "stopped" if status == "cancelled" else "blocked"

    def observe(self):
        state = self.state
        attempt = state.get("attempt") or {}
        if state["status"] not in ("arrived", "paused", "stopped", "taken_over", "waiting_localization"):
            raise ValueError("等待当前导航结束和停稳，再采集观察")
        if not state.get("stop_confirmed"):
            raise ValueError("尚无本次导航的停稳证据")
        result = self.robot.observe(attempt, self.folder / "observations")
        observation = result.get("observation", {})
        if result["status"] != "observed":
            raise RuntimeError(result.get("error") or "未采到现场观察")
        body = observation.get("robot_state", {})
        if (observation.get("boot_id") != state["boot_id"] or not attempt.get("stopped_ns")
                or observation.get("capture_ns", 0) <= attempt["stopped_ns"]
                or body.get("moving") is not False or body.get("fallen") is not False):
            raise ValueError("观察缺少本次停稳后的同一开机证据")
        state["observation"] = {"data": observation, "folder": result["windows_run"]}
        self.event("observation", **state["observation"])


@contextmanager
def task_lock(folder):
    """OS-owned lock is released if a chat command exits unexpectedly."""
    with (folder / "task.lock").open("a+b") as handle:
        if handle.tell() == 0:
            handle.write(b"\0")
            handle.flush()
        handle.seek(0)
        import msvcrt
        msvcrt.locking(handle.fileno(), msvcrt.LK_LOCK, 1)
        try:
            yield
        finally:
            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)


def print_result(result):
    print(json.dumps(result, ensure_ascii=False), flush=True)


def resolve_goal(args, row, previous=None):
    goal = previous
    if args.landmark:
        matches = [item for item in row["visual"]["landmarks"] if not item.get("review")
                   and args.landmark in (item["name"], item["id"])]
        if len(matches) != 1:
            raise ValueError("所选地图内找不到唯一且已核对的地标，请给出地图坐标")
        goal = matches[0]["pose"]
    if args.goal is not None:
        goal = dict(zip(POSE_FIELDS, args.goal))
    if args.yaw_rad is not None and goal is not None:
        goal = {**goal, "yaw_rad": args.yaw_rad}
    if goal is None:
        raise ValueError("任务需要同图地标或 x、y、yaw")
    metric_values(goal, POSE_FIELDS)
    if not Geometry.factory(row["metadata"]).contains(goal["x_m"], goal["y_m"]):
        raise ValueError("目标超出原厂导航栅格")
    return goal


def active_tasks(runs, mode):
    """Recover conversation task IDs from local receipts without connecting."""
    tasks = []
    for folder in runs.glob("chat-task_*"):
        task_id = folder.name.removeprefix("chat-task_")
        if not SESSION_ID.fullmatch(task_id):
            continue
        try:
            state = json.loads((folder / "task.json").read_bytes())
        except (OSError, ValueError):
            continue
        if isinstance(state, dict) and state.get("mode") == mode and state.get("status") in ACTIVE_STATES:
            tasks.append(ChatTask(state, None, None, folder).summary())
    return sorted(tasks, key=lambda task: task["task_id"], reverse=True)


def options(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("targets").add_argument("version", nargs="?")
    active = commands.add_parser("active", help="List recoverable tasks from local state")
    active.add_argument("--mode", choices=("live", "replay"), default="live")
    start = commands.add_parser("start")
    start.add_argument("task_id", nargs="?")
    start.add_argument("--version", required=True)
    start.add_argument("--task", required=True)
    start.add_argument("--look", action="store_true", help="Collect RGB-D after verified arrival while watching")
    mode = start.add_mutually_exclusive_group(required=True)
    mode.add_argument("--archive", type=Path, action="append")
    mode.add_argument("--live", action="store_true")
    edit = commands.add_parser("modify")
    edit.add_argument("task_id")
    edit.add_argument("--note")
    for command in (start, edit):
        target = command.add_mutually_exclusive_group()
        target.add_argument("--landmark")
        target.add_argument("--goal", type=float, nargs=3, metavar=("X_M", "Y_M", "YAW_RAD"))
        command.add_argument("--yaw-rad", type=float)
    for action in ("status", "pause", "resume", "stop", "takeover", "observe"):
        command = commands.add_parser(action)
        command.add_argument("task_id")
        if action == "status":
            command.add_argument("--watch", action="store_true")
        if action == "resume":
            command.add_argument("--confirmed-localization", action="store_true")
    return parser.parse_args(argv)


def operate(task, args):
    state = task.state
    action = args.action
    if action == "start":
        task.dispatch()
    elif action == "status":
        if args.watch and state["status"] == "arrived" and state.get("look") and not state.get("auto_observe_attempted"):
            state["auto_observe_attempted"] = True
            task.persist()
            task.observe()
        else:
            task.poll()
    elif action in ("pause", "stop", "takeover"):
        if action == "pause" and state["status"] in ("waiting_localization", "stopped", "taken_over"):
            raise ValueError("当前任务已停留在终止或定位恢复状态")
        task.request_stop(action)
    elif action == "modify":
        if state["status"] in ("stopped", "taken_over"):
            raise ValueError("此任务已结束")
        goal = resolve_goal(args, task.row, state["goal"])
        if args.note:
            state["notes"].append(args.note)
            task.event("operator_note", text=args.note)
        if goal != state["goal"]:
            state["goal"] = goal
            task.event("goal_changed", goal=goal)
            if state["status"] in ("running", "dispatching", "dispatch_unknown", "stop_unconfirmed",
                                   "stopping", "localization_stopping"):
                if state.get("intent") in ("pause", "stop", "takeover"):
                    return
                task.request_stop("replace")
            elif state["status"] in ("arrived", "blocked"):
                state["status"] = "paused"
    elif action == "resume":
        status = state["status"]
        if status not in ("ready", "paused", "waiting_localization"):
            raise ValueError("任务未处于可继续状态")
        if status == "waiting_localization":
            if not args.confirmed_localization:
                raise ValueError("请先核对同图蓝箭头与实际站位、朝向，再确认恢复")
            if task.robot.replay:
                raise ValueError("历史回执缺少可验证的连续恢复样本")
        task.dispatch(recovery=status == "waiting_localization")
    elif action == "observe":
        task.observe()


def task_targets(version=None):
    from t1_map_workbench import STORE

    if not STORE.is_file():
        return {"error": "请先选定地图版本", "landmarks": []}
    db = MapWorkspace(STORE)
    if not version:
        _, selection = db.list()
        version = selection["selected"] or selection["loaded"]
    if not version:
        return {"error": "请先选定地图版本", "landmarks": []}
    row = db.read(version)
    return {"version": row["id"], "map_id": row["metadata"]["map_id"],
            "landmarks": [item for item in row["visual"]["landmarks"] if not item.get("review")]}


def main(argv):
    args = options(argv)
    if args.action == "active":
        print_result({"mode": args.mode, "source": "local_task_state", "tasks": active_tasks(ROOT / "runs", args.mode)})
        return 0
    if args.action == "targets":
        result = task_targets(args.version)
        print_result(result)
        return int("error" in result)
    from t1_map_workbench import STORE

    db = MapWorkspace(STORE)
    if args.action == "start" and args.task_id is None:
        args.task_id = new_session_id()
    args.task_id = args.task_id.removeprefix("chat-task_")
    if not SESSION_ID.fullmatch(args.task_id):
        raise ValueError("无效的任务编号")
    folder = ROOT / "runs" / ("chat-task_" + args.task_id)
    if args.action == "start":
        row = db.read(args.version)
        db.verify_local_native(row["metadata"])
        goal = resolve_goal(args, row)
        folder.mkdir(exist_ok=False)
        paths = [str(path.resolve()) for path in args.archive or ()]
        save(folder / "task.json", {"task": args.task, "version": row["id"], "mode": "live" if args.live else "replay",
                                    "archive": paths, "status": "ready", "goal": goal, "notes": [], "look": args.look})
    initial = json.loads((folder / "task.json").read_bytes())
    row = db.read(initial["version"])
    robot = LiveRobot() if initial["mode"] == "live" else ArchiveRobot(initial["archive"])
    try:
        previous = None
        while True:
            error = None
            with task_lock(folder):
                task = ChatTask(json.loads((folder / "task.json").read_bytes()), row, robot, folder)
                try:
                    operate(task, args)
                except LIVE_ERRORS as exc:
                    error = str(exc) or type(exc).__name__
                    if task.state["status"] == "ready":
                        task.state["error"] = error
                    task.event("request_error", action=args.action, error=error)
                task.persist()
                result = task.summary()
                pending_look = (task.state.get("look") and result["status"] == "arrived"
                                and not task.state.get("auto_observe_attempted"))
            if error:
                result["request_error"] = error
            if result != previous:
                print_result(result)
                previous = result
            watching = getattr(args, "watch", False)
            active = result["status"] in WATCH_STATES
            if not watching or not (active or pending_look):
                return int(bool(error))
            time.sleep(.5)
    finally:
        robot.close()
