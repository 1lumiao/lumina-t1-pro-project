"""Read Codex navigation progress for the Windows map view."""
from bisect import bisect_right
from dataclasses import dataclass
import json
import math
from pathlib import Path

from lumina.t1_teaching_capture import SESSION_ID
from t1_chat_task import ACTIVE_STATES, LABELS, LEGACY_LOCALIZATION, RECEIPT_STATES, ChatTask


@dataclass(frozen=True)
class Marker:
    x: float
    y: float
    yaw: float

    @classmethod
    def from_record(cls, record, keys):
        if not record:
            return None
        values = [record.get(key) for key in keys]
        if all(type(value) in (float, int) and math.isfinite(value) for value in values):
            return cls(*values)
        return None


def latest_live_task(runs):
    latest = None
    for folder in sorted(runs.glob("chat-task_*"), reverse=True):
        if not SESSION_ID.fullmatch(folder.name.removeprefix("chat-task_")):
            continue
        try:
            state = json.loads((folder / "task.json").read_bytes())
        except (OSError, ValueError):
            continue
        if not isinstance(state, dict) or state.get("mode") != "live" or state.get("status") not in LABELS:
            continue
        if state["status"] in ACTIVE_STATES:
            return folder, state
        if latest is None:
            latest = folder, state
    return latest


class ChatMonitor:
    def __init__(self, runs, db, read_status):
        self.runs = runs
        self.db = db
        self.read_status = read_status
        self.version = self.row = None
        self.finished_key = self.finished_receipt = None

    def sample(self, boot_id):
        local = latest_live_task(self.runs)
        if not local:
            return None
        folder, state = local
        attempt = state.get("attempt") or {}
        local_receipt = state.get("receipt")
        source = "本机记录"
        detail = ""
        board_receipt = None
        if state["status"] in RECEIPT_STATES and attempt:
            if boot_id and state.get("boot_id") != boot_id:
                detail = "任务来自另一开机记录"
            elif boot_id:
                try:
                    if self.version != state["version"]:
                        self.row = self.db.read(state["version"])
                        self.version = state["version"]
                    key = (folder.name, boot_id, attempt["run_id"])
                    board_receipt = self.finished_receipt if key == self.finished_key else self.read_status(attempt["run_id"])
                    if board_receipt["status"] != "not_found":
                        task = ChatTask(state.copy(), self.row, None, folder)
                        task.state["attempt"] = attempt.copy()
                        task.apply_navigation_receipt(board_receipt, display_only=True)
                        state = task.state
                        if board_receipt["status"] not in ("starting", "running") and state.get("stop_confirmed"):
                            self.finished_key, self.finished_receipt = key, board_receipt
                        source = "板端结束回执" if key == self.finished_key else "板端回执"
                    else:
                        detail = "板端未找到该运行"
                except (RuntimeError, ValueError, OSError, KeyError, TypeError):
                    detail = "板端进度未刷新，显示本机记录"
            else:
                detail = "连接元仔后更新板端进度"
        elif local_receipt:
            source = "已保存的板端回执"
        summary = ChatTask(state, None, None, folder).summary()
        summary["goal"] = Marker.from_record(attempt.get("goal"), ("x_m", "y_m", "yaw_rad"))
        summary["source"] = source
        summary["detail"] = detail or summary.get("error") or (summary.get("localization_fault") or {}).get("detail", "")
        # This is the receipt read by the monitor. No state or command is sent back.
        if board_receipt and board_receipt.get("status") == "running":
            feedback = board_receipt.get("feedback") or {}
            if feedback.get("factory_state") == "arrived" and summary["status"] == "running":
                summary["message"] = "原厂报告到达 · 核对停稳与位姿"
        return summary


class NavigationReplay:
    """Use recorded samples, with no interpolated positions or live connection."""
    def __init__(self, path):
        self.result = json.loads(Path(path).read_bytes())
        result = self.result
        self.version = result["version"]
        self.map_id = result["map_id"]
        self.goal = Marker.from_record(result.get("goal"), ("x_m", "y_m", "yaw_rad"))
        if result["frame"] != "map" or not self.goal:
            raise ValueError("需要包含地图目标的原厂 navigation-result.json")
        feedback = result.get("feedback") or {}
        status = result["status"]
        reason = result.get("error", "")
        fault = result.get("localization_fault") or any(token in reason for token in LEGACY_LOCALIZATION)
        stopped = feedback.get("stop_confirmed") is True or bool(feedback.get("stopped_ns"))
        self.final = ("定位异常 · 已停稳 · 等待恢复" if fault and stopped
                      else "定位异常 · 停稳未确认" if fault
                      else "已到位并停稳" if status == "arrived" and feedback.get("verified") is True and stopped
                      else "已取消 · 已停稳" if status == "cancelled" and stopped
                      else "历史任务结束 · 未确认到位")
        samples = [result.get("start_pose")]
        samples.extend(item.get("pose") for item in result.get("localization_trace", ()))
        samples = [(sample["stamp_ns"], Marker.from_record(sample, ("x", "y", "yaw")))
                   for sample in samples if sample and type(sample.get("stamp_ns")) is int and sample["stamp_ns"] > 0]
        self.arrival = Marker.from_record(feedback.get("arrival_pose_map"), ("x_m", "y_m", "yaw_rad"))
        if self.arrival and type(feedback.get("arrival_stamp_ns")) is int:
            samples.append((feedback["arrival_stamp_ns"], self.arrival))
        self.samples = sorted(((stamp, pose) for stamp, pose in samples if pose), key=lambda item: item[0])
        self.stamps = [stamp for stamp, _ in self.samples]
        self.duration_s = max(.8, (self.stamps[-1] - self.stamps[0]) / 1e9) if self.stamps else .8

    def frame(self, elapsed_s):
        finished = elapsed_s >= self.duration_s
        pose = self.arrival if finished else None
        if self.stamps and not finished:
            at = self.stamps[0] + int(elapsed_s * 1e9)
            pose = self.samples[max(0, bisect_right(self.stamps, at) - 1)][1]
        message = self.final if finished else "回放已记录的原厂位姿"
        detail = self.result.get("error", "") if finished else ""
        if pose:
            position = f"位置 x {pose.x:.2f} m，y {pose.y:.2f} m，朝向 {math.degrees(pose.yaw):.1f}°"
            detail = " · ".join(filter(None, (position, detail)))
        elif not detail:
            detail = "此时段无可用的历史位姿"
        return {"version": self.version, "run_id": self.result.get("run_id"),
                "goal": self.goal, "pose": pose, "message": message, "detail": detail,
                "source": "历史回放", "finished": finished}
