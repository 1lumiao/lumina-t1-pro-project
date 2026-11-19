"""Bind host decisions to observations and advance only from correlated feedback."""
import math
from dataclasses import dataclass
from pathlib import Path
from uuid import uuid4

from .t1_map_extension import PoseSample
from .t1_map_workspace import Geometry, encode, site_navigation_payload


ACTIONS = ("navigate_map", "move_relative", "complete", "stop")
DECISION_SCHEMA = {
    "type": "object", "additionalProperties": False,
    "properties": {
        "observation_id": {"type": "string"},
        "action": {"type": "string", "enum": list(ACTIONS)},
        "target_id": {"type": ["string", "null"]},
        "reason": {"type": "string"},
    },
    "required": ["observation_id", "action", "target_id", "reason"],
}


def metric_values(values, keys):
    if set(values) != set(keys) or any(type(x) not in (int, float) or not math.isfinite(x) for x in values.values()):
        raise ValueError("目标位姿必须使用有限的米和弧度数值")
    return values


@dataclass(frozen=True)
class Observation:
    data: dict
    attachments: dict[str, Path]
    targets: dict
    map_row: dict | None = None
    required_images: tuple[str, ...] = ("rgb", "depth")

    @property
    def identity(self):
        row = self.map_row
        return {"boot_id": self.data["boot_id"], "map_id": row["metadata"]["map_id"] if row else None,
                "version": row["id"] if row else None}

    def validate(self, after_ns, previous):
        data = self.data
        stamp = data["capture_ns"]
        if type(stamp) is not int or stamp <= after_ns:
            raise ValueError("没有采到停稳后的新观察")
        if not data["observation_id"] or not data["boot_id"]:
            raise ValueError("观察缺少编号或开机身份")
        if previous:
            if (self.identity != previous.identity or data["observation_id"] == previous.data["observation_id"]
                    or self.map_row and self.map_row["metadata"]["native_files"]
                    != previous.map_row["metadata"]["native_files"]):
                raise ValueError("开机、地图版本或观察序列与任务不一致")
        state = data["robot_state"]
        if not state or state.get("moving") is not False or state.get("fallen") is not False:
            raise ValueError("观察未确认机身停稳")
        if not set(self.required_images) <= self.attachments.keys() or not all(p.is_file() for p in self.attachments.values()):
            raise ValueError("缺少本次观察文件")
        metric_values(data["pose_at_image"], ("x_m", "y_m", "yaw_rad"))

    def context(self):
        # Keep the capture metadata and concise obstacle/depth evidence, without native file hashes.
        return {**self.data, **self.identity, "targets": self.targets, "attachments": list(self.attachments)}

    def bind(self, decision):
        target = self.targets.get(decision["target_id"])
        action = decision["action"]
        if target is None or target["action"] != action:
            raise ValueError("决策目标不属于本轮观察")
        params = target["parameters"]
        if action == "navigate_map":
            if self.map_row is None or (self.data.get("navigation_origin") or {}).get("frame") != "map":
                raise ValueError("地图目标缺少同图位姿或保存版本")
            goal = metric_values(params, ("x_m", "y_m", "yaw_rad"))
            geometry = Geometry.factory(self.map_row["metadata"])
            if not geometry.contains(goal["x_m"], goal["y_m"]):
                raise ValueError("目标超出所选原厂导航栅格")
            reference = PoseSample(**self.data["reference_pose"])
            pose = self.data["pose_at_image"]
            metric_values(vars(reference), PoseSample.__dataclass_fields__)
            if (reference.stamp_ns != self.data["capture_ns"]
                    or (reference.x, reference.y, reference.yaw) != (pose["x_m"], pose["y_m"], pose["yaw_rad"])):
                raise ValueError("地图参考位姿与 RGB-D 采集时刻不一致")
            payload = site_navigation_payload(self.map_row, self.data["boot_id"], reference, goal)
        else:
            metric_values(params, ("forward_m", "left_m", "yaw_rad"))
            if (self.data.get("navigation_origin") or {}).get("frame") != "map":
                raise ValueError("相对移动缺少图像同帧的导航位姿")
            payload = {"source_id": self.data["observation_id"], "parameters": params, "reason": decision["reason"]}
        return {"command_id": uuid4().hex, "action": action, "observation_id": self.data["observation_id"],
                "capture_ns": self.data["capture_ns"], "identity": self.identity, "payload": payload}


def validate_decision(decision, observation):
    if (not isinstance(decision, dict) or set(decision) != set(DECISION_SCHEMA["required"])
            or decision["observation_id"] != observation.data["observation_id"]
            or decision["action"] not in ACTIONS
            or not isinstance(decision["reason"], str) or not decision["reason"].strip()):
        raise ValueError("决策缺少本轮观察、受支持的操作或现场依据")
    if decision["action"] in ("complete", "stop"):
        if decision["target_id"] is not None:
            raise ValueError("结束决策不能附带运动目标")
    elif not isinstance(decision["target_id"], str) or not decision["target_id"]:
        raise ValueError("运动决策缺少当前观察中的目标编号")


def receipt_boundary(command, receipt):
    if any(receipt.get(key) != command[key] for key in ("command_id", "observation_id", "identity")):
        raise ValueError("执行回执与本次指令、观察或地图不一致")
    status = receipt["status"]
    if status == "cancelled":
        return None
    if status not in ("arrived", "waypoint_not_reached", "blocked"):
        raise ValueError("本次执行结果仍未确认")
    if status == "blocked" and receipt.get("start_attempted") is False:
        return command["capture_ns"]
    timestamp = receipt.get("settled_ns")
    if type(timestamp) is not int or timestamp <= command["capture_ns"] or receipt.get("stop_confirmed") is not True:
        raise ValueError("本次执行没有停稳证据")
    return timestamp


def run_loop(task, world, decide, output):
    """Run a task with an observation/execution adapter and a host decision callable."""
    result = {"task": task, "status": "blocked", "turns": []}
    previous = None
    after_ns = 0
    receipt = None
    with (output / "events.jsonl").open("x", encoding="utf-8") as stream:
        def record(event, value):
            stream.write(encode({"event": event, **value}) + "\n")
            stream.flush()

        try:
            while True:
                observation = world.observe(after_ns)
                observation.validate(after_ns, previous)
                turn = {"observation_id": observation.data["observation_id"],
                        "capture_ns": observation.data["capture_ns"]}
                result["turns"].append(turn)
                record("observation", {**turn, "identity": observation.identity,
                                       "images": {k: str(p) for k, p in observation.attachments.items()}})
                decision = decide(task, observation, receipt, result["turns"][:-1])
                turn["decision"] = decision
                record("decision", {"decision": decision})
                validate_decision(decision, observation)
                action = decision["action"]
                if action in ("complete", "stop"):
                    result.update(status="complete" if action == "complete" else "stopped", reason=decision["reason"])
                    break
                command = observation.bind(decision)
                record("command", {"command": command})
                receipt = world.execute(command)
                turn["receipt"] = receipt
                record("receipt", {"receipt": receipt})
                after_ns = receipt_boundary(command, receipt)
                if after_ns is None:
                    result.update(status="cancelled", stop_confirmed=receipt.get("stop_confirmed") is True)
                    break
                previous = observation
        except (KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
            result["error"] = str(error)
        record("terminal", {k: v for k, v in result.items() if k != "turns"})
    (output / "result.json").write_text(encode(result) + "\n", encoding="utf-8")
    return result
