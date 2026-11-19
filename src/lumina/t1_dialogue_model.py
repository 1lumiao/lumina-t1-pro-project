"""File exchange for a decision authored in the current Codex chat."""
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace
import re
import time
from uuid import uuid4

from .t1_teaching_capture import cancellation_file


REQUEST_ID = re.compile(r"[0-9a-f]{32}")
MEMBER = re.compile(r"[a-zA-Z0-9_.-]+")
MAX_REPLY = 1024 * 1024
MAX_IMAGE = 16 * 1024 * 1024


def json_bytes(value):
    return (json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8")


def write_packet(path, value):
    temp = path.with_name(f".{path.name}.{uuid4().hex}.partial")
    try:
        temp.write_bytes(json_bytes(value))
        for attempt in range(8):
            try:
                temp.replace(path)
                break
            except PermissionError:
                # Windows readers can briefly prevent replacing an otherwise valid packet.
                if os.name != "nt" or attempt == 7:
                    raise
                time.sleep(.01)
    finally:
        temp.unlink(missing_ok=True)


def response_payload(request_id, value):
    if not REQUEST_ID.fullmatch(request_id) or not isinstance(value, (dict, list)):
        raise ValueError("对话答复必须绑定请求编号并提供 JSON 对象或目标列表")
    answer = {"request_id": request_id, "reply": value}
    if len(json_bytes(answer)) > MAX_REPLY:
        raise ValueError("对话答复过大")
    return answer


class DialogueModel:
    """The board publishes evidence and waits; only the chat supplies a reply."""

    def __init__(self, run):
        self.provider = self.model = "codex_dialogue"
        self.root = Path(run) / "dialogue"
        self.root.mkdir(exist_ok=True)
        manifest = Path(run) / "run.json"
        if not manifest.is_file():
            write_packet(manifest, {"decision_source": "codex_dialogue", "mode": "local_dialogue"})
        self.cancelled = cancellation_file(Path(run)).exists
        self.idle = time.sleep

    def bind_robot(self, robot):
        self.idle = robot.spin

    def __call__(self, stage, prompt, image, output, record):
        if self.cancelled():
            raise InterruptedError("运行已取消")
        request_id = uuid4().hex
        folder = self.root / request_id
        folder.mkdir()
        images = [image] if isinstance(image, Path) else image
        attachments = []
        for index, image in enumerate(images, 1):
            name = image.name
            if not MEMBER.fullmatch(name) or image.suffix.lower() not in (".png", ".jpg", ".jpeg", ".webp"):
                raise ValueError("对话观察附件需为已知图像格式")
            with image.open("rb") as stream:
                raw = stream.read(MAX_IMAGE + 1)
            if not 0 < len(raw) <= MAX_IMAGE:
                raise ValueError("对话观察图像大小无效")
            member = f"{index:03d}-{name}"
            (folder / member).write_bytes(raw)
            attachments.append({"name": member, "label": name, "bytes": len(raw),
                                "sha256": hashlib.sha256(raw).hexdigest()})
        request = {"request_id": request_id, "stage": stage, "instructions": prompt.instructions,
                   "task": prompt.task, "attachments": attachments, "prepared_at_ns": time.time_ns()}
        write_packet(folder / "request.json", request)
        pending = self.root / "pending.json"
        write_packet(pending, {"request_id": request_id})
        record.update(provider="codex_dialogue", request_id=request_id, board_model_calls=0)
        print(json.dumps({"event": "dialogue_decision_requested", "request_id": request_id, "stage": stage}),
              flush=True)
        started = time.monotonic()
        try:
            while not self.cancelled():
                reply = folder / "reply.json"
                if reply.is_file():
                    with reply.open("rb") as stream:
                        data = stream.read(MAX_REPLY + 1)
                    if len(data) > MAX_REPLY:
                        raise ValueError("对话答复过大")
                    provided = json.loads(data)
                    if not isinstance(provided, dict) or provided != response_payload(request_id, provided.get("reply")):
                        raise ValueError("对话答复与当前观测编号不一致")
                    if self.cancelled():
                        break
                    write_packet(folder / "accepted.json", {"request_id": request_id, "time_ns": time.time_ns()})
                    return json.dumps(provided["reply"], ensure_ascii=False, allow_nan=False)
                self.idle(.1)
            raise InterruptedError("运行已取消")
        finally:
            pending.unlink(missing_ok=True)
            record["latency_ms"] = round((time.monotonic() - started) * 1000, 1)


    def choose_map_action(self, observation, stage, goal, feedback, output):
        prompt = SimpleNamespace(instructions=(
            "你负责这趟示教任务的下一步。用同图实测位姿、已核对的示教目标和上一动作回执决策。"
            "proceed 批准当前目标，由原厂选择可通行站位及路径。当前目标为 null 时确认当前导航段结束。"
            "observe 保持停稳并读取另一笔新位姿。stop 结束任务。"
            "返回 JSON 对象，恰含 action（proceed、observe、stop）和非空 reason。"),
            task=json.dumps({"current_map_pose": observation, "stage": stage,
                             "next_taught_goal": goal, "previous_receipt": feedback}, ensure_ascii=False))
        audit = {}
        try:
            reply = json.loads(self("map-navigation", prompt, [], output, audit))
            if (set(reply) != {"action", "reason"} or reply["action"] not in ("proceed", "observe", "stop")
                    or not isinstance(reply["reason"], str) or not reply["reason"].strip()):
                raise ValueError("对话返回了不受支持的地图决策")
            return reply
        finally:
            write_packet(output / "map-dialogue-model.json", audit)
