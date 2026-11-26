"""File exchange for a decision authored in the current Codex chat."""
import hashlib
import json
import os
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
import re
import threading
import time
from uuid import uuid4

from .t1_teaching_capture import cancellation_file


REQUEST_ID = re.compile(r"[0-9a-f]{32}")
MEMBER = re.compile(r"[a-zA-Z0-9_.-]+")
MAX_REPLY = 1024 * 1024
MAX_IMAGE = 16 * 1024 * 1024
UPPER_STOP_WAIT_S = 35.
_local_reply_lock = threading.Lock()


def json_bytes(value):
    return (json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8")


def update_packet_file(operation):
    for attempt in range(8):
        try:
            operation()
            return
        except PermissionError:
            # A local Windows reader can briefly hold a file open without delete sharing.
            if os.name != "nt" or attempt == 7:
                raise
            time.sleep(.01)


def write_packet(path, value):
    temp = path.with_name(f".{path.name}.{uuid4().hex}.partial")
    try:
        temp.write_bytes(json_bytes(value))
        update_packet_file(lambda: temp.replace(path))
    finally:
        temp.unlink(missing_ok=True)


def response_payload(request_id, value):
    if not REQUEST_ID.fullmatch(request_id) or not isinstance(value, (dict, list)):
        raise ValueError("对话答复必须绑定请求编号并提供 JSON 对象或目标列表")
    answer = {"request_id": request_id, "reply": value}
    if len(json_bytes(answer)) > MAX_REPLY:
        raise ValueError("对话答复过大")
    return answer


@contextmanager
def reply_transaction(run):
    # Keep the cancel marker and acceptance ordered across independent board commands.
    if os.name == "nt":
        with _local_reply_lock:
            yield
        return
    from fcntl import LOCK_EX, flock

    with (run.parent / f".reply-{run.name}.lock").open("a") as lock:
        flock(lock, LOCK_EX)
        yield


def perception_resolution(reply):
    if (not isinstance(reply, dict) or set(reply) != {'action', 'reason'}
            or reply['action'] not in ('observe_again', 'ask_human', 'stop')
            or not isinstance(reply['reason'], str) or not reply['reason'].strip()):
        raise ValueError('感知异常处理回执无效')


class DialogueModel:
    """The board publishes evidence and waits; only the chat supplies a reply."""

    def __init__(self, run, *, motion_relay=False):
        self.provider = self.model = "codex_dialogue"
        self.run = Path(run)
        self.root = self.run / "dialogue"
        self.root.mkdir(exist_ok=True)
        manifest = Path(run) / "run.json"
        if not manifest.is_file():
            write_packet(manifest, {"decision_source": "codex_dialogue", "mode": "local_dialogue"})
        self.cancelled = cancellation_file(Path(run)).exists
        self.idle = time.sleep
        if motion_relay:
            self.upper_io = self._upper_io

    def bind_robot(self, robot):
        self.idle = robot.spin
        self.cancelled = robot.cancelled
        if getattr(self, "upper_peer", None):
            self.upper_peer.idle = self.idle

    def __call__(self, stage, prompt, image, output, record, *, cleanup=False, validate=None):
        if self.cancelled() and not cleanup:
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
        if stage not in ("upper-io", "operator-confirmation"):
            print(json.dumps({"event": "dialogue_decision_requested", "request_id": request_id, "stage": stage}),
                  flush=True)
        started = time.monotonic()
        try:
            while cleanup or not self.cancelled():
                reply = folder / "reply.json"
                if reply.is_file():
                    try:
                        with reply.open("rb") as stream:
                            data = stream.read(MAX_REPLY + 1)
                        try:
                            if len(data) > MAX_REPLY:
                                raise ValueError("对话答复过大")
                            provided = json.loads(data)
                            if not isinstance(provided, dict) or provided != response_payload(request_id, provided.get("reply")):
                                raise ValueError("对话答复与当前观测编号不一致")
                            if validate:
                                validate(provided["reply"])
                        except (ValueError, RecursionError) as error:
                            update_packet_file(lambda: reply.replace(folder / "rejected-reply.json"))
                            write_packet(folder / "reply-error.json", {"request_id": request_id,
                                                                       "error": str(error)})
                            write_packet(pending, {"request_id": request_id, "reply_error": str(error)})
                        else:
                            with reply_transaction(self.root.parent):
                                if self.cancelled() and not cleanup:
                                    break
                                write_packet(folder / "accepted.json", {"request_id": request_id, "time_ns": time.time_ns()})
                            return json.dumps(provided["reply"], ensure_ascii=False, allow_nan=False)
                    except OSError as error:
                        record["reply_io_error"] = str(error)
                elif stage == "perception-exception":
                    try:
                        unavailable = json.loads((folder / "codex-unavailable.json").read_bytes())
                    except (OSError, ValueError):
                        pass
                    else:
                        if (isinstance(unavailable, dict) and unavailable.get("request_id") == request_id
                                and isinstance(unavailable.get("error"), str)):
                            record["codex_unavailable"] = unavailable["error"]
                            return ""
                if cleanup and time.monotonic() - started >= UPPER_STOP_WAIT_S + 5.:
                    raise RuntimeError('运控板未返回上肢停稳与交还回执')
                self.idle(.1)
            raise InterruptedError("运行已取消")
        finally:
            try:
                update_packet_file(lambda: pending.unlink(missing_ok=True))
            except OSError as error:
                record["pending_cleanup_error"] = str(error)
            record["latency_ms"] = round((time.monotonic() - started) * 1000, 1)

    def _upper_io(self, operation, **payload):
        prompt = SimpleNamespace(instructions="", task={"operation": operation, **payload})
        return json.loads(self("upper-io", prompt, [], self.root, {}, cleanup=operation == 'stop'))

    def confirm_on_site(self, context, image, output):
        audit = {}
        prompt = SimpleNamespace(instructions=context['prompt'], task=json.dumps(context, ensure_ascii=False))
        def validate(reply):
            if reply != {'operator_confirmation': context['confirmation']}:
                raise ValueError('现场确认与本次交接请求不一致')

        self('operator-confirmation', prompt, [image] if image else [], output, audit, validate=validate)
        return audit['request_id']

    def resolve_perception_exception(self, context, image, output):
        prompt = SimpleNamespace(instructions=(
            '本次步骤缺少可验证的现场证据。结合当前回执和图像，决定是否值得用已配置模型重新观察。'
            '只返回 action 为 observe_again、ask_human 或 stop，并给出非空 reason。'
            '若仍无法判断，ask_human 的 reason 要描述现场人员应确认的具体事实。'
            '不能用文字判断代替承载、人员让开或交付的现场回执。'),
            task=json.dumps(context, ensure_ascii=False))
        audit = {}
        response = self('perception-exception', prompt, [image] if image else [], output, audit,
                        validate=perception_resolution)
        if response:
            return json.loads(response)
        return self.resolve_perception_locally(context, image, audit)

    def resolve_perception_locally(self, context, image, audit):
        from http.client import HTTPException
        from .t1_program_perception import model_address, local_model_call

        settings = self.run.parent.parent / 'data' / 'perception-agent.json'
        errors = {'codex': audit['codex_unavailable']}
        request_id = audit['request_id']
        packet = {'request_id': request_id, 'context': context, 'attachment': str(image) if image else None}
        try:
            device = json.loads(settings.read_bytes())
            if not isinstance(device, dict):
                raise ValueError('本机 Agent 登记无效')
            port, timeout = model_address(device)
            answer = local_model_call(port, packet, timeout, cancelled=self.cancelled, path='/resolve-perception')
            if not isinstance(answer, dict) or answer.get('request_id') != request_id:
                raise ValueError('本机 Agent 答复与本次异常编号不一致')
            reply = answer.get('reply')
            perception_resolution(reply)
            return {**reply, 'resolved_by': 'local_agent', 'resolver_errors': errors}
        except InterruptedError:
            raise
        except FileNotFoundError:
            errors['local_agent'] = '本机 Agent 服务未登记'
        except (HTTPException, ValueError, OverflowError, OSError, RecursionError) as error:
            errors['local_agent'] = str(error)
        return {'action': 'ask_human', 'reason': '请核对本次未能确认的现场状态。',
                'resolved_by': 'human', 'resolver_errors': errors}


    def choose_map_action(self, observation, stage, goal, feedback, output):
        prompt = SimpleNamespace(instructions=(
            "你负责这趟示教任务的下一步。用同图实测位姿、已核对的示教目标和上一动作回执决策。"
            "按 task_context 的原始要求保留明确指定的顺序、目标和朝向，参考下一步所需的对象关系。"
            "proceed 批准当前目标，由原厂选择可通行站位及路径。"
            "observe 保持停稳并读取另一笔新位姿。stop 结束任务。"
            "返回 JSON 对象，恰含 action（proceed、observe、stop）和非空 reason。"),
            task=json.dumps({"current_map_pose": observation, "stage": stage,
                             "next_taught_goal": goal, "previous_receipt": feedback}, ensure_ascii=False))
        audit = {}
        def validate(reply):
            if (not isinstance(reply, dict) or set(reply) != {"action", "reason"}
                    or reply["action"] not in ("proceed", "observe", "stop")
                    or not isinstance(reply["reason"], str) or not reply["reason"].strip()):
                raise ValueError("对话返回了不受支持的地图决策")
        try:
            return json.loads(self("map-navigation", prompt, [], output, audit, validate=validate))
        finally:
            try:
                write_packet(output / "map-dialogue-model.json", audit)
            except OSError:
                pass

    def choose_map_stop(self, observation, stage, goal, candidates, output):
        prompt = SimpleNamespace(instructions=(
            "原示教站位当前不可用。station_candidates 是程序用当前地图、代价图和机身足迹筛过的站位。"
            "根据同图定位、示教停靠位姿、当前目标与 task_context 的证据，选一个适合下一项操作的站位。"
            "保留用户明确指定的位置、到达朝向及操作约束。"
            "只选列表内的 candidate_id，保留该候选的坐标和朝向。程序随后交原厂规划并核验路径。"
            "返回恰含 candidate_id 和非空 reason 的 JSON 对象。"),
            task=json.dumps({'execute': True, 'current_map_pose': observation,
                             'stage': {key: stage.get(key) for key in ('action', 'target', 'arrival_heading',
                                                                       'success_condition', 'task_context')},
                             'next_taught_goal': goal, 'station_candidates': candidates}, ensure_ascii=False))
        audit = {}
        def validate(reply):
            if (not isinstance(reply, dict) or set(reply) != {'candidate_id', 'reason'}
                    or not any(reply['candidate_id'] == candidate['candidate_id'] for candidate in candidates)
                    or not isinstance(reply['reason'], str) or not reply['reason'].strip()):
                raise ValueError('Codex 选点须返回本轮候选编号和理由')
        try:
            return json.loads(self('map-navigation', prompt, [], output, audit, validate=validate))
        finally:
            try:
                write_packet(output / 'map-dialogue-model.json', audit)
            except OSError:
                pass
