"""Persist and format actual dialogue receipts for the local workbench, without SSH."""
import json
from pathlib import Path
import time

from lumina.teaching_memory import normalize_cue
from lumina.t1_dialogue_model import write_packet
from lumina.t1_teaching_capture import SESSION_ID


def read(path):
    try:
        value = json.loads(Path(path).read_bytes())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def sync_relearned_selection(root, run_id, result, launch):
    """Replace the Windows selection only when it points to the discarded revision."""
    discarded = result.get("discarded_version")
    source = result.get("source_session_id")
    if (result.get("status") != "learned" or launch.get("operation") != "relearn"
            or not discarded or discarded != launch.get("discard_version")
            or not source or source != launch.get("source_session_id")):
        return False
    restore = root / "data" / "teaching" / "workbench-restore.json"
    last_view_path = restore.with_name("workbench-last-run.json")
    preset, last_view = read(restore), read(last_view_path)
    selected = preset.get("task_session")
    replaced = last_view.get("run_id") if selected == run_id else selected
    if not isinstance(replaced, str) or not SESSION_ID.fullmatch(replaced) or replaced == run_id:
        return False
    old = root / "runs" / f"board_{replaced}"
    old_result = read(old / "result.json")
    if old_result.get("version") != discarded or old_result.get("source_session_id") != source:
        return False
    old_cue = read(old / "learning-source.json").get("cue")
    new_cue = launch.get("cue")
    if not (isinstance(old_cue, str) and old_cue.strip() and isinstance(new_cue, str) and new_cue.strip()):
        return False
    if normalize_cue(old_cue) != normalize_cue(new_cue):
        return False
    if selected != run_id:
        write_packet(restore, {**preset, "task_session": run_id})
    if last_view.get("run_id") == replaced:
        write_packet(last_view_path, {**last_view, "run_id": run_id, "operation": "relearn"})
    return True


def operator_handoff_reply(context):
    stage = context.get('stage_context') or {}
    body = context.get('current_robot_state') or {}
    hold = body.get('upper_control') or {}
    confirmations = context.get('next_saved_route')
    if (not stage.get('operator_handoff_confirmation') or confirmations not in (1, 2)
            or body.get('moving') is not False or body.get('fallen') is not False
            or hold.get('holding') is not True or hold.get('fault')):
        return None
    actions = [
        {'action': 'confirm_step', 'reason': '现场操作员确认已松手，袋柄稳定挂在前臂上，人员已让开通道。'},
        {'action': 'follow_saved_route', 'reason': '沿已保存路线返回原工位和朝向。'},
    ]
    if confirmations == 2:
        feedback = context.get('last_tool_feedback') or {}
        if feedback.get('tool') != 'upper_pose' or feedback.get('holding') is not True:
            return None
        actions.insert(0, {'action': 'confirm_step', 'reason': '伸臂回执正在持位，现场确认前臂已能承接袋柄。'})
    return {'actions': actions}


def record_progress(folder, result, command):
    previous = read(folder / "dialogue-progress.json")
    action = command["action"]
    if action in ("next", "status"):
        receipt = {key: result[key] for key in ("status", "phase", "stop_confirmed", "cancelled", "localization_fault") if key in result}
        feedback = result.get("feedback") or result.get("receipt")
        if isinstance(feedback, dict):
            receipt.update(feedback)
        previous.update(status=result["status"], updated_ns=time.time_ns(), events=result.get("events", []), receipt=receipt)
        request = result.get("request") or {}
        previous.update(request_id=request.get("request_id"), stage=request.get("stage"))
        previous.pop('handoff_confirmation_request_id', None)
        if request:
            try:
                context = json.loads(request["task"])
            except (ValueError, TypeError, KeyError):
                context = {}
            previous["context"] = {k: context[k] for k in ("goal", "step_number", "stage_number", "stage",
                "current_map_pose", "next_taught_goal", "previous_receipt") if k in context}
            if request.get('stage') == 'decision' and operator_handoff_reply(context):
                previous['handoff_confirmation_request_id'] = request['request_id']
        for event in result.get("events", []):
            name = event.get("event")
            if name == "task_selected":
                previous["task_source"] = event
            elif name == "motion_feedback":
                previous["last_feedback"] = event
            elif name == "step_completed":
                previous["last_completed_step"] = event.get("step")
            elif name == "map_localized":
                previous["map_localized"] = event
            elif name == "navigation_progress":
                previous["navigation_progress"] = event
            if name in ("decision", "stage_check", "step_completed") and event.get("step"):
                previous["current_step"] = event["step"]
    elif action == "reply" and result.get("status") in ("submitted", "already_submitted"):
        previous.update(latest_decision=command["response"], decision_submitted_ns=time.time_ns())
        previous["events"] = []
        previous["status"] = "reply_submitted"
        previous.pop('handoff_confirmation_request_id', None)
    elif action == "stop":
        now = time.time_ns()
        previous.update(status=result["status"], events=[], cancel_requested_ns=now, updated_ns=now)
    previous["ssh_sessions_opened"] = result.get("ssh_sessions_opened")
    write_packet(folder / "dialogue-progress.json", previous)


STATUS = {"launched": "板端已启动", "attached": "已找到原运行", "running": "板端处理中",
    "starting": "板端启动中", "decision_required": "等待对话判断", "reply_submitted": "决策已提交，等待新回执",
    "cancel_requested": "已请求取消，等待板端确认", "stop_feedback_lost": "停止回执暂未取回",
    "cancelled": "本次运行已取消", "learned": "学习已保存",
    "blocked": "处理受阻", "failed": "执行未完成", "complete": "任务完成", "completed": "任务完成",
    "completed_by_decision_confirmation": "任务完成", "completed_by_stage_confirmation": "任务完成",
    "upper_release_unconfirmed": "任务步骤完成，上肢约束解除未确认",
    "pending_execution_check": "预览结束，待真机核对", "trigger_verified": "对话触发已确认"}
STAGE = {"learning": "解析示教", "decision": "判断下一步", "stage-check": "核对阶段",
    "goal-check": "核对目标", "grounding-boxes": "框选操作目标", "grounding-visibility": "识别操作目标",
    "map-navigation": "二维地图导航"}


def view(folder, selected=None, now_ns=None):
    launch = read(folder / "request.json")
    progress = read(folder / "dialogue-progress.json")
    terminal = read(folder / "terminal.json")
    trigger = read(folder / "codex-trigger.json")
    source = progress.get("task_source") or {}
    selected = selected or {}
    context = progress.get("context") or {}
    status = terminal.get("status") or progress.get("status") or "awaiting_codex"
    operation = launch.get("operation", "run")
    mode = ("对话投递验证" if operation == "verification" else "示教学习" if operation in ("learn", "learn-session")
            else "重新学习" if operation == "relearn" else "真机执行" if launch.get("execute") else "预览（不发送动作）")
    states = {"prepared": "正在发送", "submitted": "已送入对话，等待接收确认", "received": "对话已确认接收",
              "delivery_failed": "发送失败，可重试", "delivery_unknown": "发送结果待核对，禁止自动重发"}
    received = trigger.get("received_thread_id")
    target = trigger.get("target") or {}
    conversation = (f"{target.get('title') or 'Codex'} · {received}" if received else
                    f"目标：{target['title']} · 尚未确认接收" if target.get("title") else "尚未登记接收对话")
    last = progress.get("last_feedback") or {}
    decision = progress.get("latest_decision") or {}
    block = decision.get('actions')
    if isinstance(block, list):
        labels = [row['action'] for row in block if isinstance(row, dict) and isinstance(row.get('action'), str)]
        decision = {'action': ' → '.join(labels)}
    receipt = terminal or progress.get("receipt") or last
    receipt = receipt if isinstance(receipt, dict) else {}
    stopped = receipt.get("stop_confirmed")
    stop = "已停稳（回执确认）" if stopped is True else "停稳未确认" if stopped is False else "未取得停稳回执"
    if stopped is not True and (terminal.get("upper_stop") or {}).get("stop_confirmed") is True:
        stop = "运控板已确认停稳" if stopped is None else stop + " · 运控板已确认停稳"
    release = terminal.get("upper_release") or {}
    if release:
        stop += " · 上肢约束已解除" if release["released"] else " · 上肢约束解除未确认"
    cancelled = receipt.get("cancelled")
    cancel = "已取消（回执确认）" if cancelled is True or receipt.get("status") == "cancelled" else "尚无取消确认"
    fault = receipt.get("localization_fault") or last.get("localization_fault")
    map_info = (selected.get("teaching_map") or {}).get("map") or {}
    localized = progress.get("map_localized") or {}
    map_id = localized.get("map_id") or map_info.get("map_id")
    current_step = context.get("step_number") or context.get("stage_number") or progress.get("current_step")
    navigation = progress.get("navigation_progress") or {}
    stage = STAGE.get(progress.get("stage"), "等待阶段回传")
    if status == "running" and navigation.get("step") == current_step and navigation.get("path_wait"):
        stage = navigation["path_wait"]
    task_map = f"地图 {map_id}" if map_id else "未取得任务地图绑定"
    stamp = progress.get("updated_ns")
    age = max(0., ((now_ns or time.time_ns()) - stamp) / 1e9) if stamp else None
    values = {"task": selected.get("task", {}).get("title") or launch.get("cue") or "尚未选择任务",
        "mode": mode, "run_id": launch.get("run_id") or folder.name.removeprefix("dialogue_"),
        "selected_version": f"版本 {selected['version']}" if selected.get("version") is not None else "尚未载入示教版本",
        "actual_version": f"版本 {source['version']} · {source.get('session_id', '')}" if source.get("version") is not None else "等待板端选择回执",
        "map": task_map, "status": STATUS.get(status, "等待对话处理" if status == "awaiting_codex" else status),
        "stage": (f"第 {current_step} 步 · " if current_step else "") + stage,
        "conversation": conversation, "model": (target.get("model_label") + "（点击时界面）") if target.get("model_label") else "Codex 对话（尚无界面模型记录）",
        "delivery": states.get(trigger.get("status"), "尚未自动发送"),
        "decision": str(decision.get("action") or "尚无本轮决策") + (" · " + decision["reason"] if decision.get("reason") else ""),
        "stop": stop, "cancel": cancel, "localization": "定位异常，等待核对恢复" if fault else "尚无本轮定位异常回执",
        "freshness": f"最近板端记录：{age:.1f} 秒前" if age is not None else "尚无本轮板端记录",
        "error": terminal.get("upper_control_fault") or trigger.get("error") or terminal.get("error")
                 or release.get("error") or "", "folder": str(folder),
        "retry_allowed": trigger.get("status") == "delivery_failed",
        'handoff_confirmation_request_id': (progress.get('handoff_confirmation_request_id')
            if launch.get('execute') and status == 'decision_required' else None)}
    if operation == "verification":
        values.update(map="本次不使用地图", selected_version="本次不读取示教", actual_version="本次不读取示教",
                      stop="本次不连接元仔", cancel="本次不连接元仔", localization="本次不采集定位")
    return values
