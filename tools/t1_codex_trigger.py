"""Send a workbench request to the Codex composer currently open on Windows."""
import argparse
from contextlib import contextmanager
import ctypes
from ctypes import wintypes
import json
import os
import re
import shutil
import sqlite3
import subprocess
from pathlib import Path
import sys
import time
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_dialogue_model import write_packet
from lumina.t1_teaching_capture import SESSION_ID
from t1_workbench_status import read


class DeliveryUnknown(RuntimeError):
    pass


class CodexUnavailable(RuntimeError):
    """The configured delivery tool cannot submit a message."""


@contextmanager
def desktop():
    if sys.platform != "win32":
        raise RuntimeError("当前对话触发需要 Windows 桌面")
    import comtypes
    from comtypes.client import CreateObject, GetModule
    comtypes.CoInitialize()
    try:
        GetModule("UIAutomationCore.dll")
        from comtypes.gen import UIAutomationClient as uia
        yield CreateObject(uia.CUIAutomation, interface=uia.IUIAutomation), uia
    finally:
        comtypes.CoUninitialize()


def codex_window():
    user = ctypes.WinDLL("user32", use_last_error=True)
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    user.EnumWindows.argtypes = [callback_type, wintypes.LPARAM]
    user.IsWindowVisible.argtypes = [wintypes.HWND]
    user.GetWindowThreadProcessId.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.DWORD)]
    kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.QueryFullProcessImageNameW.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.LPWSTR,
                                                ctypes.POINTER(wintypes.DWORD)]
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    windows = []

    def visit(hwnd, _):
        if not user.IsWindowVisible(hwnd):
            return True
        pid = wintypes.DWORD()
        user.GetWindowThreadProcessId(hwnd, ctypes.byref(pid))
        handle = kernel.OpenProcess(0x1000, False, pid.value)
        if handle:
            try:
                size = wintypes.DWORD(32768)
                path = ctypes.create_unicode_buffer(size.value)
                if (kernel.QueryFullProcessImageNameW(handle, 0, path, ctypes.byref(size))
                        and Path(path.value).name.lower() == "chatgpt.exe"):
                    windows.append((int(hwnd), Path(path.value)))
            finally:
                kernel.CloseHandle(handle)
        return True

    user.EnumWindows(callback_type(visit), 0)
    if len(windows) != 1:
        raise RuntimeError("请保留一个打开目标 Codex 对话的桌面窗口" if windows else "没有找到打开的 Codex 桌面窗口")
    return windows[0]


def elements(api, scope, kind, uia):
    condition = api.CreatePropertyCondition(uia.UIA_ControlTypePropertyId, kind)
    found = scope.FindAll(uia.TreeScope_Subtree, condition)
    return [found.GetElement(i) for i in range(found.Length)]


def current_target(api, uia):
    hwnd, desktop_executable = codex_window()
    window = api.ElementFromHandle(hwnd)
    documents = elements(api, window, uia.UIA_DocumentControlTypeId, uia)
    main = [element for element in documents if element.CurrentAutomationId == "RootWebArea"]
    if len(main) != 1:
        raise RuntimeError("无法唯一识别当前对话页面，未发送")
    document = main[0]
    editors = [element for element in elements(api, document, uia.UIA_EditControlTypeId, uia)
               if element.CurrentIsEnabled and not element.CurrentIsOffscreen]
    # The file tree can expose another visible Edit element in the same document.
    composers = [element for element in editors
                 if " ".join((element.CurrentName or "").split()).casefold()
                 in ("和 codex 一起工作", "work with codex")]
    candidates = composers or editors
    if len(candidates) != 1:
        raise RuntimeError("无法唯一识别 Codex 输入框，未发送")
    editor = candidates[0]
    buttons = [element.CurrentName or "" for element in elements(api, document, uia.UIA_ButtonControlTypeId, uia)]
    mode = [label for label in buttons if "当前模式" in label or "current mode" in label.casefold()]
    if mode:
        codex_page = any(re.search(r"\bCodex\b", label, re.IGNORECASE) for label in mode)
    else:
        codex_page = bool(composers)
    if not codex_page:
        raise RuntimeError("无法核验当前页面是 Codex 对话，未发送")
    models = [label for label in buttons if re.match(r"^(GPT-|o\d)", label) and len(label) < 70]
    return document, editor, {"window": hwnd, "title": document.CurrentName,
        "model_label": models[0] if len(models) == 1 else None,
        "thread_id": resolve_thread(document.CurrentName),
        "desktop_executable": str(desktop_executable),
        "document_id": list(document.GetRuntimeId()), "composer_id": list(editor.GetRuntimeId())}


def capture_target():
    with desktop() as (api, uia):
        _, _, target = current_target(api, uia)
        return target


def resolve_thread(title, codex_home=None):
    """Resolve the visible name against saved metadata; never guess a recent thread."""
    home = codex_home or Path(os.getenv("CODEX_HOME", str(Path.home() / ".codex")))
    databases = list(home.glob("state_[0-9]*.sqlite"))
    if not databases:
        raise RuntimeError("找不到本机 Codex 对话索引，未发送")
    database = max(databases, key=lambda item: int(item.stem.split("_")[-1]))
    with sqlite3.connect(database.as_uri() + "?mode=ro", uri=True, timeout=2) as connection:
        columns = {row[1] for row in connection.execute("pragma table_info(threads)")}
        if "name" not in columns:
            raise RuntimeError("本机 Codex 对话索引版本不支持名称核对，未发送")
        rows = connection.execute("select id from threads where archived=0 and (name=? or (name is null and title=?)) limit 2",
                                  (title, title)).fetchall()
    if len(rows) != 1:
        raise RuntimeError("当前是尚未建立的新对话，或存在同名对话，无法唯一确定接收窗口")
    return rows[0][0]


def find_codex_cli(observed):
    desktop_executable = observed.get("desktop_executable")
    if desktop_executable:
        # The shipped CLI tracks the running desktop app, including after a package update.
        bundled = Path(desktop_executable).parent / "resources" / "codex.exe"
        if bundled.is_file():
            return str(bundled)
    executable = shutil.which("codex.exe") or shutil.which("codex")
    if executable:
        return executable
    raise CodexUnavailable("找不到本机官方 Codex 命令")


def submit_current(target, message, ticket_id):
    """Queue through the official CLI; do not type, focus windows or change drafts."""
    observed = capture_target()
    if not target.get('thread_id') or observed.get('thread_id') != target['thread_id']:
        raise RuntimeError("点击后 Codex 对话已经切换，未发送到其他对话")
    executable = find_codex_cli(observed)
    try:
        result = subprocess.run([executable, "queue", "--thread", target["thread_id"],
            "--message", message, "--resume"], capture_output=True, text=True, encoding="utf-8", errors="replace",
            timeout=20, creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
    except subprocess.TimeoutExpired as error:
        raise DeliveryUnknown("消息投递等待超时，结果待核对，未自动重发") from error
    match = re.search(r"Queued message ([0-9a-f-]+) for thread ([0-9a-f-]+)", result.stdout)
    if result.returncode or not match or match[2] != target["thread_id"]:
        raise RuntimeError((result.stderr or result.stdout or "Codex 未确认消息入队").strip()[:300])
    return {"status": "submitted", "title": target["title"], "queue_message_id": match[1],
            "target_thread_id": match[2], "resume_warning": result.stderr.strip() or None,
            "transport": "official_codex_queue"}


def trigger(folder, run_id, operation, target=None, *, verification=False, request_id=None,
            retry=False, sender=submit_current):
    if not SESSION_ID.fullmatch(run_id):
        raise ValueError("无效的运行编号")
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "codex-trigger.json"
    from t1_chat_task import task_lock
    with task_lock(folder):
        if path.is_file():
            previous = json.loads(path.read_bytes())
            if previous.get('request_id') == request_id:
                status = previous.get('status')
                if status in ('dispatching', 'submitted', 'received', 'delivery_unknown') or (status == 'prepared' and not retry):
                    return previous
                if retry and (previous.get('target') or {}).get('thread_id'):
                    target = previous['target']
        ticket_id = uuid4().hex
        packet = {"ticket_id": ticket_id, "run_id": run_id, "operation": operation,
                  "status": "prepared", "target": target or {}, "created_ns": time.time_ns()}
        if request_id is not None:
            packet['request_id'] = request_id
        write_packet(path, packet)
    if operation == "control":
        entry, arguments = "chat_t1.py", f"control accept {run_id} --ticket {ticket_id}"
    elif verification:
        entry, arguments = "t1_codex_trigger.py", f"acknowledge {run_id} --ticket {ticket_id}"
    else:
        entry, arguments = "chat_t1.py", f"dialogue next {run_id} --ticket {ticket_id} --wait 24"
    executable = Path(sys.executable)
    if executable.name.lower() == "pythonw.exe":
        executable = executable.with_name("python.exe")
    python_path = executable.as_posix().replace("'", "''")
    script_path = (ROOT / "tools" / entry).as_posix().replace("'", "''")
    label = {"finish": "结束并学习", "relearn": "用原录制重学", "run": "运行／预览", "trigger": "对话触发验证"}.get(operation, operation)
    prompt = (f"【元仔工作台 · {label} · 票据 {ticket_id}】用户已在工作台点击此操作，本条由按钮自动发送。"
        f"项目 {ROOT.as_posix()}，运行编号 {run_id}。"
        f"先用 PowerShell 执行下面的命令。\n& '{python_path}' -X utf8 '{script_path}' {arguments}\n")
    if operation == "control":
        cue = read(folder / "request.json").get("cue")
        if isinstance(cue, str) and 0 < len(cue) <= 240:
            prompt += "指令快照 " + json.dumps(cue, ensure_ascii=False) + "。"
        prompt += (
            "仅以 accept 返回的运行和修订为准。终态只读。"
            "去某个地点时先走地图导航。若返回 map_navigation，按给出的地图版本和唯一地标走 task；地标有歧义就确认。"
            "地点未匹配时用 task targets 核对已保存的目标，定位或路径阻塞时保留原地图任务。"
            "短动作返回包含指令、修订、回执及 tools 参数契约。按契约选择工具并填参数。"
            '决策用 {"action":"dispatch","revision":当前修订,"id":"新GUID","tool":"工具名","parameters":{},"reason":"一句依据"}，'
            "映射到 control dispatch --revision --id --tool --parameters-json --reason --wait 24。"
            "用户明确给定的目标、参数和约束须原样执行与验收，仅做必要的单位换算。偏差按实测回执报告。"
            "已知工具直接用。需要观测才采集，move_base 须先 observe 并查看图像。"
            "固件或关节映射有冲突、关键反馈缺失时只说明缺的一项，勿猜测或重发。"
            "执行时只用返回包和必要的新观测，省去查源码、SDK、历史日志和临时脚本。执行中只更新工作台。"
        )
    elif request_id is not None:
        prompt += (
            f"这是示教程序需要判断的例外，观测编号 {request_id}。核对返回的 request_id，"
            "只有仍是此观测才按返回的工具和证据答复。提交后由工作台跟进原运行。"
            "如已换到其他请求、等待现场确认或出现终态，按回执报告。"
        )
    else:
        prompt += ("本次仅验证软件投递，确认接收后简短回复，不连接或移动机器人。" if verification else
        "首个 next 同时登记接收。按返回的 request.instructions、task、必要附件和实际回执做本轮决策，"
        "无需重读请求文件、源码、SDK 或历史日志。用 dialogue reply --request-id ... --response-json ... --wait 24 "
        "提交一份 JSON 并读下一次回执。按原运行编号跟进到终态，不要重新发起。"
        "示教动作决策用请求中给出的动作块格式，一次返回按现有证据能决定的连续动作。"
        "以包内 execute 为本趟运动标记，学习和预览不授权运动。"
        "执行中只更新工作台。终态按实际回执简短回复，分别说明上肢控制状态和物品交接结果。"
        "用户报告已经放到手上时保留这个现场事实。持位中断或步骤未完成时，交接结果按现场证据表述，"
        "缺少证据就说交接未核验。")
    try:
        target = target or capture_target()
        packet["target"] = target
        with task_lock(folder):
            latest = json.loads(path.read_bytes())
            if latest["ticket_id"] != ticket_id or latest.get("status") == "received":
                return latest
            packet['status'] = 'dispatching'
            write_packet(path, packet)
        delivered = sender(target, prompt, ticket_id)
        packet.update(delivered, submitted_ns=time.time_ns())
    except DeliveryUnknown as error:
        packet.update(status="delivery_unknown", error=str(error))
    except CodexUnavailable as error:
        packet.update(status='delivery_failed', error=str(error), definitive_unavailable=True)
    except Exception as error:
        packet.update(status="delivery_failed", error=str(error))
    with task_lock(folder):
        latest = json.loads(path.read_bytes())
        if latest.get("ticket_id") != ticket_id or latest.get("status") == "received":
            packet = latest
        else:
            write_packet(path, packet)
    return packet


def acknowledge(folder, run_id, ticket_id, thread_id):
    path = folder / "codex-trigger.json"
    if not thread_id:
        raise ValueError("当前环境没有 Codex 对话标识，不能确认接收")
    from t1_chat_task import task_lock
    with task_lock(folder):
        packet = json.loads(path.read_bytes())
        if packet["run_id"] != run_id or packet["ticket_id"] != ticket_id:
            raise ValueError("接收回执不属于这次工作台请求")
        expected = (packet.get("target") or {}).get("thread_id")
        if packet["operation"] == "control" and not expected:
            raise ValueError("工作台未确定本次控制的目标对话")
        if expected and expected != thread_id:
            raise ValueError("接收回执来自其他对话，不属于按钮点击时的目标")
        if packet.get("received_thread_id") and packet["received_thread_id"] != thread_id:
            raise ValueError("这次请求已经由另一个对话确认接收")
        if packet.get("status") == "received":
            return packet
        packet.update(status="received", received_thread_id=thread_id, received_ns=time.time_ns())
        write_packet(path, packet)
        if packet["operation"] == "trigger":
            write_packet(folder / "terminal.json", {"status": "trigger_verified", "run_id": run_id,
                "received_thread_id": thread_id, "source": "desktop_chat_acknowledgement",
                "motion_commands_sent": False})
    return packet


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("inspect")
    ack = commands.add_parser("acknowledge")
    ack.add_argument("run_id")
    ack.add_argument("--ticket", required=True)
    args = parser.parse_args()
    if args.action == "inspect":
        result = capture_target()
    else:
        if not SESSION_ID.fullmatch(args.run_id):
            parser.error("无效的运行编号")
        result = acknowledge(ROOT / "runs" / f"dialogue_{args.run_id}", args.run_id,
                             args.ticket, os.getenv("CODEX_THREAD_ID"))
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
