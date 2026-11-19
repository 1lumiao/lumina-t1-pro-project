"""Windows workbench for the T1 board's one-demonstration workflow."""

import argparse
import json
import os
import queue
import threading
import time
import tkinter as tk
from uuid import uuid4
from tkinter import filedialog, messagebox, ttk

from t1_agent_remote import (ACTIVE, ACTIVE_RUN, ROOT, cancel_teaching, close_teaching, finish_teaching,
                             new_session_id, recall_teaching, relearn_teaching, resume_teaching_run,
                             run_teaching, start_teaching, mark_teaching_node)
from lumina.t1_teaching_capture import SESSION_ID
from ssh_readonly import save
from t1_map_workbench import MapWorkbench
from t1_control import control_request, folder_for, prepare_live, run_status
from lumina.t1_action_session import TERMINAL
from t1_workbench_status import read as read_record, view as task_view


RESTORE = ACTIVE.with_name("workbench-restore.json")
LAST_VIEW = ACTIVE.with_name("workbench-last-run.json")
LAST_CONTROL = ACTIVE.with_name("workbench-last-control.json")
CONTROL_STATUS = {"awaiting_codex": "等待当前对话接收", "chat_received": "当前对话已接收",
                  "awaiting_decision": "等待 Codex 决策", "tool_received": "固定工具已接收",
                  "executing": "执行中", "revising": "正在停止旧动作，等待停稳后修改",
                  "stopping": "已请求停止，等待反馈", "cancelled": "已取消", "completed": "任务完成",
                  "connecting": "正在连接元仔", "feedback_lost": "执行会话暂失回传", "failed": "执行失败", "stop_unconfirmed": "停稳未确认", "interrupted": "执行会话中断"}


class BoardWorkbench:
    def __init__(self, root):
        self.root = root
        self.job = None
        self.run_id = json.loads(ACTIVE_RUN.read_bytes())["session"] if ACTIVE_RUN.is_file() else None
        if self.run_id is None:
            self.run_id = read_record(ACTIVE.with_name("pending-codex.json")).get("run_id")
        self.last_run = None
        self.restored = None
        self.selected_result = None
        self.view_run_id = read_record(LAST_VIEW).get("run_id")
        self.next_details_refresh = 0
        self.control_run = read_record(LAST_CONTROL).get("run_id")
        self.control_busy = False
        self.control_stopping = False
        self.control_error = ""
        self.events = queue.Queue()
        self.cue = tk.StringVar()
        self.notes = tk.StringVar()
        self.external = tk.StringVar()
        self.listen = tk.BooleanVar(value=True)
        if RESTORE.is_file():
            preference = json.loads(RESTORE.read_bytes()).get('listen')
            if type(preference) is bool:
                self.listen.set(preference)
        self.node_kind = tk.StringVar(value='自动识别')
        self.node_label = tk.StringVar()
        self.status = tk.StringVar(value="填召回词并开始示教，等显示录制已开始后再走。按关键场景分阶段学习。")
        root.title("Lumina · 元仔一次示教")
        root.geometry("1180x820")
        root.minsize(1040, 700)
        root.protocol("WM_DELETE_WINDOW", self.close)

        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True)
        panel = ttk.Frame(tabs, padding=16)
        map_panel = ttk.Frame(tabs)
        details_panel = ttk.Frame(tabs, padding=18)
        tabs.add(panel, text="一次示教")
        tabs.add(map_panel, text="地图导航")
        self.control_panel = ttk.Frame(tabs, padding=18)
        tabs.add(self.control_panel, text="Codex 控制")
        tabs.add(details_panel, text="任务与回执")
        self.details_panel = details_panel
        self.tabs, self.teaching_panel, self.map_panel = tabs, panel, map_panel
        self.teaching_map_version = None
        panel.columnconfigure(1, weight=1)
        panel.rowconfigure(9, weight=1)
        ttk.Label(panel, text="元仔一次示教", font=("Microsoft YaHei UI", 17, "bold")).grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 12))
        model_label = "推理：Codex 对话 · 执行：原厂工具"
        ttk.Label(panel, text=model_label).grid(
            row=0, column=1, sticky='e', padx=(0, 8), pady=(0, 12))
        for row, label, value in ((1, "召回词", self.cue), (2, "意图补充（可选）", self.notes),
                                  (3, "第三人视频（可选）", self.external)):
            ttk.Label(panel, text=label).grid(row=row, column=0, sticky="w", pady=5, padx=(0, 12))
            ttk.Entry(panel, textvariable=value).grid(row=row, column=1, sticky="ew", pady=5)
        ttk.Button(panel, text="选文件", command=self.choose_video).grid(row=3, column=2, padx=(8, 0))
        ttk.Button(panel, text="地图工作台", command=self.open_maps).grid(
            row=0, column=2, sticky="e", pady=(0, 12))
        self.buttons = {}
        for row, entries in (
            (4, (("restore", "载入上次示教", self.restore_last), ("play", "播放示教回放", self.play_demo),
                 ("clear", "使用其他任务", self.clear_restore))),
            (5, (("start", "开始示教", self.start), ("finish", "结束并学习", self.finish),
                 ("abandon", "结束且保留记录", self.abandon), ("recall", "查看已学任务", self.recall),
                 ("resume", "继续查看", self.resume), ("relearn", "用原录制重学", self.relearn))),
            (6, (("preview", "预览停靠位姿", lambda: self.run(False)), ("execute", "运行测试", lambda: self.run(True)),
                 ("stop", "停止测试", self.stop), ("folder", "打开结果", self.open_result))),
        ):
            toolbar = ttk.Frame(panel)
            toolbar.grid(row=row, column=0, columnspan=3, sticky="ew", pady=(8, 0))
            for key, label, handler in entries:
                button = ttk.Button(toolbar, text=label, command=handler)
                button.pack(side="left", padx=(0, 7))
                self.buttons[key] = button
            if row == 6:
                ttk.Checkbutton(toolbar, text="等待说出召回词", variable=self.listen).pack(side="left")
        node_bar = ttk.Frame(panel)
        node_bar.grid(row=7, column=0, columnspan=3, sticky='ew', pady=(8, 0))
        ttk.Label(node_bar, text='示教节点（可选）').pack(side='left')
        ttk.Combobox(node_bar, textvariable=self.node_kind, values=('自动识别', '导航交界', '技能交界'),
                     state='readonly', width=10).pack(side='left', padx=6)
        ttk.Entry(node_bar, textvariable=self.node_label, width=28).pack(side='left', padx=6)
        self.buttons['node'] = ttk.Button(node_bar, text='记录当前节点', command=self.mark_node)
        self.buttons['node'].pack(side='left')
        self.compact_summary = tk.StringVar(value="尚未启动任务")
        self.compact_detail = tk.StringVar(value="按钮会把请求发送到点击时打开的 Codex 对话")
        card = ttk.LabelFrame(panel, text="当前任务", padding=(10, 7))
        card.grid(row=8, column=0, columnspan=3, sticky="ew", pady=(10, 0))
        card.columnconfigure(0, weight=1)
        ttk.Label(card, textvariable=self.compact_summary, font=("Microsoft YaHei UI", 10, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(card, textvariable=self.compact_detail, wraplength=880).grid(row=1, column=0, sticky="w", pady=(4, 0))
        ttk.Button(card, text="任务详情", command=lambda: self.tabs.select(details_panel)).grid(row=0, column=1, rowspan=2, padx=(12, 0))
        self.detail_values = {}
        fields = [("task", "任务／召回词"), ("mode", "本次操作"), ("run_id", "运行编号"),
                  ("selected_version", "工作台选中版本"), ("actual_version", "板端实际运行版本"),
                  ("map", "任务地图"), ("status", "实际状态"), ("stage", "当前阶段"),
                  ("delivery", "按钮消息投递"), ("conversation", "实际接收对话"), ("decision", "最近模型决策"),
                  ("model", "对话界面模型"),
                  ("cancel", "取消回执"), ("stop", "停稳回执"), ("localization", "定位异常"),
                  ("freshness", "板端回传时间"), ("folder", "电脑保存位置"), ("error", "待处理问题")]
        details_panel.columnconfigure(1, weight=1)
        ttk.Label(details_panel, text="任务与实际回执", font=("Microsoft YaHei UI", 17, "bold")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))
        for row, (key, label) in enumerate(fields, 1):
            value = self.detail_values[key] = tk.StringVar(value="—")
            ttk.Label(details_panel, text=label).grid(row=row, column=0, sticky="w", padx=(0, 18), pady=4)
            ttk.Entry(details_panel, textvariable=value, state="readonly").grid(row=row, column=1, sticky="ew", pady=4)
        actions = ttk.Frame(details_panel)
        actions.grid(row=len(fields)+1, column=0, columnspan=2, sticky="w", pady=(12, 6))
        ttk.Button(actions, text="复制运行编号", command=lambda: self.copy_detail("run_id")).pack(side="left", padx=(0, 8))
        self.buttons["retry_send"] = ttk.Button(actions, text="重试发送到当前对话", command=self.retry_codex)
        self.buttons["retry_send"].pack(side="left", padx=(0, 8))
        self.buttons["trigger"] = ttk.Button(actions, text="验证对话触发（不连接元仔）", command=self.verify_trigger)
        self.buttons["trigger"].pack(side="left")
        ttk.Label(details_panel, text="点击学习／测试后自动发送到当时打开的 Codex 对话。对话忙碌时先排队；收到确认后显示其真实编号。", wraplength=1040).grid(
            row=len(fields)+2, column=0, columnspan=2, sticky="w", pady=(6, 0))
        self.output = tk.Text(panel, state="disabled", wrap="word", font=("Microsoft YaHei UI", 10),
                              padx=10, pady=10)
        self.output.grid(row=9, column=0, columnspan=3, sticky="nsew", pady=(12, 0))
        ttk.Label(panel, textvariable=self.status, wraplength=760).grid(
            row=10, column=0, columnspan=3, sticky="w", pady=(10, 0))
        self.map_navigation = MapWorkbench(map_panel, can_start_navigation=self.can_start_navigation,
                                           navigation_changed=self.refresh, teach_on_map=self.choose_teaching_map)
        self.setup_control()
        self.tabs.bind("<<NotebookTabChanged>>", self.refresh_map_tab)
        if ACTIVE.is_file():
            self.status.set("有待结束的示教。可检查录制状态，或结束后学习。")
        elif self.run_id:
            self.status.set("有一趟板端运行待查看。连回元仔后点「继续查看」。")
        elif RESTORE.is_file():
            self.restore_last()
        self.refresh()
        self.root.after(100, self.poll)

    def setup_control(self):
        panel = self.control_panel
        panel.columnconfigure(1, weight=1)
        self.control_text = tk.StringVar()
        ttk.Label(panel, text="给元仔的指令").grid(row=0, column=0, sticky="w", padx=(0, 12))
        ttk.Entry(panel, textvariable=self.control_text).grid(row=0, column=1, columnspan=2, sticky="ew")
        actions = ttk.Frame(panel)
        actions.grid(row=1, column=0, columnspan=3, sticky="w", pady=10)
        self.control_buttons = {}
        for key, label, callback in (
            ("start", "发送给元仔（真机）", self.send_control),
            ("modify", "修改当前指令", lambda: self.edit_control("modify")),
            ("stop", "停止当前指令", lambda: self.edit_control("stop")),
            ("retry", "重试投递", self.retry_control),
        ):
            button = ttk.Button(actions, text=label, command=callback)
            button.pack(side="left", padx=(0, 8))
            self.control_buttons[key] = button
        self.control_labels = {}
        labels = ("运行／修订号", "当前指令", "对话投递／接收", "当前阶段", "执行工具／模型理由",
                  "动作反馈", "底盘位置与反馈时间", "关节反馈", "取消与停稳", "待处理问题")
        for row, label in enumerate(labels, 2):
            value = self.control_labels[label] = tk.StringVar(value="—")
            ttk.Label(panel, text=label).grid(row=row, column=0, sticky="nw", padx=(0, 14), pady=5)
            ttk.Label(panel, textvariable=value, wraplength=800).grid(row=row, column=1, columnspan=2, sticky="w", pady=5)

    def send_control(self):
        cue = self.control_text.get().strip()
        if not cue:
            self.control_error = "请填写要交给当前 Codex 的指令"
            return
        self.control_error = ""
        self.launch("control", lambda: prepare_live(cue), notify_codex=True)

    def retry_control(self):
        from t1_codex_trigger import trigger
        run_id = self.control_run
        if run_id:
            self.control_error = ""
            self.launch("control_retry", lambda: trigger(folder_for(run_id), run_id, "control"))

    def edit_control(self, action):
        run_id, cue = self.control_run, self.control_text.get().strip()
        if not run_id:
            return
        if action == "modify" and not cue:
            self.control_error = "请把修改后的完整指令填在输入框"
            return
        self.control_error = ""
        command = {"action": action, "id": uuid4().hex}
        if action == "modify":
            command["cue"] = cue
            self.control_busy = True
            job = "control_update"
        else:
            self.control_stopping = True
            job = "control_stop"
        self.launch(job, lambda: control_request(run_id, command), auxiliary=True)

    def update_control(self):
        state, delivery = {}, {}
        if self.control_run:
            try:
                folder = folder_for(self.control_run)
                state = run_status(folder)
                if state.get("mode") == "live":
                    delivery = read_record(folder / "codex-trigger.json")
                else:
                    state, self.control_run = {}, None
            except ValueError:
                self.control_run = None
        status = state.get("status")
        active = state.get("active") or state.get("last_action") or {}
        feedback = state.get("feedback") or {}
        stop = (state.get("last_action") or {}).get("stop_confirmed")
        if state.get("active") and status in ("tool_received", "executing", "revising", "stopping"):
            stop = None
        pose = feedback.get("odom_pose")
        observation = feedback.get("observation") or {}
        map_pose = observation.get("pose_at_image")
        map_position = (f" · 观察时地图 x {map_pose['x_m']:.3f} m、y {map_pose['y_m']:.3f} m"
                        if map_pose else " · 无有效同帧地图定位" if observation else "")
        joint = feedback.get("joint_feedback") or {}
        joint_count = len(joint.get("joints", {}))
        stamp = state.get("received_ns")
        age = max(0., (time.time_ns() - stamp) / 1e9) if stamp else None
        stopped = ("已停稳（回执确认）" if stop is True else "停稳未确认" if stop is False else
                   "执行尚未启动，已取消" if state.get("no_execution_started") else "尚无停稳回执")
        received = delivery.get("received_thread_id")
        target = delivery.get("target") or {}
        tool = active.get("tool")
        fraction = feedback.get("fraction")
        phases = {"accepted": "已接收", "executing": "执行中", "confirming_stop": "核对停稳"}
        outcomes = {"interrupted": "指令已中止", "failed": "动作失败", "verified": "动作已核验", "unverified": "未核验完成"}
        revision = state.get("revision")
        cue = state.get("cue")
        if state.get("pending_revision"):
            cue += " → " + state["pending_revision"]
        values = (
            f"{self.control_run} · 修订 {revision or '—'}" if self.control_run else "—",
            cue or "—",
            f"已接收 · {received}" if received else {
                "prepared": "正在投递", "submitted": f"已入队 · {target.get('title', 'Codex')}",
                "delivery_failed": "投递失败", "delivery_unknown": "投递结果待核对",
            }.get(delivery.get("status"), "—"),
            CONTROL_STATUS.get(status, "—"),
            f"{tool} · {active.get('reason') or '—'}" if tool else "—",
            (" · ".join(filter(None, (phases.get(active.get("phase")), outcomes.get(active.get("status")),
                f"进度 {fraction:.0%}" if fraction is not None else "",
                f"下发帧 {feedback['motion_frames']}" if "motion_frames" in feedback else ""))) or "—"),
            (f"里程计 x {pose[0]:.3f} m · y {pose[1]:.3f} m · yaw {pose[2]:.3f} rad" if pose else "尚无有效里程计")
                + map_position
                + (f" · 本机接收 {age:.1f} 秒前" if age is not None else ""),
            (f"{joint['source']} · 源时间 {joint['source_ns']} · 接收 {joint['received_ns']}" if joint else
                "尚无关节样本")
                + (f" · {joint_count} 个关节" if joint_count else "")
                + (" · 上肢反馈就绪" if feedback.get("upper_ready") else " · 上肢反馈未就绪" if feedback else ""),
            ("已请求停止 · " if state.get("cancel_requested") else "") + stopped,
            self.control_error or delivery.get("error") or state.get("error") or active.get("stop_error")
                or (active.get("error") if active.get("status") == "failed" else "")
                or (active.get("result") or {}).get("blocked") or feedback.get("state_error") or feedback.get("joint_error") or "—",
        )
        for field, value in zip(self.control_labels.values(), values):
            field.set(value)
        in_progress = bool(status and status not in TERMINAL)
        nav = getattr(self, "map_navigation", None)
        ready = self.job is None and self.run_id is None and not ACTIVE.is_file() and not (nav and nav.nav_run)
        for key, enabled in (
            ("start", ready and not in_progress), ("stop", in_progress and status != "stopping" and not self.control_stopping),
            ("modify", status in ("awaiting_decision", "tool_received", "executing", "revising")
             and not self.control_busy and not self.control_stopping),
            ("retry", ready and in_progress and delivery.get("status") == "delivery_failed"),
        ):
            self.control_buttons[key].configure(state="normal" if enabled else "disabled")

    def open_maps(self):
        from t1_map_workbench import open_workbench
        if getattr(self, "maps_window", None) and self.maps_window.winfo_exists():
            self.maps_window.lift()
        else:
            self.maps_window = open_workbench(self.root)

    def refresh_map_tab(self, event):
        if self.tabs.select() == str(self.map_panel):
            self.map_navigation.guard(self.map_navigation.refresh)

    def refresh(self):
        active = ACTIVE.is_file()
        pending = ACTIVE.with_name("pending-codex.json").is_file()
        idle = self.job is None
        navigation = getattr(self, "map_navigation", None)
        navigating = navigation is not None and navigation.nav_run is not None
        self.buttons["start"].configure(text="检查录制" if active else "开始示教")
        available = idle and not active and not pending and self.run_id is None and not navigating
        allowed = {"start": idle and not pending and self.run_id is None and not navigating, "finish": idle and active, "abandon": idle and active,
                   'node': idle and active,
                   "recall": idle, "preview": available, "execute": available, "resume": idle and (ACTIVE_RUN.is_file() or pending),
                   "stop": self.run_id is not None, "folder": self.last_run is not None, "relearn": available,
                   "restore": available and RESTORE.is_file(), "clear": available and self.restored is not None,
                   "play": self.restored is not None and self.restored["video"].is_file()}
        allowed.update(trigger=idle and self.run_id is None and not active,
                       retry_send=idle and getattr(self, "retry_allowed", False))
        for key, button in self.buttons.items():
            button.configure(state="normal" if allowed[key] else "disabled")
        self.update_task_details()

    def copy_detail(self, key):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.detail_values[key].get())

    def update_task_details(self):
        pending = read_record(ACTIVE.with_name("pending-codex.json"))
        run_id = self.run_id or pending.get("run_id") or self.view_run_id
        if not run_id or not SESSION_ID.fullmatch(run_id):
            if self.restored or self.selected_result:
                result = self.restored["result"] if self.restored else self.selected_result
                self.compact_summary.set(f"{result['task']['title']} · 已选版本 {result['version']} · 尚未启动")
                self.detail_values["task"].set(result["task"]["title"])
                self.detail_values["selected_version"].set("版本 " + str(result["version"]))
            return
        self.view_run_id = run_id
        values = task_view(ROOT / "runs" / ("dialogue_" + run_id), self.restored["result"] if self.restored else self.selected_result)
        for key, var in self.detail_values.items():
            var.set(values[key])
        self.compact_summary.set(f"{values['task']} · {values['mode']} · {values['status']}")
        self.compact_detail.set(f"{run_id}\n{values['delivery']} · {values['conversation']}")
        self.retry_allowed = values["retry_allowed"]
        self.buttons["retry_send"].configure(state="normal" if self.job is None and self.retry_allowed else "disabled")

    def verify_trigger(self):
        session = new_session_id()
        folder = ROOT / "runs" / ("dialogue_" + session)
        folder.mkdir(exist_ok=True)
        save(folder / "request.json", {"run_id": session, "operation": "verification", "cue": "对话投递验证", "execute": False})
        self.launch("trigger", lambda: {"status": "awaiting_codex", "run_id": session, "windows_run": str(folder)}, notify_codex=True)

    def retry_codex(self):
        from t1_codex_trigger import trigger
        session = self.view_run_id
        if session and self.retry_allowed:
            folder = ROOT / "runs" / ("dialogue_" + session)
            operation = read_record(folder / "codex-trigger.json").get("operation", "run")
            self.launch("retry_send", lambda: trigger(folder, session, operation, verification=operation == "trigger"))

    def can_start_navigation(self):
        return (self.job is None and self.run_id is None and not ACTIVE.is_file() and not ACTIVE_RUN.is_file()
                and not ACTIVE.with_name("pending-codex.json").is_file())

    def log(self, text):
        self.output.configure(state="normal")
        self.output.insert("end", str(text) + "\n")
        self.output.see("end")
        self.output.configure(state="disabled")

    def choose_video(self):
        path = filedialog.askopenfilename(title="选择同一次示教的第三人视频")
        if path:
            self.external.set(path)

    def restore_last(self):
        try:
            preset = json.loads(RESTORE.read_bytes())
            task_session = preset["task_session"]
            if not SESSION_ID.fullmatch(task_session):
                raise ValueError("已保存任务编号无效")
            result_dir = ROOT / "runs" / f"board_{task_session}"
            result = json.loads((result_dir / "result.json").read_bytes())
            source_session = result["source_session_id"]
            if not SESSION_ID.fullmatch(source_session):
                raise ValueError("原示教编号无效")
            cue = json.loads((result_dir / "learning-source.json").read_bytes())["cue"]
        except (OSError, ValueError, KeyError) as error:
            self.status.set(f"无法载入上次示教：{error}")
            return
        self.restored = {"task_session": task_session, "result": result, "cue": cue,
                         "video": ROOT / "runs" / f"board_{source_session}" / "teaching-replay.mp4"}
        corrected = self.restored['video'].with_name('teaching-replay-color-corrected.mp4')
        receipt = corrected.with_suffix('.json')
        if corrected.is_file() and receipt.is_file():
            info = json.loads(receipt.read_bytes())
            if info.get('source_session_id') == source_session and info.get('color_revision') == 2:
                self.restored['video'] = corrected
        self.last_run = result_dir
        if not self.cue.get().strip():
            self.cue.set(cue)
        self.show_task(result["task"], result["version"])
        self.status.set("已载入上次示教。可改填本次召回词，再点「运行测试」。")
        self.refresh()

    def clear_restore(self):
        self.restored = None
        self.selected_result = None
        self.root.title("Lumina · 元仔一次示教")
        self.status.set("可按召回词查看或运行其他已学任务。")
        self.refresh()

    def play_demo(self):
        if self.restored:
            os.startfile(self.restored["video"])

    def launch(self, job, action, *, auxiliary=False, notify_codex=False):
        if not auxiliary:
            self.job = job
            self.refresh()

        def work():
            try:
                target = None
                target_error = None
                if notify_codex:
                    from t1_codex_trigger import capture_target, trigger
                    try:
                        target = capture_target()
                    except Exception as error:
                        target_error = str(error)
                result = action()
                if notify_codex and result.get("status") == "awaiting_codex":
                    session = result["run_id"]
                    folder = ROOT / "runs" / ("dialogue_" + session)
                    save(LAST_CONTROL if job == "control" else LAST_VIEW, {"run_id": session, "operation": job})
                    if target_error:
                        result["codex_trigger"] = {"run_id": session, "operation": job, "status": "delivery_failed", "error": target_error}
                        save(folder / "codex-trigger.json", result["codex_trigger"])
                    else:
                        result["codex_trigger"] = trigger(folder, session, job, target, verification=job == "trigger")
                self.events.put(("done", job, result))
            except Exception as error:
                self.events.put(("error", job, str(error)))

        threading.Thread(target=work, daemon=True).start()

    def need_cue(self):
        cue = self.cue.get().strip()
        if not cue:
            self.status.set("先填写一个容易说清的召回词，例如「走到窗边」。")
        return cue

    def choose_teaching_map(self):
        row = self.map_navigation.row
        if not row or not self.can_start_navigation():
            self.map_navigation.action_error.set("先选择已有地图并结束当前任务")
            return
        self.teaching_map_version = row["id"]
        self.tabs.select(self.teaching_panel)
        self.status.set(f"已选择地图 {row['metadata']['map_id']} / {row['id'][:6]}。填召回词后点「开始示教」。")

    def start(self):
        if not ACTIVE.is_file() and not self.need_cue():
            return
        site_map = None
        if self.teaching_map_version and not ACTIVE.is_file():
            try:
                site_map = self.map_navigation.teaching_identity(self.teaching_map_version)
            except (OSError, ValueError) as error:
                self.status.set(str(error))
                return
        self.restored = None
        self.status.set("正在准备机载录像和动作记录…")

        def record():
            session = json.loads(ACTIVE.read_bytes())["session"] if ACTIVE.is_file() else new_session_id()
            return start_teaching(session, site_map=site_map)

        self.launch("start", record)

    def finish(self):
        cue = self.need_cue()
        if cue:
            notes, external = self.notes.get(), self.external.get().strip()
            self.status.set("正在保存录像并学习阶段、关键场景和动作顺序…")
            self.launch("finish", lambda: finish_teaching(cue, notes, external), notify_codex=True)

    def mark_node(self):
        kind = {'自动识别': 'auto', '导航交界': 'navigation', '技能交界': 'skill'}[self.node_kind.get()]
        label = self.node_label.get()
        self.launch('node', lambda: mark_teaching_node(kind, label))

    def abandon(self):
        self.status.set("正在结束采集并保留板端原始记录…")
        self.launch("abandon", close_teaching)

    def relearn(self):
        cue = self.restored["cue"] if self.restored else self.need_cue()
        if cue:
            self.cue.set(cue)
            session = new_session_id()
            self.status.set("正在用原录制重新学习停靠位置和到点朝向…")
            self.launch("relearn", lambda: relearn_teaching(cue, session), notify_codex=True)

    def recall(self):
        self.sync_restore()
        if self.restored:
            result = self.restored["result"]
            self.show_task(result["task"], result["version"])
            return
        cue = self.need_cue()
        if cue:
            self.status.set("正在从板端记忆召回…")
            self.launch("recall", lambda: recall_teaching(cue))

    def run(self, execute):
        self.sync_restore()
        cue = self.need_cue()
        if not cue:
            return
        mapped = bool(self.restored and self.restored["result"].get("teaching_map", {}).get("navigation_ready"))
        readiness = ("确认元仔已在本次示教的二维地图中正确定位，现场具备本次任务所需条件，且你可以停机。" if mapped else
                     "确认元仔已回到示教起点，现场具备本次示教任务所需条件，且你可以停机。")
        if execute and not messagebox.askokcancel("启动真机测试", readiness):
            return
        listen = self.listen.get()
        task_session = self.restored["task_session"] if self.restored else None
        self.run_id = session_id = new_session_id()
        self.status.set("正在连接元仔…")
        self.launch("run", lambda: run_teaching(
            cue, session_id, listen=listen, execute=execute, task_session=task_session,
            on_event=lambda event: self.events.put(("event", "run", event))), notify_codex=True)

    def sync_restore(self):
        """Refresh a restored demonstration when its selected revision changes."""
        if self.restored and RESTORE.is_file():
            preset = json.loads(RESTORE.read_bytes())
            if preset["task_session"] != self.restored["task_session"]:
                self.restore_last()

    def stop(self):
        session_id = self.run_id
        if session_id:
            self.status.set("正在发出停止请求…")
            self.launch("stop", lambda: cancel_teaching(session_id), auxiliary=True)

    def resume(self):
        self.status.set("正在重新连接并查看板端运行…")
        self.launch("run", lambda: resume_teaching_run(
            on_event=lambda event: self.events.put(("event", "run", event))))

    def open_result(self):
        if self.last_run:
            os.startfile(self.last_run)

    def close(self):
        self.map_navigation.remote.close()
        self.root.destroy()

    def show_task(self, task, version):
        self.selected_result = {"task": task, "version": version}
        self.root.title(f"Lumina · 元仔一次示教 · 已选版本 {version}")
        self.log(f"已学版本 {version} · {task['title']}\n目标  {task['goal']}")
        for index, step in enumerate(task["steps"], 1):
            instruction = step["vln_instruction"] or step["action"]
            self.log(f"{index}. {instruction}")
            for part in step.get("route", []):
                evidence = "、".join(part["evidence"])
                self.log(f"   · {part['direction']}｜{part['landmark']}｜{part['instruction']} [{evidence}]")
            self.log(f"   完成条件  {step['success_condition']}")
            if step.get('stage'):
                stage = step['stage']
                self.log(f"   阶段类型  {'VLN 导航' if step['kind'] == 'navigation' else '技能 · ' + step['kind']}")
                self.log(f"   开始条件  {stage['entry_condition']} [{'、'.join(stage['entry_evidence'])}]")
                self.log(f"   结束证据  {'、'.join(stage['exit_evidence'])}")
                self.log(f"   执行说明  {stage['execution_instruction']}")
            if step.get("arrival_heading"):
                self.log(f"   到点朝向  {step['arrival_heading']}")
        if task["uncertainties"]:
            self.log("待核实  " + "；".join(task["uncertainties"]))

    def poll(self):
        if time.monotonic() >= self.next_details_refresh:
            self.update_task_details()
            self.update_control()
            self.next_details_refresh = time.monotonic() + .5
        marker = ACTIVE.with_name("pending-codex.json")
        if marker.is_file():
            try:
                pending = json.loads(marker.read_bytes())
                folder = ROOT / "runs" / ("dialogue_" + pending["run_id"])
                progress = folder / "dialogue-progress.json"
                if progress.is_file():
                    current = json.loads(progress.read_bytes())
                    if current.get("updated_ns") != getattr(self, "dialogue_progress_ns", None):
                        self.dialogue_progress_ns = current["updated_ns"]
                        for event in current.get("events", []):
                            self.events.put(("event", "run", event))
                        if current["status"] == "decision_required":
                            label = {"learning": "解析示教", "decision": "判断下一步", "stage-check": "核对阶段",
                                     "goal-check": "核对目标", "map-navigation": "选择导航目标",
                                     "grounding-boxes": "定位操作目标", "grounding-visibility": "识别当前目标"}
                            self.status.set("正在等待当前 Codex 对话 · " + label.get(current.get("stage"), "分析观察"))
                terminal = folder / "terminal.json"
                if terminal.is_file():
                    result = json.loads(terminal.read_bytes())
                    marker.unlink()
                    self.run_id = None
                    self.events.put(("done", "finish" if pending["operation"] == "learning" else "run", result))
            except (OSError, ValueError, KeyError):
                pass
        try:
            while True:
                kind, job, result = self.events.get_nowait()
                if kind == "event":
                    event = result["event"]
                    if event == "voice_armed":
                        self.status.set(f"请在 90 秒内说「{result['cue']}」。")
                    elif event == "voice_recalled":
                        self.status.set(f"语音已召回「{result['text']}」。")
                    elif event == "task_selected":
                        self.root.title(f"Lumina · 元仔一次示教 · 本次运行版本 {result['version']}")
                        self.log(f"本次运行版本 {result['version']} · {result['session_id']}")
                    elif event == "camera_health":
                        labels = {"checking": "检查机载图像", "restarting_hal_camera": "自动恢复原厂相机",
                                  "restarting_percep": "自动恢复原厂感知", "waiting_for_frames": "等待恢复后的图像",
                                  "ready": "机载图像已就绪", "failed": "机载图像恢复未完成"}
                        self.status.set(labels.get(result["stage"], result["stage"]))
                        self.log(labels.get(result["stage"], result["stage"]))
                    elif event == "map_localized":
                        self.status.set('已在本次示教地图中定位，开始执行记录的路线。')
                        self.log('地图导航 · 已定位 · 地图 ' + result['map_id'])
                    elif event == "decision":
                        self.log(f"计划 · 步骤 {result['step']} · {result.get('action_id', '')} · {result['action_candidate']} · {result['reason']}")
                        intent = result.get("navigation_intent")
                        if intent:
                            self.log(f"   本段目标  {intent['target']} · 方式  {intent['strategy']}")
                            self.log(f"   到达后应看到  {intent['expected_view']}")
                        if result["action_candidate"] == "navigate_to_stop":
                            goal = result["parameters"]
                            selected = result.get("navigation_selection")
                            if selected:
                                self.log(f"   现场候选点  {selected['candidate_id']} · 可达路径 {selected['path_length_m']:.2f} m")
                            self.log(f"   目标位姿  前向 {goal['forward_m']:.2f} m · 左向 {goal['left_m']:.2f} m"
                                     f" · 相对航向 {goal['yaw_rad']:.2f} rad")
                    elif event == 'stage_check':
                        label = {'entry_pending': '正在确认起点', 'running': '起点已确认，阶段尚未完成', 'exit_confirmed': '阶段已完成'}[result['phase']]
                        self.status.set(f"阶段 {result['step']} · {label}")
                        mapped = result.get('verification_source') == 'factory_map_localization_and_ordered_navigation_receipts'
                        if mapped:
                            self.log(f"阶段 {result['step']} · 地图路线 {result['completed_waypoints']}/{result['total_waypoints']} · {label}")
                        else:
                            self.log(f"阶段 {result['step']} · {label} · 画面匹配 {result.get('matched_reference') or '未确定'}")
                        self.log(f"   {'当前定位' if mapped else '当前实景'}  {result['current_description']}")
                        scene = result.get('scene_memory_summary') or {}
                        if scene.get('label'):
                            visible = scene.get('association') in ('first_seen', 'same_target_visible')
                            self.log('   关键场景  ' + scene['label'] + (' · 当前可见' if visible else ' · 保留上次观察，等待重新关联'))
                        self.log(f"   核对结果  {result['reason']}")
                        for item in result['visible_evidence'] + result['conflicts']:
                            self.log('   · ' + item)
                        if not mapped and not result.get('exit_confirmed'):
                            self.log('   进度 · 后续根据实际动作和新画面确认完成；这不是禁止移动的提示。')
                    elif event == "navigation_segment":
                        end_x, end_y = result["end_xy"]
                        label = "目标位姿" if result["final"] else "局部续算点"
                        self.log(f"   {label} · {result['path_poses']} 个路径点 · "
                                 f"x {end_x:.2f} m · y {end_y:.2f} m · 朝向 {result['end_yaw_rad']:.2f} rad")
                    elif event == "motion_feedback":
                        if result.get('dispatched') is False:
                            binding = result.get('navigation_binding') or {}
                            reasons = binding.get('issues', []) + (binding.get('semantic_check') or {}).get('conflicts', [])
                            detail = '；'.join(str(item) for item in reasons) or result.get('reason', '查看动作反馈')
                            self.status.set('本次动作未下发：' + detail[:180])
                        self.log('实际回执 · ' + result.get('action_id', result.get('tool', ''))
                                 + (' · 未下发' if result.get('dispatched') is False else ' · 等待现场核验任务结果'))
                        self.log(json.dumps(result, ensure_ascii=False))
                        if result.get("failure_source") == "local_planner":
                            self.log("   本地规划结果  " + result.get("planner", {}).get("reason_text", "未找到路径"))
                        elif result.get("failure_source") == "factory_controller":
                            detail = result.get("controller_result", {})
                            for line in detail.get("navigation_log", {}).get("lines", []):
                                self.log("   原厂日志  " + line)
                    elif event == "connection_lost":
                        self.status.set("暂时断开，正在尝试重新查看。现场停机请使用原厂控制。")
                    elif event == "connection_restored":
                        self.status.set("已重新连接，正在同步原来的板端运行。")
                    elif event == 'step_completed':
                        self.log(f"第 {result['step']} 步完成 · {result['reason']}")
                    else:
                        self.log(json.dumps(result, ensure_ascii=False))
                    continue
                record = result if isinstance(result, dict) else {}
                if job in ("control", "control_retry", "control_update", "control_stop"):
                    if job in ("control", "control_retry"):
                        self.job = None
                        if job == "control" and record.get("run_id"):
                            self.control_run = record["run_id"]
                    elif job == "control_stop":
                        self.control_stopping = False
                    else:
                        self.control_busy = False
                    if kind == "error" or record.get("status") in ("rejected", "interrupted", "feedback_lost"):
                        self.control_error = record.get("error") or str(result)
                    self.refresh()
                    self.update_control()
                    continue
                if job == "run" and not ACTIVE_RUN.is_file() and record.get("status") != "awaiting_codex":
                    self.run_id = None
                if job != "stop":
                    self.job = None
                if record.get("run_id") and SESSION_ID.fullmatch(record["run_id"]):
                    self.view_run_id = record["run_id"]
                if record.get("codex_trigger"):
                    delivery = record["codex_trigger"]
                    self.log("对话投递 · " + delivery["status"] + (" · " + delivery["error"] if delivery.get("error") else ""))
                if kind == "error":
                    detail = str(result).strip().splitlines()
                    self.status.set("处理未完成：" + (detail[-1][:180] if detail else "查看下方错误记录"))
                    self.log(result)
                elif job in ("trigger", "retry_send"):
                    self.last_run = record.get("windows_run") or (str(ROOT / "runs" / ("dialogue_" + self.view_run_id)) if self.view_run_id else None)
                    delivery = record.get("codex_trigger") or record
                    self.status.set("已发送到当前打开的对话；对话忙碌时将排队处理。" if
                        delivery.get("status") in ("submitted", "received") else
                        "对话请求尚未送达，请在「任务与回执」查看原因。")
                elif job == "start":
                    self.status.set("录制已开始。走完示教路线并停稳后，点击「结束并学习」。")
                    if site := result.get("site_map"):
                        self.log(f"示教地图 {site['map_id']} / {site['version'][:6]} · 自动更新地图 · 同图记录位姿")
                    else:
                        self.log('导航方式 · 按阶段识别关键场景，结合现场画面执行')
                    self.log(f"实测关节来源  {result['joint_source']}")
                    if result.get('video'):
                        video = result['video']
                        self.log(f"连续视频目标 {video['target_fps']} fps · 编码 {video['target_bitrate']} · 原始分辨率，实测帧率在结束后保存")
                elif job == 'node':
                    self.log(f"已标记节点 · {result['kind']} · {result['label'] or '由学习识别具体动作'}")
                    self.status.set('节点已保存，继续示教。')
                elif job in ("finish", "relearn"):
                    self.last_run = result.get("windows_run")
                    if result["status"] == "awaiting_codex":
                        self.run_id = result["run_id"]
                        self.status.set("示教已保存，对话投递及学习状态见「任务与回执」。")
                        self.log(f"Codex 学习运行编号  {result['run_id']}")
                    elif result["status"] == "learned":
                        if result.get('source_session_id'):
                            session = result["run"].rsplit("/", 1)[-1]
                            save(RESTORE, {"task_session": session})
                            self.restore_last()
                        else:
                            self.restored = None
                            self.show_task(result["task"], result["version"])
                        alignment = result.get("time_alignment", {})
                        if alignment.get("quality") == "segment_only":
                            ms = alignment["uncertainty_ns"] / 1_000_000
                            self.log(f"两板时间不确定度约 {ms:.0f} ms。关节数据按动作时间段使用。")
                        if result.get('navigation_mode') == 'scene':
                            self.status.set('场景示教已学好。回到起点后可运行测试，按阶段识别地标并判断行走。')
                        elif result.get('teaching_map'):
                            self.status.set('示教、地图和转弯路线已保存。在本图内正确定位后可运行。'
                                            if result['teaching_map'].get('navigation_ready') else
                                            '示教与地图已保存，路线坐标尚未生成。')
                            self.log('对应地图 · ' + result['teaching_map']['map']['map_id'])
                        else:
                            self.status.set("学习已保存到板端。可关闭重开工作台，再召回或运行测试。")
                    else:
                        self.log(result.get("error", result["status"]))
                        detail = str(result.get("error", result["status"])).strip().splitlines()[-1]
                        self.status.set("学习未完成：" + detail[:160] + "。原始记录已保留，可重试。")
                elif job == "recall":
                    self.show_task(result["draft"]["task"], result["version"])
                    self.status.set("已从板端读取保存的任务版本。")
                elif job == "run":
                    self.last_run = result.get("windows_run")
                    self.log(json.dumps(result, ensure_ascii=False))
                    if result["status"] == "awaiting_codex":
                        self.run_id = result["run_id"]
                        self.status.set("任务已启动，对话接收及处理状态见「任务与回执」。")
                    elif result["status"] in ("blocked", "failed"):
                        step = f"第 {result['step']} 步" if result.get("step") else "启动"
                        self.status.set(f"{step}未完成。{result.get('error', '点击「打开结果」查看证据。')}")
                    else:
                        self.status.set("板端运行已结束。点击「打开结果」查看证据。")
                elif job == "stop":
                    self.status.set("板端已收到停止请求，等待本次运行退出。")
                else:
                    self.status.set("采集已结束，板端记录已保留。")
                self.refresh()
        except queue.Empty:
            self.root.after(100, self.poll)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    map_mode = parser.add_mutually_exclusive_group()
    map_mode.add_argument("--replay-navigation", help="Open the map tab with a recorded navigation-result.json")
    map_mode.add_argument("--connect-map", action="store_true", help="Open the map tab and connect to the robot")
    args = parser.parse_args()
    root = tk.Tk()
    ui = BoardWorkbench(root)
    if args.replay_navigation:
        ui.tabs.select(ui.map_panel)
        ui.map_navigation.guard(lambda: ui.map_navigation.start_chat_replay(args.replay_navigation))
    elif args.connect_map:
        ui.tabs.select(ui.map_panel)
        ui.map_navigation.connect()
    root.mainloop()


if __name__ == "__main__":
    main()
