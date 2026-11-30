"""Windows workbench for the T1 board's one-demonstration workflow."""

import argparse
import traceback
import json
import os
import re
from pathlib import Path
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
from lumina.t1_teaching_program import BOARD_RECEIPTS_POLICY, MAP_ARRIVAL_CONDITION, format_learning_gaps
from lumina.teaching_memory import normalize_cue
from ssh_readonly import save
from t1_map_workbench import MapWorkbench
from t1_control import control_request, folder_for, prepare_live, run_status, undelivered_control
from lumina.t1_action_session import TERMINAL
from t1_workbench_status import read as read_record, view as task_view
from t1_workbench_status import stop_receipt_pending
from windows_tk import create_root


RESTORE = ACTIVE.with_name("workbench-restore.json")
LAST_VIEW = ACTIVE.with_name("workbench-last-run.json")
LAST_CONTROL = ACTIVE.with_name("workbench-last-control.json")
LEARNING_RETRY = ACTIVE.with_name("workbench-learning-retry.json")
CONTROL_STATUS = {"awaiting_codex": "等待当前对话接收", "chat_received": "当前对话已接收",
                  "awaiting_decision": "等待 Codex 决策", "tool_received": "固定工具已接收",
                  "executing": "执行中", "revising": "正在停止旧动作，等待停稳后修改",
                  "finishing": "正在核对上肢约束解除",
                  "stopping": "已请求停止，等待反馈", "cancelled": "已取消", "completed": "任务完成",
                  "connecting": "正在连接元仔", "feedback_lost": "执行会话暂失回传", "failed": "执行失败", "stop_unconfirmed": "停稳未确认", "interrupted": "执行会话中断"}


class BoardWorkbench:
    def __init__(self, root):
        self.root = root
        ACTIVE.parent.mkdir(parents=True, exist_ok=True)
        self.job = None
        self.run_id = json.loads(ACTIVE_RUN.read_bytes())["session"] if ACTIVE_RUN.is_file() else None
        if self.run_id is None:
            self.run_id = read_record(ACTIVE.with_name("pending-codex.json")).get("run_id")
        self.last_run = None
        self.handoff_request = None
        self.handoff_submitting = False
        self.route_options = None
        self.last_program_exception = None
        self.restored = None
        self.replay_source = None
        self.selected_result = None
        self.view_run_id = read_record(LAST_VIEW).get("run_id")
        self.next_details_refresh = 0
        self.control_run = read_record(LAST_CONTROL).get("run_id")
        self.control_active = False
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
        model_label = "学习：Codex · 执行：示教程序与原厂工具"
        ttk.Label(panel, text=model_label).grid(
            row=0, column=1, sticky='e', padx=(0, 8), pady=(0, 12))
        for row, label, value in ((1, "召回词", self.cue), (2, "意图补充（可选）", self.notes),
                                  (3, "第三人视频（可选）", self.external)):
            ttk.Label(panel, text=label).grid(row=row, column=0, sticky="w", pady=5, padx=(0, 12))
            ttk.Entry(panel, textvariable=value).grid(row=row, column=1, sticky="ew", pady=5)
        ttk.Button(panel, text="选文件", command=self.choose_video).grid(row=3, column=2, padx=(8, 0))
        self.buttons = {}
        for row, entries in (
            (4, (("restore", "载入上次示教", self.restore_last), ("play", "播放示教回放", self.play_demo),
                 ("clear", "使用其他任务", self.clear_restore), ("program", "查看程序", self.show_program),
                 ("route", "设置本次路线", self.configure_route))),
            (5, (("start", "开始示教", self.start), ("finish", "结束并学习", self.finish),
                 ("abandon", "结束且保留记录", self.abandon), ("discard", "丢弃本次录制", self.discard),
                 ("recall", "查看已学任务", self.recall),
                 ("resume", "继续查看", self.resume), ("relearn", "用原录制重学", self.relearn))),
            (6, (("preview", "预览停靠位姿", lambda: self.run(False)), ("execute", "运行测试", lambda: self.run(True)),
                 ("stop", "停止测试", self.stop), ("folder", "打开结果", self.open_result),
                 ("handoff", "已挂稳并让开", self.confirm_handoff))),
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
        root.report_callback_exception = self.report_callback_exception
        self.setup_control()
        self.tabs.bind("<<NotebookTabChanged>>", self.refresh_map_tab)
        if self.run_id:
            self.status.set("有一趟板端运行待查看。连回元仔后点「继续查看」。")
        else:
            if RESTORE.is_file():
                self.restore_last()
            if ACTIVE.is_file():
                self.status.set("上次录制还没结束。可直接丢弃，或在「运行测试」时选择如何处理。")
        self.update_control()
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
        undelivered = False
        if self.control_run:
            try:
                folder = folder_for(self.control_run)
                state = run_status(folder)
                if state.get("mode") == "live":
                    delivery = read_record(folder / "codex-trigger.json")
                    undelivered = undelivered_control(folder, state, delivery)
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
        release = active.get("upper_release") or {}
        if release:
            stopped += " · 上肢约束已解除" if release["released"] else " · 上肢约束解除未确认"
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
            "未投递 · 可重试" if undelivered else CONTROL_STATUS.get(status, "—"),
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
                or release.get("error")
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
        blocks_navigation = in_progress and not undelivered
        if blocks_navigation != self.control_active:
            self.control_active = blocks_navigation
            self.refresh()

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
        teaching_ready = idle and not pending and self.run_id is None and not navigating and not self.control_active
        available = teaching_ready and not active
        retry = not active and bool(self.failed_learning_run())
        self.buttons["finish"].configure(text="重试上次学习" if retry else "结束并学习")
        allowed = {"start": teaching_ready, "finish": (idle and active) or (available and retry), "abandon": idle and active,
                   "discard": idle and active,
                   'node': idle and active,
                   "recall": idle, "preview": available, "execute": teaching_ready, "resume": idle and (ACTIVE_RUN.is_file() or pending),
                   "stop": self.run_id is not None or pending or ACTIVE_RUN.is_file(),
                   "folder": self.last_run is not None, "relearn": available,
                   "restore": available and RESTORE.is_file(), "clear": available and self.restored is not None,
                   "play": self.restored is not None and self.replay_source is None}
        allowed.update(trigger=idle and self.run_id is None and not active,
                       retry_send=idle and getattr(self, "retry_allowed", False), handoff=False,
                       program=self.restored is not None,
                       route=teaching_ready and bool(self.restored and
                             self.restored['result'].get('teaching_map', {}).get('navigation_ready')))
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
        if 'handoff' in self.buttons:
            request_id = values.get('handoff_confirmation_request_id')
            self.handoff_request = (run_id, request_id) if request_id and self.run_id == run_id else None
            label = {'delivery': '已取走并交付', 'verification': '确认观察结果'}.get(
                values.get('operator_confirmation'), '已挂稳并让开')
            self.buttons['handoff'].configure(text=label,
                state='normal' if self.handoff_request and not self.handoff_submitting else 'disabled')

    def confirm_handoff(self):
        if not self.handoff_request or self.handoff_submitting:
            return
        from t1_dialogue_relay import relay_request
        import t1_dialogue_remote

        run_id, request_id = self.handoff_request
        folder = ROOT / 'runs' / ('dialogue_' + run_id)
        self.handoff_submitting = True
        self.buttons['handoff'].configure(state='disabled')
        self.launch('handoff', lambda: relay_request(folder, run_id,
            {'action': 'confirm_handoff', 'request_id': request_id}, Path(t1_dialogue_remote.__file__)), auxiliary=True)

    def verify_trigger(self):
        session = new_session_id()
        folder = ROOT / "runs" / ("dialogue_" + session)
        folder.mkdir(parents=True, exist_ok=True)
        save(folder / "request.json", {"run_id": session, "operation": "verification", "cue": "对话投递验证", "execute": False})
        self.launch("trigger", lambda: {"status": "awaiting_codex", "run_id": session, "windows_run": str(folder)}, notify_codex=True)

    def retry_codex(self):
        from t1_codex_trigger import trigger
        session = self.view_run_id
        if session and self.retry_allowed:
            folder = ROOT / "runs" / ("dialogue_" + session)
            previous = read_record(folder / "codex-trigger.json")
            operation = previous.get("operation", "run")
            self.launch("retry_send", lambda: trigger(folder, session, operation, previous.get('target'),
                        verification=operation == "trigger", request_id=previous.get('request_id'), retry=True))

    def can_start_navigation(self):
        return (self.job is None and self.run_id is None and not ACTIVE.is_file() and not ACTIVE_RUN.is_file()
                and not ACTIVE.with_name("pending-codex.json").is_file() and not self.control_active)

    def log(self, text):
        self.output.configure(state="normal")
        self.output.insert("end", str(text) + "\n")
        self.output.see("end")
        self.output.configure(state="disabled")

    def choose_video(self):
        path = filedialog.askopenfilename(title="选择同一次示教的第三人视频")
        if path:
            self.external.set(path)

    def saved_program(self):
        if not self.restored:
            return None
        result = self.restored['result']
        if program := result.get('pyrua_program'):
            return program
        candidate = read_record(ROOT / 'configs' / 't1_task_execution.json').get(self.restored.get('task_session'), {})
        identity = result.get('teaching_map', {}).get('map', {})
        if (candidate.get('version'), candidate.get('map_id'), candidate.get('map_version')) == (
                result.get('version'), identity.get('map_id'), identity.get('version')):
            return candidate.get('program')
        return None

    def show_program(self):
        if program := self.saved_program():
            cells = '\n\n'.join(f'# 步骤 {number}\n{source}' for number, source in enumerate(program['cells'], 1))
            self.log(cells)
        else:
            self.status.set('此示教版本尚未保存 PyRUA 程序，可用原录制重学。')

    def configure_route(self):
        import io
        import math
        from zipfile import BadZipFile, ZipFile

        from PIL import Image, ImageTk
        from lumina.t1_map_extension import render_saved_layout
        from lumina.t1_map_workspace import Geometry, heading
        from lumina.t1_mapped_route import recover_recorded_waypoints
        from t1_map_workbench import align_costmap_layer

        result = self.restored['result']
        identity = result['teaching_map']['map']
        map_scope = {key: identity[key] for key in ('map_id', 'version')}
        session = self.restored['task_session']
        db = self.map_navigation.db
        try:
            row = db.read(identity['version'])
            if row['metadata']['map_id'] != identity['map_id']:
                raise ValueError('找不到本次示教绑定的地图')
            base = Geometry.factory(row['metadata'])
            artifact = row['artifact']
            verified, _ = db.read_layout_state(artifact)
            manual_map, manual_costs = db.read_grid_edits(artifact)
            geometry, png = render_saved_layout(row, verified | manual_map)
            with Image.open(io.BytesIO(png)) as saved:
                image = saved.convert('RGBA')
            snapshot = db.read_costmap_snapshots(artifact).get(('global', artifact))
            if snapshot:
                costmap_image = image.copy()
                layer = align_costmap_layer(snapshot[3], snapshot[2], geometry, geometry.width, geometry.height)
                costmap_image.alpha_composite(layer.convert('RGBA'))
        except (OSError, KeyError, ValueError) as error:
            self.status.set(str(error))
            return
        annotated = Image.new('RGBA', image.size)
        for (column, row_index), cost in manual_costs.items():
            if cost == 100:
                u, v = geometry.pixel(*base.world(column + .5, row_index + .5))
                if 0 <= u < geometry.width and 0 <= v < geometry.height:
                    annotated.putpixel((int(u), geometry.height - 1 - int(v)), (110, 46, 175, 210))
        image.alpha_composite(annotated)
        if snapshot:
            costmap_image.alpha_composite(annotated)
        landmarks = [item for item in row['visual']['landmarks'] if not item.get('review')]
        steps = result['task']['steps']
        navigation = {number: step for number, step in enumerate(steps, 1) if step['kind'] == 'navigation'}
        if not navigation:
            self.status.set('此示教版本没有可设置的地图导航步骤。')
            return
        final_number = max(navigation)
        can_replace = final_number == len(steps) or (
            final_number == len(steps) - 1 and steps[-1]['kind'] == 'interaction')
        saved_task = result
        if not saved_task.get('mapped_route'):
            try:
                with ZipFile(ROOT / 'runs' / f'board_{session}' / 'task.zip') as package:
                    saved_task = json.loads(package.read('task.json'))
            except (OSError, BadZipFile, KeyError, ValueError):
                pass
        taught = {}
        saved_route = saved_task.get('mapped_route') or {}
        if saved_route.get('map') == identity:
            setup = read_record(ROOT / 'configs' / 't1_task_execution.json').get(session, {})
            if (setup.get('route_evidence') and (setup.get('version'), setup.get('map_id'), setup.get('map_version'))
                    == (result['version'], identity['map_id'], identity['version'])):
                try:
                    saved_route = recover_recorded_waypoints(saved_route, saved_task['demonstration_telemetry'],
                                                             setup['route_evidence'])
                except (KeyError, ValueError) as error:
                    self.status.set(f'无法核对原示教途经点：{error}')
                    return
            taught = {stage['step']: stage['goals'] for stage in saved_route.get('stages', [])}
        prior = self.route_options
        previous = prior[1]['stages'] if prior and prior[0] == session and prior[1]['map'] == map_scope else {}
        vias = {number: list(previous.get(str(number), {}).get('via', [])) for number in navigation}
        destination = previous.get(str(final_number), {}).get('destination')

        window = tk.Toplevel(self.root)
        window.title('本次示教路线')
        window.transient(self.root)
        panel = ttk.Frame(window, padding=16)
        panel.pack(fill='both', expand=True)
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(1, weight=1)
        ttk.Label(panel, text=f"{row['name']} · 地图 {identity['map_id']} · 版本 {identity['version']}").grid(
            row=0, column=0, sticky='w', pady=(0, 8))
        show_costmap = tk.BooleanVar(window, value=bool(snapshot))
        canvas = tk.Canvas(panel, width=610, height=590, bg='#252b31', highlightthickness=0)
        canvas.grid(row=1, column=0, sticky='nsew')
        editor = ttk.Frame(panel, padding=(12, 0, 0, 0))
        editor.grid(row=0, column=1, rowspan=3, sticky='nsew')
        ttk.Label(editor, text='导航步骤').pack(anchor='w')
        selector = ttk.Combobox(editor, values=[f'步骤 {number} · {step["target"]}' for number, step in navigation.items()],
                                width=42, state='readonly')
        selector.pack(fill='x')
        selector.current(0)
        number_at = list(navigation)
        mode = tk.StringVar(window, 'via')
        choices = ttk.Frame(editor)
        choices.pack(fill='x', pady=(8, 2))
        ttk.Radiobutton(choices, text='添加途经点', value='via', variable=mode).pack(side='left')
        replace = ttk.Radiobutton(choices, text='替换终点', value='destination', variable=mode)
        replace.pack(side='left', padx=(8, 0))
        ttk.Label(editor, text='按行进顺序点击地图或添加地标。紫色为手工代价障碍。', wraplength=330).pack(anchor='w')
        landmark_row = ttk.Frame(editor)
        landmark_row.pack(fill='x', pady=(6, 0))
        landmark_entry = ttk.Combobox(landmark_row, values=[item['name'] for item in landmarks], width=25)
        landmark_entry.pack(side='left', fill='x', expand=True)
        ttk.Label(editor, text='地图朝向（度，逆时针为正）').pack(anchor='w', pady=(7, 0))
        angle = ttk.Entry(editor)
        angle.pack(fill='x')
        ttk.Label(editor, text='留空时途经点采用路线方向，替换终点沿用原站位朝向。', wraplength=330).pack(anchor='w')
        ttk.Label(editor, text='地图终点名称（可选）').pack(anchor='w', pady=(6, 0))
        end_name = ttk.Entry(editor)
        end_name.pack(fill='x')
        points = tk.Listbox(editor, width=42, height=9, exportselection=False)
        points.pack(fill='both', expand=True, pady=(8, 0))
        list_controls = ttk.Frame(editor)
        list_controls.pack(fill='x', pady=(3, 0))
        final_text = tk.StringVar(window)
        ttk.Label(editor, textvariable=final_text, wraplength=330).pack(anchor='w', pady=(6, 0))
        error_text = tk.StringVar(window)
        ttk.Label(editor, textvariable=error_text, wraplength=330, foreground='#a22721').pack(anchor='w')
        display = None

        def redraw():
            canvas.delete('route-pins')
            if not display:
                return
            _, left, top, sx, sy = display
            number = number_at[selector.current()]

            def draw_point(point, label, color, radius, orient=False):
                u, v = geometry.pixel(point['x_m'], point['y_m'])
                x, y = left + u*sx, top + (geometry.height - v)*sy
                if orient:
                    yaw = point['yaw_rad'] - geometry.yaw
                    canvas.create_line(x, y, x + 16*math.cos(yaw), y - 16*math.sin(yaw),
                                       fill=color, width=2, arrow='last', tags='route-pins')
                canvas.create_oval(x-radius, y-radius, x+radius, y+radius, fill=color,
                                   outline='white', tags='route-pins')
                canvas.create_text(x+radius+2, y-9, text=label, fill=color, anchor='w', tags='route-pins')

            for item in landmarks:
                draw_point(item['pose'], item['name'], '#146d51', 3)
            chosen = vias[number]
            originals = taught.get(number, [])
            if originals:
                for index, original in enumerate(originals[:-1], 1):
                    if not chosen or original.get('required_passage'):
                        label = '原必经点' if original.get('required_passage') else f'原途经点 {index}'
                        draw_point(original, label, '#495360', 3)
                draw_point(originals[-1], '原站位', '#3b4756', 5, orient=True)
            for index, point in enumerate(chosen, 1):
                draw_point(point, str(index), '#005cba', 5, orient=True)
            if number == final_number and destination:
                draw_point(destination, '新终点', '#a82c28', 6, orient=True)

        def resize_map():
            nonlocal display
            cw, ch = canvas.winfo_width(), canvas.winfo_height()
            scale = min(max(1, cw-28) / geometry.width, max(1, ch-28) / geometry.height)
            width, height = max(1, round(geometry.width*scale)), max(1, round(geometry.height*scale))
            left, top = (cw-width)/2, (ch-height)/2
            display = geometry, left, top, width/geometry.width, height/geometry.height
            bitmap = costmap_image if show_costmap.get() else image
            canvas.photo = ImageTk.PhotoImage(bitmap.resize((width, height), Image.Resampling.NEAREST), master=window)
            canvas.delete('all')
            canvas.create_image(left, top, image=canvas.photo, anchor='nw')
            redraw()

        def point_text(point):
            return (f"{point['name']} · {point['x_m']:.2f}, {point['y_m']:.2f} m · "
                    f"{math.degrees(point['yaw_rad']):.1f}°")

        def refresh(selected=None):
            number = number_at[selector.current()]
            editable_endpoint = can_replace and number == final_number
            replace.state(['!disabled'] if editable_endpoint else ['disabled'])
            end_name.state(['!disabled'] if editable_endpoint else ['disabled'])
            reset_end.state(['!disabled'] if editable_endpoint and destination else ['disabled'])
            if not editable_endpoint:
                mode.set('via')
            points.delete(0, tk.END)
            for index, point in enumerate(vias[number], 1):
                points.insert(tk.END, f'{index}. {point_text(point)}')
            if selected is not None:
                points.selection_set(selected)
                points.see(selected)
            final_text.set(f'新终点 · {point_text(destination)}' if number == final_number and destination else '')
            error_text.set('')
            redraw()

        def append(points_to_add):
            nonlocal destination
            number = number_at[selector.current()]
            if mode.get() == 'destination':
                if len(points_to_add) != 1:
                    raise ValueError('替换终点时请选择一个位置。')
                destination, = points_to_add
                refresh()
            else:
                vias[number].extend(points_to_add)
                refresh(len(vias[number]) - 1)

        def add_landmark():
            selected = []
            for name in filter(None, map(str.strip, re.split('[,，、]', landmark_entry.get()))):
                matches = [item for item in landmarks if name in (item['id'], item['name'])]
                if len(matches) != 1:
                    error_text.set(f'找不到唯一且已核对的地图地标：{name}')
                    return
                point, = matches
                pose = point['pose']
                if not base.contains(pose['x_m'], pose['y_m']):
                    error_text.set(f'地标超出原厂导航栅格：{name}')
                    return
                selected.append({'landmark_id': point['id'], 'name': point['name'], **pose})
            if selected:
                try:
                    append(selected)
                except ValueError as error:
                    error_text.set(str(error))

        def pick(event):
            if display is None:
                return
            point = self.map_navigation.canvas_world(event, within_map=True, display=display)
            if point is None or not base.contains(*point):
                error_text.set('请选择原厂导航栅格内的位置。')
                return
            x, y = point
            number = number_at[selector.current()]
            originals = taught.get(number, [])
            replacing = mode.get() == 'destination'
            text = angle.get().strip()
            if text:
                try:
                    degrees = float(text)
                    if not math.isfinite(degrees):
                        raise ValueError
                    yaw = heading(math.radians(degrees))
                except ValueError:
                    error_text.set('请填写有限的地图朝向角度。')
                    return
            elif replacing:
                if not originals:
                    error_text.set('请填写新终点的地图朝向。')
                    return
                yaw = originals[-1]['yaw_rad']
            elif vias[number]:
                prior_point = vias[number][-1]
                yaw = math.atan2(y - prior_point['y_m'], x - prior_point['x_m'])
            elif originals:
                endpoint = originals[-1]
                yaw = math.atan2(endpoint['y_m'] - y, endpoint['x_m'] - x)
            else:
                yaw = geometry.yaw
            label = '地图终点' if replacing else '地图点'
            name = (end_name.get().strip() if replacing else '') or f'{label} ({x:.2f}, {y:.2f})'
            append([{'map_point_id': uuid4().hex, 'name': name, 'x_m': x, 'y_m': y, 'yaw_rad': yaw}])

        def edit_order(offset):
            selection = points.curselection()
            if not selection:
                return
            index, = selection
            current = vias[number_at[selector.current()]]
            if offset == 0:
                current.pop(index)
                refresh(min(index, len(current) - 1) if current else None)
            elif 0 <= index + offset < len(current):
                current[index], current[index+offset] = current[index+offset], current[index]
                refresh(index + offset)

        def clear_destination():
            nonlocal destination
            destination = None
            refresh()

        def save_route():
            stages = {str(number): {'via': chosen} for number, chosen in vias.items()
                      if chosen or previous.get(str(number), {}).get('via') == []}
            if destination:
                stages.setdefault(str(final_number), {})['destination'] = destination
            self.route_options = (session, {'map': map_scope, 'stages': stages}) if stages else None
            self.status.set('已为下一趟保留选定路线。' if stages else '下一趟使用原示教路线。')
            window.destroy()

        if snapshot:
            stamp = time.strftime('%m-%d %H:%M', time.localtime(snapshot[4]/1e9))
            ttk.Checkbutton(panel, text=f'全局代价图快照 · {stamp}', variable=show_costmap,
                            command=resize_map).grid(row=2, column=0, sticky='w', pady=(5, 0))
        ttk.Button(landmark_row, text='添加地标', command=add_landmark).pack(side='left')
        for label, offset in (('上移', -1), ('下移', 1), ('删除', 0)):
            ttk.Button(list_controls, text=label, command=lambda value=offset: edit_order(value)).pack(side='left')
        reset_end = ttk.Button(editor, text='恢复原终点', command=clear_destination)
        reset_end.pack(anchor='w')
        ttk.Button(editor, text='应用到本次运行', command=save_route).pack(anchor='e', pady=(8, 0))
        selector.bind('<<ComboboxSelected>>', lambda _: refresh())
        canvas.bind('<Configure>', lambda _: resize_map())
        canvas.bind('<Button-1>', pick)
        refresh()
        window.grab_set()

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
        if self.restored and self.view_run_id == self.restored["task_session"]:
            self.view_run_id = task_session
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
        limit = result.get('testable_until_step')
        self.status.set(f'已载入可测试程序，执行至第 {limit} 步后停稳。' if limit else
                        '已载入上次示教。可改填本次召回词，再点「运行测试」。')
        self.refresh()

    def clear_restore(self):
        self.restored = None
        self.route_options = None
        self.selected_result = None
        self.root.title("Lumina · 元仔一次示教")
        self.status.set("可按召回词查看或运行其他已学任务。")
        self.refresh()

    def play_demo(self):
        if not self.restored or self.replay_source:
            return
        video = self.restored["video"]
        if video.is_file():
            self.open_teaching_video(video)
            return
        from t1_agent_remote import fetch_teaching_replay

        source = self.restored["result"]["source_session_id"]
        self.replay_source = source
        self.status.set("正在取回示教回放…")
        self.refresh()
        self.launch("replay", lambda: fetch_teaching_replay(source), auxiliary=True)

    def open_teaching_video(self, video):
        try:
            os.startfile(str(video))
        except OSError as error:
            self.status.set(f"无法打开示教回放：{error}")
        else:
            self.status.set("已打开示教回放。")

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
                if result.get('status') in ('program_started', 'program_start_unknown'):
                    session = result['run_id']
                    folder = ROOT / 'runs' / ('dialogue_' + session)
                    save(LAST_VIEW, {'run_id': session, 'operation': job})
                    if notify_codex:
                        save(folder / 'program-codex-target.json', {'target': target, 'error': target_error})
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

    @staticmethod
    def failed_learning_run():
        run_id = read_record(LEARNING_RETRY).get("run_id")
        return run_id if isinstance(run_id, str) and SESSION_ID.fullmatch(run_id) else None

    def finish(self):
        if not ACTIVE.is_file():
            failed_run = self.failed_learning_run()
            if failed_run:
                from t1_agent_remote import retry_teaching

                session = new_session_id()
                self.status.set("正在用上次录制重试学习…")
                self.launch("finish", lambda: retry_teaching(failed_run, session), notify_codex=True)
            return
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
        self.status.set("正在停止录制…")
        self.launch("abandon", close_teaching)

    def discard(self):
        session = read_record(ACTIVE).get("session")
        if session and messagebox.askokcancel("丢弃本次录制", "停止并丢弃这次录制？"):
            self.status.set("正在丢弃本次录制…")
            self.launch("discard", lambda: close_teaching(discard=True, expected_session=session))

    def relearn(self):
        pending = read_record(LEARNING_RETRY) if self.restored is None else {}
        failed_run = pending.get('run_id')
        failed_cue = pending.get('cue')
        if isinstance(failed_run, str) and SESSION_ID.fullmatch(failed_run):
            if not failed_cue:
                failed_cue = read_record(ROOT / 'runs' / f'dialogue_{failed_run}' / 'request.json').get('cue')
        else:
            failed_run = None
        cue = self.restored["cue"] if self.restored else self.cue.get().strip() or failed_cue or self.need_cue()
        if cue:
            source_session = self.restored["result"]["source_session_id"] if self.restored else None
            self.cue.set(cue)
            session = new_session_id()
            self.status.set("正在用原录制重新学习示教程序…")
            notes = self.notes.get().strip() or None
            if failed_run and failed_cue and normalize_cue(cue) == normalize_cue(failed_cue):
                from t1_agent_remote import retry_teaching

                self.launch("relearn", lambda: retry_teaching(failed_run, session, notes=notes), notify_codex=True)
            else:
                self.launch("relearn", lambda: relearn_teaching(cue, session, source_session_id=source_session, notes=notes),
                            notify_codex=True)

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
        if self.restored and (limit := self.restored['result'].get('testable_until_step')):
            readiness = f'本次只执行到第 {limit} 步，之后停稳。\n\n{readiness}'
        recording = read_record(ACTIVE).get("session") if execute else None
        discard = False
        if recording:
            discard = messagebox.askyesnocancel(
                "结束录制并运行测试", readiness + "\n\n是 · 丢弃录制并运行\n否 · 保留录制并运行\n取消 · 返回")
            if discard is None:
                return
        elif execute and not messagebox.askokcancel("启动真机测试", readiness):
            return
        listen = self.listen.get()
        task_session = self.restored["task_session"] if self.restored else None
        route = getattr(self, 'route_options', None)
        if route and route[0] != task_session:
            self.status.set('示教版本已变更，请核对该版本并重新选本次路线。')
            return
        options = {'program_watch': True} if execute else {}
        if route and route[0] == task_session:
            options['route_binding'] = route[1]
        self.run_id = session_id = new_session_id()
        self.status.set("正在停止录制，再启动测试…" if recording else "正在连接元仔…")

        def launch_run():
            if recording:
                close_teaching(discard=discard, expected_session=recording)
            return run_teaching(cue, session_id, listen=listen, execute=execute, task_session=task_session,
                                on_event=lambda event: self.events.put(("event", "run", event)), **options)

        policy = self.restored["result"].get('execution_policy') if self.restored else None
        self.launch("run", launch_run, notify_codex=not execute or policy != BOARD_RECEIPTS_POLICY)

    def sync_restore(self):
        """Refresh a restored demonstration when its selected revision changes."""
        if self.restored:
            selected = read_record(RESTORE).get("task_session")
            if selected and selected != self.restored["task_session"]:
                self.restore_last()

    def stop(self):
        session_id = self.run_id or self.saved_run_id()
        if session_id:
            self.run_id = session_id
            terminal = read_record(ROOT / "runs" / f"dialogue_{session_id}" / "terminal.json")
            if terminal and not stop_receipt_pending(terminal):
                self.events.put(("done", "stop", {**terminal, "run_id": session_id}))
                return
            self.status.set("正在发出停止请求…")
            self.launch("stop", lambda: {**cancel_teaching(session_id), "run_id": session_id}, auxiliary=True)

    def saved_run_id(self):
        return (read_record(ACTIVE.with_name('pending-codex.json')).get('run_id')
                or read_record(ACTIVE_RUN).get('session'))

    def resume(self):
        pending = read_record(ACTIVE.with_name("pending-codex.json"))
        label = "正在查看示教学习…" if pending.get("operation") == "learning" else "正在查看原有运行…"
        self.status.set(label)
        self.launch("run", lambda: resume_teaching_run(
            on_event=lambda event: self.events.put(("event", "run", event))))

    def open_result(self):
        if self.last_run:
            os.startfile(self.last_run)

    def close(self):
        self.map_navigation.remote.close()
        self.root.destroy()

    def report_callback_exception(self, error_type, error, trace):
        self.map_navigation.record_link('workbench_callback_error', detail=str(error),
                                        traceback=''.join(traceback.format_exception(error_type, error, trace)))
        self.map_navigation.action_error.set(str(error))
        self.status.set(str(error))

    def show_task(self, task, version):
        self.selected_result = {"task": task, "version": version}
        self.root.title(f"Lumina · 元仔一次示教 · 已选版本 {version}")
        lines = [f"已学版本 {version} · {task['title']}", f"目标  {task['goal']}"]
        for index, step in enumerate(task["steps"], 1):
            instruction = step["vln_instruction"] or step["action"]
            lines.append(f"{index}. {instruction}")
            for part in step.get("route", []):
                evidence = "、".join(part["evidence"])
                lines.append(f"   · {part['direction']}｜{part['landmark']}｜{part['instruction']} [{evidence}]")
            map_navigation = (step.get('kind') == 'navigation'
                              and step['success_condition'] == MAP_ARRIVAL_CONDITION)
            if map_navigation:
                lines.append("   按原厂同图到达、朝向和停稳回执推进")
                if policy := step.get('station_policy'):
                    mode = '固定原位' if policy['mode'] == 'fixed' else '同区可调整'
                    if 'max_shift_m' in policy:
                        mode += f"，任务允许偏移 {policy['max_shift_m']:g} m"
                    lines.append(f"   作业站位  {mode} · {policy['reason']}")
            else:
                lines.append(f"   完成条件  {step['success_condition']}")
            if step.get('stage') and not map_navigation:
                stage = step['stage']
                lines.append(f"   阶段类型  {'VLN 导航' if step['kind'] == 'navigation' else '技能 · ' + step['kind']}")
                lines.append(f"   开始条件  {stage['entry_condition']} [{'、'.join(stage['entry_evidence'])}]")
                lines.append(f"   结束证据  {'、'.join(stage['exit_evidence'])}")
                lines.append(f"   执行说明  {stage['execution_instruction']}")
            if step.get("arrival_heading"):
                lines.append(f"   到点朝向  {step['arrival_heading']}")
        if task["uncertainties"]:
            lines.append("待核实  " + "；".join(task["uncertainties"]))

        self.output.configure(state="normal")
        try:
            previous = self.output.tag_nextrange("task_summary", "1.0")
            if previous:
                self.output.delete(*previous)
            self.output.insert("end", "\n".join(lines) + "\n", ("task_summary",))
            self.output.see("end")
        finally:
            self.output.configure(state="disabled")

    def offer_program_exception(self, folder, run_id, request_id):
        if getattr(self, 'last_program_exception', None) == (run_id, request_id):
            return
        target_file = folder / 'program-codex-target.json'
        receipt = read_record(target_file)
        if not receipt:
            return
        previous = read_record(folder / 'codex-trigger.json')
        if previous.get('request_id') == request_id:
            if not previous.get('definitive_unavailable'):
                return
        self.last_program_exception = (run_id, request_id)
        from t1_codex_trigger import trigger

        def deliver():
            delivery = previous if previous.get('request_id') == request_id else None
            if delivery is None:
                if receipt.get('target'):
                    delivery = trigger(folder, run_id, 'run', receipt['target'], request_id=request_id)
                else:
                    delivery = {'run_id': run_id, 'operation': 'run', 'request_id': request_id,
                                'status': 'delivery_failed', 'definitive_unavailable': True,
                                'error': receipt.get('error') or '未取得对话'}
                    save(folder / 'codex-trigger.json', delivery)
            if (delivery.get('definitive_unavailable')
                    and read_record(folder / request_id / 'request.json').get('stage') == 'perception-exception'):
                from t1_dialogue_relay import relay_request

                reply = relay_request(folder, run_id, {'action': 'exception_unavailable',
                    'request_id': request_id, 'error': delivery['error']}, ROOT / 'tools/t1_dialogue_remote.py')
                return {**delivery, 'board_notice': reply}
            return delivery

        self.launch('program_exception', deliver, auxiliary=True)

    def poll(self):
        if time.monotonic() >= self.next_details_refresh:
            if self.job is None and self.run_id is None and not ACTIVE.is_file():
                self.sync_restore()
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
                                     "perception-exception": "判断感知异常",
                                     "goal-check": "核对目标", "map-navigation": "选择导航目标",
                                     "grounding-boxes": "定位操作目标", "grounding-visibility": "识别当前目标"}
                            self.status.set("正在等待当前 Codex 对话 · " + label.get(current.get("stage"), "分析观察"))
                        if pending.get('program_watch') and current['status'] == 'decision_required' and current.get('request_id'):
                            self.offer_program_exception(folder, pending['run_id'], current['request_id'])
                        if current['status'] == 'operator_confirmation_required':
                            self.status.set(current.get('operator_prompt') or '等待现场确认。')
                        elif current["status"] == "stop_feedback_lost":
                            self.status.set("停止请求已登记，暂未取回板端确认。可点「停止」续查。")
                        elif current['status'] == 'stop_pending':
                            self.status.set('本次停稳或上肢交还待核对，可点「停止」继续。')
                terminal = folder / "terminal.json"
                # The launcher can still be returning its earlier awaiting_codex response.
                if self.job is None and terminal.is_file():
                    result = json.loads(terminal.read_bytes())
                    if stop_receipt_pending(result):
                        result = None
                else:
                    result = None
                if result:
                    if pending["operation"] == "learning":
                        if result["status"] in ("learned", "testable"):
                            saved = read_record(LEARNING_RETRY)
                            if saved and saved.get("source_session_id") == result.get("source_session_id"):
                                LEARNING_RETRY.unlink(missing_ok=True)
                        elif result["status"] in ("failed", "blocked", "cancelled"):
                            launch = read_record(folder / "request.json")
                            if launch.get("operation") == "learn-session" and launch.get("run_id") == pending["run_id"]:
                                save(LEARNING_RETRY, {"run_id": pending["run_id"],
                                                      "source_session_id": launch.get("source_session_id") or pending["run_id"],
                                                      "cue": launch["cue"]})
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
                    elif event == 'route_plan':
                        route = result['route']
                        counts = '，'.join(f"第 {row['step']} 步 {len(row['goals'])} 点" for row in route['stages'])
                        self.log('本次有序路线 · ' + counts)
                    elif event == "decision":
                        step = f"步骤 {result['step']} · " if 'step' in result else ''
                        self.log(f"计划 · {step}{result.get('action_id', '')} · {result['action_candidate']} · {result['reason']}")
                        intent = result.get("navigation_intent")
                        if intent:
                            self.log(f"   本段目标  {intent['target']} · 方式  {intent['strategy']}")
                            self.log(f"   到达后应看到  {intent['expected_view']}")
                        if result["action_candidate"] == "navigate_to_stop":
                            goal = result["parameters"]
                            selected = result.get("navigation_selection")
                            if selected:
                                self.log(f"   现场候选点  {selected['candidate_id']} · 可达路径 {selected['path_length_m']:.2f} m")
                            if result.get("mapped_goal"):
                                self.log(f"   地图目标位姿  x {goal['x_m']:.2f} m · y {goal['y_m']:.2f} m"
                                         f" · 航向 {goal['yaw_rad']:.2f} rad")
                            else:
                                self.log(f"   目标位姿  前向 {goal['forward_m']:.2f} m · 左向 {goal['left_m']:.2f} m"
                                         f" · 相对航向 {goal['yaw_rad']:.2f} rad")
                    elif event == 'action_block':
                        tools = ' → '.join(action['action'] for action in result['actions'])
                        self.log(f"第 {result['step']} 步 · 已学动作块 · {tools}")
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
                    elif event == 'program_handoff_wait':
                        detail = f"第 {result['step']} 步 · {result['detail']}"
                        self.status.set(detail)
                        self.log(detail)
                    elif event == "navigation_progress":
                        source = ('备用路径 · 原厂跟踪' if result.get('source') == 'lumina_footprint_plan_factory_follow_path'
                                  else '原厂地图导航')
                        phase = result.get('navigation_phase')
                        detail = result.get('path_wait') or result.get('factory_description')
                        if not detail:
                            detail = {"planning_with_footprint": "正在规划备用路径",
                                      "submitting": "正在提交路径", "settling": "核对停稳"}.get(phase, "正在执行")
                        self.status.set(f"{source} · {detail}")
                        self.log(f"{source} · {detail}")
                        if result.get('controller_log'):
                            self.log('原厂日志 · ' + result['controller_log'])
                    elif event == "navigation_recovery":
                        label = ('已停稳，等待原厂定位恢复。' if result['phase'] == 'waiting_for_localization' else
                                 '定位已恢复，正在重规划同一目标。')
                        self.status.set(label)
                        self.log(label)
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
                if job == 'program_exception':
                    self.log('示教程序 · 对话投递 · ' + str(record.get('status') or result))
                    if kind == 'error' or (record.get('board_notice') or {}).get('status') == 'relay_error':
                        self.last_program_exception = None
                    self.update_task_details()
                    continue
                if job == 'handoff':
                    self.handoff_submitting = False
                    if record.get('status') == 'submitted':
                        self.status.set('已记录现场确认，等待本趟执行回执。')
                    elif kind == 'error' or record.get('status') == 'relay_error':
                        self.status.set(record.get('error') or str(result))
                    self.update_task_details()
                    continue
                if job == "stop" and record.get("run_id") and record["run_id"] != self.run_id:
                    continue
                if job == "replay":
                    source, self.replay_source = self.replay_source, None
                    if self.restored and self.restored["result"]["source_session_id"] == source:
                        if kind == "error":
                            self.status.set(f"未能取回示教回放：{result}。可再次点击尝试。")
                        elif record.get("status") == "ready":
                            self.open_teaching_video(record["video"])
                        elif record.get("status") == "finalizing":
                            self.status.set("原始录制已保存，回放正在编码。")
                        elif record.get("status") == "blocked":
                            self.status.set(record.get("error") or "这次示教回放生成未完成。")
                        else:
                            self.status.set("此示教的录像暂不可用。")
                    self.refresh()
                    continue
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
                if job == 'run' and record.get('status') not in (
                        'awaiting_codex', 'program_started', 'program_start_unknown', 'stop_pending'):
                    self.run_id = self.saved_run_id()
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
                    elif result["status"] in ("learned", "testable"):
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
                        if limit := result.get('testable_until_step'):
                            self.status.set(f'已保存可测试程序。点「运行测试」执行至第 {limit} 步后停稳。')
                            self.log(format_learning_gaps(result['learning_gaps']))
                        elif result.get('navigation_mode') == 'scene':
                            self.status.set('场景示教已学好。回到起点后可运行测试，按阶段识别地标并判断行走。')
                        elif result.get('teaching_map'):
                            self.status.set('示教、地图和转弯路线已保存。在本图内正确定位后可运行。'
                                            if result['teaching_map'].get('navigation_ready') else
                                            '示教与地图已保存，路线坐标尚未生成。')
                            self.log('对应地图 · ' + result['teaching_map']['map']['map_id'])
                        else:
                            self.status.set("学习已保存到板端。可关闭重开工作台，再召回或运行测试。")
                    elif gaps := result.get('learning_gaps'):
                        self.log(format_learning_gaps(gaps))
                        numbers = '、'.join(str(number) for number in sorted({gap['step'] for gap in gaps}))
                        retry = '可点「重试上次学习」。' if self.failed_learning_run() else ''
                        self.status.set(f'草案已保存。第 {numbers} 步仍缺执行证据，详情见「任务与回执」。{retry}')
                    else:
                        self.log(result.get("error", result["status"]))
                        detail = (str(result.get("error") or "").strip() or result["status"]).splitlines()[-1]
                        retry = "。可点「重试上次学习」。" if self.failed_learning_run() else "。原始记录已保留。"
                        self.status.set("学习未完成：" + detail[:160] + retry)
                elif job == "recall":
                    self.show_task(result["draft"]["task"], result["version"])
                    self.status.set("已从板端读取保存的任务版本。")
                elif job == "run":
                    self.last_run = result.get("windows_run")
                    self.log(json.dumps(result, ensure_ascii=False))
                    if result['status'] in ('program_started', 'program_start_unknown', 'stop_pending'):
                        self.run_id = result['run_id']
                        self.route_options = None
                        message = {'program_start_unknown': '启动回执待核对。仍可查看或停止本次运行。',
                                   'stop_pending': '本次停稳或上肢交还待核对，可点「停止」继续。',
                                   'program_started': '任务已启动。进度和现场确认见「任务与回执」。'}[result['status']]
                        self.status.set(message)
                    elif result["status"] == "awaiting_codex":
                        self.run_id = result["run_id"]
                        label = "正在续看示教学习。" if result.get("operation") == "learning" else "任务已启动。"
                        self.status.set(label + "对话接收及处理状态见「任务与回执」。")
                    elif result["status"] in ("blocked", "failed"):
                        step = f"第 {result['step']} 步" if result.get("step") else "启动"
                        stopped = "，元仔已停稳" if result.get("stop_confirmed") else ""
                        self.status.set(f"{step}未完成{stopped}。{result.get('error', '点击「打开结果」查看证据。')}")
                    elif result["status"] == "cancelled":
                        if result.get("motion_commands_sent") is False:
                            self.status.set("已取消，本次未发送运动指令。")
                        else:
                            detail = "已取消，板端已确认停止。" if result.get("stop_confirmed") else "本次运行已取消。"
                            self.status.set(detail + (result.get("upper_control_fault") or ""))
                    else:
                        self.status.set("板端运行已结束。点击「打开结果」查看证据。")
                elif job == "stop" and self.run_id:
                    if result["status"] == "cancel_requested":
                        self.status.set("停止请求已登记，等待本次运行的结束回执。")
                    elif result["status"] == "stop_feedback_lost":
                        self.status.set("停止请求已登记，板端回执暂未收到，正在续查本次运行。")
                    elif result["status"] == "relay_error":
                        self.status.set(f"停止请求未确认。{result.get('error', '')}")
                    else:
                        self.events.put(("done", "run", result))
                elif job == "discard":
                    self.status.set("录制已丢弃。")
                elif job == "abandon":
                    if result["status"] == "finalizing":
                        self.status.set("录制已停止，原始数据已保留，回放正在后台生成。")
                    elif result["status"] == "blocked":
                        self.status.set(result.get("error", "本次录制未完成。"))
                    else:
                        self.status.set("录制已停止，记录已保留。")
                self.refresh()
        except queue.Empty:
            pass
        finally:
            self.root.after(100, self.poll)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    map_mode = parser.add_mutually_exclusive_group()
    map_mode.add_argument("--replay-navigation", help="Open the map tab with a recorded navigation-result.json")
    map_mode.add_argument("--map", action="store_true", help="Open the map tab")
    map_mode.add_argument("--connect-map", action="store_true", help="Open the map tab and connect to the robot")
    args = parser.parse_args(argv)
    root = create_root()
    ui = BoardWorkbench(root)
    if args.replay_navigation:
        ui.tabs.select(ui.map_panel)
        ui.map_navigation.guard(lambda: ui.map_navigation.start_chat_replay(args.replay_navigation))
    elif args.map or args.connect_map:
        ui.tabs.select(ui.map_panel)
        if args.connect_map:
            ui.map_navigation.connect()
    root.mainloop()


if __name__ == "__main__":
    main()
