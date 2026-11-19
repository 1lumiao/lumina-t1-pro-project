"""Windows desktop entry point for recording and reviewing T1 demonstrations."""
import os
import queue
import sqlite3
import sys
import threading
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from lumina.teaching_memory import export_memory, recall_memory, save_memory
from lumina.teaching_recording import Recording, rtsp_input
from lumina.teaching_session import learn_task, new_run, write_json


class TeachingWindow:
    def __init__(self, root, workspace=ROOT):
        self.root = root
        self.workspace = workspace
        self.memory = workspace / "data" / "teaching" / "memory.sqlite3"
        self.recording = None
        self.external_started_at = None
        self.run = None
        self.draft = None
        self.saved = None
        self.busy = False
        self.status = tk.StringVar(value="填入原厂视频流可连续录制。留空时由第三人拍摄，结束后选择录像。")
        root.title("Lumina · 元仔示教工作台")
        root.geometry("920x700")
        root.minsize(810, 580)
        root.protocol("WM_DELETE_WINDOW", self.close)
        panel = ttk.Frame(root, padding=16)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(1, weight=1)
        panel.rowconfigure(7, weight=1)
        ttk.Label(panel, text="一次示教 · 自主拆解 · 长程记忆", font=("Microsoft YaHei UI", 16, "bold")).grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 12))
        self.rtsp = self.field(panel, 1, "原厂 RTSP")
        self.key = tk.StringVar()
        self.model = tk.StringVar(value="codex_dialogue")
        ttk.Label(panel, text="解析与学习 · 当前 Codex 对话").grid(row=2, column=1, sticky="w")
        self.notes = self.field(panel, 4, "口述转写／补充（可选）")
        self.cue = self.field(panel, 5, "文本召回词")
        toolbar = ttk.Frame(panel)
        toolbar.grid(row=6, column=0, columnspan=3, sticky="w", pady=12)
        self.start_button = self.button(toolbar, "开始示教", self.start)
        self.stop_button = self.button(toolbar, "结束示教", self.end)
        self.import_button = self.button(toolbar, "导入视频并学习", self.import_video)
        self.save_button = self.button(toolbar, "保存到长程记忆", self.save)
        self.recall_button = self.button(toolbar, "召回任务", self.recall)
        self.export_button = self.button(toolbar, "导出任务包", self.export)
        self.folder_button = self.button(toolbar, "打开示教记录", self.open_run)
        view = ttk.Frame(panel)
        view.grid(row=7, column=0, columnspan=3, sticky="nsew")
        self.output = tk.Text(view, wrap="word", font=("Microsoft YaHei UI", 11), padx=12, pady=12, state="disabled")
        scrollbar = ttk.Scrollbar(view, command=self.output.yview)
        self.output.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        self.output.pack(side="left", fill="both", expand=True)
        ttk.Label(panel, textvariable=self.status, wraplength=670).grid(row=8, column=0, columnspan=3, sticky="w", pady=(10, 0))
        self.show("示教时由你带领 T1，并触发已经可用的原厂技能。已有录像也可以直接导入。\n"
                  "学习会把抽取的画面和补充文本交给当前 Codex 对话。任务草案经你检查后可保存。\n"
                  "本窗口提供文本召回和任务查看。")
        self.refresh()

    @staticmethod
    def field(parent, row, label, value="", show=""):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=(0, 12), pady=4)
        var = tk.StringVar(value=value)
        ttk.Entry(parent, textvariable=var, show=show).grid(row=row, column=1, columnspan=2, sticky="ew", pady=4)
        return var

    @staticmethod
    def button(parent, label, command):
        button = ttk.Button(parent, text=label, command=command)
        button.pack(side="left", padx=(0, 6))
        return button

    def show(self, text):
        self.output.configure(state="normal")
        self.output.delete("1.0", "end")
        self.output.insert("1.0", text)
        self.output.configure(state="disabled")

    def refresh(self):
        active = self.recording is not None or self.external_started_at is not None
        idle = not self.busy and not active
        for button, enabled in ((self.start_button, idle), (self.stop_button, active),
                                (self.import_button, idle), (self.save_button, idle and self.draft is not None),
                                (self.recall_button, idle), (self.export_button, idle and self.saved is not None),
                                (self.folder_button, self.run is not None)):
            button.configure(state="normal" if enabled else "disabled")

    def fail(self, error):
        self.status.set(f"处理未完成。{error}")
        self.refresh()

    def settings(self):
        return self.notes.get(), "", "codex_dialogue"

    def start(self):
        url = self.rtsp.get().strip()
        try:
            arguments = rtsp_input(url) if url else None
            self.run = new_run(self.workspace / "runs")
            if arguments:
                self.recording = Recording(self.run, arguments)
            else:
                self.external_started_at = datetime.now().astimezone().isoformat()
        except (OSError, ValueError) as error:
            self.fail(error)
            return
        self.draft = None
        self.saved = None
        if self.external_started_at:
            self.show("请让拍摄者开始录像，由你带领 T1 完成整趟示教。")
            self.status.set("外拍示教进行中。完成后点「结束示教」并选择录像。")
            self.refresh()
            return
        self.show("等待第一帧。状态显示正在录制后，再带元仔完成示教。")
        self.status.set("正在连接原厂视频流…")
        self.refresh()
        self.watch_recording(self.recording)

    def watch_recording(self, recording):
        if self.recording is not recording:
            return
        try:
            if recording.ready():
                self.status.set("正在录制。完成整趟示教后，点「结束示教」。")
        except (OSError, ValueError) as error:
            self.recording = None
            recording.process.stdin.close()
            self.fail(error)
            return
        self.root.after(600, self.watch_recording, recording)

    def background(self, action, done):
        self.busy = True
        self.refresh()
        results = queue.Queue()

        def worker():
            try:
                results.put((None, action()))
            except Exception as error:
                results.put((error, None))

        def check():
            try:
                error, result = results.get_nowait()
            except queue.Empty:
                self.root.after(150, check)
                return
            self.busy = False
            if error:
                self.fail(error)
            else:
                done(result)
                self.refresh()

        threading.Thread(target=worker, daemon=True).start()
        self.root.after(150, check)

    def end(self):
        if self.external_started_at:
            self.finish_external()
            return
        recording = self.recording
        self.recording = None
        notes, key, model = self.settings()
        self.status.set("正在结束录制，随后自动学习…")

        def finish():
            video = recording.stop()
            write_json(recording.run / "run.json", {"decision_source": "codex_dialogue", "mode": "local_learning"})
            return learn_task(video, recording.run, notes, "", "codex_dialogue")

        self.background(finish, self.learned)

    def finish_external(self):
        notes, key, model = self.settings()
        video = filedialog.askopenfilename(title="选择第三人拍摄的完整示教录像")
        if not video:
            return
        try:
            write_json(self.run / "recording.json", {
                "started_at": self.external_started_at, "ended_at": datetime.now().astimezone().isoformat(),
                "source": "external_camera", "video": video, "video_time_aligned_to_wall_clock": False,
            })
        except OSError as error:
            self.fail(error)
            return
        self.external_started_at = None
        self.analyze(video, notes, "", "codex_dialogue")

    def import_video(self):
        notes, key, model = self.settings()
        video = filedialog.askopenfilename(title="选择这次示教的原始录像")
        if not video:
            return
        try:
            self.run = new_run(self.workspace / "runs")
        except OSError as error:
            self.fail(error)
            return
        self.draft = None
        self.saved = None
        self.analyze(video, notes, key, model)

    def analyze(self, video, notes, key, model):
        run = self.run
        write_json(run / "run.json", {"decision_source": "codex_dialogue", "mode": "local_learning"})
        self.status.set(f"正在提取示教，等待当前 Codex 对话学习 · {run.name}")
        self.background(lambda: learn_task(video, run, notes, "", "codex_dialogue"), self.learned)

    def learned(self, draft):
        if draft is None:
            self.status.set("录像已保存，等待当前 Codex 对话学习。")
            return
        self.draft = draft
        self.display_task(draft)
        self.status.set("已生成任务草案。检查步骤和证据后，填写召回词并保存。")

    def display_task(self, draft):
        plan = draft["task"]
        lines = [plan["title"], plan["goal"], ""]
        for index, step in enumerate(plan["steps"], 1):
            lines.extend((f"{index}. {step['action']}　[{step['kind']}]", f"   目标  {step['target']}",
                          f"   完成条件  {step['success_condition']}"))
            if step["vln_instruction"]:
                lines.append(f"   VLN  {step['vln_instruction']}")
            binding = step.get("factory_binding")
            if binding:
                basis = {"factory_sdk": "SDK", "factory_composition": "原厂接口组合"}.get(binding["basis"], "历史实机接口")
                lines.append(f"   原厂候选  {binding['endpoint']}（{basis}）")
            else:
                lines.append("   原厂候选  待绑定")
            lines.extend(("   示教证据  " + ", ".join(step["evidence"]), ""))
        if plan["uncertainties"]:
            lines.extend(["待确认", *plan["uncertainties"]])
        self.show("\n".join(lines))

    def save(self):
        try:
            cue = self.cue.get()
            version = save_memory(self.memory, cue, self.draft)
            self.saved = (cue, version, self.draft)
            self.status.set(f"已保存版本 {version}。关闭窗口重新打开后，可用同一召回词读取。")
            self.refresh()
        except (OSError, ValueError, sqlite3.Error) as error:
            self.fail(error)

    def recall(self):
        try:
            cue = self.cue.get()
            version, draft = recall_memory(self.memory, cue)
            self.run = self.workspace / "runs" / draft["session_id"]
            self.draft = None
            self.saved = (cue, version, draft)
            self.display_task(draft)
            self.status.set(f"已从磁盘召回版本 {version}。")
            self.refresh()
        except (OSError, ValueError, sqlite3.Error) as error:
            self.fail(error)

    def export(self):
        path = filedialog.asksaveasfilename(title="导出已保存的任务和示教证据", defaultextension=".zip",
                                            initialfile=f"{self.run.name}.zip")
        if not path:
            return
        try:
            export_memory(Path(path), self.run, *self.saved)
            self.status.set(f"任务包已导出。{path}")
        except (OSError, ValueError) as error:
            self.fail(error)

    def open_run(self):
        try:
            os.startfile(self.run)
        except OSError as error:
            self.fail(error)

    def close(self):
        if self.busy:
            messagebox.showinfo("示教工作台", "正在结束录制或学习，请等待处理完成。")
        elif self.recording or self.external_started_at:
            messagebox.showinfo("示教工作台", "请先结束示教，保存录像后再关闭。")
        else:
            self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    TeachingWindow(root)
    root.mainloop()
