"""Tk preview for the Windows active-listening session."""

from __future__ import annotations

import threading
import tkinter as tk
from tkinter import ttk

import cv2
from PIL import Image, ImageTk
from .windows_tk import create_root


class ListeningWindow:
    """Render the latest worker updates on the Tk thread."""

    def __init__(self, *, on_start, on_stop, cue: str, replay: bool = False):
        self._on_start = on_start
        self._on_stop = on_stop
        self._replay = replay
        self._lock = threading.Lock()
        self._pending_frame = None
        self._pending_status = None
        self._pending_command = None
        self._preview = None
        self._rendered_frame = None
        self._image = None
        self._overlays = None
        self._command_track_id = None
        self._running = False
        self._stop_requested = False
        self._closed = False
        self._timer = None

        self.root = create_root()
        self.root.title("元仔主动倾听" + (" · 回放" if replay else ""))
        self.root.geometry("1040x680")
        self.root.minsize(660, 455)
        self.root.protocol("WM_DELETE_WINDOW", self._close)

        content = ttk.Frame(self.root, padding=(18, 14))
        content.pack(expand=True, fill="both")
        controls = ttk.Frame(content)
        controls.pack(fill="x", pady=(0, 10))
        self._start_button = ttk.Button(controls, text="开始", command=self._start)
        self._start_button.pack(side="left")
        self._stop_button = ttk.Button(controls, text="停止", command=self._stop, state="disabled")
        self._stop_button.pack(side="left", padx=(8, 14))
        ttk.Label(controls, text=f"触发词  {cue}").pack(side="right")
        self._status_label = ttk.Label(controls, text="等待开始")
        self._status_label.pack(side="left", fill="x", expand=True)

        self._canvas = tk.Canvas(content, bg="#111827", highlightthickness=0)
        self._canvas.pack(fill="both", expand=True)
        self._image_item = self._canvas.create_image(0, 0, anchor="nw", state="hidden")
        self._placeholder = self._canvas.create_text(
            0, 0, text="点击开始回放" if replay else "点击开始使用摄像头和麦克风",
            fill="#d1d5db", font=("Microsoft YaHei UI", 11),
        )
        self._canvas.bind("<Configure>", self._resize_preview)

        self._command_meta = ttk.Label(content, text="最新指令", foreground="#465468")
        self._command_meta.pack(fill="x", pady=(11, 3))
        self._command_label = ttk.Label(
            content, text="等待识别", font=("Microsoft YaHei UI", 15, "bold"),
        )
        self._command_label.pack(fill="x")

    def publish_frame(self, frame, boxes, selected_track_id=None):
        """Accept a BGR frame that the producer will leave unchanged."""
        with self._lock:
            self._pending_frame = frame, tuple(boxes), selected_track_id

    def publish_status(self, text, running=None):
        with self._lock:
            if running is None and self._pending_status is not None:
                running = self._pending_status[1]
            self._pending_status = text, running

    def publish_command(self, track_id, text, timestamp):
        with self._lock:
            self._pending_command = track_id, text, timestamp

    def run(self):
        self._timer = self.root.after(0, self._tick)
        self.root.mainloop()

    def _tick(self):
        self._drain_updates()
        self._timer = self.root.after(40, self._tick)

    def _drain_updates(self):
        with self._lock:
            frame, status, command = self._pending_frame, self._pending_status, self._pending_command
            self._pending_frame = self._pending_status = self._pending_command = None
        if status is not None:
            message, running = status
            if running is False:
                self._running = self._stop_requested = False
            elif running is True and not self._stop_requested:
                self._running = True
            if not self._stop_requested:
                self._status_label.configure(text=message)
            self._update_buttons()
        if command is not None:
            self._command_track_id, message, timestamp = command
            self._command_meta.configure(text=f"最新指令  ·  人物 {self._command_track_id}  ·  {timestamp:.2f} 秒")
            self._command_label.configure(text=message)
        if frame is not None:
            self._preview = frame
        if frame is not None or command is not None:
            self._render_preview()

    def _update_buttons(self):
        self._start_button.configure(state="disabled" if self._running else "normal")
        self._stop_button.configure(state="normal" if self._running and not self._stop_requested else "disabled")

    def _start(self):
        self._running = True
        self._preview = self._rendered_frame = self._image = self._overlays = None
        self._command_track_id = None
        self._canvas.itemconfigure(self._image_item, image="", state="hidden")
        self._canvas.itemconfigure(self._placeholder, state="normal")
        self._canvas.delete("face")
        self._command_meta.configure(text="最新指令")
        self._command_label.configure(text="等待识别")
        self._status_label.configure(text="正在打开回放" if self._replay else "正在初始化")
        self._update_buttons()
        self._on_start()

    def _stop(self):
        if self._running and not self._stop_requested:
            self._stop_requested = True
            self._status_label.configure(text="正在停止")
            self._update_buttons()
            self._on_stop()

    def _close(self):
        if self._closed:
            return
        self._drain_updates()
        self._closed = True
        if self._timer is not None:
            self.root.after_cancel(self._timer)
        try:
            self._stop()
        finally:
            self.root.destroy()

    def _resize_preview(self, event):
        self._canvas.coords(self._placeholder, event.width / 2, event.height / 2)
        self._command_label.configure(wraplength=event.width)
        self._render_preview()

    def _render_preview(self):
        if self._preview is None:
            return
        frame, boxes, selected = self._preview
        if self._command_track_id is not None:
            selected = self._command_track_id
        frame_height, frame_width = frame.shape[:2]
        canvas_width = self._canvas.winfo_width()
        canvas_height = self._canvas.winfo_height()
        scale = min(canvas_width / frame_width, canvas_height / frame_height)
        width = max(1, round(frame_width * scale))
        height = max(1, round(frame_height * scale))
        left = (canvas_width - width) // 2
        top = (canvas_height - height) // 2
        if frame is not self._rendered_frame or self._image.width() != width or self._image.height() != height:
            scaled = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
            rgb = cv2.cvtColor(scaled, cv2.COLOR_BGR2RGB)
            self._image = ImageTk.PhotoImage(Image.fromarray(rgb), master=self.root)
            self._rendered_frame = frame
            self._canvas.itemconfigure(self._placeholder, state="hidden")
            self._canvas.itemconfigure(self._image_item, image=self._image, state="normal")
        self._canvas.coords(self._image_item, left, top)

        overlays = boxes, selected, left, top, width / frame_width, height / frame_height
        if overlays == self._overlays:
            return
        self._overlays = overlays
        self._canvas.delete("face")
        horizontal_scale, vertical_scale = overlays[-2:]
        for track_id, x, y, w, h in boxes:
            x1 = left + max(0, x) * horizontal_scale
            y1 = top + max(0, y) * vertical_scale
            x2 = left + min(frame_width, x + w) * horizontal_scale
            y2 = top + min(frame_height, y + h) * vertical_scale
            if x1 >= x2 or y1 >= y2:
                continue
            active = track_id == selected
            color = "#4ade80" if active else "#cbd5e1"
            tags = ("face", "track", "selected") if active else ("face", "track")
            self._canvas.create_rectangle(x1, y1, x2, y2, outline=color, width=3 if active else 2, tags=tags)
            label = self._canvas.create_text(
                x1 + 5, max(top, y1 - 22) + 2, text=f"人物 {track_id}", anchor="nw",
                fill="#111827", font=("Microsoft YaHei UI", 9, "bold"), tags="face",
            )
            a, b, c, d = self._canvas.bbox(label)
            background = self._canvas.create_rectangle(a - 4, b - 1, c + 4, d + 1, fill=color,
                                                       outline="", tags="face")
            self._canvas.tag_lower(background, label)
