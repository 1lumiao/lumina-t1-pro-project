"""Run local camera/microphone command attribution and show the selected face."""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import threading
import time

import numpy as np

from .momuse_replay import CACHE, FPS, INITIAL_FRAMES, ROOT, SAMPLE_RATE, SAMPLES_PER_FRAME


WINDOW_FRAMES = 6 * FPS
FIRST_ANALYSIS_FRAMES = 3 * FPS
ANALYSIS_HOP_FRAMES = FPS
APERTURE_SIZE = 112
CUE_TIME_TOLERANCE = 0.7


@dataclass
class TargetWindow:
    start_frame: int
    faces: np.ndarray


@dataclass
class ListeningWindowData:
    start_frame: int
    end_frame: int
    audio: np.ndarray
    targets: dict[int, TargetWindow]


class LiveBuffer:
    """Keep a bounded timestamp-aligned interval of audio and face crops."""

    def __init__(self):
        self.audio = deque()
        self.faces = deque()
        self.audio_end = 0
        self.video_end = 0

    @property
    def end_frame(self):
        return min(self.video_end, self.audio_end // SAMPLES_PER_FRAME)

    def append_audio(self, pts, samples):
        begin = round(pts * SAMPLE_RATE)
        end = begin + len(samples)
        self.audio.append((begin, samples))
        self.audio_end = max(self.audio_end, end)
        oldest = self.audio_end - (WINDOW_FRAMES + FPS) * SAMPLES_PER_FRAME
        while self.audio[0][0] + len(self.audio[0][1]) <= oldest:
            self.audio.popleft()

    def append_faces(self, index, faces):
        if index == self.video_end - 1 and self.faces:
            self.faces[-1] = (index, faces)
        elif index >= self.video_end:
            self.faces.append((index, faces))
            self.video_end = index + 1
        while self.faces and self.faces[0][0] < self.video_end - WINDOW_FRAMES - FPS:
            self.faces.popleft()

    def snapshot(self):
        if not self.audio or not self.faces:
            return None
        end = self.end_frame
        start = max(0, end - WINDOW_FRAMES, self.faces[0][0],
                    math.ceil(self.audio[0][0] / SAMPLES_PER_FRAME))
        if end - start < INITIAL_FRAMES:
            return None
        audio_start = start * SAMPLES_PER_FRAME
        audio_end = end * SAMPLES_PER_FRAME
        audio = np.zeros(audio_end - audio_start, dtype=np.float32)
        for offset, samples in self.audio:
            overlap_start = max(offset, audio_start)
            overlap_end = min(offset + len(samples), audio_end)
            if overlap_start < overlap_end:
                audio[overlap_start-audio_start:overlap_end-audio_start] = (
                    samples[overlap_start-offset:overlap_end-offset]
                )
        observations = {}
        for index, faces in self.faces:
            if start <= index < end:
                for track_id, crop in faces.items():
                    observations.setdefault(track_id, []).append((index, crop))
        targets = {}
        for track_id, frames in observations.items():
            first = frames[0][0]
            if end - first < INITIAL_FRAMES or sum(
                index < first + INITIAL_FRAMES for index, _ in frames
            ) < 5:
                continue
            crops = np.zeros((end-first, APERTURE_SIZE, APERTURE_SIZE), dtype=np.float32)
            for index, crop in frames:
                crops[index-first] = crop
            targets[track_id] = TargetWindow(first, crops)
        return ListeningWindowData(start, end, audio, targets)


class CommandHistory:
    """Merge duplicate detections in overlapping windows without moving focus back."""

    def __init__(self):
        self.events = []

    def add(self, command):
        current = self.events[-1] if self.events else None
        for index, previous in enumerate(self.events):
            if (previous["track_id"] == command["track_id"] and previous["cue"] == command["cue"]
                    and abs(previous["start_s"] - command["start_s"]) <= CUE_TIME_TOLERANCE
                    and previous["start_s"] < command["end_s"]
                    and command["start_s"] < previous["end_s"]):
                if command["end_s"] > previous["end_s"]:
                    updated = {**command, "start_s": previous["start_s"]}
                    if "reported_at_s" in previous:
                        updated["reported_at_s"] = previous["reported_at_s"]
                    self.events[index] = updated
                    return updated if previous is current else None
                return None
        self.events.append(command)
        self.events.sort(key=lambda event: event["start_s"])
        return command if self.events[-1] is command else None


class ListeningModels:
    def __init__(self, args):
        import cv2
        import torch

        from .active_listening_commands import CommandRecognizer
        from .active_listening_vision import DETECTOR, RECOGNIZER, _model_file
        from .momuse_replay import load_model

        if not torch.cuda.is_available():
            raise RuntimeError("MoMuSE 需要可用的 CUDA PyTorch 环境")
        self.torch = torch
        self.cv2 = cv2
        self.detector = _model_file(DETECTOR)[0]
        self.recognizer = _model_file(RECOGNIZER)[0]
        self.momuse, _ = load_model(CACHE / "src", CACHE / "MoMuSE.pt", torch)
        self.commands = CommandRecognizer(cues=args.cue, language=args.language, device="cuda")
        self.commands.prepare()

    def analyze(self, window, separators):
        from .active_listening_stream import TrackSeparator

        started = time.perf_counter()
        for track_id in separators.keys() - window.targets.keys():
            del separators[track_id]
        tracks = {}
        for track_id, target in window.targets.items():
            offset = (target.start_frame - window.start_frame) * SAMPLES_PER_FRAME
            if track_id not in separators:
                separators[track_id] = TrackSeparator(self.momuse, self.torch)
            separated = separators[track_id].push(
                window.audio[offset:], target.faces, start_frame=target.start_frame,
            )
            if offset:
                separated = np.pad(separated, (offset, 0))
            tracks[track_id] = separated
        transcribe_started = time.perf_counter()
        result = self.commands.recognize(tracks, start_s=window.start_frame / FPS)
        result["separation_s"] = transcribe_started - started
        result["transcription_s"] = time.perf_counter() - transcribe_started
        return result


class ListeningSession:
    def __init__(self, args, view=None):
        self.args = args
        self.view = view
        self.buffer = LiveBuffer()
        self.ready = threading.Condition()
        self.stopping = threading.Event()
        self.history = CommandHistory()
        self.separators = {}
        self.source = None
        self.capture_worker = None
        self.capture_error = None
        self.capture_done = False
        self.selected_id = None
        self.last_preview = None
        self.analyses = []
        self.frame_count = 0
        self.audio_samples = 0
        self.clock_origin = None

    def status(self, text, running=None):
        if self.view is not None:
            self.view.publish_status(text, running)

    def close(self):
        self.stopping.set()
        if self.source is not None:
            self.source.close()
        with self.ready:
            self.ready.notify_all()

    def capture(self, models):
        try:
            from .active_listening_capture import open_camera, open_replay
            from .active_listening_vision import FaceModels, FaceTracks

            if self.args.replay is not None:
                source = open_replay(self.args.replay, ffmpeg=self.args.ffmpeg)
            else:
                source = open_camera(
                    ffmpeg=self.args.ffmpeg, video_device=self.args.video_device,
                    audio_device=self.args.audio_device,
                )
            with self.ready:
                if self.stopping.is_set():
                    source.close()
                    return
                self.source = source
            tracks = FaceTracks()
            detector = None
            for packet in self.source:
                if self.stopping.is_set():
                    break
                if self.clock_origin is None:
                    self.clock_origin = time.perf_counter() - packet.pts
                if packet.audio is not None:
                    with self.ready:
                        self.audio_samples += len(packet.audio)
                        self.buffer.append_audio(packet.pts, packet.audio)
                        self.ready.notify()
                    continue
                frame = packet.video
                height, width = frame.shape[:2]
                if detector is None:
                    detector = FaceModels(models.cv2, models.detector, models.recognizer, width, height)
                    self.status("正在听，等待指令", True)
                index = round(packet.pts * FPS)
                observed = tracks.update(index, list(detector.detect(frame)), self.selected_id)
                crops = {track_id: detector.aperture(frame, face) for track_id, face in observed.items()}
                with self.ready:
                    self.frame_count += 1
                    self.buffer.append_faces(index, crops)
                    self.ready.notify()
                if self.view is not None:
                    boxes = [(track_id, *(round(float(value)) for value in face.row[:4]))
                             for track_id, face in observed.items()]
                    self.last_preview = (frame, boxes)
                    self.view.publish_frame(frame, boxes, self.selected_id)
        except Exception as exc:
            if not self.stopping.is_set():
                self.capture_error = exc
        finally:
            if self.source is not None:
                self.source.close()
            with self.ready:
                self.capture_done = True
                self.ready.notify_all()

    def run(self, models):
        if self.stopping.is_set():
            return
        self.capture_worker = threading.Thread(target=self.capture, args=(models,), name="av-capture")
        self.capture_worker.start()
        last_end = 0
        while not self.stopping.is_set():
            with self.ready:
                self.ready.wait_for(
                    lambda: self.stopping.is_set() or self.capture_done or
                    self.buffer.end_frame >= max(FIRST_ANALYSIS_FRAMES, last_end + ANALYSIS_HOP_FRAMES)
                )
                if self.capture_error is not None:
                    raise self.capture_error
                if self.stopping.is_set() or self.buffer.end_frame <= last_end:
                    break
                last_end = self.buffer.end_frame
                window = self.buffer.snapshot()
            if window is None or not window.targets or not window.audio.any():
                continue
            started = time.perf_counter()
            result = models.analyze(window, self.separators)
            if self.stopping.is_set():
                break
            self.analyses.append({
                "end_s": window.end_frame / FPS,
                "elapsed_s": time.perf_counter() - started,
                "separation_s": result["separation_s"],
                "transcription_s": result["transcription_s"],
                "status": result["status"],
                "candidate_tracks": list(window.targets),
            })
            for command in result["commands"]:
                command = {**command, "reported_at_s": round(time.perf_counter() - self.clock_origin, 3)}
                current = self.history.add(command)
                if current is not None:
                    self.selected_id = current["track_id"]
                    if self.view is not None:
                        self.view.publish_command(self.selected_id, current["text"], current["start_s"])
                        preview = self.last_preview
                        if preview is not None:
                            self.view.publish_frame(*preview, self.selected_id)
            if result["status"] == "ambiguous":
                self.status("检测到重叠指令，暂时无法分清是谁说的")
            elif result["status"] == "accepted":
                self.status("已收到指令，继续听")
            else:
                self.status("正在听，等待指令")

    def result(self, status, error):
        return {
            "status": status, "error": error,
            "replay": str(self.args.replay) if self.args.replay is not None else None,
            "cues": self.args.cue, "frames": self.frame_count,
            "audio_samples": self.audio_samples, "commands": self.history.events,
            "analyses": self.analyses,
        }


class LiveApplication:
    def __init__(self, args):
        self.args = args
        self.view = None
        self.models = None
        self.worker = None
        self.session = None

    def execute(self, session):
        status, error = "completed", None
        try:
            session.status("准备本地语音模型…", True)
            if self.models is None:
                self.models = ListeningModels(self.args)
            session.status("正在打开视频和音频…", True)
            session.run(self.models)
            if session.stopping.is_set():
                status = "stopped"
            elif session.frame_count == 0 or session.audio_samples == 0:
                raise RuntimeError("没有收到完整的摄像头和麦克风数据")
        except Exception as exc:
            status, error = "failed", str(exc)
        finally:
            session.close()
            if session.capture_worker is not None:
                session.capture_worker.join()
        result = session.result(status, error)
        now = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        path = self.args.receipt or ROOT / "runs" / f"{now}_p4_active_listening_live" / "receipt.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        message = error or ("回放完成" if self.args.replay is not None and status == "completed" else "已停止")
        session.status(message, False)
        if self.args.headless:
            print(json.dumps({"receipt": str(path), **result}, ensure_ascii=False))
        return int(status == "failed")

    def start(self):
        if self.worker is not None and self.worker.is_alive():
            return
        self.session = ListeningSession(self.args, self.view)
        self.worker = threading.Thread(target=self.execute, args=(self.session,), name="live-listening")
        self.worker.start()

    def stop(self):
        if self.session is not None:
            self.session.close()

    def run(self):
        if self.args.headless:
            session = ListeningSession(self.args)
            try:
                return self.execute(session)
            except KeyboardInterrupt:
                session.close()
                return 130
        from .active_listening_live_ui import ListeningWindow

        self.view = ListeningWindow(on_start=self.start, on_stop=self.stop,
                                    cue=" / ".join(self.args.cue), replay=self.args.replay is not None)
        try:
            self.view.run()
        finally:
            self.stop()
            if self.worker is not None:
                self.worker.join()
        return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, help="play a local video through the live pipeline")
    parser.add_argument("--cue", action="append", help="accepted spoken cue, repeat for alternatives")
    parser.add_argument("--language", default="zh", help="ASR language code or auto")
    parser.add_argument("--video-device", help="Windows DirectShow camera name")
    parser.add_argument("--audio-device", help="Windows DirectShow microphone name")
    parser.add_argument("--ffmpeg", default="ffmpeg")
    parser.add_argument("--receipt", type=Path)
    parser.add_argument("--headless", action="store_true", help="verify a local replay without opening the UI")
    args = parser.parse_args()
    args.cue = tuple(args.cue or ["元仔"])
    if args.language == "auto":
        args.language = None
    if args.replay is not None:
        args.replay = args.replay.resolve()
        if not args.replay.is_file():
            parser.error(f"Replay file does not exist: {args.replay}")
    if args.headless and args.replay is None:
        parser.error("--headless requires --replay")
    return LiveApplication(args).run()


if __name__ == "__main__":
    raise SystemExit(main())
