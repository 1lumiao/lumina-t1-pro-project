"""Supply timestamped webcam frames and microphone samples on one timeline."""

from collections.abc import Iterator
from contextlib import contextmanager, suppress
from dataclasses import dataclass
import os
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time

import numpy as np

if __package__:
    from .momuse_replay import FPS, SAMPLE_RATE
else:
    from momuse_replay import FPS, SAMPLE_RATE


@dataclass(frozen=True, slots=True)
class CapturePacket:
    """PTS in seconds and a BGR frame or mono 16 kHz float32 samples."""

    pts: float
    video: np.ndarray | None = None
    audio: np.ndarray | None = None

    def __post_init__(self) -> None:
        if (self.video is None) == (self.audio is None):
            raise ValueError("A capture packet requires exactly one payload")


@dataclass(frozen=True, slots=True)
class _CameraDevices:
    video: str | None
    audio: str | None


def _directshow_devices(output: str) -> dict[str, list[tuple[str, str]]]:
    devices: dict[str, list[tuple[str, str]]] = {"video": [], "audio": []}
    legacy_kind = ""
    kinds: set[str] = set()
    for line in output.splitlines():
        match = re.match(r"^\[dshow [^]]+\]\s+(.*)$", line)
        if not match:
            continue
        message = match[1]
        if message.startswith("DirectShow video devices"):
            legacy_kind = "video"
        elif message.startswith("DirectShow audio devices"):
            legacy_kind = "audio"
        elif entry := re.fullmatch(r'"(.*)"(?: \(([^()]*)\))?', message):
            name = entry[1]
            kinds = devices.keys() & set((entry[2] or legacy_kind).split(", "))
            for kind in kinds:
                devices[kind].append((name, name))
        elif alternative := re.fullmatch(r'Alternative name "(.*)"', message):
            for kind in kinds:
                devices[kind][-1] = (devices[kind][-1][0], alternative[1])
            kinds.clear()
    return devices


def _choose_device(kind: str, candidates: list[tuple[str, str]], choice: str | None) -> str:
    for friendly, identifier in candidates:
        if choice is None or choice in (friendly, identifier):
            return identifier
    available = "、".join(friendly for friendly, _ in candidates)
    label = "摄像头" if kind == "video" else "麦克风"
    if choice is None:
        raise RuntimeError(f"DirectShow 没有发现可用的{label}")
    raise RuntimeError(f"DirectShow 找不到{label} {choice!r}。可用设备为 {available or '无'}")


def _kill(process: subprocess.Popen) -> None:
    if process.poll() is None:
        with suppress(ProcessLookupError):
            process.kill()


class _PipeReader:
    # Windows Python may report the FFmpeg pipe as seekable. PyAV needs a read-only view.
    def __init__(self, pipe):
        self.read = pipe.read


class CaptureSource:
    """One use on a capture worker, with cancellation callable from any thread."""

    def __init__(self, ffmpeg: str, source: Path | _CameraDevices, *, realtime: bool):
        self._ffmpeg = ffmpeg
        self._source = source
        self._realtime = realtime
        self._closed = threading.Event()
        self._lock = threading.Lock()
        self._started = False
        self._process: subprocess.Popen | None = None

    def close(self) -> None:
        self._closed.set()
        with self._lock:
            if self._process is not None:
                _kill(self._process)

    @contextmanager
    def _launch(self, arguments: list[str], *, stderr):
        with self._lock:
            process = None
            if not self._closed.is_set():
                process = subprocess.Popen(
                    [self._ffmpeg, "-hide_banner", "-nostdin", *arguments],
                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=stderr,
                    bufsize=0, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                )
                self._process = process
        try:
            yield process
        finally:
            if process is not None:
                _kill(process)
                process.stdout.close()
                process.wait()
                with self._lock:
                    self._process = None

    def _input_arguments(self) -> list[str]:
        if isinstance(self._source, Path):
            # Frame-threaded decoding can queue the first video frames behind newer audio.
            return ["-threads:v", "1", "-i", str(self._source)]

        with self._launch(
            ["-list_devices", "true", "-f", "dshow", "-i", "dummy"],
            stderr=subprocess.STDOUT,
        ) as process:
            if process is None:
                return []
            output, _ = process.communicate()
        if self._closed.is_set():
            return []
        devices = _directshow_devices(output.decode("utf-8", errors="replace"))
        video = _choose_device("video", devices["video"], self._source.video)
        audio = _choose_device("audio", devices["audio"], self._source.audio)
        # Request the native camera format. The output filter resamples onto the model cadence.
        return ["-f", "dshow", "-audio_buffer_size", "40", "-use_video_device_timestamps", "false",
                "-rtbufsize", "64M", "-analyzeduration", "100000", "-probesize", "1000000",
                "-i", f"video={video}:audio={audio}"]

    def __iter__(self) -> Iterator[CapturePacket]:
        with self._lock:
            if self._closed.is_set() or self._started:
                return
            self._started = True
        try:
            yield from self._packets()
        finally:
            self.close()

    def _packets(self) -> Iterator[CapturePacket]:
        import av

        input_arguments = self._input_arguments()
        if self._closed.is_set():
            return
        arguments = [
            "-loglevel", "error", *input_arguments, "-map", "0:v:0", "-map", "0:a:0",
            "-vf", f"fps={FPS}", "-c:v", "rawvideo", "-pix_fmt", "bgr24", "-threads:v", "1",
            "-c:a", "pcm_f32le", "-ar", str(SAMPLE_RATE), "-ac", "1",
            "-max_interleave_delta", "100000", "-flush_packets", "1", "-f", "nut", "pipe:1",
        ]
        with tempfile.TemporaryFile() as error_log, self._launch(arguments, stderr=error_log) as process:
            if process is None:
                return
            start = None
            decode_error = None
            try:
                with av.open(_PipeReader(process.stdout), format="nut",
                             options={"analyzeduration": "100000"}) as container:
                    for frame in container.decode(video=0, audio=0):
                        if self._closed.is_set():
                            return
                        pts = float(frame.pts * frame.time_base)
                        if self._realtime:
                            if start is None:
                                start = time.monotonic() - pts
                            if self._closed.wait(max(0.0, start + pts - time.monotonic())):
                                return
                        if isinstance(frame, av.VideoFrame):
                            yield CapturePacket(pts, video=frame.to_ndarray(format="bgr24"))
                        else:
                            yield CapturePacket(pts, audio=frame.to_ndarray().reshape(-1))
            except av.FFmpegError as error:
                decode_error = error
                _kill(process)
            if self._closed.is_set():
                return
            if process.wait() != 0 or decode_error is not None:
                error_log.seek(0, os.SEEK_END)
                error_log.seek(max(0, error_log.tell() - 8192))
                details = error_log.read().decode("utf-8", errors="replace").strip()
                raise RuntimeError(f"FFmpeg 音视频采集失败。{details or decode_error}") from decode_error


def open_camera(*, ffmpeg: str = "ffmpeg", video_device: str | None = None,
                audio_device: str | None = None) -> CaptureSource:
    """Open a Windows webcam and microphone together inside a DirectShow graph."""
    return CaptureSource(ffmpeg, _CameraDevices(video_device, audio_device), realtime=False)


def open_replay(path: Path, *, ffmpeg: str = "ffmpeg", realtime: bool = True) -> CaptureSource:
    """Read a recording through the same packet interface as the webcam."""
    return CaptureSource(ffmpeg, Path(path), realtime=realtime)
