"""Read-only recording from the original T1 camera stream."""
import subprocess
from datetime import datetime
from urllib.parse import urlsplit

from .teaching_session import WINDOW_FLAGS, write_json


def rtsp_input(url):
    parsed = urlsplit(url)
    if parsed.scheme != "rtsp" or not parsed.hostname or parsed.username is not None or parsed.password is not None:
        raise ValueError("请输入已确认的原厂 RTSP 地址，地址内不要包含账号或密码")
    if not parsed.path or parsed.query or parsed.fragment:
        raise ValueError("请填写原厂视频流的完整地址")
    return ["-rtsp_transport", "tcp", "-timeout", "5000000", "-i", url]


class Recording:
    def __init__(self, run, input_args):
        self.run = run
        self.video = run / "demonstration.mkv"
        self.progress = run / "capture-progress.txt"
        self.has_frames = False
        self.started_at = datetime.now().astimezone().isoformat()
        with (run / "capture.log").open("wb") as log:
            self.process = subprocess.Popen([
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-stats_period", "0.5",
                "-progress", str(self.progress), *input_args, "-map", "0:v:0", "-map", "0:a:0?",
                "-c", "copy", "-flush_packets", "1", str(self.video),
            ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=log, creationflags=WINDOW_FLAGS)

    def ready(self):
        if self.process.poll() is not None:
            raise ValueError("相机流已中断，请检查 capture.log")
        if self.has_frames:
            return True
        if not self.progress.is_file():
            return False
        for line in self.progress.read_text(encoding="ascii").splitlines():
            key, _, value = line.partition("=")
            if key in ("frame", "out_time_us") and value.strip().isdigit() and int(value) > 0:
                self.has_frames = True
                break
        return self.has_frames

    def stop(self):
        process = self.process
        try:
            if process.poll() is not None:
                raise ValueError("相机流提前结束，请检查 capture.log")
            try:
                process.stdin.write(b"q\n")
                process.stdin.flush()
                code = process.wait(timeout=12)
            except (OSError, subprocess.TimeoutExpired):
                process.kill()
                process.wait()
                raise ValueError("录像未能正常结束，请检查 capture.log") from None
            if code or not self.video.is_file() or self.video.stat().st_size == 0:
                raise ValueError("没有生成有效录像，请检查 capture.log")
        finally:
            process.stdin.close()
        write_json(self.run / "recording.json", {
            "started_at": self.started_at, "ended_at": datetime.now().astimezone().isoformat(),
            "video": self.video.name,
        })
        return self.video
