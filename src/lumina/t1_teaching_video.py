"""Full-resolution RGB recording independent of the slower RGB-D projection."""
import json
import queue
import subprocess
import threading
from pathlib import Path

from PIL import Image

from .t1_rgbd import decode_image
from .teaching_session import write_json


class TeachingVideo:
    def __init__(self, run, profile):
        self.run, self.profile = run, profile
        self.config = json.loads((Path(__file__).resolve().parents[2] / 'configs/t1_teaching_video.json').read_bytes())
        self.folder = run / 'video-rgb'
        self.folder.mkdir(exist_ok=True)
        self.queue = queue.Queue(maxsize=64)
        self.count = self.dropped = 0
        self.error = None
        self.previous_ns = 0
        self.first_ns = self.last_ns = None
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def accept(self, message, stamp, received):
        # Sample real source frames, never manufacture frames by interpolation.
        if stamp <= self.previous_ns or stamp - self.previous_ns < .9e9 / self.config['fps']:
            return
        meta = {key: getattr(message, key) for key in ('height', 'width', 'step', 'encoding')}
        try:
            self.queue.put_nowait((bytes(message.data), meta, stamp, received))
            self.previous_ns = stamp
        except queue.Full:
            self.dropped += 1

    def _write(self):
        try:
            with (self.run / 'video-frames.jsonl').open('w', encoding='utf-8', buffering=1) as index:
                while True:
                    item = self.queue.get()
                    if item is None:
                        return
                    raw, meta, stamp, received = item
                    rgb = decode_image(raw, meta, self.profile.get('channel_order'))
                    name = f'{self.count:07d}.jpg'
                    Image.fromarray(rgb).save(self.folder / name, quality=self.config['jpeg_quality'], subsampling=0)
                    index.write(json.dumps({'file': 'video-rgb/' + name, 'source_ns': stamp,
                                            'received_ns': received, 'width': meta['width'], 'height': meta['height']}) + '\n')
                    self.count += 1
                    self.first_ns = self.first_ns or stamp
                    self.last_ns = stamp
        except Exception as error:
            self.error = str(error)

    def snapshot(self):
        span = (self.last_ns or 0) - (self.first_ns or 0)
        return {'frames': self.count, 'dropped_frames': self.dropped, 'target_fps': self.config['fps'],
                'measured_fps': (self.count - 1) * 1e9 / span if span > 0 else None,
                'target_bitrate': self.config['bitrate'], 'error': self.error}

    def close(self):
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=.2)
                break
            except queue.Full:
                pass
        self.thread.join(timeout=12)
        if self.thread.is_alive():
            raise RuntimeError('连续视频写入尚未结束，原始帧已保留')
        if self.error:
            raise RuntimeError('连续视频记录失败：' + self.error)

    def encode(self, start_ns, end_ns, heartbeat=lambda: None, *, cancelled=lambda: False):
        rows = [json.loads(line) for line in (self.run / 'video-frames.jsonl').read_text(encoding='utf-8').splitlines()]
        rows = [row for row in rows if start_ns <= row['source_ns'] <= end_ns]
        if len(rows) < 2:
            raise RuntimeError('连续视频缺少有效帧，原始 RGB-D 已保留')
        listing = self.run / 'video-concat.txt'
        with listing.open('w', encoding='utf-8') as out:
            for i, row in enumerate(rows):
                out.write(f"file '{row['file']}'\n")
                duration = ((rows[i + 1]['source_ns'] - row['source_ns']) / 1e9 if i + 1 < len(rows)
                            else 1 / self.config['fps'])
                out.write(f'duration {duration:.9f}\n')
            out.write(f"file '{rows[-1]['file']}'\n")
        target = self.run / 'teaching-replay.mp4'
        pending = target.with_name('.teaching-replay.partial.mp4')
        with (self.run / 'video-encode.log').open('wb') as log:
            process = subprocess.Popen(['ffmpeg', '-nostdin', '-y', '-hide_banner', '-loglevel', 'error',
                '-f', 'concat', '-safe', '1', '-i', listing.name, '-vsync', 'vfr', '-c:v', self.config['codec'],
                '-preset', self.config['preset'], '-b:v', self.config['bitrate'], '-pix_fmt', 'yuv420p',
                '-movflags', '+faststart', pending.name], cwd=self.run, stdout=log, stderr=log)
            while process.poll() is None:
                if cancelled():
                    process.kill()
                    process.wait()
                    pending.unlink(missing_ok=True)
                    return
                heartbeat()
                try:
                    process.wait(timeout=.25)
                except subprocess.TimeoutExpired:
                    continue
        if process.returncode:
            raise RuntimeError('视频编码失败，请查看 video-encode.log；原始高清帧已保留')
        info = json.loads(subprocess.check_output(['ffprobe', '-v', 'error', '-show_streams', '-show_format',
                                                   '-of', 'json', str(pending)]))
        stream = next(row for row in info['streams'] if row['codec_type'] == 'video')
        metadata = {**self.snapshot(), 'source': self.config['source'], 'file': target.name,
                    'width': stream['width'], 'height': stream['height'], 'codec': stream['codec_name'],
                    'encoded_average_fps': stream.get('avg_frame_rate'), 'bit_rate': stream.get('bit_rate'),
                    'duration_s': float(info['format']['duration']), 'start_ns': rows[0]['source_ns'],
                    'end_ns': rows[-1]['source_ns'], 'recorded_frames': len(rows),
                    'timing': 'source timestamps; no interpolated frames'}
        metadata_path = self.run / 'teaching-replay.json'
        pending_metadata = metadata_path.with_name('.teaching-replay.tmp')
        write_json(pending_metadata, metadata)
        pending.replace(target)
        pending_metadata.replace(metadata_path)
        return metadata
