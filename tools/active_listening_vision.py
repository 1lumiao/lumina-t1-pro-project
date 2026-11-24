"""Select and follow a face in a local recording for MoMuSE."""

from collections import deque
from contextlib import closing
from dataclasses import dataclass, field
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import ssl
import subprocess
import tempfile
import time
from urllib.request import urlopen

import numpy as np

if __package__:
    from .momuse_replay import FPS, INITIAL_FRAMES, ROOT
else:
    from momuse_replay import FPS, INITIAL_FRAMES, ROOT


MODEL_CACHE = ROOT / ".cache" / "active-listening" / "vision"
MODEL_SOURCE = "https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models"
DETECTOR = (
    "face_detection_yunet", "face_detection_yunet_2023mar.onnx",
    "8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4",
)
RECOGNIZER = (
    "face_recognition_sface", "face_recognition_sface_2021dec.onnx",
    "0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79",
)
LOCK_FRAMES = 5
SWITCH_FRAMES = FPS
RECENT_TRACK_FRAMES = FPS * 2
DETECTION_SCORE = 0.8
MAX_DETECTOR_SIDE = 640
IDENTITY_COSINE = 0.363  # OpenCV SFace example threshold for LFW
FACE_SIZE = 224
APERTURE_SIZE = 112
FACE_CONTEXT = 1.5  # Crop side in multiples of the detected face height
CROP_SMOOTHING_ALPHA = 0.10


def _hash_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as data:
        while chunk := data.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def _https_context():
    try:
        return ssl.create_default_context()
    except ssl.SSLError:
        # A malformed native certificate can prevent Python from loading the store.
        import certifi

        return ssl.create_default_context(cafile=certifi.where())


def _model_file(spec, override=None):
    family, name, expected = spec
    url = f"{MODEL_SOURCE}/{family}/{name}"
    path = Path(override).resolve() if override is not None else MODEL_CACHE / name
    if override is not None:
        return path, {"path": str(path), "sha256": _hash_file(path)}
    if not path.is_file() or _hash_file(path) != expected:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".onnx.part", delete=False) as file:
            partial = Path(file.name)
        try:
            try:
                with urlopen(url, timeout=30, context=_https_context()) as response, partial.open("wb") as file:
                    shutil.copyfileobj(response, file)
            except (ImportError, ssl.SSLError):
                # Some Windows certificate stores contain entries Python's OpenSSL rejects.
                # Windows curl validates TLS through the native certificate backend.
                system_root = os.environ.get("SystemRoot")
                system_curl = Path(system_root) / "System32" / "curl.exe" if system_root else None
                curl = str(system_curl) if system_curl and system_curl.is_file() else shutil.which("curl.exe")
                if curl is None:
                    raise
                subprocess.run([curl, "--fail", "--location", "--silent", "--show-error",
                                "--connect-timeout", "10", "--max-time", "60",
                                "--output", str(partial), url], check=True)
            if _hash_file(partial) != expected:
                raise ValueError(f"SHA-256 mismatch for {name}")
            partial.replace(path)
        finally:
            partial.unlink(missing_ok=True)
    return path, {"path": str(path), "url": url, "sha256": expected}


def _video_info(ffprobe, path):
    probe = subprocess.run(
        [ffprobe, "-v", "error", "-select_streams", "v:0", "-show_entries",
         "stream=width,height,start_time:stream_side_data=rotation:format=start_time",
         "-of", "json", str(path)],
        check=True, stdout=subprocess.PIPE,
    )
    info = json.loads(probe.stdout)
    streams = info["streams"]
    if not streams:
        raise ValueError(f"No video stream in {path}")
    stream = streams[0]
    width, height = stream["width"], stream["height"]
    for data in stream.get("side_data_list", ()):
        if abs(data.get("rotation", 0)) % 180 == 90:
            width, height = height, width
            break
    origin = float(info.get("format", {}).get("start_time", 0))
    video_start = float(stream.get("start_time", origin)) - origin
    first_frame = max(0, math.floor(video_start * FPS + 0.5))
    return width, height, first_frame


def _video_frames(ffmpeg, path, width, height, first_frame):
    command = [ffmpeg, "-v", "error", "-i", str(path), "-map", "0:v:0",
               "-vf", f"fps={FPS}:start_time=0", "-pix_fmt", "bgr24", "-threads:v", "1",
               "-f", "rawvideo", "pipe:1"]
    frame_bytes = width * height * 3
    with subprocess.Popen(command, stdout=subprocess.PIPE) as decoder:
        try:
            index = 0
            while pixels := decoder.stdout.read(frame_bytes):
                if len(pixels) != frame_bytes:
                    raise ValueError(f"Incomplete video frame in {path}")
                # The fps filter pads with its first frame before the video stream starts.
                # Treat those samples as missing so attention cannot lock before an image exists.
                yield None if index < first_frame else np.frombuffer(pixels, dtype=np.uint8).reshape(height, width, 3)
                index += 1
            if decoder.wait():
                raise subprocess.CalledProcessError(decoder.returncode, command)
        finally:
            if decoder.poll() is None:
                decoder.kill()


@dataclass
class Face:
    row: np.ndarray
    embedding: np.ndarray
    crop_xyh: np.ndarray = field(init=False)

    def __post_init__(self):
        mouth_x, mouth_y = self.row[10:14].reshape(2, 2).mean(axis=0)
        self.crop_xyh = np.array([mouth_x, mouth_y, self.row[3]], dtype=np.float32)

    @property
    def center(self):
        return self.row[:2] + self.row[2:4] / 2


class FaceModels:
    def __init__(self, cv2, detector_path, recognizer_path, width, height):
        self.cv2 = cv2
        scale = min(1.0, MAX_DETECTOR_SIDE / max(width, height))
        self.size = (max(1, round(width * scale)), max(1, round(height * scale)))
        self.resize = self.size != (width, height)
        self.unscale = np.array([width / self.size[0], height / self.size[1]] * 7, np.float32)
        self.detector = cv2.FaceDetectorYN.create(str(detector_path), "", self.size, DETECTION_SCORE)
        self.recognizer = cv2.FaceRecognizerSF.create(str(recognizer_path), "")

    def detect(self, frame):
        image = self.cv2.resize(frame, self.size, interpolation=self.cv2.INTER_AREA) if self.resize else frame
        _, rows = self.detector.detect(image)
        if rows is None:
            return
        for row in rows:
            if self.resize:
                row[:14] *= self.unscale
            aligned = self.recognizer.alignCrop(frame, row)
            embedding = self.recognizer.feature(aligned).ravel().copy()
            norm = np.linalg.norm(embedding)
            if norm > 0 and np.isfinite(norm):
                yield Face(row, embedding / norm)

    def aperture(self, frame, face):
        # Author demo clips center the lips. Set a face-scale square around that point
        # before applying the authors' 224 px resize and 112 px center aperture.
        x, y, height = map(float, face.crop_xyh)
        scale = FACE_SIZE / (FACE_CONTEXT * height)
        transform = self.cv2.getRotationMatrix2D((x, y), 0, scale)
        transform[:, 2] += [FACE_SIZE / 2 - x, FACE_SIZE / 2 - y]
        crop = self.cv2.warpAffine(frame, transform, (FACE_SIZE, FACE_SIZE),
                                   borderMode=self.cv2.BORDER_REPLICATE)
        inset = (FACE_SIZE - APERTURE_SIZE) // 2
        inner = crop[inset:inset + APERTURE_SIZE, inset:inset + APERTURE_SIZE]
        return self.cv2.cvtColor(inner, self.cv2.COLOR_BGR2GRAY).astype(np.float32) / 255


@dataclass
class Track:
    appearance: np.ndarray
    center: np.ndarray
    last_frame: int
    crop_xyh: np.ndarray


class FaceTracks:
    def __init__(self):
        self.tracks = {}
        self.next_id = 1

    def update(self, frame, faces, selected_id):
        self.tracks = {key: track for key, track in self.tracks.items()
                       if key == selected_id or frame - track.last_frame <= RECENT_TRACK_FRAMES}
        centers = [face.center for face in faces]
        pairs = []
        for index, face in enumerate(faces):
            for track_id, track in self.tracks.items():
                similarity = float(track.appearance @ face.embedding)
                if similarity < IDENTITY_COSINE:
                    continue
                # Use position only as a tie-breaker for continuous tracks. After a gap,
                # a different face at the old location cannot substitute for appearance.
                if frame == track.last_frame + 1:
                    distance = np.linalg.norm(centers[index] - track.center)
                    similarity -= 0.08 * min(distance / max(1, face.row[3]), 1)
                pairs.append((-similarity, track_id, index))

        observed = {}
        claimed = set()
        for _, track_id, index in sorted(pairs):
            if track_id in observed or index in claimed:
                continue
            track = self.tracks[track_id]
            face = faces[index]
            appearance = 0.85 * track.appearance + 0.15 * face.embedding
            track.appearance = appearance / np.linalg.norm(appearance)
            track.center = centers[index]
            track.last_frame = frame
            alpha = CROP_SMOOTHING_ALPHA
            face.crop_xyh = (1 - alpha) * track.crop_xyh + alpha * face.crop_xyh
            track.crop_xyh = face.crop_xyh
            observed[track_id] = face
            claimed.add(index)
        for index, face in enumerate(faces):
            if index not in claimed:
                track_id = self.next_id
                self.next_id += 1
                self.tracks[track_id] = Track(face.embedding, centers[index], frame, face.crop_xyh)
                observed[track_id] = face
        return observed


def _track_frames(frames, detect, aperture, width, height, target_x, *, include_switch_context=False):
    tracks = FaceTracks()
    focus = np.array([target_x * width, height / 2], dtype=np.float32)
    selected_id = pending_id = None
    pending_count = missing = 0
    zero = np.zeros((APERTURE_SIZE, APERTURE_SIZE), dtype=np.float32)
    crops, preview, segments, events, positions = [], [], [], [], []
    alternate_context = {}

    for frame_index, frame in enumerate(frames):
        detections = [] if frame is None else list(detect(frame))
        observed = tracks.update(frame_index, detections, selected_id)
        frame_apertures = ({track_id: aperture(frame, face) for track_id, face in observed.items()}
                           if include_switch_context else {})
        crop = zero
        if selected_id in observed:
            if missing:
                events.append({"type": "reacquire", "frame": frame_index,
                               "track_id": selected_id, "missing_frames": missing})
            missing = pending_count = 0
            pending_id = None
            crop = (frame_apertures[selected_id] if include_switch_context
                    else aperture(frame, observed[selected_id]))
        else:
            if selected_id is not None:
                if not missing:
                    events.append({"type": "loss", "frame": frame_index, "track_id": selected_id})
                missing += 1
            closest = min(observed, default=None,
                          key=lambda key: (float(np.linalg.norm(observed[key].center - focus)), key))
            if closest is None or closest != pending_id:
                pending_count = 0
                preview.clear()
                pending_id = closest
            if closest is not None:
                pending_count += 1
                if selected_id is None:
                    preview.append(frame_apertures[closest] if include_switch_context
                                   else aperture(frame, observed[closest]))
                    if pending_count >= LOCK_FRAMES:
                        first = frame_index + 1 - LOCK_FRAMES
                        selected_id = closest
                        segments.append({"start_frame": first, "track_id": selected_id})
                        events.append({"type": "lock", "frame": frame_index, "start_frame": first,
                                       "track_id": selected_id})
                        crops[first:] = preview[:-1]
                        for position in positions[first:]:
                            position["selected_track_id"] = selected_id
                        crop = preview[-1]
                        preview.clear()
                elif min(missing, pending_count) >= SWITCH_FRAMES:
                    segments[-1]["end_frame"] = frame_index
                    event = {"type": "switch", "frame": frame_index, "track_id": closest,
                             "previous_track_id": selected_id, "missing_frames": missing,
                             "candidate_frames": pending_count}
                    selected_id = closest
                    segment = {"start_frame": frame_index, "track_id": selected_id}
                    history = alternate_context.get(selected_id)
                    if history is not None and len(history) == INITIAL_FRAMES:
                        context_start = frame_index - INITIAL_FRAMES
                        event["context_start_frame"] = segment["context_start_frame"] = context_start
                        segment["context_faces"] = np.stack(history)
                    events.append(event)
                    segments.append(segment)
                    crop = (frame_apertures[selected_id] if include_switch_context
                            else aperture(frame, observed[selected_id]))
                    missing = 0
        if include_switch_context:
            # Drop an absent identity's buffer so every retained frame is contiguous.
            alternate_context = {
                track_id: alternate_context[track_id] if track_id in alternate_context else deque(maxlen=INITIAL_FRAMES)
                for track_id in frame_apertures if track_id != selected_id
            }
            for track_id, history in alternate_context.items():
                history.append(frame_apertures[track_id])
        crops.append(crop)
        positions.append({
            "frame": frame_index,
            "selected_track_id": selected_id,
            "faces": [{"track_id": track_id, "box_xywh": [round(float(x), 2) for x in face.row[:4]],
                       "confidence": round(float(face.row[-1]), 4)}
                      for track_id, face in sorted(observed.items())],
        })
    if segments:
        segments[-1]["end_frame"] = len(crops)
    faces = np.stack(crops) if crops else np.empty((0, APERTURE_SIZE, APERTURE_SIZE), dtype=np.float32)
    return faces, segments, {"events": events, "positions": positions}


def track_target(
    video: Path, *, ffmpeg: str = "ffmpeg", ffprobe: str = "ffprobe", target_x: float = 0.5,
    detector_model: Path | None = None, include_switch_context: bool = False,
) -> tuple[np.ndarray, list[dict], dict]:
    """Return grayscale apertures, selected runs, and tracking evidence at 25 fps.

    A switched run may carry one second of preceding candidate apertures for model
    initialization. The context is separate from the selected run's output bounds.
    """
    if not math.isfinite(target_x) or not 0 <= target_x <= 1:
        raise ValueError("target_x must be between 0 and 1")
    import cv2

    started = time.perf_counter()
    width, height, first_frame = _video_info(ffprobe, video)
    detector, detector_source = _model_file(DETECTOR, detector_model)
    recognizer, recognizer_source = _model_file(RECOGNIZER)
    models = FaceModels(cv2, detector, recognizer, width, height)
    with closing(_video_frames(ffmpeg, video, width, height, first_frame)) as frames:
        faces, segments, diagnostics = _track_frames(
            frames, models.detect, models.aperture, width, height, target_x,
            include_switch_context=include_switch_context,
        )
    diagnostics.update({
        "elapsed_s": time.perf_counter() - started,
        "source": {"video": str(video), "width_px": width, "height_px": height, "opencv": cv2.__version__,
                   "first_video_frame": first_frame,
                   "detector": detector_source, "recognizer": recognizer_source},
        "settings": {"fps": FPS, "video_start_s": 0, "target_x": target_x, "target_y": 0.5,
                     "lock_frames": LOCK_FRAMES, "switch_missing_frames": SWITCH_FRAMES,
                     "switch_candidate_frames": SWITCH_FRAMES, "recent_track_frames": RECENT_TRACK_FRAMES,
                     "switch_context_enabled": include_switch_context, "switch_context_frames": INITIAL_FRAMES,
                     "detector_score": DETECTION_SCORE, "detector_max_side_px": MAX_DETECTOR_SIDE,
                     "identity_cosine": IDENTITY_COSINE, "context_face_height_ratio": FACE_CONTEXT,
                     "crop_smoothing_alpha": CROP_SMOOTHING_ALPHA, "crop_roll_compensation": False,
                     "face_size_px": FACE_SIZE, "aperture_size_px": APERTURE_SIZE},
    })
    return faces, segments, diagnostics
