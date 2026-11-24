"""Transcribe the extracted waveform locally using CTranslate2 Whisper."""

from __future__ import annotations

import os
from pathlib import Path
from time import perf_counter
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import numpy as np


DEFAULT_MODEL = (
    Path(__file__).resolve().parents[1]
    / ".cache" / "active-listening" / "asr" / "faster-whisper-small"
)
SAMPLE_RATE = 16_000


def _load_decoder(model: str | Path | None, *, device: str = "cpu"):
    model_path = DEFAULT_MODEL if model is None else Path(model).expanduser().resolve()
    # Faster Whisper otherwise tries to download a tokenizer for incomplete local models.
    if not (model_path / "tokenizer.json").is_file():
        raise FileNotFoundError(f"Local ASR model with tokenizer.json not found: {model_path}")

    try:
        from faster_whisper import WhisperModel
    except ModuleNotFoundError as error:
        if error.name != "faster_whisper":
            raise
        raise RuntimeError("Install faster-whisper==1.2.1 in the Python environment.") from error

    decoder = WhisperModel(
        str(model_path),
        device=device,
        compute_type="int8_float16" if device == "cuda" else "int8",
        cpu_threads=min(8, os.cpu_count() or 1),
        local_files_only=True,
    )
    return decoder, model_path


def _decode(decoder, source: str | np.ndarray, language: str | None):
    output, info = decoder.transcribe(
        source,
        language=language,
        task="transcribe",
        beam_size=5,
        temperature=0.0,
        condition_on_previous_text=False,
        vad_filter=True,
    )
    raw_segments = list(output)
    segments = [
        {"start_s": float(segment.start), "end_s": float(segment.end), "text": segment.text.strip()}
        for segment in raw_segments
    ]
    return "".join(segment.text for segment in raw_segments).strip(), info.language if segments else None, segments


def _receipt(text, language, segments, model_path, started):
    return {
        "text": text,
        "language": language,
        "segments": segments,
        "backend": "faster-whisper",
        "model": str(model_path),
        "inference_seconds": perf_counter() - started,
    }


def transcribe(
    wave_path: Path, *, model: str | Path | None = None, language: str | None = None
) -> dict:
    """Return text and segment times in the supplied WAV's timeline."""
    if not wave_path.is_file():
        raise FileNotFoundError(f"Target waveform not found: {wave_path}")
    decoder, model_path = _load_decoder(model)
    started = perf_counter()
    text, detected_language, segments = _decode(decoder, str(wave_path), language)
    return _receipt(text, detected_language, segments, model_path, started)


def transcribe_ranges(
    audio: np.ndarray,
    *,
    ranges: list[tuple[int, int, int]],
    model: str | Path | None = None,
    language: str | None = None,
) -> dict:
    """Decode each selected identity independently on the original 16 kHz timeline."""
    if audio.ndim != 1 or audio.dtype.name != "float32":
        raise ValueError("Target audio must be a mono float32 array at 16 kHz")
    decoder, model_path = _load_decoder(model)
    started = perf_counter()
    transcript = []
    languages = set()
    segments = []
    previous_end = 0
    for start, end, track_id in ranges:
        if not previous_end <= start < end <= len(audio):
            raise ValueError("ASR ranges must be ordered, nonempty, and within the audio")
        previous_end = end
        text, detected_language, decoded = _decode(decoder, audio[start:end], language)
        if text:
            transcript.append(text)
        if detected_language is not None:
            languages.add(detected_language)
        start_s, end_s = start / SAMPLE_RATE, end / SAMPLE_RATE
        for segment in decoded:
            segment["start_s"] = min(end_s, start_s + max(0.0, segment["start_s"]))
            segment["end_s"] = min(end_s, max(segment["start_s"], start_s + segment["end_s"]))
            segment["track_id"] = track_id
        segments.extend(decoded)

    detected_language = next(iter(languages)) if len(languages) == 1 else None
    return _receipt("\n".join(transcript), detected_language, segments, model_path, started)
