"""Find addressed commands in separate, synchronized speaker waveforms."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from pathlib import Path
import re
import unicodedata

import numpy as np

from .active_listening_asr import SAMPLE_RATE, _load_decoder


_HAN = r"\u3400-\u9fff\uf900-\ufaff"
_WORD = rf"[^\W_{_HAN}]"
_TOKEN = re.compile(rf"[{_HAN}]|{_WORD}+(?:['’]{_WORD}+)*")
_SENTENCE_END = re.compile(r"[.!?。！？…;；\n]+")
_CLAUSE_COMMA = frozenset(",，")
_OPEN_QUOTE = frozenset("\"'‘“「『«‹")
_BODY_DELIMITERS = " \t\r\n,，、:：-—"
_CLAUSE_PAUSE_S = 0.30
_ALIAS_PAUSE_S = 0.20
# Spellings returned by the local model for Windows Mandarin voices saying the name.
_YUANZAI_ALIASES = ("元梓", "元資", "源資", "元子", "原子", "袁姿", "原宰", "原载", "元宰")


def _normalized(token):
    return unicodedata.normalize("NFKC", token).casefold().replace("’", "'")


@dataclass(frozen=True)
class _Token:
    text: str
    offset: int
    end_offset: int
    start_s: float | None = None
    end_s: float | None = None


@dataclass(frozen=True)
class _Detection:
    event: dict
    cue_end_s: float


def _segment_tokens(segment, text):
    matches = list(_TOKEN.finditer(text))
    word_times = [
        (_normalized(match[0]), float(word.start), float(word.end))
        for word in getattr(segment, "words", None) or ()
        for match in _TOKEN.finditer(word.word)
    ]
    normalized = [_normalized(match[0]) for match in matches]
    if normalized == [word[0] for word in word_times]:
        return [
            _Token(word[0], match.start(), match.end(), word[1], word[2])
            for match, word in zip(matches, word_times)
        ]
    return [_Token(value, match.start(), match.end()) for value, match in zip(normalized, matches)]


def _cue_location(text, tokens, index, segment_starts_clause, language):
    anchor = index
    if index and language == "en" and tokens[index - 1].text in {"but", "and"}:
        anchor -= 1
    first = tokens[anchor]
    previous = tokens[anchor - 1] if anchor else None
    between = text[previous.end_offset if previous else 0:first.offset]
    if any(character in _OPEN_QUOTE for character in between):
        return False
    if previous is None:
        return segment_starts_clause
    if _SENTENCE_END.search(between):
        return True
    if not _CLAUSE_COMMA.intersection(between):
        return False
    if anchor != index:
        return True
    return (first.start_s is not None and previous.end_s is not None
            and first.start_s - previous.end_s >= _CLAUSE_PAUSE_S)


def _separate_address(text, tokens, after_cue):
    if after_cue == len(tokens):
        return False
    last, first_body = tokens[after_cue - 1:after_cue + 1]
    separator = text[last.end_offset:first_body.offset]
    return (bool(_CLAUSE_COMMA.intersection(separator))
            or (first_body.start_s is not None and last.end_s is not None
                and first_body.start_s - last.end_s >= _ALIAS_PAUSE_S))


class CommandRecognizer:
    """Keep one local Whisper decoder and attribute a cue to its speaker track."""

    def __init__(
        self, *, cues=("元仔",), language: str = "zh", model: str | Path | None = None,
        device: str = "cpu",
    ):
        patterns = [
            (tuple(_normalized(match[0]) for match in _TOKEN.finditer(cue)), cue.strip(), False)
            for cue in cues
        ]
        if not patterns or any(not pattern for pattern, _, _ in patterns):
            raise ValueError("At least one spoken command cue is required")
        if language == "zh" and (("元", "仔"), "元仔", False) in patterns:
            patterns.extend((tuple(alias), "元仔", True) for alias in _YUANZAI_ALIASES)
        self.cues = sorted(patterns, key=lambda pair: len(pair[0]), reverse=True)
        self.language = language
        self.model = model
        self.device = device
        self.decoder = None

    def _find_commands(self, segments, track_id, start_s, duration):
        detections = []
        previous_end = None
        previous_text = ""

        def time_at(relative_s):
            return start_s + min(duration, max(0.0, relative_s))

        for segment in segments:
            text = segment.text.strip()
            if not text:
                continue
            tokens = _segment_tokens(segment, text)
            words = tuple(token.text for token in tokens)
            segment_start = tokens[0].start_s if tokens and tokens[0].start_s is not None else segment.start
            segment_starts_clause = (
                previous_end is None or bool(_SENTENCE_END.fullmatch(previous_text[-1:]))
                or segment_start - previous_end >= _CLAUSE_PAUSE_S
            )
            locations = []
            for index in range(len(tokens)):
                for pattern, cue, alias in self.cues:
                    after_cue = index + len(pattern)
                    if (words[index:after_cue] == pattern
                            and (not alias or _separate_address(text, tokens, after_cue))
                            and _cue_location(text, tokens, index, segment_starts_clause, self.language)):
                        locations.append((index, after_cue, cue))
                        break

            for location_index, (index, after_cue, cue) in enumerate(locations):
                if after_cue == len(tokens):
                    continue
                first, last_cue = tokens[index], tokens[after_cue - 1]
                sentence_end = _SENTENCE_END.search(text, last_cue.end_offset)
                before_next_cue = (tokens[locations[location_index + 1][0]].offset
                                   if location_index + 1 < len(locations) else len(text))
                end_offset = min(sentence_end.end() if sentence_end else len(text), before_next_cue)
                body = text[last_cue.end_offset:end_offset].strip(_BODY_DELIMITERS)
                if not _TOKEN.search(body):
                    continue
                final_token = next(token for token in reversed(tokens) if token.offset < end_offset)
                event_start = time_at(segment.start if first.start_s is None else first.start_s)
                event_end = time_at(segment.end if final_token.end_s is None else final_token.end_s)
                cue_end = time_at(segment.end if last_cue.end_s is None else last_cue.end_s)
                if event_start < event_end:
                    detections.append(_Detection({
                        "track_id": track_id, "text": body,
                        "transcript": text[first.offset:end_offset].strip(_BODY_DELIMITERS),
                        "start_s": event_start, "end_s": event_end, "cue": cue,
                    }, cue_end))
            previous_end = tokens[-1].end_s if tokens and tokens[-1].end_s is not None else segment.end
            previous_text = text
        return detections

    def prepare(self):
        if self.decoder is None:
            options = {} if self.device == "cpu" else {"device": self.device}
            self.decoder, _ = _load_decoder(self.model, **options)

    def recognize(self, tracks: dict[int, np.ndarray], *, start_s: float) -> dict:
        """Decode mono float32 tracks at 16 kHz on their shared session timeline."""
        start_s = float(start_s)
        if not isfinite(start_s):
            raise ValueError("The listening window start time must be finite")
        diagnostics = []
        detections = []
        for track_id, audio in sorted(tracks.items()):
            if audio.ndim != 1 or audio.dtype != np.float32:
                raise ValueError("The speaker waveform must be a mono float32 array at 16 kHz")
            transcript = ""
            if audio.any():
                self.prepare()
                segments, _ = self.decoder.transcribe(
                    audio, language=self.language, task="transcribe", beam_size=5, temperature=0.0,
                    condition_on_previous_text=False, vad_filter=True, word_timestamps=True,
                )
                segments = list(segments)
                transcript = "".join(segment.text for segment in segments).strip()
                detections.extend(self._find_commands(segments, int(track_id), start_s, len(audio) / SAMPLE_RATE))
            diagnostics.append({"track_id": int(track_id), "transcript": transcript})

        detections.sort(key=lambda item: item.event["start_s"])
        overlaps = set()
        for index, first in enumerate(detections):
            for other_index in range(index + 1, len(detections)):
                other = detections[other_index]
                if other.event["start_s"] >= first.cue_end_s:
                    break
                if first.event["track_id"] != other.event["track_id"]:
                    overlaps.update((index, other_index))

        commands = [item.event for index, item in enumerate(detections) if index not in overlaps]
        ambiguous = [item.event for index, item in enumerate(detections) if index in overlaps]
        status = "ambiguous" if ambiguous else "accepted" if commands else "no_command"
        return {"status": status, "command": commands[-1] if commands else None,
                "commands": commands, "ambiguous": ambiguous, "tracks": diagnostics}
