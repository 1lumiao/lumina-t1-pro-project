"""Incremental MoMuSE separation for an individual live face track."""

import numpy as np

from .momuse_replay import (
    HOP_FRAMES, INITIAL_FRAMES, SAMPLES_PER_FRAME, VIDEO_MEAN, VIDEO_STD,
    WINDOW_SAMPLES, estimate_window,
)


WINDOW_FRAMES = (WINDOW_SAMPLES + SAMPLES_PER_FRAME - 1) // SAMPLES_PER_FRAME


class TrackSeparator:
    """Preserve a track's model memory and emitted audio across overlapping snapshots."""

    def __init__(self, model, torch):
        self._model = model
        self._torch = torch
        self._device = next(model.parameters()).device
        self._end_frame = None

    def push(self, audio: np.ndarray, faces: np.ndarray, *, start_frame: int) -> np.ndarray:
        if self._end_frame is None or start_frame > self._end_frame:
            self._origin = self._end_frame = start_frame
            self._output_start = start_frame
            self._audio = self._visual = self._output = None
            self._memory = []

        audio_end = start_frame + len(audio) // SAMPLES_PER_FRAME
        available_end = min(audio_end, start_frame + len(faces))
        first_hop = self._end_frame + (INITIAL_FRAMES if self._output is None else HOP_FRAMES)
        if available_end >= first_hop:
            end = available_end - (available_end - first_hop) % HOP_FRAMES
            self._advance(audio, faces, start_frame, first_hop, end)

        result = np.zeros(len(audio), dtype=np.float32)
        overlap_start = max(start_frame, self._output_start)
        overlap_end = min(audio_end, self._end_frame)
        if overlap_start < overlap_end:
            samples = (overlap_end - overlap_start) * SAMPLES_PER_FRAME
            offset = (overlap_start - self._output_start) * SAMPLES_PER_FRAME
            emitted = self._output[0, offset:offset + samples].cpu().numpy()
            if not np.isfinite(emitted).all():
                raise RuntimeError("MoMuSE returned non-finite samples")
            destination = (overlap_start - start_frame) * SAMPLES_PER_FRAME
            result[destination:destination + samples] = emitted
        return result

    def _advance(self, audio, faces, start_frame, first_hop, end_frame):
        torch = self._torch
        samples_per_frame = SAMPLES_PER_FRAME
        previous_end = self._end_frame
        new_start = previous_end - start_frame
        new_end = end_frame - start_frame
        with torch.inference_mode():
            audio = torch.from_numpy(audio[new_start * samples_per_frame:new_end * samples_per_frame])
            audio = audio.to(self._device).unsqueeze(0)
            visual = (faces[new_start:new_end] - VIDEO_MEAN) / VIDEO_STD
            visual = torch.from_numpy(visual).to(self._device).unsqueeze(0)
            input_start = previous_end
            if self._audio is not None:
                input_start -= self._visual.shape[1]
                audio = torch.cat((self._audio, audio), dim=1)
                visual = torch.cat((self._visual, visual), dim=1)

            # Keep the current snapshot's output plus any preceding overlap the model needs.
            output_start = max(self._output_start, min(start_frame, previous_end - WINDOW_FRAMES))
            output = audio.new_empty((1, (end_frame - output_start) * samples_per_frame))
            emitted = previous_end * samples_per_frame
            output_base = output_start * samples_per_frame
            if self._output is not None:
                old_offset = (output_start - self._output_start) * samples_per_frame
                output[:, :emitted - output_base] = self._output[:, old_offset:]

            # The upstream model replaces entries in this list in-place.
            memory = self._memory.copy()
            input_base = input_start * samples_per_frame
            for end in range(first_hop, end_frame + 1, HOP_FRAMES):
                end_sample = end * samples_per_frame
                begin = max(self._origin * samples_per_frame, end_sample - WINDOW_SAMPLES)
                visual_begin = (begin + samples_per_frame - 1) // samples_per_frame
                cached = output[:, begin - output_base:emitted - output_base] if emitted > begin else None
                estimate, memory, _ = estimate_window(
                    self._model, audio[:, begin - input_base:end_sample - input_base],
                    visual[:, visual_begin - input_start:end - input_start], memory, cached, torch,
                )
                output[:, emitted - output_base:end_sample - output_base] = estimate[:, emitted - begin:]
                emitted = end_sample

            self._audio = audio[:, -WINDOW_FRAMES * samples_per_frame:]
            self._visual = visual[:, -WINDOW_FRAMES:]
            self._output = output
            self._output_start = output_start
            self._end_frame = end_frame
            self._memory = memory
