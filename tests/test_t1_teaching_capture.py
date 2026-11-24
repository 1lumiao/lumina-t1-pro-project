"""Verify that board startup failures leave a queryable capture result."""
import pytest

from lumina import t1_teaching_capture as capture


def test_capture_worker_spawn_error_is_reported_on_follow_up(tmp_path, monkeypatch):
    session_id = "20261119_190000_teaching_12345678"
    worker = tmp_path / "t1_agent.py"

    def unavailable(*args, **kwargs):
        raise OSError("process limit reached")

    monkeypatch.setattr(capture.subprocess, "Popen", unavailable)
    with pytest.raises(OSError, match="process limit reached"):
        capture.start_capture(tmp_path, session_id, worker)

    saved = capture.status(capture.session_path(tmp_path, session_id))
    assert saved["status"] == "blocked"
    assert "process limit reached" in saved["error"]
    assert capture.start_capture(tmp_path, session_id, worker) == saved
    assert capture.stop_capture(capture.session_path(tmp_path, session_id)) == saved


def test_preserving_raw_recording_returns_while_video_is_encoding(tmp_path, monkeypatch):
    recording = capture.session_path(tmp_path, "20261119_190000_teaching_12345678")
    recording.mkdir(parents=True)
    finalizing = {"status": "finalizing"}
    monkeypatch.setattr(capture, "status", lambda path: finalizing)

    acknowledged = []
    assert capture.stop_capture(recording, wait_for_video=False, on_request=acknowledged.append) == finalizing
    assert acknowledged == [(recording / "stop").stat().st_mtime_ns]
