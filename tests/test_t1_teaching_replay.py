"""Verify read-only recovery of the original demonstration replay."""
from contextlib import contextmanager
import io
import stat
from types import SimpleNamespace

import pytest

import t1_agent_remote as remote


SOURCE = "20261118_192300_teaching_01234567"


class ReplaySftp:
    def __init__(self, video):
        self.video = video
        self.interrupt = False
        self.capture_status = None
        self.offsets = []

    def lstat(self, path):
        assert path == f"/board/runs/{SOURCE}/teaching-replay.mp4"
        if self.video is None:
            raise FileNotFoundError(path)
        return SimpleNamespace(st_mode=stat.S_IFREG, st_size=len(self.video), st_mtime=123)

    def open(self, path, mode):
        assert mode == "rb"
        if path.endswith("/capture-status.json"):
            if self.capture_status is None:
                raise FileNotFoundError(path)
            return io.BytesIO(self.capture_status)
        fake = self

        class Stream(io.BytesIO):
            def seek(self, offset):
                fake.offsets.append(offset)
                return super().seek(offset)

            def read(self, size):
                if fake.interrupt and self.tell() > 0:
                    raise EOFError("connection lost")
                return super().read(size)

        return Stream(self.video)


@pytest.fixture
def replay(tmp_path, monkeypatch):
    monkeypatch.setattr(remote, "ROOT", tmp_path)
    sftp = ReplaySftp(b"a" * (1024 * 1024) + b"end of video")
    connections = []

    @contextmanager
    def connect(*, publish):
        connections.append(publish)
        yield SimpleNamespace(brain=SimpleNamespace(sftp=sftp, base="/board"))

    monkeypatch.setattr(remote, "TeachingConnection", connect)
    folder = tmp_path / "runs" / f"board_{SOURCE}"
    folder.mkdir(parents=True)
    return sftp, connections, folder


def test_replay_recovers_the_original_session_and_resumes_interrupted_transfer(replay):
    sftp, connections, folder = replay
    target = folder / "teaching-replay.mp4"
    sftp.interrupt = True
    with pytest.raises(RuntimeError, match="续传"):
        remote.fetch_teaching_replay(SOURCE)
    assert not target.exists()

    sftp.interrupt = False
    result = remote.fetch_teaching_replay(SOURCE)
    assert result == {"status": "ready", "video": str(target)}
    assert target.read_bytes() == sftp.video
    assert sftp.offsets == [0, 1024 * 1024]
    assert connections == [False, False]
    assert remote.fetch_teaching_replay(SOURCE) == result
    assert connections == [False, False]


def test_missing_replay_leaves_the_learned_result_intact(replay):
    sftp, connections, folder = replay
    sftp.video = None
    learned = folder / "result.json"
    learned.write_bytes(b'{"status":"learned"}')
    assert remote.fetch_teaching_replay(SOURCE) == {"status": "not_found"}
    assert learned.read_bytes() == b'{"status":"learned"}'
    assert not (folder / "teaching-replay.mp4").exists()
    assert connections == [False]


def test_replay_during_encoding_shows_actual_capture_status(replay):
    sftp, _, folder = replay
    sftp.video = b"partial video from an older worker"
    sftp.capture_status = b'{"status":"finalizing"}'
    assert remote.fetch_teaching_replay(SOURCE) == {"status": "finalizing"}
    assert not (folder / "teaching-replay.mp4").exists()
    assert sftp.offsets == []
