"""Verify recording, model evidence and durable recall without contacting a robot."""
import json
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

from lumina.teaching_memory import export_memory, save_memory
from lumina.teaching_recording import Recording
from lumina.teaching_session import learn_task, new_run, parse_proposal


def model_plan(evidence="F01"):
    return {"title": "Test task", "goal": "Task from model response", "steps": [{
        "kind": "navigation", "action": "approach", "target": "visual landmark",
        "success_condition": "arrived", "vln_instruction": "follow the marked route", "evidence": [evidence],
        "capability_id": "navigation",
    }], "uncertainties": []}


class TeachingSessionTests(unittest.TestCase):
    def test_reject_unrecorded_evidence(self):
        with self.assertRaisesRegex(ValueError, "不存在的示教证据"):
            parse_proposal(json.dumps(model_plan("F99")), {"frames": [{"id": "F01"}], "notes": ""}, {})

    def test_model_cannot_supply_an_unlisted_factory_endpoint(self):
        plan = model_plan()
        plan["steps"][0]["capability_id"] = "/made/up/interface"
        result = parse_proposal(json.dumps(plan), {"frames": [{"id": "F01"}], "notes": ""}, {})
        self.assertIsNone(result["steps"][0]["factory_binding"])

    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "FFmpeg is not installed")
    def test_record_learn_and_recall_in_new_process(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / "示教输入.mp4"
            subprocess.run(["ffmpeg", "-v", "error", "-f", "lavfi", "-i", "testsrc2=s=160x90:r=10:d=2",
                            "-c:v", "mpeg4", str(source)], check=True, capture_output=True, timeout=10)
            run = new_run(root / "runs")
            recording = Recording(run, ["-re", "-stream_loop", "-1", "-i", str(source)])
            try:
                deadline = time.monotonic() + 8
                while not recording.ready() and time.monotonic() < deadline:
                    time.sleep(0.1)
                self.assertTrue(recording.ready())
                recorded = recording.stop()
            finally:
                if recording.process.poll() is None:
                    recording.process.kill()
                    recording.process.wait()
                if not recording.process.stdin.closed:
                    recording.process.stdin.close()

            from lumina.t1_dialogue_model import DialogueModel, response_payload, write_packet
            model = DialogueModel(run)
            requests = []

            def answer(_):
                request_id = json.loads((run / 'dialogue/pending.json').read_bytes())['request_id']
                folder = run / 'dialogue' / request_id
                packet = json.loads((folder / 'request.json').read_bytes())
                self.assertEqual(packet['stage'], 'learning')
                self.assertTrue(packet['attachments'])
                self.assertTrue(all((folder / row['name']).is_file() for row in packet['attachments']))
                requests.append(packet)
                write_packet(folder / 'reply.json', response_payload(request_id, model_plan()))

            model.idle = answer
            with patch('lumina.t1_dialogue_model.DialogueModel', return_value=model) as factory:
                draft = learn_task(recorded, run, "Sample notes", "", "codex_dialogue")
            factory.assert_called_once_with(run)
            self.assertEqual(draft["task"]["steps"][0]["factory_binding"]["endpoint"], "/navi/command")
            self.assertEqual(len(requests), 1)
            self.assertEqual(draft['model']['board_model_calls'], 0)
            self.assertTrue((run / "session.json").is_file() and (run / "proposal.json").is_file())
            memory = root / "memory.sqlite3"
            self.assertEqual(save_memory(memory, "Demo cue", draft), 1)
            self.assertEqual(save_memory(memory, "demo cue", draft), 1)
            package = root / "mission.zip"
            export_memory(package, run, "demo cue", 1, draft)
            with zipfile.ZipFile(package) as exported:
                self.assertEqual(set(exported.namelist()), {"task.json", "frames/F01.png"})
                self.assertEqual(json.loads(exported.read("task.json"))["task"], draft["task"])
            revised = dict(draft, session_id="new_session")
            self.assertEqual(save_memory(memory, "demo cue", revised), 2)
            child = subprocess.run([sys.executable, "-c", """
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
from lumina.teaching_memory import recall_memory
version, draft = recall_memory(Path(sys.argv[2]), 'DEMO CUE')
assert version == 2 and draft['session_id'] == 'new_session'
""", str(SRC), str(memory)], capture_output=True, timeout=10)
            self.assertEqual(child.returncode, 0, child.stderr.decode(errors="replace"))
