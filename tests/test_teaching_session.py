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

import pytest
from learning_fixtures import with_learning_coverage

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

from lumina.teaching_memory import export_memory, save_memory
from lumina.teaching_recording import Recording
from lumina.teaching_session import learn_evidence, learn_task, new_run, parse_proposal


def model_plan(evidence="F01"):
    return {"title": "Test task", "goal": "Task from model response", "steps": [{
        "kind": "navigation", "action": "approach", "target": "visual landmark",
        "success_condition": "arrived", "vln_instruction": "follow the marked route", "evidence": [evidence],
        "capability_id": "navigation",
    }], "uncertainties": []}


def test_recovery_prompt_in_a_proposal_without_a_program():
    plan = model_plan()
    session = {'notes': '', 'frames': [{'id': 'F01'}]}
    plan['steps'][0]['recovery_prompt'] = '请移开遮挡。'
    parsed = parse_proposal(json.dumps(plan), session, {})
    assert parsed['steps'][0]['recovery_prompt'] == '请移开遮挡。'
    plan['steps'][0]['recovery_prompt'] = ' '
    with pytest.raises(ValueError, match='recovery_prompt'):
        parse_proposal(json.dumps(plan), session, {})


@pytest.mark.parametrize('trigger', ['verified_map_stop', 'stationary'])
def test_learned_skill_block_keeps_model_parameters_and_rejects_preapproved_navigation(trigger):
    session = {'notes': '', 'frames': [{'id': 'F01'}], 'teaching_map': {'map': {'map_id': 'demo'}}}
    plan = model_plan()
    motion = {'action': 'upper_pose', 'reason': 'F01 中已对齐的准备姿态',
              'parameters': {'targets': {'left_elbow': {'position_rad': .42}}, 'max_velocity_rad_s': .31}}
    block = {'trigger': trigger, 'evidence': ['F01'], 'actions': [motion]}
    plan['steps'].append({**plan['steps'][0], 'kind': 'operation', 'vln_instruction': '', 'action_block': block})
    result = parse_proposal(json.dumps(plan), session, {})
    assert result['steps'][1]['action_block'] == block
    motion['action'] = 'navigate_to_stop'
    with pytest.raises(ValueError, match='停稳上肢工具'):
        parse_proposal(json.dumps(plan), session, {})


@pytest.mark.parametrize(('prior', 'mapped'), [([], True), (['speech'], True), (['navigation'], False)])
def test_verified_map_stop_requires_prior_navigation_in_the_same_map_task(prior, mapped):
    from lumina.t1_teaching_program import validate_program

    plan = model_plan()
    base = plan['steps'][0]
    plan['steps'] = [{**base, 'kind': kind, 'vln_instruction': base['vln_instruction'] if kind == 'navigation' else ''}
                     for kind in prior]
    plan['steps'].append({**base, 'kind': 'operation', 'vln_instruction': '', 'action_block': {
        'trigger': 'verified_map_stop', 'evidence': ['F01'], 'actions': []}})
    session = {'notes': '', 'frames': [{'id': 'F01'}], 'teaching_map': {'map_id': 'demo'} if mapped else None}
    with pytest.raises(ValueError, match='verified_map_stop'):
        parse_proposal(json.dumps(plan), session, {})
    cells = ["robo.pause('等待')" for _ in prior] + ['robo.learned_action()']
    with pytest.raises(ValueError, match='verified_map_stop'):
        validate_program({'schema_version': 1, 'cells': cells}, plan['steps'], mapped=mapped)


def test_learning_rejects_preparation_claim_without_an_operation_step(tmp_path):
    session = {"duration_ms": 100, "notes": "接袋前先伸臂", "frames": [{"id": "F01", "offset_ms": 0, "file": "F01.png"}],
               "telemetry": {"frames": [{"id": "F01", "mc": {"moving": False},
                   "joint_change": {"largest_joint_changes_rad": [
                       {"joint": "FR_HIP_PITCH_Joint", "min": 1.51, "max": 2.64, "end_minus_start": 1.13}]}}]}}
    requests = []

    def model(stage, prompt, images, run, record):
        request = json.loads(prompt.task)
        requests.append(request)
        plan = model_plan()
        plan["steps"][0].update(kind="interaction", action="等待递袋", vln_instruction="", capability_id=None)
        joint = {"status": "operation", "note": "伸臂到接袋位置", "evidence": ["F01"], "steps": [1],
                 "checkpoints": ["F01:FR_HIP_PITCH_Joint"]}
        plan["evidence_coverage"] = {
            "visual": [{"status": "used", "note": "机器人到接袋位置", "evidence": ["F01"], "steps": [1]}],
            "navigation": [{"status": "unavailable", "note": "无地图或里程计数据", "evidence": [], "steps": []}],
            "joints": [joint],
            "body_state": [{"status": "used", "note": "确认机身停稳", "evidence": ["F01"], "steps": [1]}],
            "intent": [{"status": "used", "note": "接袋前先伸臂", "evidence": ["notes"], "steps": [1]}],
        }
        if "correction" in request:
            plan["steps"].insert(0, {**plan["steps"][0], "kind": "operation", "action": "伸臂准备接袋"})
        return json.dumps(plan, ensure_ascii=False)

    draft = learn_evidence(session, tmp_path, "", "codex_dialogue", model_call=model)

    assert len(requests) == 2
    assert requests[0]["evidence_requirements"]["stationary_joint_windows"][0]["id"] == "F01:FR_HIP_PITCH_Joint"
    assert "operation" in requests[1]["correction"]
    assert [s["kind"] for s in draft["task"]["steps"]] == ["operation", "interaction"]
    assert draft["evidence_coverage"]["joints"][0]["steps"] == [1]


def test_learning_does_not_save_a_proposal_if_evidence_channels_are_still_missing(tmp_path):
    session = {"duration_ms": 100, "notes": "", "frames": [{"id": "F01", "offset_ms": 0, "file": "F01.png"}]}
    with pytest.raises(ValueError, match="evidence_coverage"):
        learn_evidence(session, tmp_path, "", "codex_dialogue", model_call=lambda *_: json.dumps(model_plan()))
    assert not (tmp_path / "proposal.json").exists()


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
                plan = with_learning_coverage(model_plan(), json.loads(packet['task']))
                write_packet(folder / 'reply.json', response_payload(request_id, plan))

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
