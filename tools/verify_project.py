"""Verify provenance, the eight-skill map, and planned experimental coverage."""
import ast
import hashlib
import json
from collections import Counter
from pathlib import Path

from audit_sources import ROOT, audit


def read(path):
    return json.loads((ROOT / path).read_text(encoding="utf-8"))


def main():
    audit_result = audit()
    checked = 0
    for manifest_path in ("references/factory/manifest.json", "references/yuanzai/dependencies/manifest.json"):
        for entry in read(manifest_path)["files"]:
            body = (ROOT / entry["path"]).read_bytes()
            assert hashlib.sha256(body).hexdigest() == entry["sha256"], entry["path"]
            checked += 1
    factory = read("references/factory/manifest.json")
    assert hashlib.sha256((ROOT / factory["source_archive"]).read_bytes()).hexdigest() == factory["archive_sha256"]
    paper = read("references/paper/manifest.json")
    assert hashlib.sha256((ROOT / paper["path"]).read_bytes()).hexdigest() == paper["sha256"]
    expected_skills = {"GoToLandmark", "NavigateNearObj", "MoveBase", "Pickup", "PushObjOnGround", "OpenDoor", "CallElevator", "UseElevator"}
    skills = read("configs/skills.json")["skills"]
    assert len(skills) == 8 and {s["paper_name"] for s in skills} == expected_skills
    for skill in skills:
        tree = ast.parse((ROOT / skill["upstream_file"]).read_text(encoding="utf-8"))
        assert any(isinstance(n, ast.ClassDef) and n.name == skill["upstream_class"] for n in ast.walk(tree)), skill
        assert skill["hardware_verified"] is False and skill["status"] == "mapped_not_implemented"
    trials = read("configs/experiment_plan.json")["trials"]
    counts = Counter(t["method"] for t in trials)
    assert counts == {"bumble": 70, "come": 70, "inner_monologue": 30}, counts
    assert len({t["trial_id"] for t in trials}) == len(trials) == 170
    groups = Counter((t["method"], t["task"], t["building"]) for t in trials)
    assert len(groups) == 17 and set(groups.values()) == {10}
    scenes = {}
    for trial in trials:
        signature = (trial["task"], trial["building"], trial["instruction_id"], trial["instruction"], trial["distractor_group"])
        assert scenes.setdefault(trial["scene_id"], signature) == signature
        assert trial["status"] == "planned_requires_scene_and_platform_configuration"
        assert all(trial[k] is None for k in ("scene_definition", "start_pose", "start_floor", "map_version", "model_version", "long_term_memory_version"))
    assert len(scenes) == 70
    summary = {"mode": "offline_verification", "upstream_files_verified": audit_result["verified_upstream_files"],
               "original_yuanzai_files_verified": audit_result["verified_yuanzai_files"],
               "additional_reference_files_verified": checked, "skills_mapped": 8,
               "planned_trials_by_method": dict(counts), "physical_scene_definitions_required": len(scenes),
               "firmware_version": factory["firmware_version"], "robot_connected": False,
               "upstream_runtime_executed": False}
    output = ROOT / "runs/20261105_p0_source_audit_001/verification.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
