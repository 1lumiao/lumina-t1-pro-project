"""Replay an archived visual decision in the current Codex chat without robot motion."""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_dialogue_model import DialogueModel
from lumina.t1_factory_tools import validate_parameters


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Directory with saved request and its original images")
    parser.add_argument("output", type=Path)
    parser.add_argument("--compact-interface-inventory", action="store_true",
                        help="Remove raw ROS discovery listing; retain every callable tool and parameter")
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    request_file = source / "decision.deepseek-request.json"
    request = json.loads(request_file.read_text(encoding="utf-8"))
    if args.compact_interface_inventory:
        task = json.loads(request["task"])
        task.pop("factory_interface_inventory", None)
        request["task"] = json.dumps(task, ensure_ascii=False)
    images = []
    for name in request["images"]:
        if Path(name).name != name:
            raise ValueError("Image name must be relative to the archived decision")
        images.append(source / name)
    inputs = [request_file, *images]
    provenance = {"source_directory": str(source),
                  "same_instructions_task_and_images": not args.compact_interface_inventory,
                  "removed_input_fields": ["factory_interface_inventory"] if args.compact_interface_inventory else [],
                  "motion_commands_sent": False,
                  "input_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},
                  "baseline": json.loads((source / "decision.json").read_text(encoding="utf-8")),
                  "baseline_model": json.loads((source / "decision-model.json").read_text(encoding="utf-8"))}
    (output / "provenance.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2), encoding="utf-8")
    record = {}
    result = {"motion_commands_sent": False, "source_directory": str(source)}
    try:
        reply = DialogueModel(output)("decision", SimpleNamespace(
            instructions=request["instructions"], task=request["task"]), images, output, record)
        try:
            decision = json.loads(reply)
            result["json_only"] = True
        except ValueError:
            blocks = re.findall(r"```(?:json)?\s*\n(.*?)\n```", reply, re.DOTALL)
            if len(blocks) != 1:
                raise ValueError("Model did not return a single JSON decision") from None
            decision = json.loads(blocks[0])
            result["json_only"] = False
            result["format_note"] = "JSON extracted for comparison only; original runtime would reject the surrounding prose"
        allowed = json.loads(request["task"])["allowed_actions"]
        if decision["action"] not in allowed:
            raise ValueError("Model returned an action outside the supplied tool list")
        if not isinstance(decision.get("reason"), str):
            raise ValueError("Model did not provide a reason string")
        validate_parameters(decision["action"], decision["parameters"])
        result.update(status="decision_received", decision=decision)
    except Exception as error:
        result.update(status="error", error=str(error))
    result["model"] = record
    text = json.dumps(result, ensure_ascii=False, indent=2)
    (output / "result.json").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
