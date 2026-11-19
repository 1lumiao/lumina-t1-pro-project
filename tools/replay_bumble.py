"""Run BUMBLE decisions with recorded replies or the current Codex chat, with execution disabled."""
import argparse
import hashlib
import io
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_dialogue_model import DialogueModel
from lumina.bumble_prompts import BumblePrompts, COMMIT, required_text
from lumina.gsam import BumbleGsam, segment_frame
from lumina.observation import Observation


def replay(case_file, output, *, gsam_device=None, sam_device="cuda", model=None,
           case_raw=None, replay_history=()):
    result = {"status": "rejected", "upstream_commit": COMMIT, "mode": "offline_reply_replay",
              "model_invocations": 0, "motion_commands_sent": False, "inputs": {}, "prompts": []}
    gsam = None
    if gsam_device is not None:
        result["mode"] = "local_gsam_reply_replay"
        result["gsam"] = {}
    if model is not None:
        result.update(mode="codex_dialogue", model_calls=[], instance_masks=[])

    def asset(name):
        path = (case_file.parent / name).resolve()
        if not path.is_relative_to(case_file.parent):
            raise ValueError("asset must stay inside the case directory")
        raw = path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        if name in result["inputs"] and result["inputs"][name] != digest:
            raise ValueError(f"input changed during replay: {name}")
        result["inputs"][name] = digest
        return raw

    def observation(spec, kind):
        def segment(rgb):
            nonlocal gsam
            if kind == "selection" and spec["segmentation"] != "scene":
                raise ValueError("selection requires scene segmentation")
            evidence = result["gsam"]
            if gsam is None:
                gsam = BumbleGsam(ROOT, evidence, gsam_device, sam_device=sam_device)
            attempt = {"stage": stage, "observation": spec["file"], "queries": []}
            evidence["queries"].append(attempt)
            mask = segment_frame(rgb, kind, gsam.segment, attempt["queries"])
            path = output / f"{stage}_instances.npy"
            np.save(path, mask, allow_pickle=False)
            attempt.update(mask=path.name, mask_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
            return mask

        obs = Observation.load(io.BytesIO(asset(spec["file"])), spec, case["max_skew_ns"],
                               adapter.button_mask, segment=segment if gsam_device is not None else None)
        if model is not None:
            path = output / f"{stage}_validated_instances.npy"
            np.save(path, obs.instances, allow_pickle=False)
            result["instance_masks"].append({"stage": stage, "observation": spec["file"], "file": path.name,
                                             "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
        return obs

    missing = object()

    def ask(name, prompt):
        image_file = output / f"{name}.png"
        success, encoded = cv2.imencode(".png", cv2.cvtColor(prompt.rgb, cv2.COLOR_RGB2BGR))
        if not success:
            raise OSError(f"could not write {image_file.name}")
        image_file.write_bytes(encoded.tobytes())
        payload = {"instructions": prompt.instructions, "task": prompt.task, "marks": prompt.marks,
                   "reply_field": prompt.reply_field, "image": image_file.name,
                   "image_sha256": hashlib.sha256(image_file.read_bytes()).hexdigest()}
        path = output / f"{name}.json"
        path.write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        result["prompts"].append(path.name)
        if model is None:
            return replies[name] if name in replies else missing
        record = {"stage": name, "prompt": path.name, "image_sha256": payload["image_sha256"]}
        result["model_calls"].append(record)
        result["model_invocations"] += 1
        return model(name, prompt, image_file, output, record)

    stage = "case"
    try:
        if replay_history and model is not None:
            raise ValueError("text-only episode history is available for recorded replay only")
        raw = case_file.read_bytes() if case_raw is None else case_raw
        (output / "input.json").write_bytes(raw)
        result["case_path"] = str(case_file)
        result["case_sha256"] = hashlib.sha256(raw).hexdigest()
        case = json.loads(raw)
        if type(case["schema_version"]) is not int or case["schema_version"] != 1:
            raise ValueError("unsupported replay schema")
        result["sample_origin"] = required_text(case["sample_origin"], "sample_origin")
        adapter = BumblePrompts(ROOT)
        result["upstream_sources"] = adapter.sources
        result["history_mode"] = "recorded_episode_text" if replay_history else "empty"
        if replay_history:
            result["episode_history_steps"] = len(replay_history)
        stage = "selection"
        obs = observation(case["observation"], "selection")
        floor = case["floor"]
        replies = case.get("replies", {})
        reply = ask(stage, adapter.selection(obs, case["task"], floor, case["step"],
                                             replay_history=replay_history))
        if reply is missing:
            result["status"] = "awaiting_selection_reply"
            return result
        skill, subtask = adapter.select(reply)
        result.update(skill=skill, subtask=subtask)
        stage = "parameters"
        parameter_spec = case.get("parameter_observation", case["observation"])
        selection_used_floor = (gsam is not None and len(result["gsam"]["queries"][0]["queries"]) > 1)
        if "parameter_observation" in case or (
            selection_used_floor and skill in {"move", "pick_up_object", "push_object_on_ground",
                                               "navigate_to_point_on_ground"}
        ):
            parameter_obs = observation(parameter_spec, parameter_spec["segmentation"])
        else:
            parameter_obs = obs
        result["parameter_observation"] = parameter_spec["file"]
        landmarks = None
        if skill == "goto_landmark":
            spec = case["landmarks"]
            if type(spec["floor"]) is not int or spec["floor"] != floor:
                raise ValueError("landmark collage must correspond to the observation floor")
            ids = spec["ids"]
            if (not isinstance(ids, list) or not ids or len(set(ids)) != len(ids) or
                    any(not isinstance(label, str) or len(label) != 1 or label not in "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
                        for label in ids)):
                raise ValueError("landmark IDs must be unique uppercase SoM letters")
            image = cv2.imdecode(np.frombuffer(asset(spec["image"]), dtype=np.uint8),
                                 cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("unreadable landmark collage")
            landmarks = (cv2.cvtColor(image, cv2.COLOR_BGR2RGB), ids, required_text(spec["summary"], "summary"))
        prompt = adapter.parameters(parameter_obs, skill, subtask, floor, landmarks=landmarks)
        reply = ask(stage, prompt)
        if reply is missing:
            result["status"] = "awaiting_parameters_reply"
            return result
        params = adapter.parse_parameters(skill, prompt, reply, floor=floor,
                                          destination_floor=case.get("destination_floor"))
        if skill == "push_object_on_ground":
            stage = "push_direction"
            prompt = adapter.parameters(parameter_obs, skill, subtask, floor, push_label=params["object_id"])
            reply = ask(stage, prompt)
            if reply is missing:
                result["status"] = "awaiting_push_direction_reply"
                return result
            params.update(adapter.parse_parameters(skill, prompt, reply, floor=floor))
        result.update(status="validated_live" if model is not None else "validated_replay", parameters=params)
    except (KeyError, ValueError, TypeError, OSError, OverflowError, ImportError, RuntimeError, cv2.error) as error:
        result.update(failed_stage=stage, error=str(error))
    finally:
        (output / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False),
                                           encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--gsam", choices=("cpu", "cuda"), metavar="DINO_DEVICE",
                        help="generate masks using local GSAM")
    parser.add_argument("--sam-device", choices=("cpu", "cuda"), default="cuda",
                        help="HQ-SAM device when using local GSAM (default: cuda)")
    parser.add_argument("--dialogue", action="store_true",
                        help="Ask the current Codex chat at each stage; recorded replies are ignored")
    parser.add_argument("--selection-format-hint", action="store_true",
                        help="append the tested JSON-only format reminder to the live skill selection prompt")
    args = parser.parse_args()
    if args.selection_format_hint and not args.dialogue:
        parser.error("--selection-format-hint requires --dialogue")
    model = None
    output = args.output.resolve()
    if not output.is_relative_to((ROOT / "runs").resolve()):
        parser.error("output must be a new subdirectory of runs")
    output.mkdir(parents=True, exist_ok=False)
    if args.dialogue:
        chat = DialogueModel(output)
        def model(stage, prompt, image, folder, record):
            if args.selection_format_hint:
                from types import SimpleNamespace
                prompt = SimpleNamespace(instructions=prompt.instructions + '\nReturn only the requested JSON.', task=prompt.task)
            return chat(stage, prompt, image, folder, record)
    result = replay(args.case.resolve(), output, gsam_device=args.gsam, sam_device=args.sam_device, model=model)
    print(json.dumps({"status": result["status"], "result": str(output / "result.json")}, ensure_ascii=False))
    return 1 if result["status"] == "rejected" else 0


if __name__ == "__main__":
    raise SystemExit(main())
