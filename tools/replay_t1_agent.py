"""Replay an ordered synthetic episode through the BUMBLE decision pipeline."""

import argparse
import hashlib
import json
from pathlib import Path

from replay_bumble import ROOT, replay, required_text
from lumina.agent_report import render_report


def check_feedback(feedback, decision, floor):
    if feedback["skill"] != decision["skill"]:
        raise ValueError("feedback skill does not match the selected skill")
    outcome = feedback["outcome"]
    if outcome not in ("succeeded", "failed"):
        raise ValueError("feedback outcome must be succeeded or failed")
    expected_floor = floor
    if outcome == "succeeded" and decision["skill"] == "use_elevator":
        expected_floor = decision["parameters"]["destination_floor"]
    if type(feedback["floor_after"]) is not int or feedback["floor_after"] != expected_floor:
        raise ValueError("feedback floor does not match the recorded skill outcome")
    detail = required_text(feedback["detail"], "feedback detail")
    return {"outcome": outcome, "detail": detail, "floor_after": expected_floor}


def replay_episode(source, output):
    result = {"status": "rejected", "mode": "synthetic_episode_replay", "sample_origin": "synthetic",
              "motion_commands_sent": False, "model_invocations": 0, "steps": []}
    history = []
    try:
        raw = source.read_bytes()
        (output / "episode.json").write_bytes(raw)
        result["episode_sha256"] = hashlib.sha256(raw).hexdigest()
        episode = json.loads(raw)
        if (type(episode["schema_version"]) is not int or episode["schema_version"] != 1
                or episode["sample_origin"] != "synthetic"):
            raise ValueError("episode replay requires schema 1 and synthetic samples")
        task = required_text(episode["task"], "task")
        result["task"] = task
        floor, steps = episode["initial_floor"], episode["steps"]
        if type(floor) is not int or not isinstance(steps, list) or not steps:
            raise ValueError("episode requires an integer initial floor and at least one step")
        result["total_steps"] = len(steps)
        for index, step in enumerate(steps):
            directory = f"step_{index + 1:03}"
            row = {"number": index + 1, "floor": floor, "directory": directory, "history_steps": len(history)}
            result["steps"].append(row)
            case_path = (source.parent / step["case"]).resolve()
            if not case_path.is_relative_to(source.parent):
                raise ValueError("step case must stay inside the episode directory")
            case_raw = case_path.read_bytes()
            case = json.loads(case_raw)
            if (case["sample_origin"] != "synthetic" or case["task"] != task
                    or type(case["floor"]) is not int or case["floor"] != floor
                    or type(case["step"]) is not int or case["step"] != index):
                raise ValueError("step case must match the episode task, synthetic origin, floor and index")

            step_dir = output / directory
            step_dir.mkdir()
            decision = replay(case_path, step_dir, case_raw=case_raw, replay_history=history)
            row.update({key: decision[key] for key in ("status", "skill", "subtask", "parameters", "error",
                                                       "failed_stage", "case_sha256") if key in decision})
            row["artifacts"] = [name for name in ("selection.png", "parameters.png", "push_direction.png",
                                                  "selection.json", "result.json") if (step_dir / name).is_file()]
            if decision["status"] == "rejected":
                result["error"] = decision["error"]
                break
            if decision["status"] != "validated_replay":
                result["status"] = "awaiting_decision"
                break
            if step.get("feedback") is None:
                result["status"] = "awaiting_feedback"
                break

            feedback = check_feedback(step["feedback"], decision, floor)
            row["feedback"] = feedback
            floor = feedback["floor_after"]
            history.append({"query": task, "model_response": (decision["subtask"], decision["skill"]),
                            "is_success": feedback["outcome"] == "succeeded",
                            "env_reasoning": feedback["detail"]})
        else:
            result["status"] = "replay_complete"
    except (KeyError, OSError, TypeError, ValueError) as error:
        result["error"] = str(error)
        if result["steps"]:
            result["steps"][-1]["error"] = str(error)

    (output / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                                        encoding="utf-8")
    (output / "index.html").write_text(render_report(result), encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to((ROOT / "runs").resolve()) or output == (ROOT / "runs").resolve():
        parser.error("output must be a new subdirectory of runs")
    output.mkdir(parents=True, exist_ok=False)
    result = replay_episode(args.episode.resolve(), output)
    print(json.dumps({"status": result["status"], "report": str(output / "index.html")}, ensure_ascii=False))
    return 0 if result["status"] == "replay_complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
