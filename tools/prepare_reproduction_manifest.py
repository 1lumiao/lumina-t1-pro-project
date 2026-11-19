"""Generate reviewable skill and trial plans. This does not execute any trial."""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def save(path: str, value: dict) -> None:
    destination = ROOT / path
    destination.parent.mkdir(parents=True, exist_ok=True)
    content = json.dumps(value, ensure_ascii=False, indent=2) + "\n"
    if destination.exists() and destination.read_text(encoding="utf-8") != content:
        raise ValueError("Refusing to overwrite an edited configuration: " + path)
    destination.write_text(content, encoding="utf-8")


def main() -> None:
    specifications = [
        ("GoToLandmark", "goto_landmark.py", "GoToLandmarkSkill", "goto_landmark", ["landmark_id"], ["factory_navigation", "map_localization"]),
        ("NavigateNearObj", "navigate_to_point.py", "NavigateToPointSkill", "navigate_to_point_on_ground", ["object_id"], ["factory_rgbd_tf", "gsam", "factory_navigation"]),
        ("MoveBase", "move_to.py", "MoveToSkill", "move", ["direction"], ["factory_navigation", "fresh_pose"]),
        ("Pickup", "pickup.py", "PickupSkill", "pick_up_object", ["object_id"], ["factory_rgbd_tf", "factory_upper", "gripper", "reachability"]),
        ("PushObjOnGround", "push_obs_ground.py", "PushObsGrSkill", "push_object_on_ground", ["object_id", "direction"], ["factory_navigation", "factory_upper", "object_motion_feedback"]),
        ("OpenDoor", "open_door.py", "OpenDoorSkill", "open_door", ["door_side"], ["factory_navigation", "factory_upper", "door_feedback"]),
        ("CallElevator", "use_elevator.py", "CallElevatorSkill", "call_elevator", ["button_id", "current_floor", "destination_floor"], ["factory_navigation", "factory_upper", "contact_feedback", "elevator_entry_feedback"]),
        ("UseElevator", "use_elevator.py", "UseElevatorSkill", "use_elevator", ["button_id", "destination_floor"], ["factory_navigation", "factory_upper", "contact_feedback", "floor_feedback", "map_localization"]),
    ]
    skills = []
    for paper, file, cls, name, parameters, dependencies in specifications:
        skills.append({"paper_name": paper, "upstream_file": "third_party/bumble/bumble/tiago/skills/" + file,
                       "upstream_class": cls, "upstream_runtime_name": name,
                       "planned_parameters": parameters, "requires": dependencies,
                       "status": "mapped_not_implemented", "hardware_verified": False,
                       "implementation_priority": ["factory_skill", "factory_composition", "existing_algorithm_via_factory", "minimal_custom_gap"],
                       "evidence": []})
    save("configs/skills.json", {"schema_version": 1, "kind": "implementation_plan_not_runtime_registry", "skills": skills})

    instructions = {
        "retrieve_marker": [
            "I want to color the sky in my drawing. Can you get me a marker?",
            "I want to color grass in my drawing. Can you get me a marker?",
            "I need to color some hearts. Can you get a marker for that?"],
        "retrieve_soda": [
            "Could you grab me a drink that is low in calories?",
            "Any chance you can find me a sugar-free soda?",
            "I want something fizzy to drink, but I am on diet. Can you help me with that?"],
        "rearrange_chairs": [
            "Could you make the seating chairs in the reception area more orderly?",
            "Make the reception area more welcoming by arranging the chairs",
            "Can you help me arrange the chairs in the reception area?"],
    }
    trials = []
    for method in ("bumble", "come", "inner_monologue"):
        for task, forms in instructions.items():
            buildings = ("B1",) if task == "rearrange_chairs" or method == "inner_monologue" else ("B1", "B2", "B3")
            for building in buildings:
                for index in range(10):
                    scene_id = f"{building}_{task}_{index+1:02d}"
                    trials.append({"trial_id": method + "_" + scene_id, "method": method,
                                   "task": task, "building": building, "scene_id": scene_id,
                                   "instruction_id": index % 3, "instruction": forms[index % 3],
                                   "distractor_group": None if task == "rearrange_chairs" else ("5-10" if index % 2 == 0 else "20-25"),
                                   "scene_definition": None, "start_pose": None, "start_floor": None,
                                   "map_version": None, "model_version": None, "long_term_memory_version": None,
                                   "status": "planned_requires_scene_and_platform_configuration"})
    save("configs/experiment_plan.json", {"schema_version": 1, "kind": "trial_plan_no_results_no_execution",
         "source": "PROJECT_PLAN section 7.1; local paper v1 Table I and Appendix VII-B",
         "planning_choices": ["Instruction order cycles 0/1/2 over ten trials (4/3/3); paper does not specify the exact scheduling.",
                              "Low/high distractor groups alternate for five scenes each; physical scenes are not configured yet.",
                              "Matching scene_id across methods must reference the same frozen physical scene.",
                              "B1/B2/B3 are planning identifiers, not confirmed physical buildings."],
         "method_implementation_status": {"bumble": "not_implemented", "come": "protocol_mapping_pending", "inner_monologue": "not_implemented"},
         "trials": trials})
    print(json.dumps({"skills": len(skills), "planned_trials": len(trials), "execution": "none"}, ensure_ascii=False))


if __name__ == "__main__":
    main()
