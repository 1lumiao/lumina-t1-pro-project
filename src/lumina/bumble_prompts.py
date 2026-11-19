"""Render the pinned BUMBLE prompts and validate offline model replies."""
import ast
import copy
import hashlib
import json
import re
from dataclasses import dataclass
from types import SimpleNamespace

import cv2
import numpy as np


COMMIT = "4ff5ac0d8475b233179ad71bda82cddbb568f5af"
SKILL_DIR = "bumble/tiago/skills/"
PROMPTER_DIR = "bumble/tiago/prompters/"
# The selector displays the same ordering as the default upstream rw_eval.py.
SKILLS = {
    "pick_up_object": ("pickup.py", "PickupSkill", "make_prompt", "object_id"),
    "move": ("move_to.py", "MoveToSkill", "make_prompt", "direction_to_move"),
    "goto_landmark": ("goto_landmark.py", "GoToLandmarkSkill", "make_prompt", "landmark_id"),
    "open_door": ("open_door.py", "OpenDoorSkill", "make_prompt", "place_to_push"),
    "call_elevator": ("use_elevator.py", "CallElevatorSkill", "make_prompt", "button_id"),
    "use_elevator": ("use_elevator.py", "UseElevatorSkill", "make_prompt_floor_ch", "button_id"),
    "push_object_on_ground": ("push_obs_ground.py", "PushObsGrSkill", "make_prompt_object", "object_id"),
    "navigate_to_point_on_ground": ("navigate_to_point.py", "NavigateToPointSkill", "make_prompt_obj", "object_id"),
}


def read_reply(text):
    def unique_keys(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("duplicate keys in model reply")
        return result

    match = re.search(r"\{.*\}", text, re.DOTALL) if isinstance(text, str) else None
    if not match:
        raise ValueError("expected a JSON object in the model reply")
    return json.loads(match.group(), object_pairs_hook=unique_keys)


def required_text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty string")
    return value.strip()


@dataclass(frozen=True)
class Prompt:
    instructions: str
    task: str
    rgb: np.ndarray
    marks: dict
    reply_field: str


class BumblePrompts:
    def __init__(self, root):
        lock = json.loads((root / "references/bumble/source-lock.json").read_text(encoding="utf-8"))
        if lock["commit"] != COMMIT:
            raise ValueError("unexpected BUMBLE source lock")
        hashes = {item["path"]: item["sha256"] for item in lock["files"]}
        self.sources = {}

        def tree(path):
            source = root / "third_party/bumble" / path
            raw = source.read_bytes()
            if hashlib.sha256(raw).hexdigest() != hashes[path]:
                raise ValueError(f"pinned upstream source changed: {path}")
            self.sources[path] = hashes[path]
            return ast.parse(raw, filename=str(source))

        def functions(path, names, **bindings):
            # Load only the reviewed, hash-checked pure functions, without executing module imports.
            nodes = [node for node in tree(path).body
                     if isinstance(node, ast.FunctionDef) and node.name in names]
            if {node.name for node in nodes} != set(names):
                raise ValueError(f"missing upstream function in {path}")
            code = compile(ast.Module(body=nodes, type_ignores=[]), path, "exec")
            exec(code, bindings)
            return [bindings[name] for name in names]

        self.selector, self.selector_history = functions(SKILL_DIR + "selector.py",
                                                         ["make_prompt", "make_history_prompt"])
        self.parameter = {}
        self.descriptions = []
        for skill, (file, class_name, function, _) in SKILLS.items():
            path = SKILL_DIR + file
            self.parameter[skill], = functions(path, [function])
            klass = next(node for node in tree(path).body if isinstance(node, ast.ClassDef) and node.name == class_name)
            initializer = next(node for node in klass.body if isinstance(node, ast.FunctionDef) and node.name == "__init__")
            assignment = next(node for node in initializer.body if isinstance(node, ast.Assign)
                              and any(ast.unparse(target) == "self.skill_descs" for target in node.targets))
            expression = compile(ast.Expression(assignment.value), path, "eval")
            self.descriptions.append(eval(expression, {"self": SimpleNamespace(skill_name=skill, move_length=0.3)}))
        self.push_direction, = functions(SKILL_DIR + "push_obs_ground.py", ["make_prompt_dir"])
        self.get_button_positions, _ = functions(SKILL_DIR + "use_elevator.py",
                                                 ["get_button_positions", "clearout_mask_image"], np=np, cv2=cv2)
        self.draw_boxes, = functions(PROMPTER_DIR + "object_bbox.py", ["bbox_prompt_img"],
                                    cv2=cv2, ObjectBbox=SimpleNamespace)
        project, = functions("bumble/utils/vision_utils.py", ["pos2pixels"], np=np)
        self.draw_directions, _, _ = functions(
            PROMPTER_DIR + "direction.py", ["prompt_move_img", "get_prompt_to_add", "add_arrows_to_image"],
            cv2=cv2, np=np, copy=copy, VU=SimpleNamespace(pos2pixels=project),
        )

    @staticmethod
    def _style(rgb, scale=0.03):
        size = min(rgb.shape[:2])
        return {"rgb_scale": 255, "color": (0, 0, 0), "mix_alpha": 0.6, "thickness": 2,
                "add_object_boundary": False, "radius": max(1, int(size * scale)),
                "fontsize": max(1, int(size * 30 * scale))}

    def _marks(self, observation, skill="", boxes=None):
        scale = {"move": 0.04, "navigate_to_point_on_ground": 0.04,
                 "push_object_on_ground": 0.06, "open_door": 0.06}.get(skill, 0.03)
        style = self._style(observation.rgb, scale)
        if skill in ("call_elevator", "use_elevator"):
            style["plot_outside_bbox"] = True
        if boxes is None:
            boxes = observation.boxes
        rgb, objects = self.draw_boxes(observation.rgb, boxes, style,
                                      {"bbox_ignore_ids": [0], "bbox_id2dist": observation.distances})
        marks = {obj.obj_id: {"instance_id": obj.env_id, "bbox_xyxy": list(obj.bbox[1:]),
                              "distance_m": obj.dist2robot} for obj in objects}
        info = {"obj_bbox_list": [obj for obj in objects if obj.dist2robot is not None],
                "bbox_id2dist": observation.distances, "add_dist_info": True, "add_obj_ind": True}
        return rgb, marks, info, style

    @staticmethod
    def _missing_distances(instructions, marks):
        unknown = [label for label, mark in marks.items() if mark["distance_m"] is None]
        if unknown:
            instructions += "\nDistance unavailable for object IDs " + ", ".join(unknown) + "."
        return instructions

    def selection(self, observation, task, floor, step, *, replay_history=()):
        if observation.segmentation != "scene" or type(floor) is not int or type(step) is not int or step < 0:
            raise ValueError("selection requires scene segmentation, integer floor and nonnegative step")
        rgb, marks, info, _ = self._marks(observation)
        info.update(floor_num=floor, step_idx=step)
        instructions, query = self.selector(self.descriptions, required_text(task, "task"), info)
        if replay_history:
            intro, descriptions, _ = self.selector_history(copy.deepcopy(replay_history))
            instructions = "\n\n".join((intro, *descriptions, instructions))
        return Prompt(self._missing_distances(instructions, marks), query, rgb, marks, "skill_name")

    def button_mask(self, rgb, instances):
        _, mask = self.get_button_positions(rgb, instances)
        return mask

    @staticmethod
    def select(reply):
        fields = read_reply(reply)
        skill = required_text(fields.get("skill_name"), "skill_name")
        if skill not in SKILLS:
            raise ValueError(f"unknown skill {skill}")
        return skill, required_text(fields.get("subtask"), "subtask")

    def _arrows(self, observation, rgb, style, position, start, distance):
        style.update(start_point=start, plot_dist_factor=1.0, arrow_length=int(min(rgb.shape[:2]) * 0.15))
        info = {"plot_robot_pos": position, "plot_robot_ori": [0, 0, 0, 1], "skill_type": "move",
                "move_dist": distance, "cam_intr": observation.intrinsics, "cam_extr": observation.base_from_optical}
        with np.errstate(divide="ignore", invalid="ignore"):
            return self.draw_directions(rgb, style, info)

    def parameters(self, observation, skill, subtask, floor, *, landmarks=None, push_label=None):
        is_elevator = skill in ("call_elevator", "use_elevator")
        if observation.segmentation != ("buttons" if is_elevator else "scene"):
            raise ValueError("parameter observation has the wrong segmentation query")
        rgb, marks, info, style = self._marks(observation, skill)
        info["floor_num"] = floor
        function = self.parameter[skill]
        field = SKILLS[skill][3]
        if skill == "goto_landmark":
            if landmarks is None:
                raise ValueError("landmark collage, IDs and floor summary are required")
            rgb, ids, summary = landmarks
            marks = dict.fromkeys(ids)
            info["summary"] = summary
        elif skill == "open_door":
            size = min(rgb.shape[:2])
            y = rgb.shape[0] // 2
            x_left, x_right = int(size * 0.2), int(rgb.shape[1] - size * 0.2)
            boxes = [(1, x_left, y, x_left, y), (2, x_right, y, x_right, y)]
            rgb, _ = self.draw_boxes(observation.rgb, boxes, dict(style, label_list=["L", "R"]),
                                    {"bbox_ignore_ids": [], "bbox_id2dist": {1: 0.0, 2: 0.0}})
            marks = {"L": "left", "R": "right"}
        elif skill == "move":
            info["move_dist"] = 0.3
            rgb = self._arrows(observation, rgb, style, np.zeros(3),
                               (rgb.shape[1] // 2, rgb.shape[0] - 20), info["move_dist"])
        elif skill == "push_object_on_ground" and push_label is not None:
            label, mark = self.object_mark(marks, push_label)
            box = next(box for box in observation.boxes if box[0] == mark["instance_id"])
            rgb, marks, info, style = self._marks(observation, skill, boxes=[box])
            marks["A"]["previous_mark"] = label
            points = observation.instance_points(box[0])
            points = points[np.isfinite(points).all(axis=1)]
            if not len(points):
                raise ValueError("push target has no finite points")
            position = points.mean(axis=0)
            above_ground = points[points[:, 2] > 0.01]
            if len(above_ground):
                position[1] = (above_ground[:, 1].min() + above_ground[:, 1].max()) / 2
            start = ((box[1] + box[3]) // 2, (box[2] + box[4]) // 2)
            rgb = self._arrows(observation, rgb, style, position, start, 0.5)
            function, field = self.push_direction, "direction_to_push"
        instructions, query = function(subtask, info)
        if skill == "move":
            instructions = self._missing_distances(instructions, marks)
        return Prompt(instructions, query, rgb, marks, field)

    @staticmethod
    def object_mark(marks, reply):
        label = required_text(reply, "object or button ID").upper()
        if label not in marks:
            raise ValueError(f"unknown SoM ID {label}")
        mark = marks[label]
        if mark["distance_m"] is None:
            raise ValueError(f"invalid center depth for SoM ID {label}")
        return label, mark

    def parse_parameters(self, skill, prompt, reply, *, floor, destination_floor=None):
        fields = read_reply(reply)
        value = required_text(fields.get(prompt.reply_field), prompt.reply_field)
        if prompt.reply_field in ("object_id", "button_id"):
            label, mark = self.object_mark(prompt.marks, value)
            result = {prompt.reply_field: label, "instance_id": mark["instance_id"]}
            if prompt.reply_field == "button_id":
                if type(destination_floor) is not int or destination_floor == floor:
                    raise ValueError("elevator requires an explicit destination floor different from the current floor")
                if skill == "use_elevator":
                    reported = fields.get("target_floor_num")
                    if type(reported) not in (int, str) or str(reported).strip() != str(destination_floor):
                        raise ValueError("model elevator destination conflicts with the replay context")
                result.update(current_floor=floor, destination_floor=destination_floor)
            return result
        if prompt.reply_field == "landmark_id":
            label = value.upper()
            if label not in prompt.marks or not isinstance(fields.get("error"), str):
                raise ValueError("expected a known landmark ID and upstream error field")
            return {"landmark_id": label, "error": fields["error"]}
        direction = value.lower()
        if skill == "open_door":
            direction = {"l": "left", "r": "right"}.get(direction, direction)
            allowed, key = ("left", "right"), "door_side"
        elif skill == "move":
            allowed, key = ("forward", "backward", "left", "right"), "direction"
        else:
            direction = {"f": "forward", "l": "left", "r": "right"}.get(direction, direction)
            allowed, key = ("forward", "left", "right"), "direction"
        if direction not in allowed:
            raise ValueError(f"invalid {prompt.reply_field}: {value}")
        return {key: direction}
