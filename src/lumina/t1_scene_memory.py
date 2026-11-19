"""Keep a scene identity and actual camera history across moves, scoped to route progress.

Adapted from the old stationary-target workflow: retain the first reference,
associate later observations, and never replace a lost target with background.
Unlike that workflow, current target XY is a model estimate, not calibrated RGB-D.
"""
from copy import deepcopy
import math
from pathlib import Path

from .teaching_session import write_json


SCENE_MEMORY_INSTRUCTIONS = (
    ' scene_memory 保存本阶段当前路线节点的关键场景身份、首次现场参考图、上一轮现场图和实际位姿变化。'
    'history-* 是本次运行过去拍到的实景，demonstration/reference-* 才是示教；只有 current-rgb 是当前画面。'
    '先对比当前与历史实景，判断机器人已经接近、越过还是转过了该地标。'
    '目标离开画面不等于目标消失或尚未到达，不能因此不断向前；结合实际位移、朝向和仍未完成的转弯判断。'
    '门洞或通道在侧面时，根据当前开口位置选择接近、斜向进入或先转向观察，不能一律等直行穿过门洞才转弯。'
    '需要观察转弯位置时，把下一次停靠选在能辨认开口和转向条件的位置，保持未完成转弯，不以长距离直走代替。'
    'scene_memory 的 expected_view 是上次计划希望看到的画面，不是已发生事实；实际运动以位姿和执行回执为准。'
    'estimated_target 是先前模型估计经实际位姿换算后的方向提示，不是实测三维点，不单凭它决定通行或完成。'
    '历史目标不明确时保留原身份，重新取景关联，不把另一个相似门或背景自动当成原目标。'
)


def image_pose(state):
    pose = ((state or {}).get('navigation_at_image') or {}).get('pose_at_image_map')
    if not isinstance(pose, dict):
        return None
    if any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k])
           for k in ('x_m', 'y_m', 'yaw_rad')):
        return None
    return deepcopy(pose)


def relative_pose(before, after):
    if before is None or after is None:
        return None
    dx, dy = after['x_m'] - before['x_m'], after['y_m'] - before['y_m']
    c, s = math.cos(before['yaw_rad']), math.sin(before['yaw_rad'])
    return {'forward_m': c * dx + s * dy, 'left_m': -s * dx + c * dy,
            'yaw_rad': math.remainder(after['yaw_rad'] - before['yaw_rad'], math.tau),
            'source': 'factory_TF_at_both_image_timestamps'}


def attach_scene_images(memory, output, images):
    """Use explicit historical filenames so a past view cannot masquerade as live."""
    attached = []
    for row in (memory or {}).get('images', []):
        source = Path(row['path'])
        if not source.is_file():
            continue
        name = 'history-' + row['role'] + '-' + str(row['capture_ns']) + '.png'
        dest = output / name
        if source.resolve() != dest.resolve():
            dest.write_bytes(source.read_bytes())
        if dest not in images:
            images.append(dest)
        attached.append({**{key: value for key, value in row.items() if key != 'path'}, 'file': name})
    return {**(memory or {}), 'images': attached}


class SceneMemory:
    def __init__(self, run):
        self.run = Path(run)
        self.scope = None
        self.anchor = self.latest = self.previous = self.last_visible = None
        self.estimate = self.plan = None
        self.association = 'not_observed'
        self.journal = []

    def begin(self, number, cursor, step):
        scope = (number, cursor)
        if scope == self.scope:
            return False
        if self.scope is not None:
            self.journal.append({'scope': list(self.scope), 'anchor': deepcopy(self.anchor),
                                 'estimated_target': deepcopy(self.estimate), 'last_plan': deepcopy(self.plan)})
        self.scope = scope
        route = step.get('route', [])
        self.route_item = deepcopy(route[cursor]) if cursor < len(route) else None
        self.target = step['target']
        self.anchor = self.last_visible = self.estimate = self.plan = None
        self.association = 'not_observed'
        # Latest frame stays as transition evidence, not the new target's reference.
        return True

    def observe(self, image, capture_ns, state, assessment):
        row = {'path': str(image), 'capture_ns': capture_ns, 'pose': image_pose(state),
               'scope': list(self.scope), 'description': assessment.get('current_description', '')}
        self.previous, self.latest = self.latest, row
        self.association = 'not_confirmed_in_current_image'
        choice = assessment.get('scene_anchor')
        seed = assessment.get('grounding_seed') or {}
        objects = seed.get('objects') or []
        if isinstance(choice, dict) and isinstance(choice.get('label'), str):
            match = next((obj for obj in objects if obj.get('label') == choice['label']
                          and obj.get('found') is True), None)
            if (match is None and assessment.get('identity_source') == 'action_decision'
                    and choice['label'].strip() and choice.get('association') in ('first_seen', 'same')):
                match = {'label': choice['label'], 'found': True, 'bbox_2d': None,
                         'source': 'action_decision_identity_without_box'}
            same = choice.get('association') == 'same'
            initial = self.anchor is None and choice.get('association') in ('first_seen', 'same')
            associated = self.anchor is not None and same and choice['label'] == self.anchor['label']
            if match is not None and (initial or associated):
                if self.anchor is None:
                    self.anchor = {**deepcopy(row), 'label': choice['label'],
                                   'bbox_2d': deepcopy(match.get('bbox_2d')),
                                   'identity_source': match.get('source', 'stage_check_grounding')}
                    self.association = 'first_seen'
                else:
                    self.association = 'same_target_visible'
                self.last_visible = {**deepcopy(row), 'label': self.anchor['label'],
                                     'bbox_2d': deepcopy(match.get('bbox_2d'))}
            elif self.anchor is not None:
                self.association = 'lost_or_uncertain_identity_preserved'
        self.save()

    def record_plan(self, decision, state):
        self.plan = {'parameters': deepcopy(decision.get('parameters')),
                     'expected_view': (decision.get('navigation_intent') or {}).get('expected_view'),
                     'reason': decision.get('reason'), 'state': 'planned_not_executed'}
        binding = decision.get('navigation_binding') or {}
        point = binding.get('look_at_body')
        pose = image_pose(state)
        if (self.anchor and pose and binding.get('status') == 'ready'
                and binding.get('landmark') == self.anchor['label'] and isinstance(point, dict)
                and self.association in ('first_seen', 'same_target_visible')
                and all(type(point.get(k)) in (int, float) and math.isfinite(point[k])
                        for k in ('forward_m', 'left_m'))):
            c, s = math.cos(pose['yaw_rad']), math.sin(pose['yaw_rad'])
            measured = {'x_m': pose['x_m'] + c * point['forward_m'] - s * point['left_m'],
                        'y_m': pose['y_m'] + s * point['forward_m'] + c * point['left_m']}
            if self.estimate is None:
                self.estimate = {**measured, 'capture_ns': self.latest['capture_ns'],
                    'source': 'model_estimate_transformed_by_factory_pose_not_measured_3d'}
            else:
                # Preserve the reference, report disagreement instead of jumping to background.
                self.estimate['latest_estimate_difference_m'] = math.hypot(
                    measured['x_m'] - self.estimate['x_m'], measured['y_m'] - self.estimate['y_m'])
        self.save()

    def context(self, state, capture_ns):
        pose = image_pose(state)
        images, stamps = [], set()
        for role, row in (('anchor', self.anchor), ('last-visible', self.last_visible),
                          ('previous', self.latest), ('previous', self.previous)):
            if row is None or row['capture_ns'] >= capture_ns or row['capture_ns'] in stamps:
                continue
            if role == 'previous' and any(r['role'] == 'previous' for r in images):
                continue
            stamps.add(row['capture_ns'])
            images.append({**deepcopy(row), 'role': role,
                           'actual_motion_to_current': relative_pose(row['pose'], pose)})
        estimate = deepcopy(self.estimate)
        if estimate and pose:
            dx, dy = estimate['x_m'] - pose['x_m'], estimate['y_m'] - pose['y_m']
            c, s = math.cos(pose['yaw_rad']), math.sin(pose['yaw_rad'])
            f, l = c * dx + s * dy, -s * dx + c * dy
            estimate['current_body'] = {'forward_m': f, 'left_m': l, 'bearing_rad': math.atan2(l, f)}
        return {'scope': list(self.scope), 'stage_target': self.target, 'active_route_item': self.route_item,
                'anchor_label': self.anchor['label'] if self.anchor else None,
                'association': self.association,
                'association_capture_ns': self.latest['capture_ns'] if self.latest else None,
                'estimated_target': estimate, 'last_plan': deepcopy(self.plan), 'images': images,
                'meaning': 'Historical observations and target identity, not current visibility or completion proof'}

    def save(self):
        write_json(self.run / 'scene-memory.json', {'scope': self.scope, 'anchor': self.anchor,
            'last_visible': self.last_visible, 'latest': self.latest, 'previous': self.previous,
            'association': self.association, 'estimated_target': self.estimate,
            'last_plan': self.plan, 'completed_scopes': self.journal})
