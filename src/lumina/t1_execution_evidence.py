"""Separate proposed actions, adapter receipts and observed task outcomes."""
from copy import deepcopy
import math

from .t1_dialogue_model import write_packet as write_json


class ExecutionEvidence:
    def __init__(self, run):
        self.run = run
        self.plans, self.executions, self.confirmations = [], [], []
        self.observations = []
        self.errors = {}

    def write(self, path, data, *, writer=None):
        try:
            (writer or write_json)(path, data)
        except (OSError, TypeError, ValueError, RecursionError) as error:
            self.errors[str(path.relative_to(self.run))] = str(error)

    def save(self):
        self.write(self.run / 'execution-evidence.json', self.context())

    def context(self, step=None):
        select = lambda rows: deepcopy([r for r in rows if step is None or r['step'] == step])
        return {'planned': select(self.plans), 'executed': select(self.executions),
                'scene_confirmed': select(self.confirmations),
                'meaning': 'Plans are intentions; adapter verification covers only that tool. '
                           'Only scene_confirmed records may establish task progress.'}

    def observe(self, step, capture_ns, state, image=None):
        self.observations.append({'id': f'O{capture_ns}', 'step': step, 'capture_ns': capture_ns,
                                  'robot_state': deepcopy(state), 'image': str(image) if image else None})

    def working_memory(self, steps, step):
        memory = self.context()
        completed = {r['step'] for r in self.confirmations if r.get('exit_confirmed') is True}
        memory.update(current_step=step,
            completed_steps=[{'step': i, 'action': steps[i - 1]['action']} for i in sorted(completed)],
            pending_steps=[{'step': i + 1, 'action': s['action'], 'target': s['target'],
                            'success_condition': s['success_condition']} for i, s in enumerate(steps)
                           if i + 1 not in completed],
            latest_observation=deepcopy(self.observations[-1]) if self.observations else None,
            recent_observations=deepcopy(self.observations[-3:]),
            current_stage_check=next((deepcopy(r) for r in reversed(self.confirmations) if r['step'] == step), None))
        # Keep the full audit on disk, but bound repeated prompt history. The
        # confirmed task state and current route prefix are never truncated.
        memory['planned'] = memory['planned'][-12:]
        memory['executed'] = memory['executed'][-12:]
        memory['scene_confirmed'] = memory['scene_confirmed'][-6:]
        memory['history_scope'] = 'recent_context; complete journal in execution-evidence.json'
        self.write(self.run / 'working-memory.json', memory)
        return memory

    def plan(self, step, decision, capture_ns):
        ident = f'A{len(self.plans) + 1:06d}'
        self.plans.append({'id': ident, 'step': step, 'capture_ns': capture_ns,
                           'action': decision['action_candidate'], 'parameters': deepcopy(decision['parameters']),
                           'reason': decision['reason'], 'stage_purpose': decision.get('stage_purpose'),
                           'dispatch_status': 'planned',
                           'navigation_binding': deepcopy(decision.get('navigation_binding'))})
        self.save()
        return ident

    def not_dispatched(self, ident, reason, feedback=None):
        plan = next(p for p in self.plans if p['id'] == ident)
        plan.update(dispatch_status=reason, feedback=deepcopy(feedback))
        self.save()

    def start(self, ident, started_ns):
        plan = next(p for p in self.plans if p['id'] == ident)
        plan['dispatch_status'] = 'dispatch_started'
        self.executions.append({'id': ident, 'step': plan['step'], 'action': plan['action'],
                                'parameters': deepcopy(plan['parameters']), 'started_ns': started_ns,
                                'status': 'started_outcome_unknown', 'feedback': None})
        self.save()

    def finish(self, ident, feedback, ended_ns, status='receipt_received'):
        row = next(e for e in self.executions if e['id'] == ident)
        row.update(status=status, ended_ns=ended_ns, feedback=deepcopy(feedback))
        self.save()

    def confirm(self, step, value):
        self.confirmations.append({'step': step, **deepcopy(value)})
        self.save()


def fresh_execution_rows(context, capture_ns, entered_ns):
    return {row['id']: row for row in (context or {}).get('executed', [])
            if row['status'] == 'receipt_received' and row.get('feedback') is not None
            and entered_ns is not None and row['started_ns'] >= entered_ns
            and row.get('ended_ns', capture_ns) < capture_ns}


def successful_skill(step, row):
    """A successful preparatory move/speech cannot stand in for an operation."""
    feedback = row.get('feedback') or {}
    if feedback.get('verified') is not True:
        return False
    action = row['action']
    binding = (step.get('factory_binding') or {}).get('id')
    if step['kind'] == 'speech':
        return action == 'speak'
    if action in ('navigate_to_stop', 'move_base', 'speak', 'wait', 'confirm_step'):
        return False
    if binding in ('transform_biped', 'transform_quadruped'):
        form = binding.removeprefix('transform_')
        return ((action == 'transform' and row['parameters'].get('form') == form)
                or (action == 'set_motion_mode' and row['parameters'].get('mode') ==
                    {'biped': 'QUADRUPED_TO_BIPED', 'quadruped': 'BIPED_TO_QUADRUPED'}[form]))
    return binding is None or action == binding


def actual_motion(row):
    feedback = row.get('feedback') or {}
    motion = feedback.get('actual_motion_since_observation')
    if motion is None and 'yaw_delta_rad' in feedback:
        motion = {'yaw_rad': feedback['yaw_delta_rad'],
                'forward_m': feedback.get('forward_distance_m', 0.),
                'left_m': feedback.get('lateral_distance_m', 0.)}
    if (not isinstance(motion, dict) or any(type(motion.get(k)) not in (int, float)
            or not math.isfinite(motion[k]) for k in ('forward_m', 'left_m', 'yaw_rad'))):
        return None
    return motion


def heading_mode(goal):
    mode = goal.get('heading_mode')
    if mode is None:
        # Legacy proposals retain their former point-facing contract.
        return 'face_landmark' if goal.get('look_at_body') is not None else 'explicit'
    if mode not in ('face_landmark', 'explicit'):
        raise ValueError('heading_mode 必须为 face_landmark 或 explicit')
    if mode == 'face_landmark' and goal.get('look_at_body') is None:
        raise ValueError('面向地标需要当前机身坐标中的地标点')
    reference = goal.get('heading_reference')
    if not isinstance(reference, str) or not reference.strip():
        raise ValueError('明确朝向模式需要 heading_reference 说明面向对象或有向通道')
    return mode


def resolve_stop_heading(goal, parameters):
    """Compile 'face this landmark at the stop' into a terminal heading, not a path bearing."""
    requested = deepcopy(parameters)
    resolved = deepcopy(parameters)
    anchor = goal.get('look_at_body') if isinstance(goal, dict) else None
    mode = heading_mode(goal or {})
    audit = {'requested_pose_body': requested, 'heading_source': 'model_explicit',
             'heading_mode': mode, 'heading_reference': (goal or {}).get('heading_reference'),
             'scope': 'terminal orientation; path direction remains factory planned'}
    if anchor is not None and mode == 'face_landmark':
        if (not isinstance(anchor, dict) or set(anchor) != {'forward_m', 'left_m'}
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in anchor.values())):
            raise ValueError('地标相对位置需要有限的 forward_m/left_m')
        dx, dy = anchor['forward_m'] - resolved['forward_m'], anchor['left_m'] - resolved['left_m']
        if dx == 0 and dy == 0:
            audit['heading_source'] = 'undefined_at_landmark'
        else:
            heading = math.atan2(dy, dx)
            # Keep equivalent floating-point representations stable for callers.
            if abs(math.remainder(heading - resolved['yaw_rad'], math.tau)) > 1e-12:
                resolved['yaw_rad'] = heading
            audit.update(heading_source='computed_from_stop_to_landmark',
                         anchor_source='model_estimate_in_current_body_frame_not_calibrated_3d_measurement')
    audit['resolved_pose_body'] = deepcopy(resolved)
    return resolved, audit


def navigation_binding(goal, parameters, step, following, references):
    """Check the model's explicit task-dependent parking geometry without clamping it."""
    if not isinstance(goal, dict):
        raise ValueError('导航需要 navigation_goal，将语义地标、位姿和完成检查关联')
    for field in ('role', 'landmark', 'observed_evidence', 'next_skill_condition'):
        if not isinstance(goal.get(field), str) or (field != 'next_skill_condition' and not goal[field].strip()):
            raise ValueError('导航目标缺少 ' + field)
    if goal['role'] not in ('final_stop', 'route_progress', 'observe', 'recovery'):
        raise ValueError('未知停靠目的')
    refs = goal.get('reference_frames')
    if not isinstance(refs, list) or not refs or any(r not in references for r in refs):
        raise ValueError('停靠目标必须引用当前阶段或下一技能的示教帧')
    for field in ('position_tolerance_m', 'heading_tolerance_rad'):
        number = goal.get(field)
        if type(number) not in (int, float) or not math.isfinite(number) or number <= 0:
            raise ValueError('停靠误差须按任务给出正数：' + field)
    anchor = goal.get('look_at_body')
    mode = heading_mode(goal)
    interval = goal.get('distance_range_m')
    issues, geometry = [], {}
    if anchor is not None:
        if (not isinstance(anchor, dict) or set(anchor) != {'forward_m', 'left_m'}
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in anchor.values())):
            raise ValueError('地标相对位置需要有限的 forward_m/left_m')
        dx, dy = anchor['forward_m'] - parameters['forward_m'], anchor['left_m'] - parameters['left_m']
        distance = math.hypot(dx, dy)
        geometry['landmark_distance_m'] = distance
        if mode == 'face_landmark' and distance == 0:
            issues.append('停靠点与朝向地标重合，无法定义面向方向')
        elif mode == 'face_landmark':
            desired = math.atan2(dy, dx)
            error = math.remainder(parameters['yaw_rad'] - desired, math.tau)
            geometry.update(required_yaw_rad=desired, heading_error_rad=error, landmark_distance_m=distance)
            if abs(error) > goal['heading_tolerance_rad']:
                issues.append('停靠朝向不满足面向指定地标的要求')
    if interval is not None:
        if (anchor is None or not isinstance(interval, list) or len(interval) != 2
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in interval)
                or not 0 <= interval[0] <= interval[1]):
            raise ValueError('地标距离范围须关联当前地标坐标，且 0 <= 下界 <= 上界')
        if not interval[0] <= distance <= interval[1]:
            issues.append('停靠点到地标的距离不在任务要求范围内')
    skill = step if step['kind'] == 'operation' else following if following and following['kind'] == 'operation' else None
    if goal['role'] == 'final_stop' and skill:
        if anchor is None or interval is None or not goal['next_skill_condition'].strip():
            issues.append('操作前停靠缺少地标位置、操作距离或下一技能准备条件')
    return {**deepcopy(goal), 'heading_mode': mode, 'task_target': step['target'], 'arrival_heading': step.get('arrival_heading'),
            'next_step': deepcopy(following), 'skill_ready_for': deepcopy(skill), 'commanded_pose_body': deepcopy(parameters),
            'geometry': geometry, 'issues': issues, 'status': 'needs_revision' if issues else 'geometry_checked',
            'anchor_source': 'model_estimate_in_current_body_frame_not_calibrated_3d_measurement',
            'semantic_check': None}


def semantic_goal_check(check, binding):
    """Scope semantic objections to the conditions needed for this proposed action."""
    keys = ('target_matches_task', 'landmark_supported', 'pose_supported', 'next_skill_supported')
    required = list(keys[:3])
    if binding['role'] == 'final_stop' and binding.get('skill_ready_for'):
        required.append(keys[3])
    if not isinstance(check, dict):
        raise ValueError('停靠核对需要逐项 JSON 对象')
    if 'checks' in check:
        rows = check['checks']
        if set(check) != {'checks'} or not isinstance(rows, dict) or set(rows) != set(keys):
            raise ValueError('停靠核对必须将依据与冲突归到四个具体条件')
        for key in keys:
            row = rows[key]
            if not isinstance(row, dict) or type(row.get('supported')) is not bool:
                raise ValueError('停靠核对缺少逐项 supported 布尔字段')
            for field in ('evidence', 'conflicts'):
                if (not isinstance(row.get(field), list)
                        or any(not isinstance(s, str) or not s.strip() for s in row[field])):
                    raise ValueError('停靠核对缺少逐项现场依据或冲突列表')
        result = {key: rows[key]['supported'] for key in keys}
        result.update(checks=deepcopy(rows), required_checks=required,
                      evidence=[s for key in required for s in rows[key]['evidence']],
                      conflicts=[s for key in required for s in rows[key]['conflicts']])
        passed = all(rows[key]['supported'] and rows[key]['evidence'] and not rows[key]['conflicts']
                     for key in required)
    else:
        # Old recordings/fake adapters retain their original strict validation.
        if any(type(check.get(k)) is not bool for k in keys):
            raise ValueError('停靠核对缺少布尔字段')
        if any(not isinstance(check.get(k), list) or any(not isinstance(v, str) for v in check[k])
               for k in ('evidence', 'conflicts')):
            raise ValueError('停靠核对缺少现场依据')
        result = {**deepcopy(check), 'required_checks': required}
        passed = all(check[k] for k in required) and check['evidence'] and not check['conflicts']
    return result, 'ready' if passed else 'needs_revision'


def parking_result(binding, feedback):
    """Controller success and numerical pose agreement remain separate from scene success."""
    if not binding:
        return {'status': 'unknown', 'reason': '没有本次停靠约束'}
    position, heading = feedback.get('position_error_m'), feedback.get('heading_error_rad')
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in (position, heading)):
        return {'status': 'unknown', 'reason': '缺少实测位置或朝向误差'}
    passed = (0 <= position <= binding['position_tolerance_m'] and abs(heading) <= binding['heading_tolerance_rad'])
    result = {'status': 'satisfied' if passed else 'not_satisfied',
              'position_error_m': position, 'heading_error_rad': heading}
    motion, anchor = actual_motion({'feedback': feedback}), binding.get('look_at_body')
    if anchor is not None:
        if not motion or not all(k in motion for k in ('forward_m', 'left_m', 'yaw_rad')):
            return {**result, 'status': 'unknown', 'reason': '缺少到地标距离核验所需的实测位移'}
        dx, dy = anchor['forward_m'] - motion['forward_m'], anchor['left_m'] - motion['left_m']
        distance = math.hypot(dx, dy)
        interval = binding.get('distance_range_m')
        mode = binding.get('heading_mode', 'face_landmark')
        if mode == 'face_landmark':
            angle = math.remainder(motion['yaw_rad'] - math.atan2(dy, dx), math.tau)
            passed &= distance > 0 and abs(angle) <= binding['heading_tolerance_rad']
            result['landmark_heading_error_rad'] = angle
        if interval is not None:
            passed &= interval[0] <= distance <= interval[1]
        result.update(status='satisfied' if passed else 'not_satisfied',
                      estimated_landmark_distance_m=distance)
    return {**result, 'scope': 'pose_and_remembered_anchor_only_scene_identity_still_requires_new_observation'}
