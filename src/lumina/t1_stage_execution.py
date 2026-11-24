"""Evidence-based entry, progress and exit checks for learned demonstration stages."""
import json
import hashlib
import io
import math
from functools import cached_property
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
from PIL import Image

from .teaching_session import write_json
from .t1_execution_evidence import actual_motion, fresh_execution_rows, successful_skill
from .t1_color import needs_legacy_swap, normalize_recorded_image, normalize_recorded_task, LEGACY_COLOR_NOTE
from .grounding import confirmed_objects
from .t1_scene_memory import SCENE_MEMORY_INSTRUCTIONS, attach_scene_images


def visual_matches(current, references):
    """Geometric image matches are evidence, not a semantic completion threshold."""
    try:
        import cv2
    except ImportError:
        return {'status': 'unavailable', 'reason': 'OpenCV unavailable', 'ranking': []}
    orb = cv2.ORB_create(nfeatures=1800)
    kp, desc = orb.detectAndCompute(np.asarray(Image.open(current).convert('L')), None)
    ranking = []
    for frame_id, path in references.items():
        other_kp, other_desc = orb.detectAndCompute(np.asarray(Image.open(path).convert('L')), None)
        good, inliers = [], 0
        if desc is not None and other_desc is not None and len(other_desc) >= 2:
            pairs = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(desc, other_desc, k=2)
            good = [pair[0] for pair in pairs if len(pair) == 2 and pair[0].distance < .75 * pair[1].distance]
            if len(good) >= 4:
                left = np.float32([kp[m.queryIdx].pt for m in good])
                right = np.float32([other_kp[m.trainIdx].pt for m in good])
                _, mask = cv2.findHomography(left, right, cv2.RANSAC, 5.0)
                if mask is not None:
                    inliers = int(mask.sum())
        ranking.append({'frame': frame_id, 'geometric_inliers': inliers, 'feature_matches': len(good)})
    ranking.sort(key=lambda row: (row['geometric_inliers'], row['feature_matches']), reverse=True)
    return {'status': 'available', 'ranking': ranking,
            'meaning': 'Feature correspondence only; repeated textures, viewpoint changes and occlusion can mislead. Not a place identity or pass/fail score.'}


class RouteBelief:
    """Temporal filtering of place evidence; scores are not calibrated probabilities."""
    def __init__(self, frame_ids):
        self.ids = sorted(frame_ids, key=lambda ref: int(ref[1:]))
        self.values = np.ones(len(self.ids)) / max(1, len(self.ids))
        self.capture_ns = None

    def update(self, matches, capture_ns):
        if self.ids and matches['status'] == 'available' and capture_ns != self.capture_ns:
            # Mostly stay near the previous visual location, while retaining global
            # relocalization and backward transitions. This never restricts tools.
            prior = .5 * self.values
            prior[1:] += .25 * self.values[:-1]
            prior[:-1] += .25 * self.values[1:]
            prior += .05 / len(prior)
            counts = {r['frame']: r['geometric_inliers'] for r in matches['ranking']}
            likelihood = np.array([1. + counts.get(ref, 0) for ref in self.ids])
            self.values = prior * likelihood
            self.values /= self.values.sum()
            self.capture_ns = capture_ns
        ranking = sorted(zip(self.ids, self.values), key=lambda pair: pair[1], reverse=True)
        return {'ranking': [{'frame': ref, 'weight': float(weight)} for ref, weight in ranking],
                'meaning': 'Temporal retrieval evidence, not a verified location or completion decision'}


class StageExecution:
    def __init__(self, package, run, *, task_data=None, steps=None):
        if task_data is None:
            with ZipFile(package) as archive:
                task_data = json.loads(archive.read('task.json'))
        self.package = package
        self.run = run
        self.telemetry = task_data.get('demonstration_telemetry', [])
        self.alignment = task_data.get('telemetry_alignment')
        self.source = task_data.get('source_session_id', task_data.get('session_id', ''))
        color_profile = task_data.get('image_color_profile')
        self.legacy_color = needs_legacy_swap(self.source, color_profile)
        self.steps = (normalize_recorded_task(task_data['task'], self.source, color_profile)['steps']
                      if steps is None else [step.copy() for step in steps])
        frame_ids = set()
        for frame in task_data['frames']:
            name = frame['id']
            # The task importer already validates IDs; never use arbitrary zip paths.
            if not name.startswith('F') or not name[1:].isascii() or not name[1:].isdigit():
                raise ValueError('无效的阶段参考帧')
            frame_ids.add(name)
        self.frame_ids = sorted(frame_ids, key=lambda name: int(name[1:]))
        # Old task packages get the same evidence gate; never bypass it because
        # a previous learning version did not yet emit stage contracts.
        for step in self.steps:
            refs = sorted({r for p in (step, *step.get('route', [])) for r in p['evidence']
                           if r in frame_ids}, key=lambda r: int(r[1:]))
            step.setdefault('stage', {'entry_condition': '现场对应本步骤的开始位置和动作前提',
                'entry_evidence': refs[:1], 'exit_evidence': refs[-1:],
                'execution_instruction': step.get('vln_instruction') or step['action']})
        self.enabled = True
        self.belief = RouteBelief(self.frame_ids)
        self.step = None
        self.entered = False
        self.entered_ns = None
        self.route_confirmed = {}
        self.history = []
        self.last = None

    @cached_property
    def references(self):
        folder = self.run / 'stage-references'
        folder.mkdir(exist_ok=True)
        paths = {}
        with ZipFile(self.package) as archive:
            for name in self.frame_ids:
                path = folder / (name + '.png')
                raw = archive.read('frames/' + name + '.png')
                if self.legacy_color:
                    with Image.open(io.BytesIO(raw)) as picture:
                        normalize_recorded_image(picture, self.source).save(path)
                else:
                    path.write_bytes(raw)
                paths[name] = path
        return paths

    def stage_telemetry(self, step, contract):
        from .board_agent import demonstration_state_evidence
        return demonstration_state_evidence({'demonstration_telemetry': self.telemetry}, step,
                                            {'contract': contract})

    def decision_context(self, number, capture_ns):
        """Supply the learned contract without another model call or entry/exit gate."""
        step = self.steps[number - 1]
        return {'assessment_mode': 'decision', 'phase': 'decision_owned',
                'stage_number': number, 'capture_ns': capture_ns,
                'contract': step['stage'], 'stage_kind': step['kind'],
                'remaining_route': step.get('route', []),
                'meaning': 'Learned task only; progress is judged by the action decision using current images and actual receipts.'}

    def assess(self, number, current_image, state, feedback, model, output, capture_ns, verified_skill=False,
               execution_context=None, scene_memory=None):
        if not self.enabled:
            return None
        if number != self.step:
            self.step, self.entered, self.last = number, False, None
            self.entered_ns, self.route_confirmed = None, {}
        step = self.steps[number - 1]
        execution_context = {key: [row for row in (execution_context or {}).get(key, []) if row['step'] == number]
                             for key in ('planned', 'executed', 'scene_confirmed')}
        contract = step['stage']
        matches = visual_matches(current_image, self.references)
        temporal = self.belief.update(matches, capture_ns)
        write_json(output / 'visual-route-match.json', matches)
        write_json(output / 'route-belief.json', temporal)
        cursor_before = len(self.route_confirmed)
        progress_refs = [r for item in step.get('route', [])[cursor_before:cursor_before + 1]
                         for r in item['evidence']]
        selected = list(dict.fromkeys([
            *contract['entry_evidence'], *contract['exit_evidence'],
            *(step['evidence'] if step['kind'] == 'operation' else []),
            *progress_refs, *(row['frame'] for row in temporal['ranking'][:2]),
            *(row['frame'] for row in matches['ranking'][:3])]))
        selected = [ref for ref in selected if ref in self.references]
        images = [current_image]
        for ref in selected:
            dest = output / ('demonstration-' + ref + '.png')
            dest.write_bytes(self.references[ref].read_bytes())
            images.append(dest)
        scene_memory = attach_scene_images(scene_memory, output, images)
        prompt = SimpleNamespace(instructions=(
            '你是示教阶段的现场核对器，只判断当前所在位置、朝向、动作状态和阶段进度，不规划运动。'
            '第一张 current-rgb.png 是实时画面，demonstration-Fxx 是示教，history-* 是此前运行实景，不能把历史图的内容写成当前可见物。'
            '先逐项描述当前图中真实可见的门、墙、通道左右，再与示教帧比较。'
            'visual_matches 是图像几何匹配辅助，分数不是语义证明；与直接观察冲突时具体说明。'
            '按当前阶段 entry_condition 确认能否开始；进入后只核对该阶段剩余动作和 success_condition。'
            '转弯前的门口与转后的走廊属于不同状态，必须检查朝向、入口左右及相邻地标关系。'
            '结合历史真实位移和上次检查判断进度，不能把计划中的目标或原厂 arrived 当成已经完成整段。'
            'completed_route_items 是已按顺序完成的 route 前缀长度，不能跳过中间转弯。'
            '技能段用当前机身/关节状态、实际调用回执及视觉结果核对，不因画面类似就声称动作已执行。'
            '条件不符或无法判断时相应布尔值为 false，写明缺少什么，禁止凭空补充场景。'
            'execution_evidence 中 planned 是未证实的意图，executed 才是实际调用及回执，scene_confirmed 是此前现场核验。'
            '只引用本步骤实际执行编号；到点仅证明局部运动。不得用播报、准备动作或错误技能证明操作完成。'
            'route_belief 只是连续观测的检索提示，不能当作到达证据。已确认路线前缀由程序维护。'
            '额外返回 checks 对象：entry、exit 各一个核验项，route 是带 index(从1开始)的核验项列表，'
            'criteria 是带 name 的核验项列表。每个核验项包含 status(satisfied/not_satisfied/unknown)、'
            'observation_id(必须为本次编号)、execution_ids(实际执行编号列表)、evidence(当前现场依据字符串)。'
            'criteria 必须核对 target(正确目标身份)、success(任务效果)，导航另核对 heading，'
            '下一步是 operation 时还核对 next_skill(距离、朝向及动作准备条件)。'
            'route 项只确认真实按顺序经过的动作；缺少执行或现场证据写 unknown。'
            'exit.execution_ids 必须指出实现本阶段目标的实际调用，不能引用只用于准备或观察的动作。'
            'entry 核验只针对起点和开始前提；尚未穿门、尚未完成本阶段或下一阶段，不否定起点。若起点本身有冲突，checks.entry.status 必须为 not_satisfied 或 unknown。'
            '只输出 JSON：current_description 字符串，matched_reference 为本次给出的 F 编号或 null，'
            'entry_met 布尔，exit_met 布尔，completed_route_items 整数，'
            'visible_evidence 为现场与参考对应关系的字符串列表，conflicts 为字符串列表，reason 字符串。'
            '同时返回 grounding_objects 列表，只列与当前未完成路线或技能相关的具体地标：'
            '{label:完整中文目标描述,found:布尔,bbox_2d:[xmin,ymin,xmax,ymax]或null}。'
            '框仅针对 current-rgb，坐标归一化0到1000。保留左/右、最近、颜色、整体/局部等区别；'
            '不可把示教目标当作现场存在，不可用泛称替换完整目标；不存在写found=false；没有相关目标返回空列表。'
            '框不是通行证明，也不能作为阶段已完成的依据。'
            '另返回 scene_anchor:{label:字符串,association:first_seen/same/uncertain,reason:字符串} 或 null。'
            '为当前未完成路线节点选最有辨识度的关键场景或地标，label 必须与 grounding_objects 的一个完整标签完全一致。'
            '已有 scene_memory.anchor_label 时结合 history-anchor 图关联同一场景；确为同一目标用 same，保持原标签。'
            '不在当前图或身份不确定时标记 found=false 和 association=uncertain，不能用相似背景替换。'
            '没有可辨识目标可返回 null，不影响如实描述现场。'
            + SCENE_MEMORY_INSTRUCTIONS),
            task=json.dumps({'stage_number': number, 'phase': 'running' if self.entered else 'entry_check',
                'reference_color_note': LEGACY_COLOR_NOTE if self.legacy_color else None,
                'stage_kind': 'VLN_navigation' if step['kind'] == 'navigation' else 'skill_' + step['kind'],
                'contract': contract, 'task': {k: step.get(k) for k in ('action', 'target', 'vln_instruction',
                    'route', 'arrival_heading', 'success_condition')}, 'reference_frames': selected,
                'visual_matches': {**matches, 'ranking': matches['ranking'][:6]},
                'route_belief': temporal, 'confirmed_route_prefix': list(self.route_confirmed.values()),
                'observation_id': f'O{capture_ns}', 'execution_evidence': execution_context,
                'next_step': self.steps[number] if number < len(self.steps) else None,
                'current_robot_state': state, 'last_tool_feedback': feedback, 'scene_memory': scene_memory,
                'demonstration_telemetry': self.stage_telemetry(step, contract),
                'telemetry_alignment': self.alignment,
                'previous_check': self.last, 'confirmed_history': self.history[-8:]}, ensure_ascii=False))
        metadata = {}
        try:
            reply = model('stage-check', prompt, images, output, metadata).strip()
            if reply.startswith('```json\n') and reply.endswith('\n```'):
                reply = reply[8:-4]
            value = json.loads(reply)
            for field in ('entry_met', 'exit_met'):
                if type(value.get(field)) is not bool:
                    raise ValueError('阶段核对缺少布尔字段 ' + field)
            for field in ('current_description', 'reason'):
                if not isinstance(value.get(field), str) or not value[field].strip():
                    raise ValueError('阶段核对缺少说明 ' + field)
            for field in ('visible_evidence', 'conflicts'):
                if not isinstance(value.get(field), list) or any(not isinstance(x, str) for x in value[field]):
                    raise ValueError('阶段核对的证据格式无效')
            if value.get('matched_reference') not in (None, *selected):
                raise ValueError('阶段核对引用了未提供的示教图')
            cursor = value.get('completed_route_items')
            route_count = len(step.get('route', []))
            if type(cursor) is not int or not 0 <= cursor <= route_count:
                raise ValueError('阶段路线进度无效')
        finally:
            write_json(output / 'stage-check-model.json', metadata)
        eligible = fresh_execution_rows(execution_context, capture_ns, self.entered_ns)
        plans = {p['id']: p for p in (execution_context or {}).get('planned', [])}
        eligible = {ident: row for ident, row in eligible.items()
                    if plans.get(ident, {}).get('stage_purpose') == 'execute'}
        checks = value.get('checks')
        if not isinstance(checks, dict) or not {'entry', 'exit', 'route', 'criteria'} <= checks.keys():
            raise ValueError('现场核对缺少逐项条件与证据引用')
        all_rows = {row['id']: row for row in (execution_context or {}).get('executed', [])}

        def checked(check):
            if (not isinstance(check, dict) or check.get('status') not in ('satisfied', 'not_satisfied', 'unknown')
                    or check.get('observation_id') != f'O{capture_ns}'
                    or not isinstance(check.get('evidence'), str) or not check['evidence'].strip()
                    or not isinstance(check.get('execution_ids'), list)
                    or any(not isinstance(ref, str) or ref not in all_rows for ref in check['execution_ids'])
                    or len(set(check['execution_ids'])) != len(check['execution_ids'])):
                raise ValueError('核验项必须引用当前观测与本步骤存在的执行记录')
            return check['status'] == 'satisfied'

        entry_ok, exit_ok = checked(checks['entry']), checked(checks['exit'])
        if not isinstance(checks['route'], list) or not isinstance(checks['criteria'], list):
            raise ValueError('路线及结果条件须逐项核对')
        blockers = []
        was_entered = self.entered
        # Entry has its own checked observation. Global notes about unfinished
        # exits or later route segments must not prevent entering at the start.
        if value['entry_met'] and entry_ok and value['visible_evidence']:
            self.entered = True
            if self.entered_ns is None:
                self.entered_ns = capture_ns
        route_checks = {}
        for check in checks['route']:
            satisfied = checked(check)
            route_index = check.get('index')
            if type(route_index) is not int or not 1 <= route_index <= route_count or route_index in route_checks:
                raise ValueError('路线核验编号无效或重复')
            route_checks[route_index] = check
            if check['status'] == 'not_satisfied':
                self.route_confirmed = {k: v for k, v in self.route_confirmed.items() if k < route_index}
        for route_index in range(1, route_count + 1):
            if route_index in self.route_confirmed:
                continue
            check = route_checks.get(route_index)
            if not check or check['status'] != 'satisfied':
                break
            rows = [eligible[r] for r in check['execution_ids'] if r in eligible and actual_motion(eligible[r])]
            if not rows:
                blockers.append(f'路线 {route_index} 缺少阶段开始后、当前观测前的实测运动')
                break
            item = step['route'][route_index - 1]
            turn = (item['direction'] + ' ' + item['instruction']).lower()
            yaw = sum(actual_motion(row).get('yaw_rad', 0.) for row in rows)
            if ('转' in turn or 'turn' in turn) and ((('右' in turn or 'right' in turn) and yaw >= 0)
                    or (('左' in turn or 'left' in turn) and yaw <= 0)):
                blockers.append(f'路线 {route_index} 的转向与引用的实测航向变化冲突')
                break
            self.route_confirmed[route_index] = check
        cursor = len(self.route_confirmed)
        criteria = {}
        for check in checks['criteria']:
            checked(check)
            name = check.get('name')
            if not isinstance(name, str) or name in criteria:
                raise ValueError('结果核验条件名称无效或重复')
            criteria[name] = check['status'] == 'satisfied'
        required = ['target', 'success']
        if step['kind'] == 'navigation':
            required.append('heading')
            if number < len(self.steps) and self.steps[number]['kind'] == 'operation':
                required.append('next_skill')
        blockers += [f'现场条件尚未确认：{key}' for key in required if not criteria.get(key)]
        cited = [eligible[r] for r in checks['exit']['execution_ids'] if r in eligible]
        if step['kind'] in ('operation', 'speech') and not any(successful_skill(step, r) for r in cited):
            blockers.append('缺少与当前阶段技能匹配且完成的执行回执')
        if step['kind'] == 'navigation':
            if not any(actual_motion(r) for r in cited):
                blockers.append('缺少本阶段的实测导航执行')
            native = [r for r in eligible.values() if r['action'] == 'navigate_to_stop']
            if native:
                latest = max(native, key=lambda r: r['started_ns'])
                plan = plans.get(latest['id'], {})
                binding = plan.get('navigation_binding') or {}
                if (latest['id'] not in checks['exit']['execution_ids'] or binding.get('role') != 'final_stop'
                        or binding.get('status') != 'ready' or latest['feedback'].get('verified') is not True
                        or latest['feedback'].get('parking_check', {}).get('status') != 'satisfied'):
                    blockers.append('最近实际停靠尚未满足最终停靠位置与朝向条件，不能沿用旧回执')
        if not was_entered or capture_ns <= (self.entered_ns or capture_ns):
            blockers.append('需要在阶段开始后重新观察并核验结果')
        if cursor != route_count:
            blockers.append('有序路线仍有未确认的动作')
        if state is None or state.get('moving') is not False or state.get('fallen') is not False:
            blockers.append('尚未确认现场机身稳定状态')
        exit_confirmed = (self.entered and value['exit_met'] and exit_ok and bool(value['visible_evidence'])
                          and not value['conflicts'] and not blockers)
        phase = 'exit_confirmed' if exit_confirmed else 'running' if self.entered else 'entry_pending'
        self.last = {**value, 'stage_number': number, 'phase': phase, 'capture_ns': capture_ns,
                     'completed_route_items': cursor, 'completion_blockers': blockers,
                     'entry_confirmed': self.entered, 'exit_confirmed': exit_confirmed}
        seed = {'image_sha256': hashlib.sha256(current_image.read_bytes()).hexdigest(),
                'capture_ns': capture_ns, 'source': 'stage-check', 'objects': []}
        try:
            seed['objects'] = confirmed_objects(json.dumps({'objects': value.get('grounding_objects')}))
            seed['status'] = 'ok'
        except (ValueError, TypeError, KeyError) as error:
            seed.update(status='unavailable', reason=str(error))
        self.last['grounding_seed'] = seed
        self.history.append(self.last)
        write_json(output / 'stage-check.json', self.last)
        write_json(output.parent / 'stage-history.json', self.history)
        return {**self.last, 'contract': contract, 'stage_kind': step['kind'],
                'remaining_route': step.get('route', [])[cursor:]}
