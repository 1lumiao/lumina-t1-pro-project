"""Validate saved PyRUA cells and select one teaching primitive per step."""
import ast

from .t1_pyrua_office_program import Program
from .t1_program_perception import VISUAL_REFERENCE, validate_evidence_checks


PROGRAM_TOOLS = {
    'observe': '在交接和到点动作获得 holding 与 stopped 布尔证据。其他阶段未提供这两项现场读数。vision_status 目前为 unavailable。',
    'fact': '用事实名读取本步骤的板载观测，返回布尔值、文本或 None。已知反向事实可匹配示教分支。',
    'navigate': '用本步骤当前绑定的同图路线和原厂回执推进，不填写坐标。',
    'learned_action': '机身停稳后执行本步骤的动作块。verified_map_stop 还需要当前站位的地图到达回执。',
    'verify_evidence': '按本步骤的 evidence_checks 用板载模型核验事实，失败时走异常处理。',
    'advance': '根据已知现场事实完成本步的已教分支。参数为推进理由。原路线和交接仍执行各自步骤。',
    'ask_user': '接袋或交付交接专用。参数为 pickup 或 delivery，以及可含 {target} 的现场提示。等待本次确认。',
    'speak': '参数为有示教和用户意图支持的播报文本。',
    'pause': '参数为具体阻塞原因，报告未完成。',
    'ask_codex': '参数为确需新观测和判断的原因。'
}
TOOL_ARITY = {'observe': 0, 'fact': 1, 'navigate': 0, 'learned_action': 0, 'verify_evidence': 0,
              'advance': 1, 'ask_user': 2, 'speak': 1, 'pause': 1, 'ask_codex': 1}
AFTER_ACTION_CELL = 'robo.verify_evidence()'
MAP_ARRIVAL_CONDITION = '按原厂有序回执确认同图到达、朝向和停稳'
BOARD_RECEIPTS_POLICY = 'board_receipts'


def format_learning_gaps(gaps):
    return '。'.join(f'第 {item["step"]} 步 · {item["reason"].rstrip("。")}' for item in gaps)


class TeachingProgramError(ValueError):
    pass


def validate_action_trigger(steps, index, *, mapped):
    step = steps[index]
    block = step.get('action_block')
    if step['kind'] != 'operation' or not isinstance(block, dict):
        raise ValueError('已学动作需要 operation 步骤的动作块')
    trigger = block.get('trigger')
    if trigger == 'verified_map_stop':
        if not mapped or not any(prior['kind'] == 'navigation' for prior in steps[:index]):
            raise ValueError('verified_map_stop 需要此前同图导航的停稳回执')
    elif trigger != 'stationary':
        raise ValueError('动作块 trigger 须为 stationary 或 verified_map_stop')


def uses_perception_facts(source):
    return any(isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
               and node.func.attr == 'fact' for node in ast.walk(ast.parse(source)))


def cell_action(source, observation, *, facts=None):
    selected = []
    facts = facts or {}

    def select(name, *arguments):
        selected.append((name, arguments))

    plan = Program({
        'observe': lambda: observation,
        'fact': facts.get,
        'navigate': lambda: select('navigate'),
        'learned_action': lambda: select('learned_action'),
        'verify_evidence': lambda: select('verify_evidence'),
        'advance': lambda reason: select('advance', reason),
        'ask_user': lambda kind, prompt: select('ask_user', kind, prompt),
        'speak': lambda text: select('speak', text),
        'pause': lambda reason: select('pause', reason),
        'ask_codex': lambda reason: select('ask_codex', reason),
    })
    plan.run(source)
    if len(selected) != 1:
        raise ValueError('每个 PyRUA 分支须选择一个执行原语')
    return selected[0]


def _fact_cases(expected, tree):
    yield dict.fromkeys(expected)
    if not expected:
        return
    yield expected
    texts = {node.value for node in ast.walk(tree)
             if isinstance(node, ast.Constant) and isinstance(node.value, str)}
    for name, value in expected.items():
        different = {not value} if type(value) is bool else texts - {value}
        for other in different | {None}:
            yield {**expected, name: other}


def _learning_gap(step, mapped, calls, normal):
    action, args = normal
    if step['kind'] == 'navigation' and mapped and calls != {'navigate'}:
        return '同图导航直接使用 robo.navigate()。需要现场判断的关键结果单独成步。'
    if action in ('pause', 'ask_codex'):
        return args[0]
    if action == 'ask_user':
        return '交接结果缺少程序可调用的自动核验。'
    if action == 'learned_action' and not (step.get('action_completion') or step.get('after_action')):
        return '已学动作缺少到位回执或动作后现场核验的完成方式。'
    if (step.get('handoff_kind') == 'pickup' or step.get('operator_handoff_confirmation')) and any(
            check['model'] == VISUAL_REFERENCE and 'bag_supported' in check['facts']
            for check in step.get('evidence_checks', ())):
        return '独立持续承载需要本次交接的时序观测，单帧视觉参考只说明当前外观。'
    return None


def validate_program(program, steps, *, mapped, require_handoff_kind=False, _after_action=False,
                     learning_gaps=None):
    if (not isinstance(program, dict) or set(program) != {'schema_version', 'cells'}
            or type(program['schema_version']) is not int or program['schema_version'] != 1
            or not isinstance(program['cells'], list) or len(program['cells']) != len(steps)):
        raise TeachingProgramError('pyrua_program 需要为每个示教步骤保存一个 cell')
    for number, (source, step) in enumerate(zip(program['cells'], steps), 1):
        try:
            if 'recovery_prompt' in step:
                prompt = step['recovery_prompt']
                if not isinstance(prompt, str) or not prompt.strip():
                    raise ValueError('recovery_prompt 须为非空文本')
            if not isinstance(source, str) or not source.strip():
                raise ValueError('cell 须为非空 Python 语句')
            tree = ast.parse(source)
            calls = set()
            facts_read = []
            for node in ast.walk(tree):
                if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                    name = node.func.attr
                    calls.add(name)
                    if name in TOOL_ARITY and (node.keywords or len(node.args) != TOOL_ARITY[name]):
                        raise ValueError(f'robo.{name} 需要 {TOOL_ARITY[name]} 个位置参数')
                    if name == 'fact':
                        facts_read.append(node.args[0])
            if _after_action and calls - {'observe', 'fact', 'verify_evidence', 'advance', 'pause'}:
                raise ValueError('动作后的核验分支只能读取证据、核验、接续已教分支或报告未完成')
            after_gaps = None
            if 'after_action' in step:
                after = step['after_action']
                if (not isinstance(after, dict) or 'evidence_checks' not in after
                        or after.keys() - {'evidence_checks', 'cell', 'max_retries'}
                        or 'learned_action' not in calls or 'action_completion' in step):
                    raise ValueError('after_action 需要本步的已学动作块和现场核验条件')
                retries = after.get('max_retries', 0)
                if type(retries) is not int or not 0 <= retries <= 3:
                    raise ValueError('after_action.max_retries 须为 0 至 3 的整数')
                after_gaps = [] if learning_gaps is not None else None
                validate_program({'schema_version': 1, 'cells': [after.get('cell', AFTER_ACTION_CELL)]},
                                 [{'kind': 'operation', 'action': step.get('action'),
                                   'evidence_checks': after['evidence_checks']}],
                                 mapped=False, _after_action=True, learning_gaps=after_gaps)
            if 'navigate' in calls and (step['kind'] != 'navigation' or not mapped):
                raise ValueError('缺少可供 PyRUA 执行的同图导航')
            if 'learned_action' in calls:
                validate_action_trigger(steps, number - 1, mapped=mapped)
            if 'ask_user' in calls and step['kind'] != 'interaction':
                raise ValueError('当前步骤没有可以核验的现场交接')
            expected = {}
            missing_handoff = [] if learning_gaps is not None else None
            if calls.intersection(('verify_evidence', 'fact')) or 'evidence_checks' in step:
                expected = {name: value for check in validate_evidence_checks(step, missing_handoff_facts=missing_handoff)
                            for name, value in check['facts'].items()}
                if 'ask_user' in calls:
                    raise ValueError('板载证据步骤须先使用 verify_evidence，现场确认由异常流程发起')
            if any(not isinstance(arg, ast.Constant) or not isinstance(arg.value, str)
                   or arg.value not in expected for arg in facts_read):
                raise ValueError('robo.fact 需要当前步骤已声明的事实名')
            handoff = step.get('handoff_kind')
            if handoff is None and step.get('operator_handoff_confirmation'):
                handoff = 'pickup'
            if 'advance' in calls and (handoff or not facts_read or step['kind'] not in ('interaction', 'operation')):
                raise ValueError('仅可依据当前板载事实完成已教的交互或操作分支，必经导航和交接沿用各自回执')
            if 'speak' in calls and step['kind'] != 'speech':
                raise ValueError('当前步骤没有示教播报')
            normal_facts = expected if facts_read else {}
            for facts in _fact_cases(normal_facts, tree):
                for holding in (False, True):
                    for stopped in (False, True):
                        action, args = cell_action(source, {'holding': holding, 'stopped': stopped,
                                                           'vision_status': 'unavailable'}, facts=facts)
                        if action == 'advance' and any(value is None for value in facts.values()):
                            raise ValueError('当前步骤的未知板载事实不能确认已完成')
                        if action == 'ask_user' and args[0] not in ('pickup', 'delivery'):
                            raise ValueError('交接类型须为 pickup 或 delivery')
                        if action == 'ask_user' and require_handoff_kind and handoff is None:
                            raise ValueError('现场确认须声明本步骤的 handoff_kind')
                        if action == 'ask_user' and handoff and args[0] != handoff:
                            raise ValueError(f'现场确认须匹配本步骤的 {handoff} 交接类型')
                        if any(not isinstance(value, str) or not value.strip() for value in args):
                            raise ValueError('PyRUA 播报、提示及原因须为非空文本')
            if learning_gaps is not None:
                # Use the same observations the runtime obtains on the normal branch.
                checking = bool(step.get('evidence_checks'))
                interaction = step['kind'] == 'interaction'
                normal = cell_action(source, {
                    'holding': bool(handoff or (interaction and not checking)),
                    'stopped': interaction or checking or bool(step.get('action_block')),
                    'vision_status': 'verified' if facts_read or _after_action else 'unavailable',
                }, facts=normal_facts)
                gap = _learning_gap(step, mapped, calls, normal)
                if not gap and after_gaps:
                    gap = f'动作后的正常分支尚未核验结果。{after_gaps[0]["reason"]}'
                if missing_handoff:
                    required = '该交接缺少可核验的现场事实 ' + '、'.join(missing_handoff) + '。'
                    gap = required + (gap or '')
                if gap:
                    item = {'step': number, 'action': step['action'], 'reason': gap}
                    if item not in learning_gaps:
                        learning_gaps.append(item)
        except (SyntaxError, ValueError) as error:
            raise TeachingProgramError(f'pyrua_program 第 {number} 步：{error}') from error
    return program
