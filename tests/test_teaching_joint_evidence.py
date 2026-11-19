"""Preserve demonstrator movement order and intermediate operation evidence."""
from lumina.t1_teaching_evidence import joint_changes
from lumina.board_agent import demonstration_state_evidence, compact_joint_evidence
from copy import deepcopy
import json


def test_out_and_back_preserves_order_and_peak_effort_for_all_joints():
    rows = [(1_000_000_000 + i * 50_000_000, i, {'joints': {
        f'joint_{j}': {'position': angle, 'velocity': speed, 'effort': effort}
        for j in range(12)}})
        for i, (angle, speed, effort) in enumerate([
            (0., 0., 0.), (.4, 8., 1.), (.8, 0., 2.), (.6, -4., 7.), (0., -6., 0.)])]
    result = joint_changes(rows, 1_000_000_000)
    assert len(result['largest_joint_changes_rad']) == 12
    assert all(row['end_minus_start'] == 0 for row in result['largest_joint_changes_rad'])
    samples = result['ordered_joint_samples']['joint_11']
    assert [row[0] for row in samples] == sorted(row[0] for row in samples)
    assert samples[0][1] == samples[-1][1] == 0
    assert max(row[1] for row in samples) == .8
    assert max(row[3] for row in samples) == 7
    assert samples[-1][0] == 200


def test_missing_feedback_is_unknown_not_zero():
    result = joint_changes([(42, 0, {'joints': {'arm': {'position': .2}}})])
    assert result['ordered_joint_samples']['arm'] == [[0., .2, None, None]]


def test_operation_uses_intermediate_measured_state_and_stays_in_stage():
    rows = [{'id': f'F{i:02d}', 'joint_change': {'samples': i}} for i in range(1, 7)]
    data = {'demonstration_telemetry': rows}
    step = {'kind': 'operation', 'evidence': ['F02', 'F05']}
    context = {'contract': {'entry_evidence': ['F02'], 'exit_evidence': ['F05']}}
    assert demonstration_state_evidence(data, step, context) == rows[1:5]
    assert demonstration_state_evidence(data, {'evidence': ['notes']}) == []


def test_compact_joint_tables_preserve_every_original_value_and_frame():
    change = joint_changes([(1000+i*100, i, {'joints':{
        'left_arm':{'position':v,'velocity':v/2,'effort':None},
        'right_arm':{'position':-v,'velocity':None,'effort':v*2}}})
        for i,v in enumerate((0.,.5,.2,0.))],1000)
    rows=[{'id':f'F{i:02d}','offset_ms':i*1000,'joint_change':deepcopy(change),
           'mc':{'moving':False},'odom':{'xyz':[i,0,0]}} for i in range(3)]
    original=deepcopy(rows)
    table=compact_joint_evidence(rows)
    restored=deepcopy(table['frames']);names=table['joint_names']
    for frame in restored:
        value=frame['joint_change'];value.update(deepcopy(table['joint_change_shared']))
        value['ordered_joint_samples']={names[i]:samples for i,samples in value.pop('ordered_joint_rows')}
        value['largest_joint_changes_rad']=[{'joint':names[i],'min':low,'max':high,'end_minus_start':delta}
            for i,low,high,delta in value.pop('largest_joint_change_rows')]
    assert rows==original==restored
    assert len(json.dumps(table))<len(json.dumps(rows))
