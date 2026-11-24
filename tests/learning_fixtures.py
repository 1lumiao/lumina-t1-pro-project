"""Fill the evidence contract for model stubs focused on other learning behavior."""
import json


def with_learning_coverage(plan, request):
    requirements = request['evidence_requirements']
    coverage = {}
    for channel, evidence in requirements['channels'].items():
        if channel == 'intent' and not evidence:
            evidence = requirements['channels']['visual'][:1]
        row = {'status': 'context' if evidence else 'unavailable',
               'note': f'Test fixture accounts for the {channel} inputs', 'evidence': evidence, 'steps': []}
        if channel == 'joints':
            row['checkpoints'] = [window['id'] for window in requirements['stationary_joint_windows']]
        coverage[channel] = [row]
    return {**plan, 'evidence_coverage': coverage}


def learning_response(plan, prompt):
    return json.dumps(with_learning_coverage(plan, json.loads(prompt.task)), ensure_ascii=False)
