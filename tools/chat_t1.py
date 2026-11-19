"""Chat operator bridge for map tasks, observations and one relative waypoint."""
import argparse
import hashlib
import json
import math
import stat
import sys

from t1_agent_remote import TeachingConnection, ROOT, source_files
from ssh_readonly import save


def use_existing_release(brain, *, verify=False):
    entries = {name: (ROOT / name).read_bytes() for name in source_files()}
    manifest = {name: hashlib.sha256(body).hexdigest() for name, body in entries.items()}
    ident = hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()[:16]
    release = brain.base + '/releases/' + ident
    if verify:
        from t1_agent_remote import verify_release
        files = {name: (digest, len(entries[name])) for name, digest in manifest.items()}
        if not verify_release(brain.client, release, files):
            raise RuntimeError(f"板端缺少与本机匹配的完整候选发布 {ident}")
    else:
        brain.sftp.stat(release + '/tools/t1_agent.py')
    brain.release = release


def collect_observation(brain, run_id, result, folder):
    folder.mkdir(parents=True, exist_ok=True)
    remote = brain.base + '/runs/' + run_id
    for name in ('result.json', 'chat-request.json', 'chat-observation.json', 'current-rgb.png',
                 'current-depth.png', 'current-local-grid.png', 'depth-metrics.json', 'motion-feedback.json'):
        try:
            info = brain.sftp.lstat(remote + '/' + name)
        except FileNotFoundError:
            continue
        if not stat.S_ISREG(info.st_mode) or info.st_size > 4 * 1024 * 1024:
            raise ValueError('观察文件类型或大小异常：' + name)
        brain.sftp.get(remote + '/' + name, str(folder / name))
    result['windows_run'] = str(folder)
    result['release'] = brain.release
    save(folder / 'remote-result.json', result)


def main():
    if sys.argv[1:2] == ['control']:
        from t1_control import main as control_main

        return control_main(sys.argv[2:])
    if sys.argv[1:2] == ['dialogue']:
        from t1_dialogue_remote import main as dialogue_main

        return dialogue_main(sys.argv[2:])
    if sys.argv[1:2] == ['task']:
        from t1_chat_task import main as task_main

        return task_main(sys.argv[2:])
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('observe', 'move', 'cancel'))
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--observation')
    parser.add_argument('--forward-m', type=float)
    parser.add_argument('--left-m', type=float)
    parser.add_argument('--yaw-deg', type=float)
    parser.add_argument('--reason')
    parser.add_argument('--reuse-release', action='store_true', help='Use this exact already-deployed source hash')
    args = parser.parse_args()
    if args.action == 'move' and any(getattr(args, k) is None for k in (
            'observation', 'forward_m', 'left_m', 'yaw_deg', 'reason')):
        parser.error('move requires observation, forward/left metres, yaw degrees and reason')
    with TeachingConnection(publish=not args.reuse_release) as connection:
        brain = connection.brain
        if args.reuse_release:
            use_existing_release(brain)
        if args.action == 'cancel':
            result = brain.run(['cancel', args.run_id])
        else:
            command = ['chat-' + args.action, '--run-id', args.run_id]
            if args.action == 'move':
                command += ['--observation', args.observation, '--forward-m', str(args.forward_m),
                    '--left-m', str(args.left_m), '--yaw-rad', str(math.radians(args.yaw_deg)), '--reason', args.reason]
            result = brain.run(command, timeout=240 if args.action == 'move' else 45, checked=False,
                on_event=lambda event: print(json.dumps(event, ensure_ascii=False), flush=True))
            collect_observation(brain, args.run_id, result, ROOT / 'runs' / ('chat_' + args.run_id))
        print(json.dumps(result, ensure_ascii=False), flush=True)
    return 1 if result['status'] == 'blocked' else 0


if __name__ == '__main__':
    raise SystemExit(main())
