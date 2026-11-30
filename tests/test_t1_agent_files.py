import ast
from hashlib import sha256
from pathlib import Path

from t1_agent_remote import deployment_sources, release_fingerprint


def test_board_release_contains_upper_protection_config_and_all_lumina_imports():
    entries = deployment_sources()
    assert {'src/lumina/t1_remote_handoff.py', 'src/lumina/t1_upper_protection.py',
            'configs/t1_upper_protection.json'} <= entries.keys()
    assert 'tools/t1_windows_vision_server.py' not in entries
    assert 'tools/run_windows_vision_server.ps1' not in entries
    for path, body in entries.items():
        if not path.endswith('.py'):
            continue
        for node in ast.walk(ast.parse(body)):
            if isinstance(node, ast.Import):
                modules = [name.name for name in node.names]
            elif isinstance(node, ast.ImportFrom):
                if node.level:
                    package = Path(path).parents[node.level - 1].relative_to('src').parts
                    prefix = '.'.join(package)
                    modules = ([prefix + '.' + node.module] if node.module else
                               [prefix + '.' + name.name for name in node.names])
                else:
                    modules = [node.module]
            else:
                continue
            for module in modules:
                if module == 'lumina' or module.startswith('lumina.'):
                    source = 'src/' + module.replace('.', '/')
                    assert source + '.py' in entries or source + '/__init__.py' in entries, (path, module)
    fingerprint = release_fingerprint({name: sha256(body).hexdigest() for name, body in entries.items()})
    assert len(fingerprint) == 16
