"""Offline source inventory. Parses source text without importing robot/vendor code."""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inspect_python(path: Path) -> dict:
    result = {"imports": [], "input_calls": [], "classes": [], "syntax_error": None}
    try:
        tree = ast.parse(path.read_text(encoding="utf-8-sig"), filename=str(path))
    except (SyntaxError, UnicodeError) as error:
        result["syntax_error"] = str(error)
        return result
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            result["imports"].extend({"module": a.name, "line": node.lineno} for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            result["imports"].append({"module": node.module or "", "level": node.level, "line": node.lineno})
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "input":
            result["input_calls"].append({"line": node.lineno, "prompt": ast.unparse(node.args[0]) if node.args else ""})
        elif isinstance(node, ast.ClassDef):
            result["classes"].append({"name": node.name, "line": node.lineno})
    return result


def audit() -> dict:
    lock = json.loads((ROOT / "references/bumble/source-lock.json").read_text(encoding="utf-8"))
    upstream = ROOT / lock["source_directory"]
    upstream_results = []
    expected = {entry["path"] for entry in lock["files"]}
    actual = {p.relative_to(upstream).as_posix() for p in upstream.rglob("*") if p.is_file()}
    for entry in lock["files"]:
        path = upstream / entry["path"]
        if not path.is_file() or digest(path) != entry["sha256"]:
            raise ValueError("Pinned upstream file missing or changed: " + entry["path"])
        if path.suffix == ".py":
            upstream_results.append({"path": entry["path"], **inspect_python(path)})
    if actual != expected:
        raise ValueError("Upstream file set changed: " + repr(sorted(actual ^ expected)))
    imported = json.loads((ROOT / "references/yuanzai/manifest.json").read_text(encoding="utf-8"))
    snapshot_names = {Path(e["destination"]).stem for e in imported["files"] if e["kind"] == "code"}
    source = Path(imported["source_root"]) / "robot_apps"
    source_names = {p.stem for p in source.glob("*.py")}
    old_results = []
    queue = sorted(snapshot_names)
    closure = {}
    while queue:
        name = queue.pop(0)
        if name in closure:
            continue
        # Examine only Python source dependencies; do not load private configs.
        path = source / (name + ".py")
        info = inspect_python(path)
        deps = sorted({e["module"].split(".")[0] for e in info["imports"]} & source_names)
        closure[name] = {"source": str(path), "sha256": digest(path), "dependencies": deps,
                         "included_in_snapshot": name in snapshot_names, "syntax_error": info["syntax_error"]}
        queue.extend(d for d in deps if d not in closure)
    for entry in imported["files"]:
        path = Path(entry["destination"])
        if not path.is_file() or digest(path) != entry["sha256"]:
            raise ValueError("Historical snapshot changed: " + str(path))
        if entry["kind"] != "code":
            continue
        info = inspect_python(path)
        local_deps = sorted({e["module"].split(".")[0] for e in info["imports"]} & source_names)
        old_results.append({"path": str(path.relative_to(ROOT)).replace("\\", "/"), **info,
                            "local_dependencies": local_deps,
                            "missing_from_snapshot": sorted(set(local_deps) - snapshot_names)})
    return {"schema_version": 1, "mode": "offline_static_analysis_no_robot_code_imported",
            "upstream_commit": lock["commit"], "upstream_tree": lock["tree_sha"],
            "verified_upstream_files": len(lock["files"]), "upstream_python": upstream_results,
            "verified_yuanzai_files": len(imported["files"]), "yuanzai_python": old_results,
            "yuanzai_dependency_closure": closure,
            "analysis_limits": ["AST imports include conditional imports, not proof of runtime availability.",
                                "Does not detect every dynamic import, resource path, subprocess, or external process.",
                                "No upstream imports, pickle deserialization, dependency installation, network, or robot commands."]}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to(ROOT):
        raise ValueError("Output must remain inside the workspace")
    report = audit()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    missing = [name for name, entry in report["yuanzai_dependency_closure"].items() if not entry["included_in_snapshot"]]
    print(json.dumps({"verified_upstream_files": report["verified_upstream_files"],
                      "verified_yuanzai_files": report["verified_yuanzai_files"],
                      "upstream_python_files": len(report["upstream_python"]),
                      "additional_local_dependencies": sorted(missing),
                      "syntax_errors": [{"path": e["path"], "error": e["syntax_error"]} for e in report["upstream_python"] if e["syntax_error"]],
                      "report": str(output)}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
