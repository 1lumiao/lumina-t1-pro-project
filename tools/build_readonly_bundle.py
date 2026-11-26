"""Package only reviewed reader files; credentials and private configs are excluded."""
import argparse
import hashlib
import io
import json
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FILES = (
    "src/lumina/__init__.py", "src/lumina/platform/__init__.py",
    "src/lumina/platform/capture.py", "src/lumina/platform/localization.py",
    "src/lumina/platform/ros_capture.py", "tools/collect_platform_readonly.py",
    "tools/check_localization_record.py", "configs/readonly_capture.json",
    "docs/READONLY_CAPTURE.md",
)


def build_bytes(workspace):
    members = {}
    for name in FILES:
        path = workspace / name
        if path.is_symlink():
            raise ValueError("Do not follow links into private or outside files")
        if not path.is_file():
            raise ValueError("Bundle source missing: " + name)
        members[name] = path.read_bytes()
    manifest = {"schema_version": 1, "kind": "board_readonly_capture_bundle", "robot_execution_verified": False,
                "files": [{"path": name, "sha256": hashlib.sha256(body).hexdigest(), "bytes": len(body)}
                          for name, body in sorted(members.items())]}
    members["bundle-manifest.json"] = (json.dumps(manifest, indent=2) + "\n").encode()
    stream = io.BytesIO()
    with zipfile.ZipFile(stream, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for name, body in sorted(members.items()):
            info = zipfile.ZipInfo("lumina-readonly/" + name, date_time=(2026, 11, 5, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            archive.writestr(info, body)
    content = stream.getvalue()
    with zipfile.ZipFile(io.BytesIO(content)) as archive:
        assert archive.testzip() is None
        assert set(archive.namelist()) == {"lumina-readonly/" + name for name in members}
        for name, body in members.items():
            assert archive.read("lumina-readonly/" + name) == body
    metadata = {"sha256": hashlib.sha256(content).hexdigest(), "bytes": len(content), **manifest}
    return content, metadata


def build(output):
    output = Path(output).resolve()
    if not output.is_relative_to(ROOT):
        raise ValueError("Bundle output must remain within workspace")
    if output.exists() or output.with_suffix(".manifest.json").exists():
        raise ValueError("Bundle already exists; use a new run identifier")
    content, metadata = build_bytes(ROOT)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(content)
    output.with_suffix(".manifest.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    result = build(args.output)
    print(json.dumps({"bundle": str(args.output), "sha256": result["sha256"], "bytes": result["bytes"],
                      "source_files": len(result["files"]), "robot_execution_verified": False}, indent=2))


if __name__ == "__main__":
    main()
