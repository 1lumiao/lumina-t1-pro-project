"""Collect selected offline reference assets and record exact provenance."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def save_exact(path: Path, data: bytes) -> None:
    if path.exists():
        if path.read_bytes() != data:
            raise ValueError("Existing reference differs: " + str(path))
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--paper",
        type=Path,
        default=None,
        help="Path to local 2410.06237v1.pdf (optional if references/paper/ already exists)",
    )
    args = parser.parse_args(argv)
    archive = ROOT / "primebot-t1.zip"
    factory_root = ROOT / "references/factory"
    records = []
    prefix = "primebot-t1/sdk/sdk_t1-v1.0.0.0/"
    with zipfile.ZipFile(archive) as source:
        for name in source.namelist():
            if name.endswith("/"):
                continue
            relative = name.removeprefix(prefix)
            selected = name.startswith(prefix) and (
                relative.startswith("aimdk_msgs/")
                or relative.startswith("examples/python/")
                or relative.startswith("examples/cpp/")
                or ("/" not in relative and relative.endswith(".md"))
            )
            if selected:
                destination = factory_root / "sdk" / relative
            elif name.endswith("/urdf/T1-V2.urdf"):
                destination = factory_root / "model/T1-V2.urdf"
            else:
                continue
            if not destination.resolve().is_relative_to(factory_root.resolve()):
                raise ValueError("Unsafe archive path")
            data = source.read(name)
            save_exact(destination, data)
            records.append({"archive_member": name, "path": destination.relative_to(ROOT).as_posix(),
                            "sha256": sha256(data), "bytes": len(data)})
    manifest = {"source_archive": "primebot-t1.zip", "archive_sha256": sha256(archive.read_bytes()),
                "sdk_label": "sdk_t1-v1.0.0.0", "firmware_version": None,
                "selection": "SDK documents, message definitions, Python/C++ examples, and URDF text; not a full SDK/mesh distribution.",
                "files": records}
    save_exact(factory_root / "manifest.json", (json.dumps(manifest, ensure_ascii=False, indent=2) + "\n").encode())

    audit = json.loads((ROOT / "runs/20261105_p0_source_audit_001/source-audit.json").read_text(encoding="utf-8"))
    dependencies = []
    for name, entry in sorted(audit["yuanzai_dependency_closure"].items()):
        if entry["included_in_snapshot"]:
            continue
        if any(word in name.lower() for word in ("credential", "secret", "private")):
            raise ValueError("Do not import sensitive dependency: " + name)
        source_path = Path(entry["source"])
        data = source_path.read_bytes()
        if sha256(data) != entry["sha256"]:
            raise ValueError("Dependency changed after audit: " + name)
        destination = ROOT / "references/yuanzai/dependencies/code" / source_path.name
        save_exact(destination, data)
        dependencies.append({"source": str(source_path), "path": destination.relative_to(ROOT).as_posix(),
                             "sha256": sha256(data), "bytes": len(data), "dependencies": entry["dependencies"]})
    dep_manifest = {"date": "2026-11-05", "status": "static_import_closure_only_not_runtime_verified",
                    "excluded": "Private configs, credentials, deployment packages, runtime resources, and robot files.",
                    "files": dependencies}
    save_exact(ROOT / "references/yuanzai/dependencies/manifest.json",
               (json.dumps(dep_manifest, ensure_ascii=False, indent=2) + "\n").encode())

    destination = ROOT / "references/paper/2410.06237v1.pdf"
    paper_manifest = ROOT / "references/paper/manifest.json"
    env_paper = os.environ.get("LUMINA_BUMBLE_PAPER_PDF")
    paper = args.paper or (Path(env_paper) if env_paper else None)
    if paper is None:
        if destination.is_file() and paper_manifest.is_file():
            data = destination.read_bytes()
            recorded = json.loads(paper_manifest.read_text(encoding="utf-8"))
            if sha256(data) != recorded.get("sha256"):
                raise ValueError("Existing paper PDF differs from references/paper/manifest.json")
        else:
            raise FileNotFoundError(
                "Missing 2410.06237v1.pdf; pass --paper <path> or set LUMINA_BUMBLE_PAPER_PDF"
            )
    else:
        data = paper.read_bytes()
        save_exact(destination, data)
        save_exact(paper_manifest, (json.dumps({
            "source": str(paper), "path": destination.relative_to(ROOT).as_posix(),
            "arxiv_version": "2410.06237v1", "sha256": sha256(data), "bytes": len(data)
        }, ensure_ascii=False, indent=2) + "\n").encode())
    print(json.dumps({"factory_reference_files": len(records), "additional_dependencies": len(dependencies),
                      "paper_sha256": sha256(data), "firmware_version": "not observed"}, indent=2))


if __name__ == "__main__":
    main()
