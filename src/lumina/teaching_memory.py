"""Persist reviewed teaching proposals and resolve a cue across restarts."""
import io
import json
import sqlite3
import unicodedata
import zipfile
from contextlib import closing


def _cue(value):
    value = unicodedata.normalize("NFKC", value).strip().casefold()
    if not value:
        raise ValueError("请输入召回词")
    return value


def _connect(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    connection = sqlite3.connect(path)
    connection.execute("""CREATE TABLE IF NOT EXISTS tasks (
        cue TEXT NOT NULL, version INTEGER NOT NULL, session_id TEXT NOT NULL, draft TEXT NOT NULL,
        PRIMARY KEY (cue, version), UNIQUE (cue, session_id)
    )""")
    return connection


def save_memory(path, cue, draft, *, prepare=None):
    cue = _cue(cue)
    with closing(_connect(path)) as connection, connection:
        connection.execute("BEGIN IMMEDIATE")
        existing = connection.execute("SELECT version FROM tasks WHERE cue = ? AND session_id = ?",
                                      (cue, draft["session_id"])).fetchone()
        if existing:
            return existing[0]
        version = connection.execute("SELECT COALESCE(MAX(version), 0) + 1 FROM tasks WHERE cue = ?",
                                     (cue,)).fetchone()[0]
        if prepare:
            prepare(version)
        connection.execute("INSERT INTO tasks VALUES (?, ?, ?, ?)",
                           (cue, version, draft["session_id"], json.dumps(draft, ensure_ascii=False)))
        return version


def recall_memory(path, cue):
    cue = _cue(cue)
    if not path.is_file():
        raise ValueError("还没有已保存的任务记忆")
    with closing(_connect(path)) as connection:
        row = connection.execute("SELECT version, draft FROM tasks WHERE cue = ? ORDER BY version DESC LIMIT 1",
                                 (cue,)).fetchone()
    if row is None:
        raise ValueError("没有找到这个召回词对应的任务")
    return row[0], json.loads(row[1])


def export_memory(destination, run, cue, version, draft):
    """Export a reviewed revision with the frame evidence it references."""
    session = json.loads((run / "session.json").read_text(encoding="utf-8"))
    if session["session_id"] != draft["session_id"] or run.name != draft["session_id"]:
        raise ValueError("示教会话与所选记忆不一致")
    references = {ref for step in draft["task"]["steps"]
                  for part in (step, *step.get("route", [])) for ref in part["evidence"]}
    needed = references - {"notes"}
    needed.update(ref for step in draft['task']['steps'] for field in ('entry_evidence', 'exit_evidence')
                  for ref in step.get('stage', {}).get(field, []))
    available = {row["id"]: row for row in session["frames"]}
    if not needed <= available.keys():
        raise ValueError("缺少任务引用的示教画面")
    package = {"schema_version": 1, "cue": _cue(cue), "version": version,
               "session_id": draft["session_id"], "task": draft["task"], "frames": []}
    if draft.get("source_session_id"):
        package["source_session_id"] = draft["source_session_id"]
    # Preserve intermediate measured movements even when the model only cites
    # boundary images. These are evidence, never replayable control payloads.
    package['demonstration_telemetry'] = session.get('telemetry', {}).get('frames', [])
    package['telemetry_alignment'] = session.get('telemetry', {}).get('time_alignment')
    package['teaching_nodes'] = session.get('teaching_nodes', [])
    package['image_color_profile'] = session.get('image_color_profile')
    package['navigation_mode'] = session.get('navigation_mode', 'scene')
    if session.get('archived_teaching_map'):
        package['archived_teaching_map'] = session['archived_teaching_map']
    if session.get('teaching_map') and session.get('navigation_mode', 'mapped') == 'mapped':
        package['teaching_map'] = session['teaching_map']
        if session['teaching_map'].get('navigation_ready'):
            package['mapped_route'] = json.loads((run/'mapped-route.json').read_bytes())
    if "notes" in references:
        package["notes"] = session["notes"]
    content = io.BytesIO()
    with zipfile.ZipFile(content, "w", zipfile.ZIP_DEFLATED) as archive:
        if package.get('teaching_map'):
            for name in ('teaching-map.png', 'teaching-map-metadata.json', 'mapping-trajectory.json'):
                if (run / name).is_file():
                    archive.write(run / name, 'map/' + name)
        for frame_id in sorted(needed):
            row = available[frame_id]
            if not frame_id.startswith("F") or not frame_id[1:].isascii() or not frame_id[1:].isdigit():
                raise ValueError("无效的示教画面编号")
            filename = f"{frame_id}.png"
            relative = f"frames/{filename}"
            archive.write(run / filename, relative)
            package["frames"].append({"id": frame_id, "offset_ms": row["offset_ms"], "file": relative})
        archive.writestr("task.json", json.dumps(package, ensure_ascii=False, indent=2))
    with destination.open("xb") as target:
        target.write(content.getbuffer())
