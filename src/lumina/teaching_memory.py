"""Persist reviewed teaching proposals and resolve a cue across restarts."""
import io
import json
import sqlite3
import unicodedata
import zipfile
from contextlib import closing


def normalize_cue(value):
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
    connection.execute("""CREATE TABLE IF NOT EXISTS retired_tasks (
        cue TEXT NOT NULL, version INTEGER NOT NULL, session_id TEXT NOT NULL, source_session_id TEXT NOT NULL,
        PRIMARY KEY (cue, version), UNIQUE (cue, session_id)
    )""")
    return connection


def save_memory(path, cue, draft, *, prepare=None, restore=None):
    cue = normalize_cue(cue)
    with closing(_connect(path)) as connection, connection:
        connection.execute("BEGIN IMMEDIATE")
        existing = connection.execute("SELECT version, draft FROM tasks WHERE cue = ? AND session_id = ?",
                                      (cue, draft["session_id"])).fetchone()
        if existing:
            version, payload = existing
            saved = json.loads(payload)
            if any(saved.get(field) != draft.get(field) for field in ('task', 'pyrua_program')):
                raise ValueError('该会话已保存不同的任务内容，请使用新学习编号保存新版本')
            if restore:
                restore(version)
            return version
        if connection.execute("SELECT 1 FROM retired_tasks WHERE cue = ? AND session_id = ?",
                              (cue, draft["session_id"])).fetchone():
            raise ValueError("该示教任务版本已清除，请用新的学习编号")
        version = connection.execute("""SELECT COALESCE(MAX(version), 0) + 1 FROM (
            SELECT version FROM tasks WHERE cue = ? UNION ALL SELECT version FROM retired_tasks WHERE cue = ?
        )""", (cue, cue)).fetchone()[0]
        if prepare:
            prepare(version)
        connection.execute("INSERT INTO tasks VALUES (?, ?, ?, ?)",
                           (cue, version, draft["session_id"], json.dumps(draft, ensure_ascii=False)))
        return version


def recall_memory(path, cue, *, source_session_id=None):
    cue = normalize_cue(cue)
    if not path.is_file():
        raise ValueError("还没有已保存的任务记忆")
    with closing(_connect(path)) as connection:
        rows = connection.execute("SELECT version, draft FROM tasks WHERE cue = ? ORDER BY version DESC", (cue,))
        for version, payload in rows:
            draft = json.loads(payload)
            if draft.get('testable_until_step'):
                continue
            if source_session_id is None or draft.get("source_session_id", draft["session_id"]) == source_session_id:
                return version, draft
    raise ValueError("没有找到这个召回词对应的任务")


def reusable_action_blocks(path, cue):
    if not path.is_file():
        return []
    with closing(_connect(path)) as connection:
        rows = connection.execute('''SELECT cue, version, session_id, draft FROM tasks
            WHERE cue != ? ORDER BY cue, version DESC''', (normalize_cue(cue),))
        complete = {}
        for other, version, session, payload in rows:
            if other in complete:
                continue
            draft = json.loads(payload)
            if not draft.get('testable_until_step'):
                complete[other] = version, session, draft
        return [{'cue': other, 'version': version, 'session_id': session, 'step': index,
                 'action': step['action'], 'target': step['target'], 'block': step['action_block'],
                 **({'after_action': step['after_action']} if 'after_action' in step else {})}
                for other, (version, session, draft) in complete.items()
                for index, step in enumerate(draft['task'].get('steps', ()), 1) if step.get('action_block')]


def retire_memory(path, cue, version, *, source_session_id):
    """Remove one learned draft and retain its identity to block stale task packages."""
    cue = normalize_cue(cue)
    if not path.is_file():
        raise ValueError("还没有已保存的任务记忆")
    with closing(_connect(path)) as connection, connection:
        connection.execute("BEGIN IMMEDIATE")
        retired = connection.execute("SELECT session_id, source_session_id FROM retired_tasks WHERE cue = ? AND version = ?",
                                     (cue, version)).fetchone()
        if retired:
            session_id, source = retired
        else:
            row = connection.execute("SELECT session_id, draft FROM tasks WHERE cue = ? AND version = ?",
                                     (cue, version)).fetchone()
            if row is None:
                raise ValueError("找不到指定要清除的任务版本")
            session_id, payload = row
            source = json.loads(payload).get("source_session_id", session_id)
        if source != source_session_id:
            raise ValueError("指定任务版本与所选原示教录制不一致")
        if not retired:
            connection.execute("INSERT INTO retired_tasks VALUES (?, ?, ?, ?)", (cue, version, session_id, source))
            connection.execute("DELETE FROM tasks WHERE cue = ? AND version = ?", (cue, version))
        return session_id


def memory_is_retired(path, cue, session_id):
    if not path.is_file():
        return False
    with closing(_connect(path)) as connection:
        return connection.execute("SELECT 1 FROM retired_tasks WHERE cue = ? AND session_id = ?",
                                  (normalize_cue(cue), session_id)).fetchone() is not None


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
    from .t1_program_perception import evidence_reference_frames, step_evidence_checks

    needed.update(ref for step in draft['task']['steps'] for check in step_evidence_checks(step)
                  for ref in evidence_reference_frames(check))
    available = {row["id"]: row for row in session["frames"]}
    if not needed <= available.keys():
        raise ValueError("缺少任务引用的示教画面")
    package = {"schema_version": 1, "cue": normalize_cue(cue), "version": version,
               "session_id": draft["session_id"], "task": draft["task"], "frames": []}
    if draft.get('evidence_coverage'):
        package['evidence_coverage'] = draft['evidence_coverage']
    if draft.get('pyrua_program'):
        package['pyrua_program'] = draft['pyrua_program']
    if draft.get('execution_policy'):
        package['execution_policy'] = draft['execution_policy']
    if limit := draft.get('testable_until_step'):
        package.update(testable_until_step=limit, learning_gaps=draft['learning_gaps'])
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
            route = json.loads((run/'mapped-route.json').read_bytes())
            if limit:
                route['stages'] = [stage for stage in route['stages'] if stage['step'] <= limit]
            package['mapped_route'] = route
    if session.get("notes"):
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
