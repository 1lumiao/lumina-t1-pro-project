"""Turn a board recording into time-linked visual and proprioceptive evidence."""

import bisect
import json
import math
from collections import defaultdict
from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageOps

from .teaching_session import extract_evidence, write_json
from .t1_color import normalize_recorded_image, recording_metadata, needs_legacy_swap


FINE_SYNC_NS = 150_000_000
COARSE_SYNC_NS = 500_000_000


def read_timeline(path):
    streams = defaultdict(list)
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            streams[row["stream"]].append(row)
    return streams


def clock_offset(sync):
    start, end = sync["start"], sync["end"]
    error = max(start["uncertainty_ns"], end["uncertainty_ns"])
    drift = abs(start["mc_minus_brain_ns"] - end["mc_minus_brain_ns"])
    if min(start["uncertainty_ns"], end["uncertainty_ns"]) < 0 or error + drift > COARSE_SYNC_NS:
        raise ValueError("两板时钟差无法用于可靠的动作段关联，已保留原始记录")
    return (start["mc_minus_brain_ns"] + end["mc_minus_brain_ns"]) // 2, error + drift


def sample_time(row, offset=0):
    received = row["received_ns"]
    source = row.get("measurement_ns") or row.get("source_ns", 0)
    # A source stamp outside the receipt clock window may use a different clock.
    if source > 0 and abs(source - received) <= 350_000_000:
        return source - offset
    return received - offset


def _series(rows, offset=0):
    return sorted((sample_time(row, offset), index, row) for index, row in enumerate(rows))


def _nearest(series, stamp, tolerance=500_000_000):
    if not series:
        return None
    index = bisect.bisect_left(series, (stamp, -1))
    time_ns, _, value = min(series[max(0, index - 1):index + 1], key=lambda item: abs(item[0] - stamp))
    return value if abs(time_ns - stamp) <= tolerance else None


def joint_changes(rows, origin_ns=None):
    if not rows:
        return None
    origin_ns = rows[0][0] if origin_ns is None else origin_ns
    by_joint = defaultdict(list)
    samples = defaultdict(list)
    for stamp, _, row in rows:
        for name, fields in row["joints"].items():
            angle = fields["position"]
            if angle is not None and math.isfinite(angle):
                by_joint[name].append(angle)
                samples[name].append((stamp, fields))
    ranges = [(name, min(angles), max(angles), angles[-1] - angles[0])
              for name, angles in by_joint.items() if len(angles) >= 2]
    ranges.sort(key=lambda item: item[2] - item[1], reverse=True)
    ordered = {}
    for name, values in samples.items():
        selected = {0, len(values) - 1,
                    min(range(len(values)), key=lambda i: values[i][1]['position']),
                    max(range(len(values)), key=lambda i: values[i][1]['position'])}
        for field in ('velocity', 'effort'):
            valid = [i for i, (_, value) in enumerate(values)
                     if isinstance(value.get(field), (int, float)) and math.isfinite(value[field])]
            if valid:
                selected.add(max(valid, key=lambda i: abs(values[i][1][field])))
        ordered[name] = [
            [round((values[i][0] - origin_ns) / 1e6, 3),
             *[round(values[i][1][field], 5)
               if isinstance(values[i][1].get(field), (int, float)) and math.isfinite(values[i][1][field])
               else None for field in ('position', 'velocity', 'effort')]]
            for i in sorted(selected)]
    return {"samples": len(rows), "largest_joint_changes_rad": [
        {"joint": name, "min": round(low, 3), "max": round(high, 3), "end_minus_start": round(delta, 3)}
        for name, low, high, delta in ranges
    ], 'ordered_joint_samples': ordered,
        'sample_columns': ['offset_ms', 'position_rad', 'velocity_rad_s', 'effort_nm'],
        'sampling': 'Measured first/last, position extrema, peak absolute velocity and effort, in time order; not the full trajectory. Null means unavailable. Effort is joint feedback, not measured hand contact force.'}


def _save_sheet(path, frames, pictures):
    columns = min(4, len(frames))
    width, height, cell = 320, 240, 263
    sheet = Image.new("RGB", (width * columns, cell * math.ceil(len(frames) / columns)), "#141c27")
    draw = ImageDraw.Draw(sheet)
    for index, (frame, picture) in enumerate(zip(frames, pictures)):
        thumbnail = ImageOps.contain(picture, (width, height))
        x, y = index % columns * width, index // columns * cell
        sheet.paste(thumbnail, (x + (width - thumbnail.width) // 2, y + (height - thumbnail.height) // 2))
        draw.text((x + 8, y + height + 4), f"{frame['id']}  {frame['offset_ms'] / 1000:.2f}s", fill="white")
    sheet.save(path)


def teaching_nodes(recording, mc, start, end):
    nodes, since = [], None
    for stamp, _, row in mc:
        if not start <= stamp <= end:
            continue
        if not row['moving'] and since is None:
            since = stamp
        if row['moving'] and since is not None:
            if stamp - since >= 800_000_000:
                nodes.append({'start_ns': since, 'end_ns': stamp, 'kind': 'auto',
                              'label': '原厂反馈中的停留', 'source': 'factory_stationary'})
            since = None
    if since is not None and end - since >= 800_000_000:
        nodes.append({'start_ns': since, 'end_ns': end, 'kind': 'auto',
                      'label': '结束前停留', 'source': 'factory_stationary'})
    file = recording / 'teaching-nodes.jsonl'
    if file.is_file():
        for line in file.read_text(encoding='utf-8').splitlines():
            row = json.loads(line)
            stamp = row['received_ns']
            if start <= stamp <= end:
                nodes.append({'start_ns': max(start, stamp - 400_000_000),
                              'end_ns': min(end, stamp + 400_000_000),
                              'kind': row['kind'], 'label': row['label'], 'source': 'operator_mark'})
    return sorted(nodes, key=lambda row: row['start_ns'])


def extract_recording(recording, notes="", external=None, *, output=None, navigation_mode='scene',
                      supplemental_from=None):
    run = output if output is not None else recording
    streams = read_timeline(recording / "timeline.jsonl")
    rgbd, mc = _series(streams["rgbd"]), _series(streams["mc"])
    sidecar = recording / "joint-sidecar.jsonl"
    coarse_uncertainty = 0
    if sidecar.is_file():
        sync = json.loads((recording / "joint-sync.json").read_bytes())
        offset, uncertainty = clock_offset(sync)
        joints = _series(read_timeline(sidecar)["joint"], offset)
        alignment = {"basis": "cross_board_clock_probe", "offset_ns": offset, "uncertainty_ns": uncertainty}
        if uncertainty > FINE_SYNC_NS:
            coarse_uncertainty = uncertainty
            alignment.update(quality="segment_only", detail="关节仅用于较宽动作时间段，不能作为与单帧精确同步的关节姿态")
    else:
        joints = _series(streams["joint"])
        alignment = {"basis": "same_board_clock"}
    if not rgbd or not joints or not mc:
        raise ValueError("示教缺少机载 RGB-D、实测关节或原厂机身反馈，原始记录已保留")
    status = json.loads((recording / "capture-status.json").read_bytes())
    marked = (recording / "teaching-start").stat().st_mtime_ns
    stopped = status["stopped_ns"]
    start = max(marked, rgbd[0][0], mc[0][0], joints[0][0])
    end = min(stopped, rgbd[-1][0], mc[-1][0], joints[-1][0])
    if start - marked > 1_000_000_000 or stopped - end > 1_000_000_000:
        raise ValueError("开始或结束附近缺少必要反馈，不能将截断的录制作为完整示教")
    if end - start < 2_000_000_000:
        raise ValueError("三路实测反馈的重叠不足 2 秒，请录制更长的一次示教")
    rgbd = [item for item in rgbd if start <= item[0] <= end]
    if len(rgbd) < 4:
        raise ValueError("对齐窗口内少于四组有效机载 RGB-D")
    for name, series in (("RGB-D", rgbd), ("关节", joints), ("运控", mc)):
        times = [start, *(item[0] for item in series if start <= item[0] <= end), end]
        if max(b - a for a, b in zip(times, times[1:])) > 2_000_000_000:
            raise ValueError(f"{name} 有超过 2 秒的采集断档，原始记录已保留")

    # Preserve route coverage and add frames near factory action/mode transitions.
    base_count = min(16, len(rgbd))
    selected = {round(index * (len(rgbd) - 1) / (base_count - 1)) for index in range(base_count)}
    last_state = None
    camera_times = [item[0] for item in rgbd]
    for stamp, _, state in mc:
        key = (state["form"], state["action"], state["action_status"])
        if start <= stamp <= end and key != last_state:
            selected.add(min(len(rgbd) - 1, bisect.bisect_left(camera_times, stamp)))
        last_state = key
    nodes = teaching_nodes(recording, mc, start, end)
    video_file = recording / 'video-frames.jsonl'
    video_rows = [json.loads(line) for line in video_file.read_text(encoding='utf-8').splitlines()] if video_file.is_file() else []
    video_rows.sort(key=lambda row: row['source_ns'])
    video_times = [row['source_ns'] for row in video_rows]

    def picture_for(stamp, record):
        index = bisect.bisect_left(video_times, stamp)
        candidates = video_rows[max(0, index - 1):index + 1]
        if candidates:
            nearest = min(candidates, key=lambda row: abs(row['source_ns'] - stamp))
            if abs(nearest['source_ns'] - stamp) <= 200_000_000:
                name = nearest['file']
                if not name.startswith('video-rgb/') or not name.endswith('.jpg') or not name[10:-4].isdigit():
                    raise ValueError('连续视频帧索引无效')
                return recording / name, nearest['source_ns']
        return recording / 'rgbd' / (record['file_id'] + '.jpg'), record['source_ns']

    @lru_cache(maxsize=None)
    def picture_sharpness(path):
        with Image.open(path) as image:
            grey = np.asarray(image.convert('L'), dtype=np.float32)
        laplace = 4 * grey[1:-1, 1:-1] - grey[:-2, 1:-1] - grey[2:, 1:-1] - grey[1:-1, :-2] - grey[1:-1, 2:]
        return float(laplace.var())

    def sharpness(index):
        stamp, _, row = rgbd[index]
        path, _ = picture_for(stamp, row)
        return picture_sharpness(path)

    for node in nodes:
        left = bisect.bisect_left(camera_times, node['start_ns'])
        right = bisect.bisect_right(camera_times, node['end_ns'])
        pool = list(range(left, right))
        if pool:
            best = max(pool, key=sharpness)
            selected.add(best)
            node['capture_file_id'] = rgbd[best][2]['file_id']
    selected = [rgbd[index] for index in sorted(selected)]
    odom = _series(streams["odom"])
    joint_times = [item[0] for item in joints]
    frames, summaries, color_images, depth_images = [], [], [], []
    previous_heading = None
    color_metadata = recording_metadata(recording)
    for index, (stamp, _, record) in enumerate(selected):
        frame_id = 'F' + str(index + 1).zfill(max(2, len(str(len(selected)))))
        name = record["file_id"]
        if len(name) != 5 or not name.isascii() or not name.isdigit():
            raise ValueError("无效的采集画面编号")
        color_path, color_stamp = picture_for(stamp, record)
        with Image.open(color_path) as image:
            color = normalize_recorded_image(image, recording.name, color_metadata)
        color.save(run / (frame_id + ".png"))
        color_images.append(color)
        with np.load(recording / "rgbd" / (name + ".npz"), allow_pickle=False) as data:
            depth = data["depth_m"]
        valid = np.isfinite(depth) & (depth > 0)
        grey = (255 * (1 - np.clip(np.where(valid, depth, 0), 0, 5) / 5)).astype(np.uint8)
        colors = np.repeat(grey[:, :, None], 3, axis=2)
        colors[~valid] = (148, 34, 164)
        depth_images.append(Image.fromarray(colors))
        lower = (selected[index - 1][0] + stamp) // 2 if index else start
        upper = (selected[index + 1][0] + stamp) // 2 if index + 1 < len(selected) else end
        if coarse_uncertainty:
            # Only include samples whose uncertainty interval fits completely
            # inside the reported segment. Short adjacent frame windows may overlap.
            lower = max(start, min(lower, stamp - 750_000_000))
            upper = min(end, max(upper, stamp + 750_000_000))
        window = joints[bisect.bisect_left(joint_times, lower + coarse_uncertainty):
                        bisect.bisect_right(joint_times, upper - coarse_uncertainty)]
        state = _nearest(mc, stamp)
        pose = _nearest(odom, stamp)
        odom_evidence = None
        if pose:
            odom_evidence = {key: pose[key] for key in ("frame", "xyz", "quaternion_xyzw")}
            x, y, z, w = pose["quaternion_xyzw"]
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            reference = (pose["frame"], pose.get("child_frame"))
            if previous_heading and previous_heading[0] == reference:
                delta = yaw - previous_heading[1]
                odom_evidence["heading_change_deg"] = round(math.degrees(math.atan2(math.sin(delta), math.cos(delta))), 2)
            previous_heading = reference, yaw
        else:
            previous_heading = None
        frame = {"id": frame_id, "offset_ms": (stamp - start) // 10**6, "file": frame_id + ".png",
                 "source_ns": color_stamp, "received_ns": record["received_ns"], "capture_file_id": name,
                 "rgb_file": str(color_path.relative_to(recording)), 'depth_source_ns': record['source_ns'],
                 'rgb_depth_offset_ms': (color_stamp - record['source_ns']) / 1e6}
        frames.append(frame)
        summaries.append({"id": frame_id, 'offset_ms': (stamp - start) // 10**6,
                          "joint_window_ms": [(lower - start) // 10**6, (upper - start) // 10**6],
                          "joint_change": joint_changes(window, start),
                          "mc": {key: state[key] for key in ("form", "action", "action_status", "moving", "fallen")} if state else None,
                          "odom": odom_evidence})
    if coarse_uncertainty and not any(row["joint_change"] and row["joint_change"]["samples"] >= 2 for row in summaries):
        raise ValueError("没有可用的关节动作段，已保留原始记录")
    _save_sheet(run / "evidence.png", frames, color_images)
    _save_sheet(run / "evidence-depth.png", frames, depth_images)
    session = {"schema_version": 1, "session_id": run.name, "duration_ms": (end - start) // 10**6,
               "notes": notes.strip(), "frames": frames, "frame_time_basis": "board_capture_aligned",
               "telemetry": {
                   "time_alignment": alignment, "joint_sources": sorted({row["source"] for _, _, row in joints}),
                   "depth_legend": "同一校正相机的深度；连续 RGB 与深度的时差见各帧 rgb_depth_offset_ms。0–5 米，越亮越近，紫色无实测值",
                   "frames": summaries, "speech": [
                       {"offset_ms": (stamp - start) // 10**6, "text": row["text"]}
                       for stamp, _, row in _series(streams["asr"]) if start <= stamp <= end
                   ][:50],
               }}
    session['recording_start_ns'] = start
    write_json(run / 'demonstration-odom.json', [{**row, 'source_ns':stamp}
        for stamp, _, row in odom if start <= stamp <= end])
    session['image_color_profile'] = recording_metadata(recording)
    site_map = recording / 'teaching-site-map.json'
    if site_map.is_file():
        identity = json.loads(site_map.read_bytes())
        poses = [(row['source_ns'], index, row) for index, row in enumerate(streams['map_pose'])
                 if start - COARSE_SYNC_NS <= row['source_ns'] <= end + COARSE_SYNC_NS]
        poses.sort()
        if len(poses) < 2:
            raise ValueError('本次示教缺少所选地图的有效定位轨迹，原始录制已保留')
        selected = {key: identity[key] for key in ('map_id', 'version', 'frame', 'native_files')}
        session['teaching_map'] = {'map': selected, 'status': 'saved', 'source': 'selected_site_map'}
        navigation_mode = 'mapped'
        layout_meta = recording / 'teaching-map-metadata.json'
        if layout_meta.is_file():
            from .t1_map_workspace import Geometry, digest, image_size

            layout = json.loads(layout_meta.read_bytes())
            body = (recording / 'teaching-map.png').read_bytes()
            geometry = Geometry(**layout['layout_geometry'])
            if (any(layout[key] != value for key, value in selected.items()) or layout['layout_sha256'] != digest(body)
                    or image_size(body, {'PNG'}) != (geometry.width, geometry.height)):
                raise ValueError('示教地图快照与开始时绑定的地图版本不一致')
            if recording != run:
                (run / 'teaching-map.png').write_bytes(body)
                write_json(run / 'teaching-map-metadata.json', layout)
            session['teaching_map']['layout'] = {k: layout[k] for k in (
                'layout_geometry', 'layout_sha256', 'observed_cells', 'landmarks', 'connections')}
        write_json(run / 'demonstration-map-poses.json', [row for _, _, row in poses])
        for frame, summary in zip(frames, summaries):
            map_pose = _nearest(poses, frame['source_ns'], COARSE_SYNC_NS)
            if map_pose:
                summary['map_pose'] = {**map_pose['pose'], 'rgb_offset_ms': (map_pose['source_ns']-frame['source_ns'])/1e6}
    if navigation_mode not in ('scene', 'mapped'):
        raise ValueError('未知的示教导航模式')
    session['navigation_mode'] = navigation_mode
    mapping = recording / 'teaching-map.json'
    if mapping.is_file() and not site_map.is_file():
        identity = json.loads(mapping.read_bytes())
        if navigation_mode == 'mapped' and identity['status'] != 'saved':
            raise ValueError('本次地图尚未保存，原始示教已保留；重试结束并学习以继续保存')
        session['teaching_map' if navigation_mode == 'mapped' else 'archived_teaching_map'] = identity
        if recording != run:
            for name in ('teaching-map.json', 'teaching-map.png', 'teaching-map-metadata.json', 'mapping-trajectory.json'):
                if (recording / name).is_file():
                    (run / name).write_bytes((recording / name).read_bytes())
    if needs_legacy_swap(recording.name, session['image_color_profile']):
        session['image_color_profile'] = {'color_revision': 2, 'decoded_color_space': 'RGB',
            'correction': 'swap_red_blue_from_confirmed_legacy_recording', 'source_session_id': recording.name}
    by_capture = {frame['capture_file_id']: frame['id'] for frame in frames}
    session['teaching_nodes'] = [
        {'start_ms': (node['start_ns'] - start) // 10**6, 'end_ms': (node['end_ns'] - start) // 10**6,
         'kind': node['kind'], 'label': node['label'], 'source': node['source'],
         'evidence': [by_capture[node['capture_file_id']]]}
        for node in nodes if node.get('capture_file_id') in by_capture]
    if (recording / 'teaching-replay.json').is_file():
        session['continuous_video'] = json.loads((recording / 'teaching-replay.json').read_bytes())
    if external:
        evidence = run / "external-evidence"
        evidence.mkdir(exist_ok=True)
        supplemental = extract_evidence(external, evidence, frame_count=8)
        pictures, external_frames = [], []
        for row in supplemental["frames"]:
            with Image.open(evidence / row["file"]) as frame:
                pictures.append(frame.convert("RGB"))
            external_frames.append({**row, "id": "X" + row["id"][1:]})
        _save_sheet(run / "evidence-external.png", external_frames, pictures)
        session["external"] = {"description": "第三人视频，时间轴未对齐。仅作补充，步骤证据编号使用机载图。",
                               "sha256": supplemental["video_sha256"]}
    if output is not None:
        session["source_session_id"] = recording.name
        supplemental = supplemental_from if supplemental_from is not None else recording
        prior = supplemental / "session.json"
        if not external and prior.is_file():
            original = json.loads(prior.read_bytes())
            if original.get("external"):
                session["external"] = original["external"]
                (run / "evidence-external.png").write_bytes((supplemental / "evidence-external.png").read_bytes())
    write_json(run / "session.json", session)
    return session
