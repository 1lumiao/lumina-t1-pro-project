"""Bind demonstrated body poses to an owned saved map and ordered route goals."""
import json
import math


SEMANTIC_ROUTE_VERSION = 2


def angle(value):
    return math.remainder(value, math.tau)


def pose2d(row):
    x, y, z, w = row['quaternion_xyzw']
    values = [row['xyz'][0], row['xyz'][1], math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))]
    if not all(math.isfinite(v) for v in values):
        raise ValueError('示教里程计包含无效位姿')
    return values


def rigid_alignment(map_pose, odom_pose):
    """Both factory poses must describe the same body at the same timestamp."""
    if len(map_pose)!=3 or len(odom_pose)!=3 or not all(math.isfinite(v) for v in [*map_pose,*odom_pose]):
        raise ValueError('地图定位或里程计位姿无效')
    yaw = angle(map_pose[2] - odom_pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return {'x_m': map_pose[0] - c*odom_pose[0] + s*odom_pose[1],
            'y_m': map_pose[1] - s*odom_pose[0] - c*odom_pose[1], 'yaw_rad': yaw}


def transform_pose(pose, transform):
    c, s = math.cos(transform['yaw_rad']), math.sin(transform['yaw_rad'])
    return [transform['x_m'] + c*pose[0] - s*pose[1],
            transform['y_m'] + s*pose[0] + c*pose[1], angle(pose[2] + transform['yaw_rad'])]


def simplify_route(samples, error_m=.1, turn_rad=math.pi/6):
    """Geometric simplification, retaining in-place turns and the final heading."""
    if len(samples) < 2:
        return list(range(len(samples)))
    selected = {0, len(samples)-1}
    pending = [(0, len(samples)-1)]
    while pending:
        a, b = pending.pop()
        if b <= a+1:
            continue
        x, y, _ = samples[a]['pose']
        ex, ey, _ = samples[b]['pose']
        dx, dy = ex-x, ey-y
        def distance(i):
            px, py, _ = samples[i]['pose']
            t = max(0., min(1., ((px-x)*dx+(py-y)*dy)/(dx*dx+dy*dy))) if dx*dx+dy*dy else 0.
            return math.hypot(px-x-t*dx, py-y-t*dy)
        middle = max(range(a+1, b), key=distance)
        if distance(middle) > error_m:
            selected.add(middle)
            pending.extend(((a,middle),(middle,b)))
    # Preserve rotation when translation alone would collapse the samples.
    anchor = 0
    for i in range(1, len(samples)):
        a, b = samples[anchor]['pose'], samples[i]['pose']
        if abs(angle(b[2]-a[2])) >= turn_rad:
            selected.update((anchor, i))
            anchor = i
        elif math.hypot(b[0]-a[0], b[1]-a[1]) > error_m:
            anchor = i
    return sorted(selected)


def build_map_route(session, task, samples, mapping, *, semantic_stops=False):
    """Use measured poses for demonstrated navigation goals."""
    if mapping.get('status') != 'saved' or not mapping.get('alignment'):
        raise ValueError('地图已保存，但尚未获得同图定位与示教坐标的对应关系')
    alignment = mapping['alignment']
    if alignment.get('map_id') != mapping['map']['map_id']:
        raise ValueError('示教位姿关联到了另一张地图')
    if alignment.get('source') != 'factory_localization_and_same_stamp_odometry':
        raise ValueError('地图对齐不是来自原厂同一时刻的定位与里程计')
    if not all(math.isfinite(alignment['map_from_odom'][k]) for k in ('x_m','y_m','yaw_rad')):
        raise ValueError('地图坐标对齐无效')
    samples = sorted(samples, key=lambda r:r['source_ns'])
    if len(samples) < 2 or any(r['frame'] != 'odom' or r.get('child_frame') != 'base_link' for r in samples):
        raise ValueError('缺少连续的原厂 odom→base_link 示教轨迹')
    start_ns = session['recording_start_ns']
    poses = [{'source_ns':r['source_ns'], 'offset_ms':(r['source_ns']-start_ns)/1e6,
              'pose':transform_pose(pose2d(r), alignment['map_from_odom'])} for r in samples]
    route = {'schema_version': SEMANTIC_ROUTE_VERSION if semantic_stops else 1,
             'map': mapping['map'], 'alignment': alignment,
             'stages': route_stages(session, task, poses, semantic_stops=semantic_stops),
             'source': 'demonstration_odometry_aligned_to_saved_factory_map',
             'limitations': ['单次末端定位对齐保留累计里程计漂移；原厂规划与现场定位负责当前路径']}
    if not semantic_stops:
        route.update(simplification_error_m=.1, turn_preservation_rad=math.pi/6)
    return route


def route_stages(session, task, poses, *, tracked=False, semantic_stops=False):
    frames = {r['id']: r for r in session['frames']}
    times = [r['offset_ms'] for r in poses]
    stages = []
    previous_end = min(range(len(times)), key=lambda i: abs(times[i])) if tracked else 0
    for number, step in enumerate(task['steps'], 1):
        refs = set(step['evidence']) | {r for item in step.get('route', []) for r in item['evidence']}
        exit_refs = step.get('stage', {}).get('exit_evidence', [])
        refs.update(exit_refs)
        end_refs = exit_refs if semantic_stops and exit_refs else refs
        available = [r for r in end_refs if r in frames]
        if not available:
            if step['kind'] == 'navigation':
                raise ValueError('地图导航步骤缺少示教时间证据')
            continue
        end_ref = max(available, key=lambda r: (frames[r]['offset_ms'], r))
        end_time = frames[end_ref]['offset_ms']
        end = min(range(len(times)), key=lambda i:abs(times[i]-end_time))
        if end < previous_end:
            raise ValueError('示教步骤时间倒序，不能生成倒序地图导航')
        if step['kind'] == 'navigation':
            segment = poses[previous_end:end+1]
            missing_endpoint = (tracked or semantic_stops) and abs(times[end] - end_time) > 500
            discontinuous = tracked and (
                len({p['segment'] for p in segment}) != 1
                or any(b['source_ns'] - a['source_ns'] > 2_000_000_000 for a, b in zip(segment, segment[1:]))
            )
            if missing_endpoint or discontinuous:
                raise ValueError(f'第 {number} 步缺少连续的同图定位，已保留示教和地图扩充记录')
            indexes = [len(segment) - 1] if semantic_stops else simplify_route(segment)
            goals = []
            for i in indexes:
                row = segment[i]
                x,y,yaw = row['pose']
                if goals and math.hypot(x-goals[-1]['x_m'], y-goals[-1]['y_m']) < .03 and abs(angle(yaw-goals[-1]['yaw_rad'])) < .03:
                    continue
                goals.append({'id':f'S{number}W{len(goals)+1}', 'x_m':x,'y_m':y,'yaw_rad':yaw,
                    'source_ns':row['source_ns'], 'offset_ms':row['offset_ms'],
                    'reference_frame':end_ref if semantic_stops else min(
                        frames, key=lambda f:abs(frames[f]['offset_ms']-row['offset_ms']))})
            if not goals:
                raise ValueError('地图导航没有可用轨迹点')
            stage = {'step':number,'goals':goals,'evidence':sorted(refs)}
            if semantic_stops and step.get('required_passage'):
                goals[-1]['required_passage'] = True
            if tracked or semantic_stops:
                stage['destination'] = {'target': step['target'], 'arrival_heading': step.get('arrival_heading'),
                                        'anchor_id': goals[-1]['id'], 'taught_yaw_rad': goals[-1]['yaw_rad']}
            stages.append(stage)
        previous_end = end
    return stages


def compile_recorded_map_route(run, session, task):
    mapping = session.get('teaching_map')
    if not mapping:
        return None
    if mapping.get('source') == 'selected_site_map':
        recorded = json.loads((run / 'demonstration-map-poses.json').read_bytes())
        poses = [{'source_ns': r['source_ns'], 'offset_ms': (r['source_ns'] - session['recording_start_ns']) / 1e6,
                  'pose': [r['pose'][key] for key in ('x', 'y', 'yaw')], 'segment': r['segment']} for r in recorded]
        if not poses or min(abs(row['offset_ms']) for row in poses) > 500:
            raise ValueError('示教开头缺少所选地图的可信定位')
        return {'schema_version': SEMANTIC_ROUTE_VERSION, 'map': mapping['map'],
                'stages': route_stages(session, task, poses, tracked=True, semantic_stops=True),
                'source': 'demonstration_tracked_in_selected_site_map'}
    source = run / 'demonstration-odom.json'
    samples = json.loads(source.read_bytes())
    return build_map_route(session, task, samples, mapping, semantic_stops=True)


class MapRouteProgress:
    def __init__(self, route):
        ids=set()
        for stage in route['stages']:
            for goal in stage['goals']:
                if goal['id'] in ids or not all(math.isfinite(goal[k]) for k in ('x_m','y_m','yaw_rad')):
                    raise ValueError('地图路线目标重复或数值无效')
                ids.add(goal['id'])
        self.route = route
        self.index = {}
        self.receipts = {}

    def goals(self, step):
        return next((s['goals'] for s in self.route['stages'] if s['step']==step), [])

    def next(self, step):
        goals = self.goals(step)
        index = self.index.get(step, 0)
        return goals[index] if index < len(goals) else None

    def accept(self, step, goal, feedback):
        anchor = self.next(step)
        if anchor is None or not feedback.get('verified') or feedback.get('map_id') != self.route['map']['map_id']:
            return False
        if goal != anchor and goal.get('anchor_id') != anchor['id']:
            return False
        if feedback.get('waypoint_id') != goal['id']:
            return False
        if ('anchor_id' in goal or self.route.get('schema_version') == SEMANTIC_ROUTE_VERSION) and (
                feedback.get('goal_map') != {key: goal[key] for key in ('x_m', 'y_m', 'yaw_rad')}):
            return False
        self.index[step] = self.index.get(step, 0)+1
        self.receipts.setdefault(step, []).append({**feedback, 'taught_anchor_id': anchor['id']})
        return True

    def complete(self, step):
        return bool(self.receipts.get(step)) and self.next(step) is None

    def assess(self, step, definition, capture_ns, current_pose=None):
        final = self.goals(step)[-1]
        receipts = self.receipts.get(step, [])
        complete = self.complete(step)
        if complete:
            arrival = receipts[-1]
            selected = arrival['goal_map']
            error, yaw_error = arrival['position_error_m'], abs(arrival['heading_error_rad'])
            description = '原厂导航回执已确认同图到点、朝向和停稳'
        elif current_pose is not None:
            selected = final
            x, y, yaw = current_pose
            error = math.hypot(x - selected['x_m'], y - selected['y_m'])
            yaw_error = abs(angle(yaw - selected['yaw_rad']))
            description = f"本图定位 x={x:.2f} m，y={y:.2f} m，航向 {yaw:.2f} rad"
        else:
            selected = final
            error = yaw_error = None
            description = '等待原厂以当前位置规划地图目标'
        done=self.index.get(step,0)
        target_type = '示教停靠点' if self.route.get('schema_version') == SEMANTIC_ROUTE_VERSION else '示教路线目标'
        reason = f"已完成 {done}/{len(self.goals(step))} 个{target_type}"
        if error is not None:
            reason += f"，位置误差 {error:.2f} m，朝向误差 {yaw_error:.2f} rad"
        return {'stage_number':step,'phase':'exit_confirmed' if complete else 'running',
            'entry_confirmed':True,'exit_confirmed':complete,'capture_ns':capture_ns,
            'verification_source':'factory_map_localization_and_ordered_navigation_receipts',
            'map_id':self.route['map']['map_id'],'completed_waypoints':done,'total_waypoints':len(self.goals(step)),
            'destination': definition.get('target'), 'arrival_heading': definition.get('arrival_heading'),
            'stop_pose_map': {key: selected[key] for key in ('x_m', 'y_m', 'yaw_rad')},
            'completed_route_items':len(definition.get('route',[])) if complete else 0,
            'current_description':description,
            'reason':reason,
            'matched_reference':final['reference_frame'] if complete else None,
            'visible_evidence':[],'conflicts':[],'completion_blockers':[],
            'execution_ids':[r['action_id'] for r in self.receipts.get(step,[])],
            'verification_scope':'recorded_navigation_route_and_heading; operation_effects_require_separate_scene_check'}

    def decision(self, step, definition, session_id, version, *, selected_goal=None):
        goal = selected_goal or self.next(step)
        result={'session_id':session_id,'task_version':version,'step':step,'stage_purpose':'execute'}
        if 'anchor_id' in goal:
            reason = '依据当前代价地图选择示教目的地的停靠位姿 ' + goal['anchor_id']
        elif self.route.get('schema_version') == SEMANTIC_ROUTE_VERSION:
            reason = '由原厂规划至示教停靠点 ' + goal['id']
        else:
            reason = '执行本次示教地图中的有序路线点 ' + goal['id']
        return {**result,'action_candidate':'navigate_to_stop','mapped_goal':goal,
            'parameters':{key: goal[key] for key in ('x_m', 'y_m', 'yaw_rad')},
            'reason':reason,
            'navigation_intent':{'target':definition['target'],'expected_view':definition['success_condition'],
                'arrival_heading':definition.get('arrival_heading'),
                'strategy': ('Lumina 以代价图和足迹规划备用路径，由原厂跟踪及避障'
                             if goal.get('footprint_replan') else '按示教记录的位置与朝向，由原厂全局导航规划及避障')},
            'navigation_binding':None}
