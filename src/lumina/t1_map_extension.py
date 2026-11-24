"""Replay registered static-geometry evidence in a fixed map frame."""

from collections import deque
import base64
from dataclasses import asdict, dataclass
import io
import math

import numpy as np

from .t1_map_workspace import Geometry, heading, render_grid
from .t1_semantic_costmap import MASKED, MOVABLE, STRUCTURE


@dataclass(frozen=True)
class PoseSample:
    stamp_ns: int
    x: float
    y: float
    yaw: float
    odom_x: float
    odom_y: float
    odom_yaw: float


def same_pose_solution(previous, pose):
    dx, dy = pose.odom_x-previous.odom_x, pose.odom_y-previous.odom_y
    rotation = previous.yaw-previous.odom_yaw
    c, s = math.cos(rotation), math.sin(rotation)
    error = math.hypot(pose.x-previous.x-c*dx+s*dy,
                       pose.y-previous.y-s*dx-c*dy)
    yaw_error = abs(heading(pose.yaw-previous.yaw-pose.odom_yaw+previous.odom_yaw))
    return error <= .35 and yaw_error <= .3


class PoseGate:
    """Require fresh sequential tracking and reject map/odom discontinuities."""

    def __init__(self, max_gap_ns=1_000_000_000):
        self.max_gap_ns = max_gap_ns
        self.previous = None
        self.count = 0
        self.tracking = False

    def check(self, pose, *, now_ns, matching_map, tracking):
        if (not matching_map or not tracking or pose is None
                or not 0 <= now_ns-pose.stamp_ns <= 1_000_000_000
                or not all(math.isfinite(v) for v in asdict(pose).values())):
            self.count, self.previous = 0, None
            return "lost" if self.tracking else "localizing"
        previous = self.previous
        if previous:
            delta = pose.stamp_ns-previous.stamp_ns
            if delta == 0:
                return "localized" if self.count >= 3 else "localizing"
            if delta < 0:
                self.count, self.previous = 0, None
                return "out_of_order"
            if delta > self.max_gap_ns:
                self.count = 0
            elif not same_pose_solution(previous, pose):
                self.count, self.previous = 0, pose
                return "jump"
        self.previous = pose
        self.count += 1
        if self.count >= 3:
            self.tracking = True
            return "localized"
        return "localizing"


def classify(cells, geometry):
    data = np.asarray(cells)
    if (data.shape != (geometry.height, geometry.width) or data.dtype.kind not in "iu"
            or np.any((data < -1) | (data > 100))):
        raise ValueError("栅格内容无效")
    return np.where(data <= -1, -1, np.where(data <= 25, 0, np.where(data >= 65, 100, -1))).astype(np.int8)


def covering_grid(base, points):
    """Return a grid covering the base and extra cells, and its base-grid offset."""
    left = bottom = 0
    right, top = base.width, base.height
    for u, v in points:
        left, bottom = min(left, u), min(bottom, v)
        right, top = max(right, u+1), max(top, v+1)
    if (left, bottom, right, top) == (0, 0, base.width, base.height):
        return base, 0, 0
    x, y = base.world(left, bottom)
    return Geometry(right-left, top-bottom, base.resolution, x, y, base.yaw), left, bottom


def render_saved_layout(row, cells):
    """Use the same saved layout raster in the map page and teaching evidence."""
    import io
    from PIL import Image

    base = Geometry.factory(row["metadata"])
    geometry, x0, y0 = covering_grid(base, cells)
    if not cells:
        return geometry, row["png"]
    edited = Image.new("RGB", (geometry.width, geometry.height), (160, 160, 160))
    with Image.open(io.BytesIO(row["png"])) as image:
        edited.paste(image, (-x0, geometry.height + y0 - base.height))
    for (x, y), value in cells.items():
        level = 0 if value == 100 else 254
        edited.putpixel((x-x0, geometry.height-1-(y-y0)), (level, level, level))
    body = io.BytesIO()
    edited.save(body, "PNG")
    return geometry, body.getvalue()


def live_keepout_mask(row, layout, *, footprint_m=0.):
    """Send only added restrictions, so zeros cannot clear factory obstacles."""
    if not math.isfinite(footprint_m) or footprint_m < 0:
        raise ValueError("禁行图的机身半径必须为非负有限值")
    occupied = [cell for cell, value in layout.items() if value == 100]
    base = Geometry.factory(row["metadata"])
    margin = math.ceil(footprint_m / base.resolution)
    coverage = occupied
    if occupied and margin:
        columns, rows = zip(*occupied)
        coverage = [(min(columns) - margin, min(rows) - margin),
                    (max(columns) + margin, max(rows) + margin)]
    geometry, left, bottom = covering_grid(base, coverage)
    cells = np.zeros((geometry.height, geometry.width), dtype=np.uint8)
    for x, y in occupied:
        cells[y - bottom, x - left] = 100
    if occupied and margin:
        # Keepout runs after inflation. Encode the reserved band separately
        # from actual occupancy so a swept footprint does not expand it again.
        expanded = cells.copy()
        for dy in range(-margin, margin + 1):
            for dx in range(-margin, margin + 1):
                if math.hypot(dx, dy) * base.resolution <= footprint_m:
                    expanded |= np.roll(cells, (dy, dx), axis=(0, 1))
        cells[(expanded == 100) & (cells == 0)] = 99
    return {"geometry": asdict(geometry), "png": base64.b64encode(render_grid(cells)).decode("ascii")}


def static_clear_mask(row, layout, cell_types, *, edits=None):
    """Project explicit empty-space corrections for previously movable cells."""
    marked = {cell: 100 for cell, value in layout.items() if value == 0 and cell_types.get(cell) == MOVABLE}
    for cell, value in (edits or {}).items():
        if value == 0:
            marked[cell] = 100
        else:
            marked.pop(cell, None)
    return live_keepout_mask(row, marked)


def decode_keepout_mask(payload):
    from PIL import Image

    geometry = Geometry(**payload["geometry"])
    if abs(geometry.yaw) > 1e-6:
        raise ValueError("原厂禁行图需要与地图坐标轴对齐")
    with Image.open(io.BytesIO(base64.b64decode(payload["png"], validate=True))) as image:
        if image.format != "PNG" or image.mode != "L" or image.size != (geometry.width, geometry.height):
            raise ValueError("禁行图的尺寸或编码与地图不一致")
        pixels = np.array(image)
    if np.any((pixels != 0) & (pixels != 3) & (pixels != 255)):
        raise ValueError("禁行图只接受占用、足迹边距和透明背景")
    pixels = pixels[::-1]
    return geometry, np.select((pixels == 0, pixels == 3), (100, 99), default=0).astype(np.int8)


def registered_layout(base, observation):
    """Resample observed cells on the base lattice, including beyond its bounds."""
    source = Geometry(**observation["geometry"])
    raw = base64.b64decode(observation["cells"], validate=True)
    if len(raw) != source.width * source.height:
        raise ValueError("语义栅格尺寸无效")
    observed = np.frombuffer(raw, dtype=np.uint8).reshape(source.height, source.width)
    if np.any(observed > STRUCTURE):
        raise ValueError("语义栅格内容无效")
    u, v = zip(*(base.pixel(*source.world(i, j)) for i, j in (
        (0, 0), (0, source.height), (source.width, 0), (source.width, source.height))))
    left, right = math.floor(min(u)), math.ceil(max(u))
    bottom, top = math.floor(min(v)), math.ceil(max(v))
    x0, y0 = base.world(left, bottom)
    patch = Geometry(right-left, top-bottom, base.resolution, x0, y0, base.yaw)
    row, column = np.indices((patch.height, patch.width))
    bx = (column+.5)*patch.resolution
    by = (row+.5)*patch.resolution
    u0, v0 = source.pixel(patch.x, patch.y)
    angle = patch.yaw-source.yaw
    c, s = math.cos(angle), math.sin(angle)
    u = np.floor(u0+(c*bx-s*by)/source.resolution).astype(int)
    v = np.floor(v0+(s*bx+c*by)/source.resolution).astype(int)
    inside = (u >= 0) & (u < source.width) & (v >= 0) & (v < source.height)
    kinds = np.zeros(row.shape, dtype=np.uint8)
    kinds[inside] = observed[v[inside], u[inside]]
    if np.any(observed == MASKED):
        if "body_xy" not in observation:
            return None
        # Mask the person and the shadow behind them. Use the factory's
        # maximum dynamic-memory guard radius around their observed cells.
        body_u, body_v = source.pixel(*observation["body_xy"])
        dx = (u+.5-body_u)*source.resolution
        dy = (v+.5-body_v)*source.resolution
        radius = np.hypot(dx, dy)
        person_v, person_u = np.nonzero(observed == MASKED)
        px = (person_u+.5-body_u)*source.resolution
        py = (person_v+.5-body_v)*source.resolution
        distances = np.hypot(px, py)
        if np.any(distances <= .3):
            return None
        count = 360
        scale = count/math.tau
        nearest = np.full(count, np.inf)
        directions = np.arctan2(py, px)*scale
        spreads = np.arcsin(.3/distances)*scale
        for angle, spread, distance in zip(directions, spreads, distances):
            bins = np.arange(math.floor(angle-spread), math.ceil(angle+spread)+1) % count
            np.minimum.at(nearest, bins, distance-.3)
        ray = np.floor(np.arctan2(dy, dx)*scale).astype(int) % count
        kinds[radius >= nearest[ray]] = MASKED
    cells = np.array([-1, 0, 100, -1, 100, 100], dtype=np.int8)[kinds]
    return patch, cells, kinds


class GridExtension:
    """Accept only same-frame grids with connected, agreeing observed overlap."""

    def __init__(self, geometry, cells, *, confirmations=3, interval_ns=1_000_000_000, overlap=12,
                 update_layout=False, min_occupied_component=1, keep_new_structures=True, clear_interval_ns=None):
        clear_interval_ns = interval_ns if clear_interval_ns is None else clear_interval_ns
        if (confirmations < 2 or not 0 <= clear_interval_ns <= interval_ns
                or overlap < 1 or min_occupied_component < 1):
            raise ValueError("增量观测参数无效")
        self.geometry = geometry
        self.base = classify(cells, geometry)
        self.confirmations, self.interval_ns, self.overlap = confirmations, interval_ns, overlap
        self.clear_interval_ns = clear_interval_ns
        self.update_layout = update_layout
        self.min_occupied_component = min_occupied_component
        self.keep_new_structures = keep_new_structures
        self.start_ns = None
        self.last_stamp = -1
        self.evidence = {}
        self.type_evidence = {}
        self.cell_types = {}
        self.confirmed = {}
        self.layout_review = {}
        self.last_saved = None

    def observe(self, geometry, cells, kinds=None, *, stamp_ns, pose_stamp_ns, trusted, dynamic=(),
                extend_from=None):
        if not trusted:
            self.evidence.clear()
            self.type_evidence.clear()
            self.layout_review.clear()
            self.start_ns = None
            return "localization_untrusted"
        if stamp_ns <= self.last_stamp or abs(stamp_ns-pose_stamp_ns) > 200_000_000:
            return "stale_or_unpaired"
        self.last_stamp = stamp_ns
        base = self.geometry
        if (not math.isclose(base.resolution, geometry.resolution, abs_tol=1e-7, rel_tol=0)
                or abs(heading(base.yaw-geometry.yaw)) > 1e-5 or base.frame != geometry.frame):
            self.evidence.clear()
            self.type_evidence.clear()
            return "frame_mismatch"
        u, v = base.pixel(geometry.x, geometry.y)
        ox, oy = round(u), round(v)
        if max(abs(u-ox), abs(v-oy)) > .03:
            self.evidence.clear()
            self.type_evidence.clear()
            return "unaligned_grid"
        data = classify(cells, geometry)
        obs = {(int(x)+ox, int(y)+oy): int(data[y, x]) for y, x in zip(*np.nonzero(data >= 0))}
        blocked = set(dynamic)
        for point in blocked:
            obs.pop(point, None)
            self.layout_review.pop(point, None)
            self.evidence.pop(point, None)
            if not self.update_layout:
                self.confirmed.pop(point, None)

        supported_occupied = None
        if self.update_layout and self.min_occupied_component > 1 and kinds is not None:
            pending = {point for point, value in obs.items() if value == 100}
            supported_occupied = set()
            while pending:
                component = {pending.pop()}
                frontier = deque(component)
                while frontier:
                    x, y = frontier.popleft()
                    neighbors = {(x + dx, y + dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)} & pending
                    pending.difference_update(neighbors)
                    component.update(neighbors)
                    frontier.extend(neighbors)
                if len(component) >= self.min_occupied_component:
                    supported_occupied.update(component)

        def original(point):
            x, y = point
            return int(self.base[y, x]) if 0 <= x < base.width and 0 <= y < base.height else -1

        def prior(point):
            if self.update_layout and point in self.confirmed:
                return self.confirmed[point]
            return original(point)

        def open_floor(point):
            if obs.get(point) != 0:
                return False
            if kinds is None:
                return True
            if original(point) == 0:
                return True
            kind = self.cell_types.get(point)
            return ((kind != STRUCTURE or not self.keep_new_structures)
                    and (original(point) != 100 or kind == MOVABLE))

        common = {point for point, value in obs.items() if prior(point) >= 0 and prior(point) == value}
        shared_floor = {point for point in common if open_floor(point)}
        if extend_from is not None:
            # The immediately preceding connected scan can bridge the rolling
            # window while its new floor is still awaiting confirmation.
            shared_floor.update(point for point, (value, _, _) in self.evidence.items()
                                if value == 0 and prior(point) == -1 and open_floor(point))
        if self.update_layout:
            # A registered, visible revisit can legitimately change much of a
            # room. The shared free cells still anchor the observed component.
            overlap_ok = len(shared_floor) >= self.overlap
        else:
            disagreements = sum(1 for point, value in obs.items() if prior(point) >= 0 and prior(point) != value)
            overlap_ok = (len(common) >= self.overlap and disagreements <= len(common) * .2
                          and any(obs[point] == 100 for point in common))
        if not overlap_ok:
            self.evidence.clear()
            self.type_evidence.clear()
            return "overlap_rejected"
        if self.start_ns is not None and stamp_ns-self.start_ns < self.clear_interval_ns:
            return "waiting_for_independent_observation"
        self.start_ns = stamp_ns

        # Flood from agreeing free space. Occupied surfaces can be observed from
        # that component but never connect two otherwise disconnected regions.
        reachable = shared_floor.copy()
        if extend_from is not None:
            body = tuple(math.floor(value) for value in base.pixel(*extend_from))
            if not open_floor(body):
                self.evidence.clear()
                self.type_evidence.clear()
                return "waiting_for_body_observation"
            reachable = {body}
        queue = deque(reachable)
        connected_floor = set()
        while queue:
            x, y = queue.popleft()
            connected_floor.add((x, y))
            for point in ((x+1,y), (x-1,y), (x,y+1), (x,y-1)):
                if point in reachable or point not in obs:
                    continue
                reachable.add(point)
                if open_floor(point):
                    queue.append(point)
        if extend_from is not None and len(shared_floor & connected_floor) < self.overlap:
            self.evidence.clear()
            self.type_evidence.clear()
            return "overlap_rejected"

        evidence, type_evidence = {}, {}
        for point in reachable:
            value, before = obs[point], prior(point)
            if extend_from is not None and before != -1:
                continue
            if value == 100 and before != 100 and supported_occupied is not None and point not in supported_occupied:
                continue
            if kinds is not None:
                x, y = point
                kind = int(kinds[y-oy, x-ox])
                recorded = self.cell_types.get(point)
                if kind in (MOVABLE, STRUCTURE) and recorded not in (kind, STRUCTURE):
                    old_kind, hits, last_hit_ns = self.type_evidence.get(point, (None, 0, 0))
                    if old_kind == kind and stamp_ns-last_hit_ns < self.interval_ns:
                        type_evidence[point] = (old_kind, hits, last_hit_ns)
                    else:
                        count = hits+1 if old_kind == kind else 1
                        if count >= self.confirmations:
                            self.cell_types[point] = recorded = kind
                        else:
                            type_evidence[point] = kind, count, stamp_ns
                # Repeated free measurements can retract additions over known
                # factory floor, including an earlier mistaken structure label.
                # Factory walls and structure in newly mapped space still block
                # clearing unless the factory cell was identified as movable.
                if value == 0 and ((self.keep_new_structures and recorded == STRUCTURE and original(point) != 0)
                                   or (original(point) == 100 and recorded != MOVABLE)):
                    continue
            if before == value:
                self.layout_review.pop(point, None)
                if not self.update_layout and point in self.confirmed and self.confirmed[point] != value:
                    self.confirmed.pop(point)
                continue
            last_value, count, last_count_ns = self.evidence.get(point, (None, 0, 0))
            clearing = value == 0 and self.confirmed.get(point) == 100
            interval = self.clear_interval_ns if clearing else self.interval_ns
            if last_value == value and stamp_ns-last_count_ns < interval:
                evidence[point] = (last_value, count, last_count_ns)
                continue
            if last_value != value:
                if not self.update_layout:
                    self.confirmed.pop(point, None)
                self.layout_review.pop(point, None)
                count = 0
            count += 1
            evidence[point] = (value, count, stamp_ns)
            if count >= self.confirmations:
                if self.update_layout and value == original(point):
                    self.confirmed.pop(point, None)
                elif self.update_layout or (before == -1 and value == 0):
                    self.confirmed[point] = value
                else:
                    self.layout_review[point] = value
        self.evidence = evidence
        self.type_evidence = type_evidence
        return "observed"

    def accept_layout(self, points):
        """Confirm static walls/layout independently of persistence in scans."""
        for point in points:
            self.confirmed[point] = self.layout_review.pop(point)

    def snapshot(self, metadata):
        if not self.confirmed and (not self.update_layout or not self.last_saved):
            return None
        changes = tuple(sorted(self.confirmed.items()))
        if changes == self.last_saved:
            return None
        base = self.geometry
        geometry, x0, y0 = covering_grid(base, self.confirmed)
        width, height = geometry.width, geometry.height
        cells = np.full((height, width), -1, np.int8)
        cells[-y0:base.height-y0, -x0:base.width-x0] = self.base
        for (i, j), value in changes:
            cells[j-y0, i-x0] = value
        return changes, {**metadata, "map_info": {
            "width": width, "height": height, "resolution": base.resolution,
            "origin": {"x": geometry.x, "y": geometry.y, "yaw": geometry.yaw}}}, render_grid(cells)
