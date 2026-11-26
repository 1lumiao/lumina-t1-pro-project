"""Select map stops and plan routes with continuous circular-footprint clearance."""
import heapq
import io
import math

import numpy as np

from .t1_local_grid import NEIGHBORS, traversable_cells


def cell_cost(raster, point):
    geometry, cells = raster
    x, y = (math.floor(p) for p in geometry.pixel(*point))
    if 0 <= x < geometry.width and 0 <= y < geometry.height:
        return int(cells[y, x])
    return None


def footprint_cost(raster, point, radius, *, require_coverage):
    """Check an exact circular footprint against occupied/unknown cell squares."""
    geometry, cells = raster
    x, y = geometry.pixel(*point)
    reach = radius / geometry.resolution
    low_x, low_y = math.ceil(x-reach)-1, math.ceil(y-reach)-1
    high_x, high_y = math.floor(x+reach), math.floor(y+reach)
    if require_coverage and not (0 <= low_x <= high_x < geometry.width and 0 <= low_y <= high_y < geometry.height):
        return None
    center = cell_cost(raster, point)
    if center is not None and (center < 0 or center == 100):
        return None
    x0, y0 = max(0, low_x), max(0, low_y)
    x1, y1 = min(high_x+1, geometry.width), min(high_y+1, geometry.height)
    if x0 >= x1 or y0 >= y1:
        return 0
    blocked = np.argwhere((cells[y0:y1, x0:x1] < 0) | (cells[y0:y1, x0:x1] == 100))
    for row, col in blocked:
        left, bottom = col+x0, row+y0
        if math.hypot(max(left-x, x-left-1, 0), max(bottom-y, y-bottom-1, 0)) <= reach:
            return None
    return center or 0


def stop_cost(static, global_costs, local_costs, point, radius):
    """Use global coverage and any overlapping part of the rolling local grid."""
    if cell_cost(static, point) != 0 or footprint_cost(static, point, radius, require_coverage=True) is None:
        return None
    overall = footprint_cost(global_costs, point, radius, require_coverage=True)
    nearby = footprint_cost(local_costs, point, radius, require_coverage=False)
    return None if overall is None or nearby is None else max(overall, nearby)


def _crossed_cells(start, end, columns, rows):
    near, far = np.zeros(len(rows)), np.ones(len(rows))
    for a, b, edges in zip(start, end, (columns, rows)):
        if a == b:
            far = np.where((edges <= a) & (a <= edges+1), far, -1)
        else:
            p, q = (edges-a)/(b-a), (edges+1-a)/(b-a)
            near = np.maximum(near, np.minimum(p, q))
            far = np.minimum(far, np.maximum(p, q))
    return near <= far


def path_footprint_collision(raster, points, radius, *, require_coverage=True):
    """Find a blocked segment and cell in a raw Nav2 costmap using a swept circle."""
    geometry, raw = raster
    pixels = [geometry.pixel(*point) for point in points]
    if not pixels or not all(math.isfinite(v) for point in pixels for v in point):
        raise ValueError('原厂路径包含无效坐标')
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError('导航足迹半径必须是正的有限米制数值')
    reach = radius / geometry.resolution
    for index, (start, end) in enumerate(zip(pixels, pixels[1:] or pixels), start=1):
        x0, y0 = (math.ceil(min(a, b)-reach)-1 for a, b in zip(start, end))
        x1, y1 = (math.floor(max(a, b)+reach) for a, b in zip(start, end))
        if require_coverage and (x0 < 0 or y0 < 0 or x1 >= geometry.width or y1 >= geometry.height):
            return index, None, None
        x0, y0 = max(0, x0), max(0, y0)
        x1, y1 = min(geometry.width-1, x1), min(geometry.height-1, y1)
        if x0 > x1 or y0 > y1:
            continue
        rows, cols = np.nonzero(raw[y0:y1+1, x0:x1+1] >= 254)
        if not rows.size:
            continue
        rows, cols = rows+y0, cols+x0
        values = raw[rows, cols]
        collision = _crossed_cells(start, end, cols, rows)
        # The 253 band is a cost preference. Test the actual swept circle against
        # occupied (254) and unobserved (255) cell squares.
        lower = np.column_stack((cols, rows))
        upper = lower + 1
        a, b = np.asarray(start), np.asarray(end)
        # For disjoint segment/square pairs, the minimum is attained by a
        # segment endpoint against the square or a square corner against the segment.
        distance = np.full(len(rows), np.inf)
        for point in (a, b):
            delta = np.maximum(np.maximum(lower-point, point-upper), 0)
            distance = np.minimum(distance, np.sum(delta**2, axis=1))
        direction = b - a
        length_sq = direction @ direction
        if length_sq > 0:
            for offset in ((0, 0), (0, 1), (1, 0), (1, 1)):
                delta = lower + offset - a
                fraction = np.clip(delta @ direction / length_sq, 0, 1)
                delta -= fraction[:, None] * direction
                distance = np.minimum(distance, np.sum(delta**2, axis=1))
        hits = np.flatnonzero(collision | (distance <= reach**2 + 1e-10))
        if hits.size:
            hit = hits[0]
            return index, geometry.world(cols[hit]+.5, rows[hit]+.5), int(values[hit])
    return None


def _smooth_route(route, clear, exposure, resolution, radius):
    cumulative = [0.]
    for a, b in zip(route, route[1:]):
        cumulative.append(cumulative[-1] + exposure(a, b))
    shortened = [route[0]]
    cursor = 0
    while cursor < len(route)-1:
        target = next((i for i in range(len(route)-1, cursor+1, -1)
                       if exposure(route[cursor], route[i]) <= cumulative[i] - cumulative[cursor] + 1e-9
                       and clear((route[cursor], route[i]))), cursor+1)
        shortened.append(route[target])
        cursor = target

    rounded = [shortened[0]]
    for previous, corner, following in zip(shortened, shortened[1:], shortened[2:]):
        trim = min(radius, math.dist(previous, corner)/2, math.dist(corner, following)/2)
        while trim >= resolution/2:
            start, end = [tuple(c+(v-c)*trim/math.dist(corner, point) for c, v in zip(corner, point))
                          for point in (previous, following)]
            steps = max(2, math.ceil(2*trim/resolution))
            curve = [tuple((1-t)**2*a+2*t*(1-t)*b+t*t*c for a, b, c in zip(start, corner, end))
                     for t in np.linspace(0., 1., steps+1)]
            exposure_before = exposure(start, corner) + exposure(corner, end)
            if sum(exposure(a, b) for a, b in zip(curve, curve[1:])) <= exposure_before + 1e-9 and clear(curve):
                rounded.extend(curve)
                break
            trim /= 2
        else:
            rounded.append(corner)
    rounded.append(shortened[-1])
    return _densify_route(rounded, resolution)


def _densify_route(route, resolution):
    dense = [route[0]]
    for a, b in zip(route, route[1:]):
        count = max(1, math.ceil(math.dist(a, b)/resolution))
        dense.extend(tuple(x+(y-x)*i/count for x, y in zip(a, b)) for i in range(1, count))
        if dense[-1] != b:
            dense.append(b)
    return dense


def _segment_exposure(raster, a, b):
    geometry, raw = raster
    distance = math.dist(a, b)
    count = max(1, math.ceil(distance / geometry.resolution))
    u, v = geometry.pixel(*a)
    x, y = geometry.pixel(*b)
    fraction = (np.arange(count) + .5) / count
    cols = np.floor(u + (x-u)*fraction).astype(int)
    rows = np.floor(v + (y-v)*fraction).astype(int)
    return distance * raw[rows, cols].mean() / 252


def _clearance_check(swept, resolution, endpoint_clearance, probe):
    constrained = tuple((point, available) for point, available in endpoint_clearance if available < probe)
    if not constrained:
        return lambda points: swept(points, probe), constrained

    def distance(a, b, point):
        return math.hypot(*(max(min(lo, hi)-p, p-max(lo, hi), 0.) for lo, hi, p in zip(a, b, point)))

    def reach(a, b):
        # Increase the clearance away from a fixed start/goal that is already near an obstacle.
        return min(probe, min(available + distance(a, b, point) / 2 for point, available in constrained))

    def clear(points):
        for a, b in zip(points, points[1:] or points):
            required = reach(a, b)
            if required < probe and math.dist(a, b) > resolution:
                samples = _densify_route([a, b], resolution)
                if not all(swept((p, q), reach(p, q)) for p, q in zip(samples, samples[1:])):
                    return False
            elif not swept((a, b), required):
                return False
        return True

    return clear, constrained


def plan_clearance_route(raster, start, goal, radius, *, local, factory_path=None, reference_path=None,
                         return_factory_path=False, cancelled):
    """Prefer clearance up to one footprint diameter, keeping JPS on ties."""
    original = None
    if factory_path:
        original = list(factory_path)
        if original[0] != start:
            original.insert(0, start)
        if original[-1] != goal:
            original.append(goal)

    reference = None
    if reference_path:
        reference_path = tuple(map(tuple, reference_path))
        first = min(range(len(reference_path)), key=lambda i: math.dist(start, reference_path[i]))
        last = min(range(first, len(reference_path)), key=lambda i: math.dist(goal, reference_path[i]))
        reference = [start, *reference_path[first:last + 1], goal]
        reference = [point for i, point in enumerate(reference) if i == 0 or point != reference[i-1]]

    step = raster[0].resolution / 2
    maximum = 2*radius

    def swept(points, reach):
        return (path_footprint_collision(raster, points, reach) is None
                and path_footprint_collision(local, points, reach, require_coverage=False) is None)

    endpoints = []
    for point in (start, goal):
        low, high = radius, maximum
        if swept((point,), high):
            low = high
        while high - low > step/8:
            mid = (low + high) / 2
            if swept((point,), mid):
                low = mid
            else:
                high = mid
        endpoints.append((point, low))

    low, high = 0, math.ceil(radius / step)
    best = ([], None)
    while low <= high:
        level = (low + high) // 2
        probe = min(maximum, radius + level * step)
        clear, constrained = _clearance_check(swept, raster[0].resolution, endpoints, probe)
        if original is not None and clear(original):
            best = (original if return_factory_path else [], probe)
            low = level + 1
            continue
        if reference is not None and clear(reference):
            best = (_densify_route(reference, raster[0].resolution), probe)
            low = level + 1
            continue
        route = plan_footprint_route(raster, start, goal, radius, local=local, cancelled=cancelled,
                                     clearance=(probe, clear, constrained))
        if route:
            best = (route, probe)
            low = level + 1
        else:
            high = level - 1
    return best


def plan_footprint_route(raster, start, goal, radius, *, local=None, cancelled=lambda: False, clearance=None):
    """Use Nav2's graded clearance costs, preserving them when smoothing shortcuts."""
    geometry, raw = raster
    resolution = geometry.resolution

    if clearance is None:
        def clear(points):
            return (path_footprint_collision(raster, points, radius) is None
                    and (local is None or path_footprint_collision(local, points, radius, require_coverage=False) is None))
        probe, constrained = radius, ()
    else:
        probe, clear, constrained = clearance

    def exposure(a, b):
        return _segment_exposure(raster, a, b)

    direct = []
    if clear((start, goal)):
        direct_exposure = exposure(start, goal)
        direct = _densify_route([start, goal], resolution)
        if direct_exposure == 0:
            return direct
    elif not (clear((start,)) and clear((goal,))):
        return []

    # Reuse the raster footprint mask to discard blocked centers cheaply.
    costs = np.select((raw == 254, raw == 255), (100, -1), default=0)
    free = traversable_cells(costs, resolution, probe)
    if constrained:
        rows, cols = np.ogrid[:geometry.height, :geometry.width]
        nearby = np.zeros_like(free)
        for point, available in constrained:
            u, v = geometry.pixel(*point)
            nearby |= np.hypot(cols+.5-u, rows+.5-v) * resolution < 2*(probe-available)
        free |= nearby & traversable_cells(costs, resolution, radius)

    def open_cell(x, y):
        return 0 <= x < geometry.width and 0 <= y < geometry.height and free[y, x]

    def center(cell):
        return geometry.world(cell[0]+.5, cell[1]+.5)

    def connections(point):
        u, v = map(math.floor, geometry.pixel(*point))
        return {(x, y) for y in range(v-1, v+2) for x in range(u-1, u+2)
                if open_cell(x, y) and clear((point, center((x, y))))}

    candidates = connections(goal)
    if not candidates:
        return direct
    parents, distances, queue = {}, {}, []

    def push(cell, cost, parent):
        distances[cell], parents[cell] = cost, parent
        heapq.heappush(queue, (cost+math.dist(center(cell), goal), cost, cell))

    for cell in connections(start):
        push(cell, math.dist(start, center(cell)), None)
    while queue:
        if cancelled():
            raise InterruptedError('运行已取消')
        _, current_cost, cell = heapq.heappop(queue)
        if current_cost != distances[cell]:
            continue
        if cell in candidates:
            route = [goal]
            while cell is not None:
                route.append(center(cell))
                cell = parents[cell]
            route.append(start)
            result = _smooth_route(route[::-1], clear, exposure, resolution, radius)
            if not clear(result):
                return direct
            if direct:
                cost = sum(math.dist(a, b) + exposure(a, b) for a, b in zip(result, result[1:]))
                if cost > math.dist(start, goal) + direct_exposure:
                    return direct
            return result
        for dx, dy, length in NEIGHBORS:
            nx, ny = neighbor = cell[0]+dx, cell[1]+dy
            if not open_cell(nx, ny):
                continue
            cost = current_cost+length*resolution*(1+int(raw[ny, nx])/252)
            if cost < distances.get(neighbor, math.inf) and clear((center(cell), center(neighbor))):
                push(neighbor, cost, cell)
    return direct


def same_open_area(static, anchor, target):
    """Keep nearby substitutes on the taught side of walls and unknown areas."""
    geometry, cells = static
    start, end = geometry.pixel(*anchor), geometry.pixel(*target)
    x0, y0 = (max(0, math.ceil(min(a, b))-1) for a, b in zip(start, end))
    x1, y1 = (math.floor(max(a, b))+1 for a, b in zip(start, end))
    rows, columns = np.nonzero(cells[y0:y1, x0:x1] != 0)
    return not np.any(_crossed_cells(start, end, columns+x0, rows+y0))


def recorded_stop_area(layout, png):
    from PIL import Image
    from .t1_map_workspace import Geometry, digest

    geometry = Geometry(**layout['layout_geometry'])
    if digest(png) != layout['layout_sha256']:
        raise ValueError('示教底图与任务包记录不一致')
    with Image.open(io.BytesIO(png)) as image:
        if image.size != (geometry.width, geometry.height):
            raise ValueError('示教底图与记录几何不一致')
        pixels = np.asarray(image.convert('L'))[::-1]
    return geometry, np.where(pixels >= 254, 0, 100).astype(np.int8)


def stop_candidates(static, global_costs, local_costs, taught, *, footprint_m, search_m, heading_tolerance_rad,
                    taught_area=None):
    geometry, _ = static
    anchor = taught['x_m'], taught['y_m']
    yaw = taught['yaw_rad']
    anchor_cost = cell_cost(static, anchor)
    area = static
    if anchor_cost != 0:
        if anchor_cost != 100 or taught_area is None or cell_cost(taught_area, anchor) != 0:
            return []
        # The archived free region locates the taught side of the obstacle.
        # Each candidate still needs clearance on the current maps.
        area = taught_area
    u, v = (math.floor(value) for value in geometry.pixel(*anchor))
    extent = math.ceil(search_m / geometry.resolution)
    # A point on the demonstrated bearing lets a shifted pose face the same
    # direction, while using the existing heading tolerance to limit rotation.
    focus = search_m * (1 + 1 / math.tan(heading_tolerance_rad))
    face = anchor[0] + focus*math.cos(yaw), anchor[1] + focus*math.sin(yaw)
    positions = [anchor]
    positions.extend(geometry.world(x + .5, y + .5)
                     for y in range(max(0, v-extent), min(geometry.height, v+extent+1))
                     for x in range(max(0, u-extent), min(geometry.width, u+extent+1)))
    candidates = []
    for point in dict.fromkeys(positions):
        offset = math.dist(anchor, point)
        if offset > search_m or (area is not static and cell_cost(area, point) != 0):
            continue
        if not same_open_area(area, anchor, point):
            continue
        cost = stop_cost(static, global_costs, local_costs, point, footprint_m)
        if cost is None:
            continue
        heading = yaw if not offset else math.atan2(face[1]-point[1], face[0]-point[0])
        candidates.append({'x_m': point[0], 'y_m': point[1], 'yaw_rad': heading,
                           'offset_m': offset, 'obstacle_cost': cost})
    candidates.sort(key=lambda p: (p['offset_m'] != 0, p['offset_m']/search_m + p['obstacle_cost']/99, p['offset_m']))
    return candidates


def wider_passage_stops(rasters, candidates, radius):
    """Rank footprint-valid passage candidates by their usable clearance."""
    scored = []
    ceiling = 2 * radius
    tolerance = rasters[0][0].resolution / 8
    for choice in candidates:
        point = choice['x_m'], choice['y_m']

        def clears(reach):
            return all(footprint_cost(raster, point, reach, require_coverage=index < 2) is not None
                       for index, raster in enumerate(rasters))

        if clears(ceiling):
            scored.append((choice, ceiling))
            continue
        low, high = radius, ceiling
        while high - low > tolerance:
            middle = (low + high) / 2
            if clears(middle):
                low = middle
            else:
                high = middle
        scored.append((choice, low))
    return sorted(scored, key=lambda item: (-item[1], item[0]['offset_m'], item[0]['obstacle_cost']))
