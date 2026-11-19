"""Select a parking pose near a demonstrated stop on the same 2-D map."""
import math

import numpy as np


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
    if center is not None and (center < 0 or center >= 99):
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


def same_open_area(static, anchor, target):
    """Keep nearby substitutes on the taught side of walls and unknown areas."""
    geometry, cells = static
    start, end = geometry.pixel(*anchor), geometry.pixel(*target)
    x0, y0 = (max(0, math.ceil(min(a, b))-1) for a, b in zip(start, end))
    x1, y1 = (math.floor(max(a, b))+1 for a, b in zip(start, end))
    rows, columns = np.nonzero(cells[y0:y1, x0:x1] != 0)
    near, far = np.zeros(len(rows)), np.ones(len(rows))
    for a, b, edges in zip(start, end, (columns+x0, rows+y0)):
        if a == b:
            far = np.where((edges <= a) & (a <= edges+1), far, -1)
        else:
            p, q = (edges-a)/(b-a), (edges+1-a)/(b-a)
            near = np.maximum(near, np.minimum(p, q))
            far = np.minimum(far, np.maximum(p, q))
    return not np.any(near <= far)


def stop_candidates(static, global_costs, local_costs, taught, *, footprint_m, search_m, heading_tolerance_rad):
    geometry, _ = static
    anchor = taught['x_m'], taught['y_m']
    yaw = taught['yaw_rad']
    if cell_cost(static, anchor) != 0:
        return []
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
        if offset > search_m or not same_open_area(static, anchor, point):
            continue
        cost = stop_cost(static, global_costs, local_costs, point, footprint_m)
        if cost is None:
            continue
        heading = yaw if not offset else math.atan2(face[1]-point[1], face[0]-point[0])
        candidates.append({'x_m': point[0], 'y_m': point[1], 'yaw_rad': heading,
                           'offset_m': offset, 'obstacle_cost': cost})
    candidates.sort(key=lambda p: (p['offset_m'] != 0, p['offset_m']/search_m + p['obstacle_cost']/99, p['offset_m']))
    return candidates
