"""Plan through the current factory costmap in its published coordinate frame."""

import heapq
import math

import numpy as np


NEIGHBORS = [(dx, dy, math.hypot(dx, dy)) for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dx or dy]


def save_local_grid_view(path, grid, pose, *, reachable_mask=None, candidates=()):
    """Show measured factory costs in body axes and describe centerline rays."""
    from PIL import Image, ImageDraw

    info = grid.info
    resolution = info.resolution
    width, height = info.width, info.height
    origin = info.origin.position
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    costs = np.asarray(grid.data).reshape(height, width)

    def body_cost(forward, left, field=costs):
        gx = np.floor((x + c * forward - s * left - origin.x) / resolution).astype(int)
        gy = np.floor((y + s * forward + c * left - origin.y) / resolution).astype(int)
        inside = (gx >= 0) & (gx < width) & (gy >= 0) & (gy < height)
        return np.where(inside, field[np.clip(gy, 0, height - 1), np.clip(gx, 0, width - 1)], -2)

    row, column = np.indices((height, width))
    values = body_cost(((height - 1) / 2 - row) * resolution, ((width - 1) / 2 - column) * resolution)
    palette = np.asarray([(157, 163, 175), (247, 249, 250), (246, 211, 129), (188, 65, 61)], dtype=np.uint8)
    classes = np.select((values == 0, (values > 0) & (values < 99), values >= 99), (1, 2, 3))
    scale = 360 / max(width, height)
    raster_size = round(width * scale), round(height * scale)
    colors = palette[classes]
    if reachable_mask is not None:
        reachable = body_cost(((height - 1) / 2 - row) * resolution,
                              ((width - 1) / 2 - column) * resolution, reachable_mask.astype(int)) == 1
        colors[(values == 0) & reachable] = (205, 235, 218)
    raster = Image.fromarray(colors).resize(raster_size, getattr(Image, "Resampling", Image).NEAREST)
    margin = 34
    pixels_w, pixels_h = raster.size
    image = Image.new("RGB", (pixels_w + 2 * margin, pixels_h + 2 * margin), "white")
    image.paste(raster, (margin, margin))
    draw = ImageDraw.Draw(image)
    cx, cy = margin + pixels_w / 2, margin + pixels_h / 2
    per_m = scale / resolution
    draw.line((cx, margin, cx, margin + pixels_h), fill=(110, 116, 122))
    draw.line((margin, cy, margin + pixels_w, cy), fill=(110, 116, 122))
    for tick in np.arange(.5, max(width, height) * resolution / 2, .5):
        if tick < width * resolution / 2:
            for sign in (-1, 1):
                line_x = cx + sign * tick * per_m
                draw.line((line_x, margin, line_x, margin + pixels_h), fill=(110, 116, 122))
        if tick < height * resolution / 2:
            for sign in (-1, 1):
                line_y = cy + sign * tick * per_m
                draw.line((margin, line_y, margin + pixels_w, line_y), fill=(110, 116, 122))
    draw.text((cx - 15, 11), "Front", fill="black")
    draw.text((5, cy - 6), "Left", fill="black")
    draw.text((margin + pixels_w + 3, cy - 6), "Right", fill="black")
    draw.text((cx - 16, margin + pixels_h + 11), "Back", fill="black")
    draw.polygon([(cx, cy - 12), (cx - 8, cy + 8), (cx + 8, cy + 8)], fill=(23, 77, 116))
    for candidate in candidates:
        px, py = cx - candidate["left_m"] * per_m, cy - candidate["forward_m"] * per_m
        draw.ellipse((px - 4, py - 4, px + 4, py + 4), fill=(25, 80, 175), outline="white")
        draw.text((px + 5, py - 8), candidate["id"], fill=(10, 40, 120), stroke_width=1, stroke_fill="white")
    image.save(path)

    distances = np.arange(1, math.ceil(math.hypot(width, height)) + 1) * resolution
    directions = {"front_left": math.pi / 4, "front": 0., "front_right": -math.pi / 4,
                  "left": math.pi / 2, "right": -math.pi / 2,
                  "back_left": 3 * math.pi / 4, "back": math.pi, "back_right": -3 * math.pi / 4}
    rays = {}
    for name, angle in directions.items():
        ray = body_cost(distances * math.cos(angle), distances * math.sin(angle))
        first = np.flatnonzero((ray >= 99) | (ray < 0))
        if first.size:
            index = first[0]
            reason = {-2: "window_edge", -1: "unknown_cell"}.get(int(ray[index]), "high_cost_cell")
            rays[name] = {"first_event_m": round(float(distances[index]), 2), "event": reason}
    return {"resolution_m": round(resolution, 3), "window_m": [round(width * resolution, 2), round(height * resolution, 2)],
            "center_rays": rays}


def traversable_cells(costs, resolution, radius):
    # The factory costmap encodes unknown as -1 and inscribed/lethal obstacles as 99/100.
    hard = (costs < 0) | (costs == 100)
    reach = math.ceil(radius / resolution + .5)
    height, width = costs.shape
    padded = np.pad(hard, reach, constant_values=True)
    footprint_overlap = np.zeros_like(hard)
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            clearance = math.hypot(max(abs(dx) - .5, 0), max(abs(dy) - .5, 0)) * resolution
            if clearance <= radius:
                x, y = dx + reach, dy + reach
                footprint_overlap |= padded[y:y + height, x:x + width]
    return (costs >= 0) & (costs < 99) & ~footprint_overlap


def plan_local_path(grid, start, target, radius, *, diagnostics=None):
    """Return centerline points and whether they reach the requested position."""
    info = grid.info
    width, height, resolution = info.width, info.height, info.resolution
    origin = info.origin.position
    costs = np.asarray(grid.data).reshape(height, width)
    free = traversable_cells(costs, resolution, radius)
    detail = diagnostics if diagnostics is not None else {}
    detail.update(source="lumina_local_planner", resolution_m=float(resolution),
                  footprint_radius_m=float(radius), start_xy=list(start), target_xy=list(target))

    def index(point):
        return (math.floor((point[0] - origin.x) / resolution),
                math.floor((point[1] - origin.y) / resolution))

    def center(cell):
        return (origin.x + (cell[0] + .5) * resolution, origin.y + (cell[1] + .5) * resolution)

    def open_cell(x, y):
        return 0 <= x < width and 0 <= y < height and bool(free[y, x])

    def exact_goal_clear():
        x, y = target
        if not (origin.x + radius <= x <= origin.x + width * resolution - radius and
                origin.y + radius <= y <= origin.y + height * resolution - radius):
            return False
        low_x, low_y = index((x - radius, y - radius))
        high_x, high_y = index((x + radius, y + radius))
        for row in range(low_y, min(high_y + 1, height)):
            for column in range(low_x, min(high_x + 1, width)):
                if 0 <= costs[row, column] < 100:
                    continue
                left = origin.x + column * resolution
                bottom = origin.y + row * resolution
                if math.hypot(max(left - x, x - left - resolution, 0),
                              max(bottom - y, y - bottom - resolution, 0)) <= radius:
                    return False
        return True

    first, wanted = index(start), index(target)
    def cell_info(cell):
        x, y = cell
        inside = 0 <= x < width and 0 <= y < height
        return {"inside_window": inside, "cost": int(costs[y, x]) if inside else None,
                "footprint_traversable": open_cell(x, y)}

    detail.update(start_cell=cell_info(first), target_cell=cell_info(wanted))
    if not open_cell(*first):
        cell = detail["start_cell"]
        if not cell["inside_window"]:
            reason, message = "start_outside_window", "当前机身位置不在本次局部栅格窗口内"
        elif cell["cost"] < 0 or cell["cost"] >= 99:
            reason, message = "start_cell_blocked", "机身中心所在格为未知或高代价格，未开始路径搜索"
        else:
            reason, message = "start_footprint_overlap", "机身中心格可用，但原厂足迹外接圆覆盖障碍、未知格或窗口边缘，未开始路径搜索"
        detail.update(reason=reason, reason_text=message, reachable_cells=None)
        return [], False
    final = open_cell(*wanted) and exact_goal_clear()
    parents, distances = {}, {first: 0.}
    queue = [(0., first)]
    nearest = first
    while queue:
        cost, cell = heapq.heappop(queue)
        if cost != distances[cell]:
            continue
        if final and cell == wanted:
            nearest = cell
            break
        if math.dist(center(cell), target) < math.dist(center(nearest), target):
            nearest = cell
        x, y = cell
        for dx, dy, length in NEIGHBORS:
            nx, ny = neighbor = (x + dx, y + dy)
            if not open_cell(nx, ny):
                continue
            if dx and dy and not (open_cell(nx, y) and open_cell(x, ny)):
                continue
            candidate = cost + length * (1 + int(costs[ny, nx]) / 98)
            if candidate < distances.get(neighbor, math.inf):
                distances[neighbor] = candidate
                parents[neighbor] = cell
                heapq.heappush(queue, (candidate, neighbor))

    reached = final and nearest == wanted
    detail.update(reachable_cells=len(distances), target_pose_clear=bool(final), reached_target=bool(reached))
    if nearest == first:
        detail.update(reason="goal_reached" if reached else "no_progress_toward_goal",
                      reason_text="目标位于当前可通行格" if reached else "可达区域内没有比当前位置更接近此目标的续算点")
        return ([start, target], True) if reached else ([], False)
    cells = [nearest]
    while cells[-1] != first:
        cells.append(parents[cells[-1]])
    points = [start, *(center(cell) for cell in reversed(cells[:-1]))]
    if reached and points[-1] != target:
        points.append(target)
    detail.update(reason="goal_reached" if reached else "partial_path",
                  reason_text="路径到达所选目标" if reached else "路径到达当前窗口内向目标推进的续算点")
    return points, reached
