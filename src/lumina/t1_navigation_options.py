"""Observation-scoped reachable waypoints and task-level navigation feedback."""
import heapq
import math

import numpy as np

from .t1_local_grid import NEIGHBORS, traversable_cells


def body_point(point, pose):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def reachable_options(grid, pose, radius):
    """Sample a connected component; samples are suggestions, not execution limits."""
    info = grid.info
    w, h, res = info.width, info.height, float(info.resolution)
    ox, oy = info.origin.position.x, info.origin.position.y
    costs = np.asarray(grid.data).reshape(h, w)
    free = traversable_cells(costs, res, radius)
    first = math.floor((pose[0] - ox) / res), math.floor((pose[1] - oy) / res)
    reached = np.zeros((h, w), dtype=bool)
    result = {"source": "/local_costmap/costmap", "scope": "current_observation",
              "footprint_radius_m": float(radius), "resolution_m": res,
              "candidates": [], "reachable_cells": 0,
              "meaning": "Footprint-connected positions in this grid snapshot; factory controller rechecks the live path"}

    def opened(x, y):
        return 0 <= x < w and 0 <= y < h and bool(free[y, x])

    if not opened(*first):
        result.update(status="start_not_traversable",
                      reason="本次栅格下起点足迹不可通行，不能据此断言四周都是实体障碍；保留具体规划反馈")
        return result, reached
    distances, parents, queue = {first: 0.}, {}, [(0., first)]
    while queue:
        cost, cell = heapq.heappop(queue)
        if cost != distances[cell]:
            continue
        x, y = cell
        reached[y, x] = True
        for dx, dy, length in NEIGHBORS:
            nx, ny = neighbor = (x + dx, y + dy)
            if not opened(nx, ny) or (dx and dy and not (opened(nx, y) and opened(x, ny))):
                continue
            value = cost + length * res * (1 + int(costs[ny, nx]) / 98)
            if value < distances.get(neighbor, math.inf):
                distances[neighbor], parents[neighbor] = value, cell
                heapq.heappush(queue, (value, neighbor))

    cells = np.asarray(list(distances), dtype=int)
    positions = np.column_stack((ox + (cells[:, 0] + .5) * res, oy + (cells[:, 1] + .5) * res))
    relative = np.asarray([body_point(point, pose) for point in positions])
    radial = np.linalg.norm(relative, axis=1)
    # Exact distance to lethal/unknown cell rectangles and the window edge.
    obstacles = np.argwhere((costs < 0) | (costs == 100))[:, ::-1]
    clearance = np.minimum.reduce((positions[:, 0] - ox, ox + w * res - positions[:, 0],
                                   positions[:, 1] - oy, oy + h * res - positions[:, 1]))
    if len(obstacles):
        for begin in range(0, len(cells), 256):
            delta = np.maximum(np.abs(cells[begin:begin + 256, None] - obstacles[None]) - .5, 0) * res
            clearance[begin:begin + 256] = np.minimum(
                clearance[begin:begin + 256], np.linalg.norm(delta, axis=2).min(axis=1))
    # Angular sectors only compress the choices shown to the model. Direct
    # coordinates, arbitrary headings and destinations beyond the window remain supported.
    sectors = np.floor((np.arctan2(relative[:, 1], relative[:, 0]) + math.pi / 8) / (math.pi / 4)).astype(int) % 8
    names = ("front", "front_left", "left", "back_left", "back", "back_right", "right", "front_right")
    selected = []
    for sector in range(8):
        indices = [i for i in np.flatnonzero(sectors == sector) if tuple(cells[i]) != first]
        if not indices:
            continue
        # Show both roomy and advancing positions when they differ.
        roomy = max(indices, key=lambda i: (clearance[i], radial[i]))
        advance = max(indices, key=lambda i: (2 * radial[i] + clearance[i] - distances[tuple(cells[i])], clearance[i]))
        for i, purpose in ((roomy, "clearance"), (advance, "progress")):
            if i not in [entry[0] for entry in selected]:
                selected.append((i, purpose, names[sector]))

    result["candidates"].append({"id": "C0", "forward_m": 0., "left_m": 0.,
                                 "map_xy": list(pose[:2]), "purpose": "observe_or_reorient",
                                 "direction": "here", "path_length_m": 0., "path_map": [list(pose[:2])]})
    for number, (index, purpose, direction) in enumerate(selected, 1):
        cell = tuple(cells[index])
        chain = [cell]
        while chain[-1] != first:
            chain.append(parents[chain[-1]])
        points = [list(pose[:2]), *[[ox + (x + .5) * res, oy + (y + .5) * res]
                                  for x, y in reversed(chain[:-1])]]
        forward, left = map(float, relative[index])
        result["candidates"].append({
            "id": f"C{number}", "forward_m": forward, "left_m": left,
            "map_xy": positions[index].tolist(), "purpose": purpose, "direction": direction,
            "bearing_rad": math.atan2(left, forward),
            "center_clearance_to_lethal_unknown_m": float(clearance[index]),
            "path_length_m": sum(math.dist(a, b) for a, b in zip(points, points[1:])),
            "path_map": points})
    result.update(status="available", reachable_cells=int(reached.sum()))
    return result, reached


def resolve_candidate(parameters, options):
    if "candidate_id" not in parameters:
        return parameters, None
    candidates = {item["id"]: item for item in (options or {}).get("candidates", [])}
    selected = candidates.get(parameters["candidate_id"])
    if selected is None:
        raise ValueError("模型选的候选点不属于本次观测")
    return {"forward_m": selected["forward_m"], "left_m": selected["left_m"],
            "yaw_rad": parameters["yaw_rad"]}, {"candidate_id": selected["id"],
             "map_xy": selected["map_xy"], "path_length_m": selected["path_length_m"],
             "position_source": "current_factory_grid", "heading_source": "model"}


class NavigationHistory:
    def __init__(self):
        self.entries = []

    def record(self, step, decision, feedback):
        self.entries.append({"step": step, "capture_ns": decision["capture_ns"],
                             "intent": decision.get("navigation_intent"),
                             "selected": decision.get("navigation_selection"), "feedback": feedback})

    def context(self, step, pose, options):
        entries = [row for row in self.entries if row["step"] == step]
        failures = []
        for index, row in enumerate(entries):
            feedback = row["feedback"]
            if feedback.get("verified"):
                continue
            goal = feedback.get("goal_map")
            relative = None
            if goal and pose is not None:
                f, l = body_point((goal["x_m"], goal["y_m"]), pose)
                relative = {"forward_m": f, "left_m": l,
                            "yaw_rad": math.remainder(goal["yaw_rad"] - pose[2], math.tau)}
            failures.append({"attempt": index + 1, "state": feedback.get("factory_state"),
                             "failure_source": feedback.get("failure_source"),
                             "planner_reason": feedback.get("planner", {}).get("reason"),
                             "goal_map": goal, "goal_in_current_body": relative,
                             "actual_arrival": feedback.get("arrival_pose_map"),
                             "actual_motion": feedback.get("actual_motion_since_observation"),
                             "intent": row["intent"]})
        for candidate in (options or {}).get("candidates", []):
            previous = [(math.dist(candidate["map_xy"], (f["goal_map"]["x_m"], f["goal_map"]["y_m"])), f)
                        for f in failures if f["goal_map"]]
            if previous:
                distance, failure = min(previous, key=lambda item: item[0])
                candidate["nearest_failed_goal"] = {"distance_m": distance, "attempt": failure["attempt"],
                                                     "state": failure["state"]}
        return {"attempt_count": len(entries), "failures": failures,
                "last_intent": entries[-1]["intent"] if entries else None,
                "last_result": entries[-1]["feedback"].get("factory_state") if entries else None,
                "instruction": "任务的地标/目标保持不变，受阻后重新选择接近方式；候选点和旧失败距离仅为决策依据，不自动禁用动作"}
