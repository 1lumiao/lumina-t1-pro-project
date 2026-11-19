"""Geometry and recovery regressions; never import a robot executor."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from lumina.t1_factory_tools import validate_parameters
from lumina.t1_local_grid import plan_local_path
from lumina.t1_navigation_options import NavigationHistory, reachable_options, resolve_candidate


def grid(costs):
    h, w = costs.shape
    return NS(info=NS(width=w, height=h, resolution=.05,
                      origin=NS(position=NS(x=-1.5, y=-1.5))), data=costs.ravel().tolist())


def test_candidates_have_connected_paths_around_wall_and_keep_retreat_choices():
    costs = np.zeros((60, 60), dtype=int)
    costs[24:37, 40] = 100
    scene = grid(costs)
    options, reachable = reachable_options(scene, (0., 0., 0.), .214)
    assert options["status"] == "available"
    assert any(item["forward_m"] < 0 for item in options["candidates"])
    assert any(item["forward_m"] > .7 for item in options["candidates"])
    for item in options["candidates"]:
        path, final = plan_local_path(scene, (0., 0.), tuple(item["map_xy"]), .214)
        assert path and final
        assert path[-1] == pytest.approx(item["map_xy"])
    assert options["reachable_cells"] == int(reachable.sum())


def test_disconnected_space_and_blocked_start_are_not_labelled_reachable():
    costs = np.zeros((60, 60), dtype=int)
    costs[:, 40] = 100
    options, reached = reachable_options(grid(costs), (0., 0., 0.), .214)
    assert not reached[:, 41:].any()
    assert all(item["map_xy"][0] < .5 for item in options["candidates"])
    costs[30, 30] = -1
    options, reached = reachable_options(grid(costs), (0., 0., 0.), .214)
    assert options["status"] == "start_not_traversable"
    assert options["candidates"] == [] and not reached.any()


def test_selected_position_uses_current_frame_and_keeps_model_heading():
    options, _ = reachable_options(grid(np.zeros((60, 60), dtype=int)), (0., 0., math.pi / 2), .214)
    selected = next(item for item in options["candidates"] if item["direction"] == "right")
    params = {"candidate_id": selected["id"], "yaw_rad": -.6}
    validate_parameters("navigate_to_stop", params)
    resolved, receipt = resolve_candidate(params, options)
    assert (-resolved["left_m"], resolved["forward_m"]) == pytest.approx(selected["map_xy"])
    assert resolved["yaw_rad"] == -.6 and receipt["candidate_id"] == selected["id"]
    # Candidate guidance does not remove explicit long targets or arbitrary headings.
    direct = {"forward_m": 7., "left_m": -2., "yaw_rad": 1.8}
    validate_parameters("navigate_to_stop", direct)
    assert resolve_candidate(direct, options) == (direct, None)
    with pytest.raises(ValueError):
        resolve_candidate({"candidate_id": "old-id", "yaw_rad": 0.}, options)


def test_failure_history_is_reexpressed_after_actual_motion_without_banning_retry():
    history = NavigationHistory()
    feedback = {"verified": False, "factory_state": "path_follow_failed", "failure_source": "factory_controller",
                "goal_map": {"x_m": 1., "y_m": 0., "yaw_rad": 0.},
                "arrival_pose_map": {"x_m": .4, "y_m": 0., "yaw_rad": math.pi / 2}}
    history.record(2, {"capture_ns": 12, "navigation_intent": {"target": "corridor"}}, feedback)
    options = {"candidates": [{"id": "C1", "map_xy": [1., 0.]}]}
    recovery = history.context(2, (.4, 0., math.pi / 2), options)
    residual = recovery["failures"][0]["goal_in_current_body"]
    assert residual["forward_m"] == pytest.approx(0., abs=1e-9)
    assert residual["left_m"] == pytest.approx(-.6)
    assert options["candidates"][0]["nearest_failed_goal"]["distance_m"] == 0.
    assert len(options["candidates"]) == 1
    assert history.context(3, (.4, 0., math.pi / 2), None)["failures"] == []
