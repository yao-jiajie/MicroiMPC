"""The RrtPlanner bindings.

The full RRT solve needs MORA and the in-tree cell, so when the scene is not
available these tests skip. Planning semantics (waypoint chain, direct
connect, validation) are covered against the real scene in
`tests/test_rrt_planner.cpp`; here the binding surface is what is exercised.
"""

from __future__ import annotations

import pytest

import microi_mpc as mim

# C12A park pose, outside the machine (constants::kDefaultC12aPark).
PARK = [2.28517646, 1.42961299, -2.49365042, 1.09394666, -0.15733236, -1.56964306]


def scene_dir() -> str:
    """Cell directory, or "" when the in-tree assets are not available."""
    try:
        return mim.resolve_scene_dir()
    except Exception:
        return ""


@pytest.mark.skipif(not scene_dir(), reason="C12A scene not available")
def test_rrt_config_and_plan_bindings() -> None:
    cfg = mim.RrtPlannerConfig()
    assert cfg.expand_step_size_rad > 0.0
    assert cfg.max_time_s > 0.0

    planner = mim.RrtPlanner()
    cfg.safe_distance_m = 0.005
    cfg.number_of_multithreading = 1
    cfg.seed_mode = mim.RrtSeedMode.Fixed
    cfg.random_seed = 2026
    planner.configure(cfg)

    planner.load_scene(scene_dir())

    assert planner.has_scene
    assert planner.has_goal

    plan = planner.plan(PARK)
    assert plan.waypoints_rad.shape[0] >= 2
    assert plan.min_clearance_m >= 0.0
    assert plan.solve_time_ms >= 0.0


def test_rrt_config_rejects_bad_parameters() -> None:
    planner = mim.RrtPlanner()
    cfg = mim.RrtPlannerConfig()
    cfg.expand_step_size_rad = 0.0
    with pytest.raises(RuntimeError):
        planner.configure(cfg)


def test_rrt_plan_requires_scene() -> None:
    planner = mim.RrtPlanner()
    with pytest.raises(RuntimeError):
        planner.plan([0.0] * 6)
