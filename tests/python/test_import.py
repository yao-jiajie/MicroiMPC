"""Basic Python binding tests for microi_mpc (no robot required)."""

from __future__ import annotations

import numpy as np
import pytest

import microi_mpc


def test_version():
    assert microi_mpc.__version__ == "0.5.0"


def test_constants():
    assert microi_mpc.constants.DEFAULT_CONTROL_PERIOD_SECONDS == 0.004
    assert len(microi_mpc.constants.DEFAULT_C12A_PARK) == 6  # C12A scenario dof
    assert microi_mpc.constants.AGILEBOT_AXES == 6  # wire protocol frame
    assert microi_mpc.constants.MAX_AXES == 12
    assert microi_mpc.constants.AGILEBOT_RPC_PORT == 5600
    assert microi_mpc.constants.AGILEBOT_TRAJECTORY_PORT == 5604
    assert microi_mpc.constants.AGILEBOT_FEEDBACK_PORT == 5605
    assert microi_mpc.constants.DEFAULT_C12A_CELL_ID == "machine_2042522135246671872"
    assert not hasattr(microi_mpc.constants, "DEFAULT_C12A_SCENE_DIR")
    assert microi_mpc.constants.C12A_MACHINE_TABLE_DEVICE_ID == "2042523149043503104"
    assert microi_mpc.constants.SELF_COLLISION_SAFE_DISTANCE_M == pytest.approx(0.001)
    assert len(microi_mpc.constants.DEFAULT_C12A_PARK) == 6
    assert len(microi_mpc.constants.DEFAULT_C12A_LOAD_GOAL) == 6


def test_inspect_scene_missing_dir():
    with pytest.raises(RuntimeError, match="config.json"):
        microi_mpc.inspect_scene("/definitely/not/a/scene")


def test_errors_are_typed_and_carry_the_code():
    with pytest.raises(microi_mpc.Error) as err:
        microi_mpc.inspect_scene("/definitely/not/a/scene")
    assert isinstance(err.value, RuntimeError)
    assert err.value.code == 1  # kInvalidArgument
    assert microi_mpc.error_code_to_string(err.value.code) == "kInvalidArgument"
    assert "kInvalidArgument" in str(err.value) and "config.json" in str(err.value)


def test_scene_dir_for_cell():
    path = microi_mpc.scene_dir_for_cell("/tmp/assets", "machine_2042522135246671872")
    assert path.endswith("machine_2042522135246671872")


def test_resolve_scene_dir():
    explicit = microi_mpc.resolve_scene_dir("/tmp/cell")
    assert explicit.endswith("cell")
    joined = microi_mpc.resolve_scene_dir(assets_root="/tmp/assets")
    assert joined.endswith("machine_2042522135246671872")


def test_site_config_has_c12a_identity():
    site = microi_mpc.load_site_config()
    assert site.cell_id == microi_mpc.constants.DEFAULT_C12A_CELL_ID
    assert microi_mpc.default_excluded_devices() == []
    assert microi_mpc.constants.C12A_MACHINE_TABLE_DEVICE_ID == "2042523149043503104"


def test_inspect_default_cell_if_present():
    from pathlib import Path

    scene = Path(microi_mpc.resolve_scene_dir())
    if not (scene / "config.json").is_file():
        pytest.skip("edit config/scene.local.json")
    info = microi_mpc.inspect_scene(str(scene))
    assert info.cell_id == microi_mpc.constants.DEFAULT_C12A_CELL_ID
    assert info.arm_device_id
    assert info.config_path.endswith("config.json")
    assert any(d.role == "arm" for d in info.devices)


def test_unit_helpers():
    assert microi_mpc.deg2rad(180.0) == pytest.approx(np.pi)
    assert microi_mpc.rad2deg(np.pi) == pytest.approx(180.0)


def test_mpc_config():
    mpc = microi_mpc.MpcConfig()
    mpc.horizon = 12
    mpc.weight_tracking = 20.0

    cfg = microi_mpc.MicroiMPCConfig()
    cfg.control_period = 0.004
    cfg.mpc = mpc
    assert cfg.mpc.horizon == 12
    assert cfg.sgr.enabled is True
    cfg.sgr.enabled = False
    assert cfg.sgr.enabled is False


def test_set_goal_and_compute_step():
    stream = microi_mpc.MicroiMPC()
    cfg = microi_mpc.MicroiMPCConfig()
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 50.0
    stream.configure(cfg)
    stream.reset([0.0] * 6)

    stream.set_goal([0.02] + [0.0] * 5)

    out = stream.compute_step()
    assert out.solver_success
    assert out.command_rad[0] > 0.0


def test_compute_step_without_a_goal_is_rejected():
    stream = microi_mpc.MicroiMPC()
    cfg = microi_mpc.MicroiMPCConfig()
    stream.configure(cfg)
    stream.reset([0.0] * 6)
    with pytest.raises(RuntimeError):
        stream.compute_step()


def test_state_estimator():
    dt = microi_mpc.constants.DEFAULT_CONTROL_PERIOD_SECONDS
    est = microi_mpc.StateEstimator(dt)
    est.reset([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    est.push_command([dt, 0.0, 0.0, 0.0, 0.0, 0.0])  # one step of dt -> 1 rad/s
    vel = est.command_velocity()
    assert vel[0] == pytest.approx(1.0)


def test_jbt_c12a_limits():
    limits = microi_mpc.get_jbt_c12a_default_limits()
    # Six active axes; the fixed-size vector carries zero padding to MAX_AXES.
    assert limits.dof == 6
    assert len(limits.position_max) == microi_mpc.constants.MAX_AXES
    assert limits.velocity_max[0] > 0.0


def test_workspace_planner_defaults():
    planner = microi_mpc.WorkspacePlanner()
    assert planner.has_goal()
    assert len(planner.goal()) == 6
    assert planner.goal()[0] == pytest.approx(
        microi_mpc.constants.DEFAULT_C12A_LOAD_GOAL[0]
    )
    cfg = microi_mpc.WorkspacePlannerConfig()
    assert cfg.min_clearance_m == pytest.approx(0.005)
    assert 0.0 < cfg.speed_scale_min <= cfg.speed_scale_max <= 1.0


def test_regulate_setpoint_clips_a_far_goal():
    q = [0.0] * 6
    v = [0.0] * 6
    goal = [2.0] + [0.0] * 5
    q_s = microi_mpc.regulate_setpoint(q, v, goal, horizon_s=0.064)
    assert 0.0 < q_s[0] < 0.02
    reach = microi_mpc.rest_reachable_interval(0.0, 2.0, 6.0, 60.0, 0.064)
    assert reach.can_stop
    assert q_s[0] == pytest.approx(reach.hi)


def test_regulate_setpoint_holds_when_rest_set_is_on_the_wrong_side():
    limit = microi_mpc.get_jbt_c12a_default_limits()
    speed = 0.2
    limit.velocity_max = [x * speed for x in limit.velocity_max]
    limit.acceleration_max = [x * speed for x in limit.acceleration_max]
    limit.jerk_max = [x * speed for x in limit.jerk_max]
    q = [0.0] * 6
    v = [0.0] * 6
    goal = [0.0] * 6
    q[1] = 0.9304
    v[1] = 0.1342
    goal[1] = 0.929613
    q_s = microi_mpc.regulate_setpoint(q, v, goal, limit, horizon_s=0.128)
    assert q_s[1] == pytest.approx(q[1])


def test_config_and_set_goal():
    stream_cfg = microi_mpc.MicroiMPCConfig()
    stream = microi_mpc.MicroiMPC()
    stream.configure(stream_cfg)
    stream.set_goal(list(microi_mpc.constants.DEFAULT_C12A_LOAD_GOAL))
    assert stream.has_goal()
