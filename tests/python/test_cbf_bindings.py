"""The CBF chain through the Python bindings, without a scene on disk.

The geometry layer needs MORA and a scene directory, so what is checked here is
everything downstream of it: rows can be built by hand, put through the
builder, and enforced by the MPC. `example/direct_p2p_cbf.cpp` is the
end-to-end version.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

import microi_mpc as mim

# The QP solves once per playback window, not once per GBT's 1 ms wire sample.
# At this test's 4 ms internal QP period the 16-step horizon is 64 ms, less than the 127 ms a
# jerk-limited stop from this reference needs, so the barrier would be asked
# to do something no admissible trajectory can do. Same as test_cbf_mpc.cpp.
DT = 0.032


def frames_for(seconds: float) -> int:
    """Frames spanning `seconds`, so these tests are written in seconds and keep
    their meaning when the control period changes."""
    return round(seconds / DT)


def wall_on_joint0(h_at_zero: float, q0_now: float) -> mim.CbfRow:
    """A barrier that shrinks as joint 0 advances: h = h_at_zero - q[0]."""
    row = mim.CbfRow()
    row.h = h_at_zero - q0_now
    row.grad = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    row.active = True
    row.link_index = 1
    return row


def test_external_closing_speed_changes_brake_margin() -> None:
    limit = mim.get_jbt_c12a_default_limits()
    cfg = mim.CbfConfig()
    cfg.safety.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.enable_external_motion = True
    builder = mim.CbfConstraintBuilder(cfg, limit)
    estimator = mim.StateEstimator(0.016)
    estimator.reset([0.0] * 6)
    row = wall_on_joint0(0.2, 0.0)
    row.grad = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    row.external_h_dot_m_s = -0.2
    out = builder.finalize(estimator, [row])
    a_n = min(limit.acceleration_max[:6])
    expected = 0.2 - 0.2**2 / (2.0 * a_n)
    assert out[0].h == pytest.approx(expected)
    estimator.set_command_state([0.0] * 6, [-0.1, 0, 0, 0, 0, 0], [0.0] * 6)
    slow_retreat = builder.finalize(estimator, [row])[0]
    assert slow_retreat.h == pytest.approx(0.2 - 0.1**2 / (2 * a_n))


def test_external_motion_switch_is_independent_from_brake_margin() -> None:
    limit = mim.get_jbt_c12a_default_limits()
    cfg = mim.CbfConfig()
    cfg.safety.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.enable_external_motion = False
    builder = mim.CbfConstraintBuilder(cfg, limit)
    estimator = mim.StateEstimator(0.016)
    estimator.reset([0.0] * 6)
    row = wall_on_joint0(0.2, 0.0)
    row.external_h_dot_m_s = -0.2
    assert builder.finalize(estimator, [row])[0].h == pytest.approx(0.2)
    cfg.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
    cfg.decay.margin.brake_margin_knots = mim.KnotSelection.NONE
    cfg.enable_external_motion = True
    builder = mim.CbfConstraintBuilder(cfg, limit)
    assert builder.finalize(estimator, [row])[0].h == pytest.approx(0.2)


def test_receding_external_motion_does_not_charge_margin() -> None:
    limit = mim.get_jbt_c12a_default_limits()
    cfg = mim.CbfConfig()
    cfg.safety.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
    builder = mim.CbfConstraintBuilder(cfg, limit)
    estimator = mim.StateEstimator(0.016)
    estimator.reset([0.0] * 6)
    row = wall_on_joint0(0.2, 0.0)
    row.external_h_dot_m_s = 0.2
    assert builder.finalize(estimator, [row])[0].h == pytest.approx(0.2)


@pytest.mark.parametrize(
    "safety,decay,full",
    [(True, False, False), (False, True, False), (False, True, True)],
)
@pytest.mark.parametrize("horizon", [1, 8])
def test_external_approach_tightens_qp(safety, decay, full, horizon):
    cfg = tracking_config()
    cfg.horizon = horizon
    cbf = enabled_cbf()
    cbf.safety.knots = mim.KnotSelection.ALL if safety else mim.KnotSelection.NONE
    cbf.decay.knots = (
        (mim.KnotSelection.ALL if full else mim.KnotSelection.FIRST)
        if decay
        else mim.KnotSelection.NONE
    )
    cbf.safety.margin.epsilon_m = 0.0
    limits = mim.get_jbt_c12a_default_limits()
    estimator = mim.StateEstimator(DT)
    estimator.reset([0.0] * 6)
    reference = mim.ReferenceBuffer()
    reference.set_reference(np.zeros((horizon + 1, 6)))
    results = []
    for external in (0.0, -0.001):
        row = wall_on_joint0(0.0, 0.0)
        row.external_h_dot_m_s = external
        solver = mim.MPCSolver(cfg, limits, cbf)
        out = solver.compute(estimator, reference, 0, [row])
        if horizon == 1:
            assert out.min_predicted_h == pytest.approx(
                -out.next_command[0] + external * DT, abs=1e-10
            )
        assert np.isfinite(out.min_predicted_h)
        results.append(out.next_command[0])
    assert results[1] < results[0] - 1e-6


def ramp_reference(target: float, span_s: float, ramp_s: float = 1.5) -> np.ndarray:
    frames = frames_for(span_s)
    t = np.arange(frames, dtype=float) * DT
    s = np.where(
        t >= ramp_s, 1.0, 0.5 * (1.0 - np.cos(np.pi * np.clip(t / ramp_s, 0.0, 1.0)))
    )
    q = np.zeros((frames, 6), dtype=float)
    q[:, 0] = target * s
    return q


def tracking_config() -> mim.MpcConfig:
    cfg = mim.MpcConfig()
    cfg.horizon = 16
    cfg.dt = DT
    cfg.weight_tracking = 50.0
    cfg.weight_velocity = 0.05
    cfg.weight_acceleration = 0.01
    # Wall-distance and limiter-correction assertions were tuned on the
    # unregularized, warm-started problem; both defaults changed.
    cfg.weight_jerk = 0.0
    # Same tolerance and slack weights as test_cbf_mpc.cpp: with the default
    # 1e-4 the 200-iteration cap truncates this hard reference and the wall
    # distance is then decided by where ADMM stopped, not by the barrier.
    cfg.solver_eps_abs = 3.0e-5
    cfg.solver_eps_rel = 3.0e-5
    cfg.solver_warm_start = True
    cfg.terminal_weight_factor = 8.0
    return cfg


def enabled_cbf() -> mim.CbfConfig:
    cfg = mim.CbfConfig()
    cfg.enabled = True
    cfg.max_rows = 4
    cfg.safety.hard_knots = mim.KnotSelection.NONE  # explicit soft-barrier fixture
    cfg.safety.margin.growth_per_step_m = 0.0
    cfg.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
    cfg.decay.margin.brake_margin_knots = mim.KnotSelection.NONE
    cfg.constrained_step_stride = 1
    cfg.slack.weight_quadratic = 1.0e5
    cfg.slack.weight_linear = 1.0e3
    return cfg


def push_analytic_state(estimator: mim.StateEstimator, cmd, out: mim.MpcOutput) -> None:
    """Commit the cubic's own end state, mirroring the runtime: JBT consumes
    velocity / acceleration for control only and does not validate them, so
    there is no backward-difference fallback."""
    v0 = np.asarray(estimator.command_velocity())
    a0 = np.asarray(estimator.command_acceleration())
    w = np.asarray(out.next_jerk)
    v_end = v0 + a0 * DT + 0.5 * w * DT * DT
    a_end = a0 + w * DT
    estimator.set_command_state(cmd, v_end, a_end)


def test_config_roundtrip():
    cfg = mim.MicroiMPCConfig()
    assert cfg.cbf.safety.knots == mim.KnotSelection.ALL
    assert cfg.cbf.decay.knots == mim.KnotSelection.FIRST
    cfg.cbf.decay.knots = mim.KnotSelection.ALL
    assert cfg.cbf.decay.knots == mim.KnotSelection.ALL
    cfg.cbf.safety.knots = mim.KnotSelection.NONE
    cfg.cbf.safety.hard_knots = mim.KnotSelection.NONE
    cfg.cbf.decay.knots = mim.KnotSelection.NONE
    assert cfg.cbf.safety.knots == mim.KnotSelection.NONE
    assert cfg.cbf.decay.knots == mim.KnotSelection.NONE
    cfg.cbf.enabled = True
    cfg.cbf.max_rows = 4
    assert cfg.cbf.enabled
    assert cfg.cbf.max_rows == 4


def test_cbf_enabled_without_scene_is_rejected():
    stream = mim.MicroiMPC()
    cfg = mim.MicroiMPCConfig()
    cfg.cbf.enabled = True
    cfg.cbf.max_rows = 4
    stream.configure(cfg)
    stream.reset([0.0] * 6)
    stream.set_goal([0.02] + [0.0] * 5)
    with pytest.raises(RuntimeError, match="loadScene"):
        stream.compute_step()


def test_cbf_row_roundtrips_through_python():
    row = wall_on_joint0(0.05, 0.01)
    assert row.h == pytest.approx(0.04)
    # grad exposes the full JointPosition capacity; only the model dof is used.
    grad = list(row.grad)
    assert len(grad) == mim.constants.MAX_AXES
    assert grad[0] == -1.0
    assert grad[1:] == [0.0] * (mim.constants.MAX_AXES - 1)
    assert "active" in repr(row)


def test_builder_drops_parked_rows():
    limits = mim.get_jbt_c12a_default_limits()
    builder = mim.CbfConstraintBuilder(enabled_cbf(), limits)
    estimator = mim.StateEstimator(DT)
    estimator.reset([0.0] * 6)

    live = wall_on_joint0(0.05, 0.0)
    parked = wall_on_joint0(0.02, 0.0)
    parked.active = False

    kept = builder.finalize(estimator, [live, parked])
    assert len(kept) == 1
    assert kept[0].h == pytest.approx(0.05)


def test_mpc_stops_the_command_at_the_wall():
    limits = mim.get_jbt_c12a_default_limits()
    wall = 0.05

    mpc = mim.MPCSolver(tracking_config(), limits, enabled_cbf())
    builder = mim.CbfConstraintBuilder(enabled_cbf(), limits)
    safety = mim.SafetyLimiter(limits, DT)
    estimator = mim.StateEstimator(DT)
    estimator.reset([0.0] * 6)

    reference = mim.ReferenceBuffer()
    reference.set_reference(ramp_reference(0.4, 2.56))
    assert len(reference) == frames_for(2.56)

    worst_h = 1e30
    for k in range(frames_for(2.0)):
        row = wall_on_joint0(wall, estimator.command_position()[0])
        worst_h = min(worst_h, row.h)
        rows = builder.finalize(estimator, [row])
        out = mpc.compute(estimator, reference, k, rows)
        assert out.solver_success
        cmd = safety.clamp_command(estimator, out.next_command)
        push_analytic_state(estimator, cmd, out)

    # The reference asks for 0.4 rad, eight times past the wall. The barrier is
    # honoured to the solver tolerance rather than exactly, hence -1e-6.
    assert worst_h >= -1e-6
    assert estimator.command_position()[0] == pytest.approx(wall, abs=1e-3)


def test_mpc_without_rows_tracks_straight_through():
    limits = mim.get_jbt_c12a_default_limits()
    mpc = mim.MPCSolver(tracking_config(), limits)
    estimator = mim.StateEstimator(DT)
    estimator.reset([0.0] * 6)

    reference = mim.ReferenceBuffer()
    reference.set_reference(ramp_reference(0.4, 2.56))

    for k in range(frames_for(2.56)):
        out = mpc.compute(estimator, reference, k)
        assert out.active_cbf_rows == 0
        push_analytic_state(estimator, out.next_command, out)

    assert estimator.command_position()[0] == pytest.approx(0.4, abs=1e-4)


def test_mir_plan_csv_matches_usa_l5_header(tmp_path):
    start = [0.0] * 6
    goal = [0.2, 0.0, 0.0, 0.0, 0.0, 0.0]
    path = tmp_path / "plan.csv"
    mim.mir_plan_csv(
        str(path), [start, goal], dt=0.001, speed_scale=0.8, hold_seconds=0.0
    )
    lines = path.read_text().splitlines()
    assert lines[0] == mim.TRAJECTORY_CSV_HEADER
    ref = Path(__file__).resolve().parents[2] / "archive" / "USA_L5_1_1ms.csv"
    if ref.is_file():
        assert lines[0] == ref.read_text().splitlines()[0]
    states = mim.mir_plan_states(
        [start, goal], dt=0.001, speed_scale=0.8, hold_seconds=0.0
    )
    copy = tmp_path / "from_states.csv"
    mim.write_trajectory_csv(str(copy), states)
    assert copy.read_text().splitlines()[0] == mim.TRAJECTORY_CSV_HEADER


def test_mir_plan_shape_and_endpoints():
    start = [0.0] * 6
    goal = [0.3, -0.2, 0.1, 0.0, 0.0, 0.0]
    traj = mim.mir_plan([start, goal], dt=DT, speed_scale=0.5, hold_seconds=0.1)

    assert traj.ndim == 2 and traj.shape[1] == 6
    np.testing.assert_allclose(traj[0], start, atol=1e-9)
    np.testing.assert_allclose(traj[-1], goal, atol=1e-9)

    # Slowing down must stretch the trajectory, not reshape it.
    slower = mim.mir_plan([start, goal], dt=DT, speed_scale=0.25, hold_seconds=0.1)
    assert len(slower) > len(traj)


def test_collision_query_reports_a_missing_scene():
    query = mim.CollisionQuery()
    assert not query.initialized()
    with pytest.raises(RuntimeError):
        query.load_scene("/nonexistent/scene/dir")
