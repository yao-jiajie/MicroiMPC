"""MirRealtimeSource: MicroiRuckig's realtime signal tracker through the binding.

The window it returns must satisfy the same box / derivative consistency rules
the mailbox enforces, and the tracker must follow a moving target across
cycles.
"""

from __future__ import annotations

import math
import pytest

import microi_mpc as mim


def make_source(dt: float = 0.016, horizon: int = 16) -> mim.MirRealtimeSource:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.dt = dt
    cfg.speed_scale = 1.0
    cfg.horizon = horizon
    return mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)


def test_window_follows_a_moving_target() -> None:
    src = make_source()
    start = [0.0] * 9
    target = list(start)
    target[0] = 0.1
    window = src.track_to(target, start, start, start, start, start, 3)

    assert len(window) == 17
    assert window.dt == 0.016
    assert window.sequence == 3
    assert window.samples[0].position[0] == 0.0
    assert window.samples[-1].position[0] > 0.0

    limit = mim.get_jbt_c12a_default_limits()
    for sample in window.samples:
        for j in range(6):
            assert math.isfinite(sample.position[j])
            assert abs(sample.velocity[j]) <= limit.velocity_max[j] * 1.001
            assert abs(sample.acceleration[j]) <= limit.acceleration_max[j] * 1.001
            assert abs(sample.jerk[j]) <= limit.jerk_max[j] * 1.001


def test_window_steps_are_derivative_consistent() -> None:
    """Mirror the ReferenceValidator Taylor residuals the mailbox applies."""
    src = make_source(horizon=8)
    start = [0.0] * 9
    target = list(start)
    target[1] = 0.15
    window = src.track_to(target, start, start, start, start, start, 1)

    limit = mim.get_jbt_c12a_default_limits()
    scale, floor = 1.5, 1e-12
    for a, b in zip(window.samples[:-1], window.samples[1:]):
        step = b.time_s - a.time_s
        assert step > 0.0
        for j in range(6):
            jm = limit.jerk_max[j]
            expected_q = (
                a.position[j] + a.velocity[j] * step + 0.5 * a.acceleration[j] * step**2
            )
            assert abs(b.position[j] - expected_q) <= scale * jm * step**3 / 6.0 + floor
            expected_v = a.velocity[j] + a.acceleration[j] * step
            assert abs(b.velocity[j] - expected_v) <= scale * jm * step**2 / 2.0 + floor
            assert (
                abs(b.acceleration[j] - a.acceleration[j]) <= scale * jm * step + floor
            )


def test_cycles_warm_start_and_reset() -> None:
    src = make_source()
    start = [0.0] * 9
    for sequence, offset in ((1, 0.05), (2, 0.10), (3, 0.15)):
        target = list(start)
        target[0] = offset
        window = src.track_to(target, start, start, start, start, start, sequence)
        assert len(window) == 17
        assert window.samples[-1].position[0] > 0.0
    src.reset()
    target = list(start)
    target[0] = 0.05
    assert len(src.track_to(target, start, start, start, start, start, 4)) == 17


@pytest.mark.parametrize("horizon", [1, 8, 40])
@pytest.mark.parametrize("goal", [0.0, 0.001, 0.5])
def test_exact_horizon_grid_including_short_trajectories(
    horizon: int, goal: float
) -> None:
    src = make_source(horizon=horizon)
    zero = [0.0] * 6
    target = [goal, 0, 0, 0, 0, 0]
    window = src.track_to(target, zero, zero, zero, zero, zero, 1)
    assert len(window) == horizon + 1
    assert [s.time_s for s in window.samples] == [k * 0.016 for k in range(horizon + 1)]
    if goal == 0.0:
        for state in window.samples:
            assert state.position[0] == 0.0
            assert state.velocity[0] == 0.0
            assert state.acceleration[0] == 0.0


def test_numerically_rest_seed_at_target_is_snapped() -> None:
    """Ruckig's synchronization step fails (P2PStatus::RuckigError) on a
    zero-displacement request whose seed velocity / acceleration are round-off
    sized but nonzero -- the state a QP leaves on an axis resting at its target.
    The seed must be snapped to exact rest at the target instead of failing."""
    src = make_source()
    home = [0.0, 0.6, -1.2, 0.0, 0.6, 0.0]
    zero = [0.0] * 6
    tiny_q = [-4.7861e-15, 0.0, 0.0, 4.7120e-13, 0.0, 5.9343e-17]
    tiny_v = [5.5281e-15, 0.0, 0.0, 1.6736e-12, 0.0, 2.1179e-16]
    tiny_a = [1.6414e-13, 0.0, 0.0, -3.3903e-13, 0.0, 3.0823e-16]
    seed_q = [h + d for h, d in zip(home, tiny_q)]
    window = src.track_to(home, zero, zero, seed_q, tiny_v, tiny_a, 9)
    assert len(window) == 17
    assert list(window.samples[0].position[:6]) == pytest.approx(home, abs=1e-12)
    assert list(window.samples[0].velocity[:6]) == pytest.approx(zero, abs=1e-12)


@pytest.mark.parametrize("horizon", [0, -1])
def test_invalid_horizon_is_rejected(horizon: int) -> None:
    with pytest.raises(ValueError, match="horizon"):
        make_source(horizon=horizon)


def test_realtime_config_has_one_horizon_setting() -> None:
    cfg = mim.MirRealtimeSourceConfig()
    assert cfg.horizon == mim.MpcConfig().horizon
    assert not hasattr(cfg, "max_frames")
    assert not hasattr(cfg, "horizon_frames")


def test_invalid_dt_is_rejected() -> None:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.dt = 0.0
    try:
        mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)
    except ValueError as exc:
        assert "dt" in str(exc)
    else:
        raise AssertionError("MirRealtimeSource accepted dt = 0")


@pytest.mark.parametrize("dt", [0.008, 0.016, 0.032])
def test_fixed_prediction_time_is_independent_of_control_period(dt: float) -> None:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.dt = dt
    cfg.mode = mim.MirTrackingMode.PREDICTIVE_FAST
    cfg.look_ahead_time = 0.032
    cfg.adaptive_horizon = False
    src = mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)
    zero = [0.0] * 6
    q = [0.1, 0, 0, 0, 0, 0]
    v = [0.2, 0, 0, 0, 0, 0]
    a = [0.1, 0, 0, 0, 0, 0]
    src.track_to(q, v, a, zero, zero, zero, 1)
    d = src.diagnostics()
    tau = cfg.look_ahead_time
    assert d["valid"]
    assert d["control_time_step_s"] == dt
    assert d["prediction_time_s"] == pytest.approx(tau)
    assert d["predicted_position"][0] == pytest.approx(0.1 + 0.2 * tau + 0.05 * tau**2)
    assert d["segment_duration_s"] > dt
    src.reset()
    assert not src.diagnostics()["valid"]


def test_mir_defaults_match_new_realtime_api() -> None:
    for cfg in (mim.MirRealtimeSourceConfig(), mim.MirTrackingConfig()):
        assert cfg.mode == mim.MirTrackingMode.PREDICTIVE_OPTIMIZED
        assert cfg.look_ahead_time == 0.1
        assert cfg.adaptive_horizon
        assert cfg.max_iterations == 8
        assert not hasattr(cfg, "look_ahead_cycles")
        assert not hasattr(cfg, "reactiveness")
        assert not hasattr(cfg, "optimized")


@pytest.mark.parametrize(
    "mode",
    [
        mim.MirTrackingMode.DIRECT,
        mim.MirTrackingMode.PREDICTIVE_OPTIMIZED,
        mim.MirTrackingMode.PREDICTIVE,
    ],
)
def test_prediction_modes_and_reset(mode) -> None:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.mode = mode
    src = mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)
    zero = [0.0] * 6
    for sequence in range(1, 4):
        src.track_to(
            [0.1 + 0.002 * sequence, 0, 0, 0, 0, 0],
            [0.125, 0, 0, 0, 0, 0],
            zero,
            zero,
            zero,
            zero,
            sequence,
        )
        diag = src.diagnostics()
        assert diag["valid"]
        assert math.isfinite(diag["prediction_time_s"])
        if mode == mim.MirTrackingMode.DIRECT:
            assert diag["prediction_time_s"] == 0.0
            assert diag["predicted_position"][0] == pytest.approx(
                0.1 + 0.002 * sequence
            )
    src.reset()
    assert not src.diagnostics()["valid"]


@pytest.mark.parametrize("value", [-0.1, math.nan, math.inf])
def test_invalid_look_ahead_time_is_rejected(value: float) -> None:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.look_ahead_time = value
    with pytest.raises(ValueError, match="look_ahead_time"):
        mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)


@pytest.mark.parametrize("value", [0, -1])
def test_invalid_iteration_budget_is_rejected(value: int) -> None:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.max_iterations = value
    with pytest.raises(ValueError, match="max_iterations"):
        mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)
