"""MirRealtimeSource: MicroiRuckig's realtime signal tracker through the binding.

The window it returns must satisfy the same box / derivative consistency rules
the mailbox enforces, and the tracker must follow a moving target across
cycles.
"""

from __future__ import annotations

import math

import microi_mpc as mim


def make_source(dt: float = 0.016, max_frames: int = 16) -> mim.MirRealtimeSource:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.dt = dt
    cfg.speed_scale = 1.0
    cfg.max_frames = max_frames
    cfg.look_ahead_cycles = 2
    return mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)


def test_window_follows_a_moving_target() -> None:
    src = make_source()
    start = [0.0] * 9
    target = list(start)
    target[0] = 0.1
    window = src.track_to(target, start, start, start, start, start, 3)

    assert len(window) == 16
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
    src = make_source(max_frames=8)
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
        assert len(window) == 16
        assert window.samples[-1].position[0] > 0.0
    src.reset()
    target = list(start)
    target[0] = 0.05
    assert len(src.track_to(target, start, start, start, start, start, 4)) == 16


def test_invalid_dt_is_rejected() -> None:
    cfg = mim.MirRealtimeSourceConfig()
    cfg.dt = 0.0
    try:
        mim.MirRealtimeSource(mim.get_jbt_c12a_default_limits(), cfg)
    except ValueError as exc:
        assert "dt" in str(exc)
    else:
        raise AssertionError("MirRealtimeSource accepted dt = 0")
