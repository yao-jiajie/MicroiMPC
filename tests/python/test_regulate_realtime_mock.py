"""C++ RealtimeLoop + RecordingTransport. No sockets, no Python wire."""

from __future__ import annotations

import numpy as np
import pytest

import microi_mpc as mim

DT = mim.constants.DEFAULT_CONTROL_PERIOD_SECONDS


def _regulate_stream(start, goal, *, speed: float = 0.1) -> mim.MicroiMPC:
    stream = mim.MicroiMPC()
    limit = mim.get_jbt_c12a_default_limits()
    limit.velocity_max = np.asarray(limit.velocity_max, dtype=float) * speed
    limit.acceleration_max = np.asarray(limit.acceleration_max, dtype=float) * speed
    limit.jerk_max = np.asarray(limit.jerk_max, dtype=float) * speed
    stream.set_joint_limit(limit)
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = DT
    cfg.mpc.dt = DT
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 50.0
    cfg.mpc.polish = False
    cfg.cbf.enabled = False
    stream.configure(cfg)
    stream.reset(start)
    stream.set_goal(goal)
    return stream


def _loop_cfg(*, steps: int, check_settle: bool) -> mim.RealtimeLoopConfig:
    cfg = mim.RealtimeLoopConfig()
    cfg.sleep = False
    cfg.use_feedback = False
    cfg.handshake_hold = True
    cfg.check_settle = check_settle
    cfg.max_duration_s = max(1, steps) * DT
    return cfg


def test_handshake_is_the_start_command():
    start = np.array(mim.constants.DEFAULT_C12A_PARK, dtype=float)
    goal = start.copy()
    goal[0] += mim.deg2rad(2.0)
    stream = _regulate_stream(start, goal)
    bus = mim.RecordingTransport()
    result = mim.RealtimeLoop().run(stream, bus, _loop_cfg(steps=20, check_settle=True))
    sent = np.asarray(bus.sent_positions())
    assert sent.shape[1] == 6
    assert sent[0] == pytest.approx(start, abs=1e-12)
    assert list(bus.sent_seqs())[0] == 0
    assert bus.stops >= 1
    assert result.steps >= 1


def test_send_failure_raises_and_records_nothing():
    start = np.zeros(6)
    stream = _regulate_stream(start, start)
    bus = mim.RecordingTransport()
    bus.fail_send = True
    runner = mim.RealtimeLoop()
    with pytest.raises(RuntimeError, match="send failed"):
        runner.run(stream, bus, _loop_cfg(steps=10, check_settle=False))
    assert list(bus.sent_seqs()) == []
    assert len(np.asarray(runner.sent_positions())) == 0
    assert bus.stops >= 1


def test_ack_loss_raises_and_does_not_retransmit():
    start = np.zeros(6)
    goal = start.copy()
    goal[0] = 0.02
    stream = _regulate_stream(start, goal)
    bus = mim.RecordingTransport()
    bus.fail_ack_at = 1
    with pytest.raises(RuntimeError, match="ACK lost"):
        mim.RealtimeLoop().run(stream, bus, _loop_cfg(steps=10, check_settle=False))
    # handshake seq 0, then seq 1 is sent before waitAck fails; no seq 2
    assert list(bus.sent_seqs()) == [0, 1]
    assert bus.stops >= 1


def test_loop_keeps_sent_after_ack_loss():
    start = np.zeros(6)
    goal = start.copy()
    goal[0] = 0.02
    stream = _regulate_stream(start, goal)
    bus = mim.RecordingTransport()
    bus.fail_ack_at = 1
    runner = mim.RealtimeLoop()
    with pytest.raises(RuntimeError, match="ACK lost"):
        runner.run(stream, bus, _loop_cfg(steps=10, check_settle=False))
    sent = np.asarray(runner.sent_positions())
    assert sent.ndim == 2 and len(sent) >= 2
    np.testing.assert_allclose(sent[0], start, atol=1e-12)


def test_dry_run_hits_max_duration():
    start = np.array(mim.constants.DEFAULT_C12A_PARK, dtype=float)
    goal = start.copy()
    stream = _regulate_stream(start, goal)
    bus = mim.RecordingTransport()
    result = mim.RealtimeLoop().run(
        stream, bus, _loop_cfg(steps=15, check_settle=False)
    )
    assert result.steps == 15
    assert result.message == "max_duration"
    assert bus.stops == 1
    # handshake + one command per step
    assert len(bus.sent_seqs()) == 16


N_POINTS = mim.constants.AGILEBOT_POINTS_PER_SEGMENT
SAMPLE_DT = mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS
SEGMENT_DT = mim.constants.AGILEBOT_SEGMENT_PERIOD_SECONDS


def _batch_stream(start, goal) -> mim.MicroiMPC:
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = SEGMENT_DT
    cfg.mpc.dt = cfg.control_period
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 50.0
    cfg.mpc.polish = False
    cfg.cbf.enabled = False
    stream = mim.MicroiMPC()
    stream.set_joint_limit(mim.get_jbt_c12a_default_limits())
    stream.configure(cfg)
    stream.reset(start)
    stream.set_goal(goal)
    return stream


def _batch_loop(*, segments: int, check_settle: bool) -> mim.RealtimeLoopConfig:
    loop = mim.RealtimeLoopConfig()
    loop.sleep = False
    loop.use_feedback = False
    loop.check_settle = check_settle
    loop.max_duration_s = max(1, segments) * SEGMENT_DT
    loop.points_per_segment = N_POINTS
    loop.sample_period_s = SAMPLE_DT
    loop.period_s = SEGMENT_DT
    return loop


def test_sixteen_point_segment_keeps_one_seq():
    start = np.array(mim.constants.DEFAULT_C12A_PARK, dtype=float)
    goal = start.copy()
    goal[0] += mim.deg2rad(2.0)
    stream = _batch_stream(start, goal)

    bus = mim.RecordingTransport()
    result = mim.RealtimeLoop().run(
        stream, bus, _batch_loop(segments=1, check_settle=False)
    )
    assert result.steps == 1
    assert list(bus.sent_seqs()) == [0] * N_POINTS + [1] * N_POINTS
    # Handshake plus one QP window, each a single TCP segment.
    assert list(bus.segment_sizes) == [N_POINTS, N_POINTS]
    sent = np.asarray(bus.sent_positions())
    assert sent.shape == (2 * N_POINTS, 6)
    assert sent[0] == pytest.approx(start, abs=1e-12)
    # time_from_start is the global 1 ms sample index, not wall elapsed.
    expected = np.arange(2 * N_POINTS) * SAMPLE_DT
    assert np.asarray(bus.sent_times()) == pytest.approx(expected, abs=1e-12)


def test_batch_mode_requires_the_handshake():
    start = np.zeros(6)
    stream = _batch_stream(start, start)
    loop = _batch_loop(segments=1, check_settle=False)
    loop.handshake_hold = False
    bus = mim.RecordingTransport()
    with pytest.raises(RuntimeError, match="handshake_hold"):
        mim.RealtimeLoop().run(stream, bus, loop)
    assert list(bus.sent_seqs()) == []


def test_batch_state_is_mirs_own_and_lands_in_the_estimator():
    start = np.zeros(6)
    goal = start.copy()
    goal[0] = 0.6
    stream = _batch_stream(start, goal)
    bus = mim.RecordingTransport()
    result = mim.RealtimeLoop().run(
        stream, bus, _batch_loop(segments=3, check_settle=False)
    )
    assert result.steps == 3

    q = np.asarray(bus.sent_positions())
    v = np.asarray(bus.sent_velocities())
    a = np.asarray(bus.sent_accelerations())
    # Backward differencing lags the true derivative, so the wire fields must
    # not simply reproduce it.
    fd = np.diff(q[N_POINTS:, 0]) / SAMPLE_DT
    assert np.max(np.abs(v[N_POINTS + 1 :, 0] - fd)) > 1e-6
    assert np.max(np.abs(v[:, 0])) > 1e-4

    # The last sample actually sent is the only state the next window may
    # start from.
    assert np.asarray(stream.command_position())[:6] == pytest.approx(q[-1], abs=1e-12)
    assert np.asarray(stream.command_velocity())[:6] == pytest.approx(v[-1], abs=1e-9)
    assert np.asarray(stream.command_acceleration())[:6] == pytest.approx(
        a[-1], abs=1e-6
    )
    assert result.max_limit_ratio <= 1.0 + 1e-9
    assert result.max_work_ms > 0.0


def test_failed_ack_rolls_the_command_state_back():
    start = np.zeros(6)
    start[0] = 0.05
    goal = start.copy()
    goal[0] = 0.4
    stream = _batch_stream(start, goal)
    bus = mim.RecordingTransport()
    bus.fail_ack_at = 1
    with pytest.raises(RuntimeError, match="ACK lost"):
        mim.RealtimeLoop().run(stream, bus, _batch_loop(segments=4, check_settle=False))

    # compute_step pushed its guide target before the failure; leaving it behind
    # would plan the next window from a point the arm never got.
    assert np.asarray(stream.command_position())[:6] == pytest.approx(start, abs=1e-12)
    assert np.asarray(stream.command_velocity())[:6] == pytest.approx(
        np.zeros(6), abs=1e-12
    )
    assert bus.stops >= 1


def test_work_budget_overrun_stops_the_loop():
    start = np.zeros(6)
    goal = start.copy()
    goal[0] = 0.6
    stream = _batch_stream(start, goal)
    loop = _batch_loop(segments=4, check_settle=False)
    loop.segment_wall_budget_s = 1e-9
    loop.max_consecutive_overruns = 0
    bus = mim.RecordingTransport()
    with pytest.raises(RuntimeError, match="budget"):
        mim.RealtimeLoop().run(stream, bus, loop)
    assert bus.stops >= 1


def test_last_fragment_is_not_acknowledged():
    start = np.array(mim.constants.DEFAULT_C12A_PARK, dtype=float)
    goal = start.copy()
    goal[0] += mim.deg2rad(0.1)
    stream = _batch_stream(start, goal)
    bus = mim.RecordingTransport()
    loop = _batch_loop(segments=200, check_settle=True)
    result = mim.RealtimeLoop().run(stream, bus, loop)
    assert result.settled

    flags = list(bus.last_fragments())
    assert flags[-1] is True
    assert not any(flags[:-N_POINTS])
    assert list(bus.sent_seqs())[-1] not in list(bus.acks)
    # Settling is not a fault, so no 二类停止 goes out.
    assert bus.stops == 0


def test_segment_diagnostics_reach_python():
    start = np.zeros(6)
    goal = start.copy()
    goal[0] = 0.6
    stream = _batch_stream(start, goal)
    traces = []
    loop = _batch_loop(segments=3, check_settle=False)
    loop.on_segment = traces.append
    bus = mim.RecordingTransport()
    result = mim.RealtimeLoop().run(stream, bus, loop)

    assert len(traces) == result.steps
    seqs = [d.seq for d in traces]
    assert seqs == list(range(1, result.steps + 1))
    for d in traces:
        assert d.points == N_POINTS
        assert d.last_time_s - d.first_time_s == pytest.approx(
            (N_POINTS - 1) * SAMPLE_DT, abs=1e-12
        )
        assert d.max_limit_ratio <= 1.0 + 1e-9
        assert d.work_ms >= 0.0
        assert np.isinf(d.min_barrier_h)
    loop.on_segment = None
    assert loop.on_segment is False


def test_sequential_goal_callbacks_observe_committed_state():
    start = np.zeros(6)
    stream = _batch_stream(start, start)
    bus = mim.RecordingTransport()
    runner = mim.RealtimeLoop()
    loop = _batch_loop(segments=20, check_settle=True)
    loop.settle_velocity_rad_s = 2e-4
    loop.settle_acceleration_rad_s2 = 1e-3
    loop.settle_cycles = 3
    reached = []
    loop.is_final_goal = lambda: len(reached) == 1

    def accepted(diag):
        np.testing.assert_allclose(stream.command_position()[:6], bus.sent_positions()[-1], atol=1e-12)
        if diag.goal_settled:
            reached.append(diag.seq)
            if len(reached) == 1:
                stream.update_target(start)

    loop.on_segment = accepted
    result = runner.run(stream, bus, loop)
    assert result.settled and reached == [3, 6]
    assert len(runner.diagnostics) == 6
    assert runner.diagnostics[-1].cycle_ms >= runner.diagnostics[-1].ack_ms
    assert result.max_cycle_ms >= result.max_work_ms


def test_python_callback_failure_stops_the_cpp_loop():
    stream = _batch_stream(np.zeros(6), np.zeros(6))
    bus = mim.RecordingTransport()
    loop = _batch_loop(segments=10, check_settle=False)

    def failing(diag):
        raise ValueError('test callback failure')

    loop.on_segment = failing
    with pytest.raises(RuntimeError, match='test callback failure'):
        mim.RealtimeLoop().run(stream, bus, loop)
    assert bus.stops >= 1


def test_mir_plan_states_returns_mirs_own_derivatives():
    states = mim.mir_plan_states(
        [np.zeros(6).tolist(), (np.eye(6)[0] * 0.4).tolist()],
        dt=SAMPLE_DT,
        speed_scale=1.0,
        hold_seconds=0.0,
    )
    q = states["position"]
    v = states["velocity"]
    t = states["time_s"]
    assert q.shape == v.shape
    assert len(t) == len(q)
    assert v[0] == pytest.approx(np.zeros(6), abs=1e-12)
    assert v[-1] == pytest.approx(np.zeros(6), abs=1e-6)
    assert q[-1, 0] == pytest.approx(0.4, abs=1e-6)
    fd = np.diff(q[:, 0]) / SAMPLE_DT
    assert np.max(np.abs(v[1:, 0] - fd)) > 1e-6


def test_minimum_duration_stretches_a_short_hop():
    # The hop has to be one MIR finishes inside a window on its own, or there
    # is nothing to stretch. A jerk-limited rest-to-rest displacement grows as
    # the cube of the duration, so shortening SEGMENT_DT by k needs the hop
    # shrunk by k^3: 1e-6 rad runs ~8 ms against the 16 ms window.
    hop = [np.zeros(6).tolist(), (np.eye(6)[0] * 1e-6).tolist()]
    quick = mim.mir_plan_states(hop, dt=SAMPLE_DT, speed_scale=1.0, hold_seconds=0.0)
    assert quick["time_s"][-1] < SEGMENT_DT

    filled = mim.mir_plan_states(
        hop,
        dt=SAMPLE_DT,
        speed_scale=1.0,
        hold_seconds=0.0,
        minimum_duration_s=SEGMENT_DT,
    )
    assert filled["time_s"][-1] >= SEGMENT_DT - 1e-9
    assert filled["position"][-1, 0] == pytest.approx(1e-6, abs=1e-9)


def _warmup(stream, start, goal, steps: int = 8) -> None:
    for _ in range(steps):
        stream.compute_step()
    stream.reset(start)
    stream.set_goal(goal)
    stream.compute_step()
    stream.reset(start)
    stream.set_goal(goal)


def test_two_warmed_batch_runs_match():
    """Two independent dry-runs of the cabinet configuration must emit the same 1 ms command."""
    start = np.array(mim.constants.DEFAULT_C12A_PARK, dtype=float)
    goal = start.copy()
    goal[0] += mim.deg2rad(2.0)

    def once():
        stream = _batch_stream(start, goal)
        _warmup(stream, start, goal)
        bus = mim.RecordingTransport()
        result = mim.RealtimeLoop().run(
            stream, bus, _batch_loop(segments=80, check_settle=True)
        )
        return (
            result,
            np.asarray(bus.sent_positions()),
            np.asarray(bus.sent_velocities()),
            np.asarray(bus.sent_accelerations()),
        )

    r1, q1, v1, a1 = once()
    r2, q2, v2, a2 = once()
    assert r1.settled and r2.settled
    assert q1.shape == q2.shape
    assert q1 == pytest.approx(q2, abs=1e-12)
    assert v1 == pytest.approx(v2, abs=1e-12)
    assert a1 == pytest.approx(a2, abs=1e-12)


def test_client_config_defaults_are_the_c_plus_ports():
    cfg = mim.AgilebotClientConfig()
    assert cfg.rpc_port == mim.constants.AGILEBOT_RPC_PORT
    assert cfg.tcp_port == mim.constants.AGILEBOT_TRAJECTORY_PORT
    assert cfg.udp_port == mim.constants.AGILEBOT_FEEDBACK_PORT
    assert cfg.use_rpc is False
    client = mim.AgilebotRealtimeClient(cfg)
    assert not client.connected()
    assert isinstance(client, mim.RealtimeTransport)
    assert isinstance(mim.RecordingTransport(), mim.RealtimeTransport)
