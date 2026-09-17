"""0.3.0 Track bindings: moving reference window, mailbox and mode machine.

The C++ side is covered in tests/test_microi_mpc_track.cpp,
tests/test_track_mode.cpp and tests/test_nominal_reference.cpp; here the
Python surface is exercised end to end (MIR source -> submit -> compute_step).
"""

from __future__ import annotations

import microi_mpc as mim


def track_config() -> mim.MicroiMPCConfig:
    dt = 0.016
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = dt
    cfg.mpc.dt = dt
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 100.0
    cfg.reference_policy = mim.ReferencePolicy.TRACK
    cfg.mpc.max_solver_iterations = 4000
    cfg.mpc.solver_eps_abs = 1e-8
    cfg.mpc.solver_eps_rel = 1e-8
    cfg.track.backup_dt = dt
    return cfg


def test_track_closed_loop_from_a_mir_window() -> None:
    limit = mim.get_jbt_c12a_default_limits()
    source = mim.MirNominalSource(limit)
    start = [0.0] * 9
    goal = [0.0] * 9
    goal[0] = 0.3

    window = source.plan_to_goal(start, start, start, goal, 7)
    assert len(window) > 16
    assert window.sequence == 7
    assert window.dt > 0.0
    assert window.samples[0].position[0] == 0.0

    mpc = mim.MicroiMPC()
    mpc.configure(track_config())
    mpc.reset(start)
    # Nothing has been accepted yet: the default Regulate policy holds, which
    # the compat view still reports as REGULATE.
    assert mpc.reference_policy() == mim.ReferencePolicy.REGULATE
    assert mpc.execution_state() == mim.ExecutionState.HELD
    assert mpc.control_mode() == mim.ControlMode.REGULATE

    assert mpc.submit_track_reference(window) == 0

    saw_track = False
    for _ in range(120):
        step = mpc.compute_step()
        saw_track = saw_track or step.reference_policy == mim.ReferencePolicy.TRACK
        assert step.execution_state in (mim.ExecutionState.FOLLOWING, mim.ExecutionState.DEVIATING)
        assert step.backup_valid

    assert saw_track
    assert abs(mpc.command_position()[0] - goal[0]) < 0.01
    assert abs(mpc.command_velocity()[0]) < 0.02
    assert mpc.reference_policy() == mim.ReferencePolicy.TRACK

    status = mpc.runtime_status()
    assert status.reference_policy == mim.ReferencePolicy.TRACK
    assert status.execution_state in (mim.ExecutionState.FOLLOWING, mim.ExecutionState.DEVIATING)
    assert status.backup_valid
    assert status.reference_sequence == 7

    diag = mpc.track_reference_diagnostics()
    assert diag.applied > 0
    assert diag.accepted == 1
    assert diag.rejected() == 0


def test_legacy_track_switches_still_resolve_track() -> None:
    """Phase C: the old switches keep working; reference_policy is the new knob."""
    start = [0.0] * 9
    goal = [0.0] * 9
    goal[0] = 0.2
    source = mim.MirNominalSource(mim.get_jbt_c12a_default_limits())
    window = source.plan_to_goal(start, start, start, goal, 1)

    # track.enabled alone (mpc.reference_mode left at REGULATE).
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = 0.016
    cfg.mpc.dt = 0.016
    cfg.track.enabled = True
    mpc = mim.MicroiMPC()
    mpc.configure(cfg)
    mpc.reset(start)
    assert mpc.submit_track_reference(window) == 0

    # mpc.reference_mode alone (track.enabled left False).
    cfg2 = mim.MicroiMPCConfig()
    cfg2.control_period = 0.016
    cfg2.mpc.dt = 0.016
    cfg2.mpc.reference_mode = mim.ReferenceMode.TRACK
    mpc2 = mim.MicroiMPC()
    mpc2.configure(cfg2)
    mpc2.reset(start)
    assert mpc2.submit_track_reference(window) == 0


def test_track_rejects_a_bad_window() -> None:
    mpc = mim.MicroiMPC()
    mpc.configure(track_config())
    mpc.reset([0.0] * 9)

    bad = mim.NominalWindow()
    bad.dt = 0.016
    bad.sequence = 1
    # No samples at all.
    assert mpc.submit_track_reference(bad) == int(mim.ReferenceRejectReason.EMPTY)

    # Track disabled: the same submission is refused before any validation.
    plain = mim.MicroiMPC()
    plain_cfg = mim.MicroiMPCConfig()
    plain_cfg.control_period = 0.016
    plain_cfg.mpc.dt = 0.016
    plain.configure(plain_cfg)
    assert plain.submit_track_reference(bad) == int(mim.ReferenceRejectReason.TRACK_DISABLED)
