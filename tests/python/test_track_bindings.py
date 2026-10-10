"""PSF bindings: moving reference window, mailbox and safe filtering loop.

The C++ side is covered in tests/test_microi_mpc_track.cpp,
tests/test_track_mode.cpp and tests/test_nominal_reference.cpp; here the
Python surface is exercised end to end (MIR source -> submit -> compute_step).
"""

from __future__ import annotations

import microi_mpc as mim
import pytest


@pytest.mark.parametrize(
    "field,value",
    [
        ("look_ahead_time", -0.1),
        ("look_ahead_time", float("nan")),
        ("look_ahead_time", float("inf")),
        ("max_iterations", 0),
    ],
)
def test_runtime_rejects_invalid_mir_configuration(field, value) -> None:
    cfg = mim.MicroiMPCConfig()
    cfg.reference_strategy = mim.ReferenceStrategy.MIR
    setattr(cfg.mir, field, value)
    with pytest.raises(mim.Error, match="MIR reference configuration"):
        mim.MicroiMPC().configure(cfg)


def test_mir_diagnostics_do_not_survive_strategy_change() -> None:
    stream = mim.MicroiMPC()
    cfg = mim.MicroiMPCConfig()
    cfg.reference_strategy = mim.ReferenceStrategy.MIR
    cfg.mir.mode = mim.MirTrackingMode.PREDICTIVE_FAST
    cfg.mir.look_ahead_time = 0.128
    cfg.mir.adaptive_horizon = False
    stream.configure(cfg)
    stream.reset([0.0] * 6)
    stream.update_target([0.1, 0, 0, 0, 0, 0])
    step = stream.compute_step()
    assert step.mir_diagnostics_valid
    assert step.mir_prediction_time_s == pytest.approx(cfg.mir.look_ahead_time)
    for strategy in (
        mim.ReferenceStrategy.REGULATE,
        mim.ReferenceStrategy.EXTERNAL_WINDOW,
    ):
        cfg.reference_strategy = strategy
        stream.configure(cfg)
        stream.reset([0.0] * 6)
        if strategy == mim.ReferenceStrategy.REGULATE:
            stream.update_target([0.0] * 6)
        step = stream.compute_step()
        assert not step.mir_diagnostics_valid
        assert step.mir_prediction_time_s == 0.0
        assert step.mir_segment_duration_s == 0.0


def test_internal_target_tracking_and_solver_name() -> None:
    assert hasattr(mim, "MPCSolver")
    assert not hasattr(mim, "PositionMpc")
    for strategy in (mim.ReferenceStrategy.REGULATE, mim.ReferenceStrategy.MIR):
        cfg = mim.MicroiMPCConfig()
        cfg.reference_strategy = strategy
        assert not hasattr(cfg.mir, "window_frames")
        stream = mim.MicroiMPC()
        stream.configure(cfg)
        stream.reset([0.0] * 6)
        stream.update_target([0.1, 0, 0, 0, 0, 0])
        for _ in range(100):
            step = stream.compute_step()
            assert step.target_sequence == 1
            if strategy == mim.ReferenceStrategy.MIR:
                assert step.seed_command_sequence == step.command_sequence
        assert abs(stream.command_position()[0] - 0.1) < 0.02
        stream.update_target([-0.1, 0, 0, 0, 0, 0])
        assert stream.compute_step().target_sequence == 2


def track_config() -> mim.MicroiMPCConfig:
    dt = 0.016
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = dt
    cfg.mpc.dt = dt
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 100.0
    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    cfg.mpc.max_solver_iterations = 4000
    cfg.mpc.solver_eps_abs = 1e-8
    cfg.mpc.solver_eps_rel = 1e-8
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
    # Nothing has been accepted yet: the default Regulate policy holds.
    assert mpc.reference_policy() == mim.ReferencePolicy.REGULATE

    assert mpc.submit_track_reference(window) == 0

    saw_psf = False
    for _ in range(120):
        step = mpc.compute_step()
        saw_psf = saw_psf or step.reference_policy == mim.ReferencePolicy.PSF

    assert saw_psf
    assert abs(mpc.command_position()[0] - goal[0]) < 0.01
    assert abs(mpc.command_velocity()[0]) < 0.02
    assert mpc.reference_policy() == mim.ReferencePolicy.PSF

    status = mpc.runtime_status()
    assert status.reference_policy == mim.ReferencePolicy.PSF
    assert status.reference_sequence == 7

    diag = mpc.track_reference_diagnostics()
    assert diag.applied > 0
    assert diag.accepted == 1
    assert diag.rejected() == 0


def test_reference_strategy_is_the_only_runtime_selector() -> None:
    """The lower-level QP mode cannot override the runtime strategy."""
    start = [0.0] * 9
    goal = [0.0] * 9
    goal[0] = 0.2
    source = mim.MirNominalSource(mim.get_jbt_c12a_default_limits())
    window = source.plan_to_goal(start, start, start, goal, 1)

    # ExternalWindow alone enables moving references.
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = 0.016
    cfg.mpc.dt = 0.016
    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    assert not hasattr(cfg, "reference_policy")
    assert not hasattr(cfg.track, "enabled")
    mpc = mim.MicroiMPC()
    mpc.configure(cfg)
    mpc.reset(start)
    assert mpc.submit_track_reference(window) == 0

    # The lower-level mode alone does not enable the mailbox.
    cfg2 = mim.MicroiMPCConfig()
    cfg2.control_period = 0.016
    cfg2.mpc.dt = 0.016
    cfg2.mpc.reference_mode = mim.ReferenceMode.PSF
    mpc2 = mim.MicroiMPC()
    mpc2.configure(cfg2)
    mpc2.reset(start)
    assert mpc2.submit_track_reference(window) == int(
        mim.ReferenceRejectReason.TRACK_DISABLED
    )


def test_track_rejects_a_bad_window() -> None:
    mpc = mim.MicroiMPC()
    mpc.configure(track_config())
    mpc.reset([0.0] * 9)

    bad = mim.NominalWindow()
    bad.dt = 0.016
    bad.sequence = 1
    # No samples at all.
    assert mpc.submit_track_reference(bad) == int(mim.ReferenceRejectReason.EMPTY)

    # PSF disabled: the same submission is refused before any validation.
    plain = mim.MicroiMPC()
    plain_cfg = mim.MicroiMPCConfig()
    plain_cfg.control_period = 0.016
    plain_cfg.mpc.dt = 0.016
    plain.configure(plain_cfg)
    assert plain.submit_track_reference(bad) == int(
        mim.ReferenceRejectReason.TRACK_DISABLED
    )
