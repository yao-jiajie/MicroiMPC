"""Native solver selection, configuration boundaries and prepare/commit behavior."""

import pytest

import microi_mpc as mim


def native_config():
    cfg = mim.MicroiMPCConfig()
    cfg.mpc.qp_backend = mim.QpBackend.HPIPM
    cfg.mpc.horizon = 4
    return cfg


def test_nonlinear_restoration_is_opt_in_and_requires_a_projection_budget():
    cfg = native_config()
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    p = cfg.cbf.prediction
    assert p.nonlinear_restoration_steps == 0
    assert p.restoration_cost_increase_fraction == 0
    p.nonlinear_restoration_steps = 4
    p.restoration_cost_increase_fraction = .05
    with pytest.raises(mim.Error, match="prediction geometry"):
        mim.MicroiMPC().configure(cfg)
    p.correction_projection_iterations = 64
    mim.MicroiMPC().configure(cfg)
    for value in (-.01, .11, float("nan"), float("inf")):
        p.restoration_cost_increase_fraction = value
        with pytest.raises(mim.Error, match="prediction geometry"):
            mim.MicroiMPC().configure(cfg)


def test_normal_prepare_exposes_inactive_nonlinear_restoration_diagnostics():
    stream = mim.MicroiMPC()
    stream.configure(native_config())
    stream.reset([0.0] * 6)
    stream.set_goal([0.01] + [0.0] * 5)
    result = stream.prepare_step()
    assert result.nonlinear_restorations == 0
    assert result.nonlinear_recovery_active is False
    assert result.recovery_accepted_without_descent is False


def test_open_loop_recovery_options_are_explicit_and_bounded():
    cfg = native_config()
    assert cfg.mpc.hpipm_riccati_metric is False
    assert cfg.mpc.hpipm_seed_repair_iterations == 0
    assert cfg.mpc.hpipm_primal_check_interval == 0
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.accept_primal_feasible_qp = True
    cfg.mpc.max_solver_iterations = 8
    cfg.mpc.hpipm_primal_check_after = 2
    cfg.mpc.hpipm_primal_check_interval = 2
    cfg.mpc.hpipm_primal_polish_iterations = 32
    cfg.mpc.hpipm_seed_repair_iterations = 8
    cfg.mpc.hpipm_riccati_metric = True
    mim.MicroiMPC().configure(cfg)
    cfg.mpc.hpipm_seed_repair_iterations = 9
    with pytest.raises(mim.Error, match="seed repair"):
        mim.MicroiMPC().configure(cfg)
    cfg.mpc.hpipm_seed_repair_iterations = 8
    cfg.mpc.hpipm_primal_check_interval = 8
    with pytest.raises(mim.Error, match="repeated checkpoints"):
        mim.MicroiMPC().configure(cfg)


def test_native_prepare_preserves_command_and_compute_commits():
    stream = mim.MicroiMPC()
    stream.configure(native_config())
    stream.reset([0.0] * 6)
    stream.set_goal([0.01] + [0.0] * 5)
    before = stream.command_position()
    candidate = stream.prepare_step()
    assert candidate.solver_success and candidate.solver_converged
    assert candidate.reused_feasible_seed is False
    assert candidate.command_rad[0] > 0
    assert stream.command_position() == before
    accepted = stream.compute_step()
    assert stream.command_position() == pytest.approx(accepted.command_rad)
    assert accepted.max_slack == 0


@pytest.mark.parametrize("backend", [mim.QpBackend.PIQP, mim.QpBackend.HPIPM])
def test_geometry_policy_and_backend_must_be_selected_together(backend):
    cfg = native_config()
    cfg.mpc.qp_backend = backend
    cfg.cbf.enabled = True
    cfg.cbf.prediction.enabled = backend == mim.QpBackend.PIQP
    with pytest.raises(mim.Error, match="HPIPM|prediction"):
        mim.MicroiMPC().configure(cfg)


@pytest.mark.parametrize("budget", [0.0, 1e-12])
def test_expired_geometry_budget_never_commits(budget):
    cfg = native_config()
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.wall_budget_s = budget
    stream = mim.MicroiMPC()
    stream.configure(cfg)
    stream.reset([0.0] * 6)
    stream.set_goal([0.01] + [0.0] * 5)
    before = stream.command_position()
    with pytest.raises(mim.Error, match="budget|deadline"):
        stream.prepare_step(1e-12)
    assert stream.command_position() == before


def test_invalid_geometry_tolerance_rejects_configuration():
    cfg = native_config()
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.tolerance_m = 0.001
    with pytest.raises(mim.Error, match="prediction geometry"):
        mim.MicroiMPC().configure(cfg)


@pytest.mark.parametrize("activation", [0.01, float("nan")])
def test_query_range_must_cover_safety_distance(activation):
    cfg = native_config()
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.collision.safe_distance_m = 0.042
    cfg.collision.activation_distance_m = activation
    with pytest.raises(mim.Error, match="activation range"):
        mim.MicroiMPC().configure(cfg)


def test_prediction_acceleration_options_are_explicit_and_default_off():
    cfg = native_config()
    assert cfg.cbf.prediction.early_accept is False
    assert cfg.cbf.prediction.compact_qp is False
    cfg.cbf.prediction.early_accept = True
    cfg.cbf.prediction.compact_qp = True
    assert cfg.cbf.prediction.early_accept is True
    assert cfg.cbf.prediction.compact_qp is True


def test_hard_recovery_defaults_and_radius_validation():
    cfg = native_config()
    assert cfg.cbf.prediction.feasibility_recovery is False
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.feasibility_recovery = True
    cfg.cbf.prediction.restoration_trust_region_rad = 0.01
    with pytest.raises(mim.Error, match="prediction geometry"):
        mim.MicroiMPC().configure(cfg)


def test_native_solver_acceleration_options_and_validation():
    cfg = native_config()
    assert cfg.mpc.hpipm_riccati_algorithm == -1
    assert cfg.mpc.hpipm_condensed_horizon == 0
    assert cfg.mpc.hpipm_dual_warm_start is False
    cfg.mpc.hpipm_riccati_algorithm = 0
    cfg.mpc.hpipm_condensed_horizon = 2
    cfg.mpc.hpipm_dual_warm_start = True
    mim.MicroiMPC().configure(cfg)
    cfg.mpc.hpipm_condensed_horizon = cfg.mpc.horizon + 1
    with pytest.raises(mim.Error, match="HPIPM algorithm configuration"):
        mim.MicroiMPC().configure(cfg)


def test_acceleration_options_are_explicit_and_default_off():
    cfg = mim.MpcConfig()
    for field in ("hpipm_hot_start", "hpipm_state_scaling", "hpipm_reachable_screening",
                  "hpipm_constraint_generation", "hpipm_optimality_screening", "hpipm_reference_row_hint",
                  "hpipm_lqr_row_hint"):
        assert getattr(cfg, field) is False
        setattr(cfg, field, True)
        assert getattr(cfg, field) is True


def test_constraint_generation_requires_compact_prediction():
    cfg = mim.MicroiMPCConfig()
    cfg.mpc.qp_backend = mim.QpBackend.HPIPM
    cfg.mpc.hpipm_constraint_generation = True
    with pytest.raises(mim.Error, match="compact prediction"):
        mim.MicroiMPC().configure(cfg)


def test_reference_hint_requires_verified_constraint_generation():
    cfg = mim.MicroiMPCConfig()
    cfg.mpc.qp_backend = mim.QpBackend.HPIPM
    cfg.mpc.hpipm_reference_row_hint = True
    with pytest.raises(mim.Error, match="reference row hint requires constraint generation"):
        mim.MicroiMPC().configure(cfg)


def test_quadratic_hint_requires_verified_constraint_generation():
    cfg = native_config()
    cfg.mpc.hpipm_lqr_row_hint = True
    with pytest.raises(mim.Error, match="LQR row hint requires constraint generation"):
        mim.MicroiMPC().configure(cfg)


def test_initialization_options_preserve_defaults_and_validate():
    cfg = native_config()
    assert cfg.mpc.hpipm_mu0 == 0
    assert cfg.mpc.hpipm_split_step == -1
    cfg.mpc.hpipm_mu0 = .1
    cfg.mpc.hpipm_split_step = 1
    mim.MicroiMPC().configure(cfg)
    cfg.mpc.hpipm_mu0 = float("nan")
    with pytest.raises(mim.Error, match="HPIPM initialization"):
        mim.MicroiMPC().configure(cfg)


def test_acceleration_cost_shift_is_opt_in_and_validated():
    cfg = native_config()
    assert cfg.mpc.hpipm_acceleration_cost_shift == 0
    cfg.mpc.hpipm_acceleration_cost_shift = .5
    mim.MicroiMPC().configure(cfg)
    for invalid in (-.01, 1., float("nan"), float("inf")):
        cfg.mpc.hpipm_acceleration_cost_shift = invalid
        with pytest.raises(mim.Error, match="acceleration cost shift"):
            mim.MicroiMPC().configure(cfg)


def test_environment_clearance_schedule_default_and_validation():
    cfg = mim.MicroiMPCConfig()
    assert cfg.cbf.prediction.environment_clearance_reduction_m == 0.0
    assert cfg.cbf.prediction.environment_clearance_full_steps == 1
    cfg.mpc.qp_backend = mim.QpBackend.HPIPM
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.collision.safe_distance_m = .030
    for invalid in (-1.0, .031, float("nan")):
        cfg.cbf.prediction.environment_clearance_reduction_m = invalid
        with pytest.raises(mim.Error):
            mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.environment_clearance_reduction_m = .010
    mim.MicroiMPC().configure(cfg)


def test_clearance_schedule_rejects_invalid_full_steps():
    cfg = native_config()
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    for invalid in (0, -1, cfg.mpc.horizon + 1):
        cfg.cbf.prediction.environment_clearance_full_steps = invalid
        with pytest.raises(mim.Error, match="prediction geometry"):
            mim.MicroiMPC().configure(cfg)


def test_feasible_seed_reuse_is_explicit_and_requires_one_qp_iteration():
    cfg = native_config()
    assert cfg.cbf.prediction.reuse_feasible_seed is False
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.reuse_feasible_seed = True
    with pytest.raises(mim.Error, match="prediction geometry"):
        mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.max_iterations = 1
    mim.MicroiMPC().configure(cfg)


def test_terminal_rest_is_explicit_and_requires_sufficient_horizon():
    cfg = native_config()
    assert cfg.cbf.prediction.terminal_rest is False
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.terminal_rest = True
    cfg.mpc.horizon = 2
    with pytest.raises(mim.Error, match="prediction geometry"):
        mim.MicroiMPC().configure(cfg)
    cfg.mpc.horizon = 6
    mim.MicroiMPC().configure(cfg)


def test_capped_primal_acceptance_is_explicit():
    cfg = native_config()
    assert cfg.cbf.prediction.accept_primal_feasible_qp is False
    cfg.cbf.prediction.accept_primal_feasible_qp = True
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    mim.MicroiMPC().configure(cfg)


def test_seed_tail_repair_requires_explicit_one_qp_policy():
    cfg = native_config()
    assert cfg.cbf.prediction.seed_tail_steps == 0
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.seed_tail_steps = 2
    with pytest.raises(mim.Error, match="prediction geometry"):
        mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.reuse_feasible_seed = True
    cfg.cbf.prediction.max_iterations = 1
    mim.MicroiMPC().configure(cfg)


def test_speed_preset_is_explicit():
    cfg = native_config()
    assert cfg.mpc.hpipm_speed_mode is False
    cfg.mpc.hpipm_speed_mode = True
    mim.MicroiMPC().configure(cfg)


def test_scp_hot_start_requires_prediction_and_matched_duals():
    cfg = native_config()
    assert cfg.mpc.hpipm_scp_hot_start is False
    cfg.mpc.hpipm_scp_hot_start = True
    with pytest.raises(mim.Error, match="SCP hot start"):
        mim.MicroiMPC().configure(cfg)
    cfg.mpc.hpipm_dual_warm_start = True
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    mim.MicroiMPC().configure(cfg)
    assert cfg.mpc.hpipm_scp_hot_start_max_violation == 1e-3
    for invalid in (-1, float('nan'), float('inf')):
        cfg.mpc.hpipm_scp_hot_start_max_violation = invalid
        with pytest.raises(mim.Error, match="seed threshold"):
            mim.MicroiMPC().configure(cfg)


def test_primal_polish_requires_explicit_capped_recovery():
    cfg = native_config()
    assert cfg.mpc.hpipm_primal_polish_iterations == 0
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.mpc.hpipm_primal_polish_iterations = 32
    with pytest.raises(mim.Error, match="primal polish"):
        mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.accept_primal_feasible_qp = True
    mim.MicroiMPC().configure(cfg)
    for invalid in (-1,257):
        cfg.mpc.hpipm_primal_polish_iterations = invalid
        with pytest.raises(mim.Error, match="primal polish"):
            mim.MicroiMPC().configure(cfg)


def test_capped_hessian_repair_requires_bounded_recovery():
    cfg = native_config()
    assert cfg.mpc.hpipm_capped_hessian_repair is False
    cfg.mpc.hpipm_capped_hessian_repair = True
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.cbf.prediction.accept_primal_feasible_qp = True
    with pytest.raises(mim.Error, match="Hessian repair"):
        mim.MicroiMPC().configure(cfg)
    cfg.mpc.hpipm_primal_polish_iterations = 32
    mim.MicroiMPC().configure(cfg)


def test_inset_tolerance_requires_capped_recovery_and_is_bounded():
    cfg = native_config()
    assert cfg.mpc.hpipm_inset_tolerance_fraction == 0
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = True
    cfg.mpc.hpipm_inset_tolerance_fraction = .1
    with pytest.raises(mim.Error, match="inset tolerance"):
        mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.accept_primal_feasible_qp = True
    mim.MicroiMPC().configure(cfg)
    assert hasattr(mim.ControlStepResult, 'inset_bound_violation')
    for invalid in (-.1,1.1,float('nan'),float('inf')):
        cfg.mpc.hpipm_inset_tolerance_fraction = invalid
        with pytest.raises(mim.Error, match="inset tolerance"):
            mim.MicroiMPC().configure(cfg)


def test_affine_geometry_backoff_is_explicit_and_requires_prediction():
    cfg=native_config()
    assert cfg.mpc.hpipm_geometry_backoff_m == 0
    cfg.mpc.hpipm_geometry_backoff_m = .00005
    with pytest.raises(mim.Error,match='geometry backoff'):
        mim.MicroiMPC().configure(cfg)
    cfg.cbf.enabled=cfg.cbf.prediction.enabled=True
    mim.MicroiMPC().configure(cfg)
    for invalid in (-1e-5,.00101,float('nan'),float('inf')):
        cfg.mpc.hpipm_geometry_backoff_m=invalid
        with pytest.raises(mim.Error,match='geometry backoff'):
            mim.MicroiMPC().configure(cfg)


def test_primal_checkpoint_is_explicit_and_requires_primal_recovery():
    cfg=native_config()
    assert cfg.mpc.hpipm_primal_check_after == 0
    cfg.cbf.enabled=cfg.cbf.prediction.enabled=True
    cfg.mpc.hpipm_primal_check_after=1
    with pytest.raises(mim.Error,match='primal checkpoint'):
        mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.accept_primal_feasible_qp=True
    mim.MicroiMPC().configure(cfg)
    for invalid in (-1,cfg.mpc.max_solver_iterations):
        cfg.mpc.hpipm_primal_check_after=invalid
        with pytest.raises(mim.Error,match='primal checkpoint'):
            mim.MicroiMPC().configure(cfg)


def test_geometry_correction_projection_is_bounded_and_requires_another_iteration():
    cfg=native_config()
    assert cfg.cbf.prediction.correction_projection_iterations == 0
    cfg.cbf.enabled=cfg.cbf.prediction.enabled=True
    cfg.cbf.prediction.correction_projection_iterations=32
    mim.MicroiMPC().configure(cfg)
    for invalid in (-1,257):
        cfg.cbf.prediction.correction_projection_iterations=invalid
        with pytest.raises(mim.Error,match='prediction geometry'):
            mim.MicroiMPC().configure(cfg)
    cfg.cbf.prediction.correction_projection_iterations=32
    cfg.cbf.prediction.max_iterations=1
    with pytest.raises(mim.Error,match='prediction geometry'):
        mim.MicroiMPC().configure(cfg)
