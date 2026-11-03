"""Native solver selection, configuration boundaries and prepare/commit behavior."""

import pytest

import microi_mpc as mim


def native_config():
    cfg = mim.MicroiMPCConfig()
    cfg.mpc.qp_backend = mim.QpBackend.HPIPM
    cfg.mpc.horizon = 4
    return cfg


def test_native_prepare_preserves_command_and_compute_commits():
    stream = mim.MicroiMPC()
    stream.configure(native_config())
    stream.reset([0.0] * 6)
    stream.set_goal([0.01] + [0.0] * 5)
    before = stream.command_position()
    candidate = stream.prepare_step()
    assert candidate.solver_success and candidate.solver_converged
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
