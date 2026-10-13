"""Nested row-family selection, validation and removed delay configuration."""

import pytest
import microi_mpc as mim


def test_row_selection_defaults_and_independent_settings():
    cfg = mim.CbfConfig()
    assert cfg.safety.knots == mim.KnotSelection.ALL
    assert cfg.decay.knots == mim.KnotSelection.FIRST
    assert cfg.safety.hard_knots == mim.KnotSelection.FIRST
    assert cfg.decay.hard_knots == mim.KnotSelection.NONE
    cfg.safety.hard_knots = mim.KnotSelection.ALL
    assert cfg.decay.hard_knots == mim.KnotSelection.NONE
    cfg.decay.knots = mim.KnotSelection.ALL
    cfg.slack.weight_linear = 250.0
    assert cfg.slack.weight_linear == 250.0
    assert not hasattr(cfg.safety, "slack")
    assert not hasattr(cfg.decay, "slack")
    assert not hasattr(cfg, "brake_delay_s")
    assert cfg.safety.stoppable_knots == mim.KnotSelection.NONE
    assert cfg.safety.margin.brake_margin_knots == mim.KnotSelection.AFTER_FIRST
    cfg.safety.margin.brake_margin_knots = mim.KnotSelection.AFTER_FIRST
    assert cfg.decay.margin.brake_margin_knots == mim.KnotSelection.ALL


@pytest.mark.parametrize("family", ["safety", "decay"])
def test_invalid_hard_subset_rejected(family):
    cfg = mim.MicroiMPCConfig()
    cfg.cbf.enabled = True
    rows = getattr(cfg.cbf, family)
    rows.knots = mim.KnotSelection.FIRST
    rows.hard_knots = mim.KnotSelection.ALL
    with pytest.raises(mim.Error, match="knot selection"):
        mim.MicroiMPC().configure(cfg)


def test_stoppable_subset_rejected():
    cfg = mim.MicroiMPCConfig()
    cfg.cbf.safety.knots = mim.KnotSelection.NONE
    cfg.cbf.safety.hard_knots = mim.KnotSelection.NONE
    cfg.cbf.safety.stoppable_knots = mim.KnotSelection.FIRST
    with pytest.raises(mim.Error, match="knot selection"):
        mim.MicroiMPC().configure(cfg)


@pytest.mark.parametrize(
    "field,value",
    [
        ("weight_quadratic", 0.0),
        ("weight_linear", -1.0),
        ("weight_linear", float("nan")),
    ],
)
def test_invalid_shared_slack_penalty_is_rejected(field, value):
    cfg = mim.MicroiMPCConfig()
    setattr(cfg.cbf.slack, field, value)
    with pytest.raises(mim.Error, match="knot selection"):
        mim.MicroiMPC().configure(cfg)


@pytest.mark.parametrize("family", ["safety", "decay"])
def test_after_first_is_a_valid_active_and_hard_subset(family):
    cfg = mim.MicroiMPCConfig()
    rows = getattr(cfg.cbf, family)
    rows.knots = mim.KnotSelection.AFTER_FIRST
    rows.hard_knots = mim.KnotSelection.AFTER_FIRST
    rows.margin.brake_margin_knots = mim.KnotSelection.AFTER_FIRST
    mim.MicroiMPC().configure(cfg)
    rows.hard_knots = mim.KnotSelection.FIRST
    with pytest.raises(mim.Error, match="knot selection"):
        mim.MicroiMPC().configure(cfg)


@pytest.mark.parametrize(
    "selection",
    [
        mim.KnotSelection.NONE,
        mim.KnotSelection.FIRST,
        mim.KnotSelection.AFTER_FIRST,
        mim.KnotSelection.ALL,
    ],
)
def test_selections_configure_without_scene_when_disabled(selection):
    cfg = mim.MicroiMPCConfig()
    cfg.cbf.safety.knots = selection
    cfg.cbf.safety.hard_knots = mim.KnotSelection.NONE
    cfg.cbf.decay.knots = selection
    mim.MicroiMPC().configure(cfg)
