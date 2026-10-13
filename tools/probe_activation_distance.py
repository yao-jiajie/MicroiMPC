#!/usr/bin/env python3
"""Sweep activation distance with Hard CBF to test if 500mm or larger solves it."""

import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example/python"))
import microi_mpc as mim
from mim_demo import resolve_scene, scale_limits

START = [2.23518, 1.361, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [1.61787, 0.588721, -1.46917, 2.68441, 1.54869, -1.59173]
SPEED = 1.0
PLAN_DT = 0.016
AXES = 6
SAFE_DISTANCE = 0.01


def test_activation_distance(
    act_dist: float, hard_cbf: bool, replan_every: bool = False
):
    print(
        f"\n---> Testing act_dist={act_dist * 1000:.0f}mm, hard_cbf={hard_cbf}, replan_every={replan_every}"
    )
    mpc = mim.MicroiMPC()
    mpc.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))

    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    cfg.collision.safe_distance_m = SAFE_DISTANCE
    cfg.collision.activation_distance_m = act_dist
    cfg.collision.max_rows = 12
    cfg.collision.max_rows_per_group = 2

    cfg.cbf.enabled = True
    if hard_cbf:
        cfg.cbf.safety.hard_knots = mim.KnotSelection.ALL
        cfg.cbf.decay.hard_knots = mim.KnotSelection.ALL
        cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
    else:
        cfg.cbf.safety.hard_knots = mim.KnotSelection.NONE
        cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
        cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.cbf.slack.weight_quadratic = 1e6
    cfg.cbf.slack.weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.005
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.max_rows = 12

    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1

    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    cfg.track.stale_after_s = 0.0

    mpc.configure(cfg)
    mpc.load_scene(resolve_scene(), exclude=mim.default_excluded_devices())
    mpc.reset(START)

    source_cfg = mim.MirNominalSourceConfig()
    source_cfg.dt = PLAN_DT
    source_cfg.speed_scale = 1.0
    source = mim.MirNominalSource(mpc.joint_limit(), source_cfg)

    if not replan_every:
        plan = source.plan_to_goal(START, np.zeros(AXES), np.zeros(AXES), GOAL, 1)
        mpc.submit_track_reference(plan)

    seq = 1
    for packet_idx in range(250):
        t_now = packet_idx * PLAN_DT
        if replan_every:
            cur_q = mpc.command_position()
            cur_v = mpc.command_velocity()
            cur_a = mpc.command_acceleration()
            plan = source.plan_to_goal(cur_q, cur_v, cur_a, GOAL, seq)
            seq += 1
            mpc.submit_track_reference(plan)

        try:
            step = mpc.compute_step()
        except Exception as exc:
            print(f"  FAILED at packet {packet_idx} (t={t_now:.3f}s): {exc}")
            return False, packet_idx, step.min_barrier_h if "step" in locals() else None

        err = np.max(np.abs(np.array(mpc.command_position()[:AXES]) - np.array(GOAL)))
        vel = np.max(np.abs(np.array(mpc.command_velocity()[:AXES])))

        if packet_idx % 25 == 0 or step.min_barrier_h < 0.03:
            print(
                f"  pkt {packet_idx:3d} (t={t_now:5.3f}s): h={step.min_barrier_h * 1000:6.1f}mm, "
                f"slack={step.max_slack * 1000:6.2f}mm, rows={step.active_cbf_rows}, err={err:6.4f}, |v|={vel:6.4f}"
            )

        if err < 0.005 and vel < 0.01 and packet_idx > 30:
            print(f"  SUCCESS reached goal at packet {packet_idx} ({t_now:.3f}s)!")
            return True, packet_idx, step.min_barrier_h

    print(f"  Finished 250 packets without settling.")
    return True, 250, step.min_barrier_h


if __name__ == "__main__":
    for act in [0.15, 0.30, 0.50, 0.80]:
        test_activation_distance(act, hard_cbf=True, replan_every=False)
