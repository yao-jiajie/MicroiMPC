#!/usr/bin/env python3
"""Diagnose exact row bounds and linear terms at packet 18-20 for act_dist=500mm."""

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


def diagnose():
    # Setup independent CollisionQuery to inspect rows
    qcfg = mim.CollisionQueryConfig()
    qcfg.safe_distance_m = SAFE_DISTANCE
    qcfg.activation_distance_m = 0.50
    qcfg.max_rows = 12
    qcfg.max_rows_per_group = 2
    query = mim.CollisionQuery()
    query.load_scene(resolve_scene(), qcfg, mim.default_excluded_devices(), True, 0)

    mpc = mim.MicroiMPC()
    mpc.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))

    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    cfg.collision.safe_distance_m = SAFE_DISTANCE
    cfg.collision.activation_distance_m = 0.50
    cfg.collision.max_rows = 12
    cfg.collision.max_rows_per_group = 2

    cfg.cbf.enabled = True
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
    plan = source.plan_to_goal(START, np.zeros(AXES), np.zeros(AXES), GOAL, 1)
    mpc.submit_track_reference(plan)

    for packet_idx in range(21):
        q_cur = np.asarray(mpc.command_position())[:AXES]
        v_cur = np.asarray(mpc.command_velocity())[:AXES]
        a_cur = np.asarray(mpc.command_acceleration())[:AXES]

        step = mpc.compute_step()

        if packet_idx in (18, 19):
            print(f"\n=================== PACKET {packet_idx} ===================")
            print(
                f"  h_raw={step.min_barrier_h * 1000:.2f}mm, h_pred={step.min_predicted_h * 1000:.2f}mm, slack={step.max_slack * 1000:.4f}mm"
            )
            print(f"  v_cur={v_cur}")
            print(f"  a_cur={a_cur}")

            raw_rows = query.query_cbf_rows(q_cur)
            print(f"  raw_rows count: {len(raw_rows)}")
            for idx, r in enumerate(raw_rows):
                g = np.asarray(r.grad)[:AXES]
                h_dot = float(np.dot(g, v_cur))
                gnorm = float(np.linalg.norm(g))
                a_n = 6.0 * gnorm
                brake_dist = (
                    (h_dot**2) / (2.0 * a_n) if h_dot < 0 and a_n > 1e-9 else 0.0
                )
                h_eff = r.h - brake_dist
                print(
                    f"    row {idx}: link={r.link_index}, h={r.h * 1000:6.1f}mm, h_dot={h_dot:6.3f}m/s, "
                    f"brake_margin={brake_dist * 1000:6.1f}mm, h_eff={h_eff * 1000:6.1f}mm"
                )


if __name__ == "__main__":
    diagnose()
