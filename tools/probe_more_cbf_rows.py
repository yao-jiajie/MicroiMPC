#!/usr/bin/env python3
"""Scan hard-CBF row quotas and activation distance without soft-min.

Plans MIR once, then tracks that reference. Backup verification is disabled:
this is an offline feasibility probe, not a production safety validation.
"""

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


def run_trace(
    max_rows: int,
    max_rows_per_group: int,
    act_dist: float,
    brake_margin=True,
    decay_gamma=0.05,
    failure_callback=None,
    before_step_callback=None,
    after_step_callback=None,
    max_iterations=None,
    horizon=16,
    speed=SPEED,
    full_decay=False,
    row_switches=(True, True),
    solver_eps=1e-4,
):
    print(f"\n=======================================================")
    print(
        f"Tracing: max_rows={max_rows}, max_rows_per_group={max_rows_per_group}, act_dist={act_dist * 1000:.0f}mm"
    )
    print(f"=======================================================")

    mpc = mim.MicroiMPC()
    mpc.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), speed))

    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    cfg.collision.safe_distance_m = SAFE_DISTANCE
    cfg.collision.activation_distance_m = act_dist
    cfg.collision.max_rows = max_rows
    cfg.collision.max_rows_per_group = max_rows_per_group

    cfg.cbf.enabled = True
    safety_on, decay_on = row_switches
    cfg.cbf.safety.knots = (
        mim.KnotSelection.ALL if safety_on else mim.KnotSelection.NONE
    )
    cfg.cbf.safety.hard_knots = cfg.cbf.safety.knots
    cfg.cbf.safety.margin.brake_margin_knots = (
        mim.KnotSelection.NONE
    )  # full-hard disables brake margin
    cfg.cbf.decay.knots = (
        (mim.KnotSelection.ALL if full_decay else mim.KnotSelection.FIRST)
        if decay_on
        else mim.KnotSelection.NONE
    )
    cfg.cbf.decay.hard_knots = cfg.cbf.decay.knots
    cfg.cbf.decay.margin.brake_margin_knots = (
        mim.KnotSelection.ALL if brake_margin else mim.KnotSelection.NONE
    )
    cfg.cbf.decay.gamma = decay_gamma
    cfg.cbf.soft_min_temperature_m = 0.0
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.max_rows = max_rows

    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = horizon
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = solver_eps
    cfg.mpc.solver_eps_rel = solver_eps
    if max_iterations is not None:
        cfg.mpc.max_solver_iterations = max_iterations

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
    accepted = mpc.submit_track_reference(plan)
    print(f"  reference submission: {accepted}")
    if accepted != int(mim.ReferenceRejectReason.NONE):
        raise RuntimeError(f"reference rejected: {accepted}")

    for packet_idx in range(250):
        t_now = packet_idx * PLAN_DT
        if before_step_callback is not None:
            before_step_callback(mpc, cfg)
        try:
            step = mpc.compute_step()
        except Exception as exc:
            print(f"  [!] Failed at packet {packet_idx} (t={t_now:.3f}s): {exc}")
            if failure_callback is not None:
                failure_callback(mpc, cfg, packet_idx)
            return "solver_failed", packet_idx
        if after_step_callback is not None:
            after_step_callback(mpc, cfg, step, packet_idx)

        q_cur = np.asarray(mpc.command_position())[:AXES]
        v_cur = np.asarray(mpc.command_velocity())[:AXES]
        a_cur = np.asarray(mpc.command_acceleration())[:AXES]
        if (
            np.max(np.abs(q_cur - GOAL)) < 1e-3
            and np.max(np.abs(v_cur)) < 1e-3
            and np.max(np.abs(a_cur)) < 1e-2
        ):
            return "converged", packet_idx
        if packet_idx % 5 == 0 or packet_idx in (17, 18, 19, 20):
            print(
                f"  pkt {packet_idx:2d} (t={t_now:.3f}s): h={step.min_barrier_h * 1000:6.1f}mm, "
                f"rows={step.active_cbf_rows}, v5={v_cur[4]:+6.2f}rad/s"
            )
    print("  Reached 250-window limit without convergence.")
    return "window_limit", 250


if __name__ == "__main__":
    for distance in (0.15, 0.50, 0.80):
        for total, per_group in ((12, 2), (24, 4), (48, 8)):
            status, packet = run_trace(total, per_group, distance)
            print(
                f"RESULT softmin=off distance={distance} rows={total} "
                f"per_group={per_group} status={status} packet={packet}",
                flush=True,
            )
