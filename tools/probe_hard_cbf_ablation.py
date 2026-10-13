#!/usr/bin/env python3
"""Offline no-soft-min ablation and frozen-state necessary-condition audit.

Independent query follows every command state to mirror witness history.
Its rows are diagnostic candidates, not an export of the failed QP. Positive impossibility
deficits only certify the indicated linear row at the captured state.
"""

import numpy as np
from probe_more_cbf_rows import run_trace, mim, resolve_scene, AXES, PLAN_DT


def audit(mpc, cfg, packet, rows):
    q = np.asarray(mpc.command_position())[:AXES]
    v = np.asarray(mpc.command_velocity())[:AXES]
    a = np.asarray(mpc.command_acceleration())[:AXES]
    limits = mpc.joint_limit()
    jm = np.asarray(limits.jerk_max)[:AXES]
    am = np.asarray(limits.acceleration_max)[:AXES]
    t = PLAN_DT
    # Relaxation: jerk and endpoint acceleration only; omitting the other
    # boxes can only increase the attainable maximum for an individual row.
    lo = np.maximum(-jm, (-am - a) / t)
    hi = np.minimum(jm, (am - a) / t)
    print(f"STATE packet={packet} q={q.tolist()} v={v.tolist()} a={a.tolist()}")
    for index, row in enumerate(rows):
        if not row.active:
            continue
        g = np.asarray(row.grad)[:AXES]
        norm = np.linalg.norm(g)
        if norm < 1e-9:
            continue
        closing = max(0.0, -float(g @ v))
        charge = closing**2 / (2 * sum(abs(g) * a for g, a in zip(row.grad, am)))
        best = float(
            g @ (v * t + 0.5 * a * t * t)
            + np.sum(g * np.where(g >= 0, hi, lo)) * t**3 / 6
        )
        for brake in (False, True):
            h = row.h - (charge if brake else 0.0)
            for gamma in (0.05, 1.0):
                deficit = -gamma * h - best
                safety_deficit = (
                    cfg.cbf.safety.margin.epsilon_m
                    + cfg.cbf.safety.margin.growth_per_step_m
                    - h
                    - best
                )
                print(
                    f"AUDIT row={index} link={row.link_index} self={row.is_self_collision} "
                    f"raw_h_mm={row.h * 1000:.6f} closing={closing:.6f} "
                    f"brake={brake} gamma={gamma} h_mm={h * 1000:.6f} "
                    f"best_delta_mm={best * 1000:.6f} decay_deficit_mm={deficit * 1000:.6f} "
                    f"safety1_deficit_mm={safety_deficit * 1000:.6f}"
                )


def make_auditor():
    query = None
    rows = []

    def observe(mpc, cfg):
        nonlocal query, rows
        if query is None:
            query = mim.CollisionQuery()
            query.load_scene(
                resolve_scene(), cfg.collision, mim.default_excluded_devices(), True, 0
            )
        rows = query.query_cbf_rows(mpc.command_position())

    def failure(mpc, cfg, packet):
        audit(mpc, cfg, packet, rows)

    return observe, failure


if __name__ == "__main__":
    for rows, per_group in ((12, 2), (24, 4)):
        for brake in (True, False):
            for gamma in (0.05, 1.0):
                observe, failure = make_auditor()
                status, packet = run_trace(
                    rows, per_group, 0.5, brake, gamma, failure, observe
                )
                print(
                    f"ABLATION rows={rows} per_group={per_group} brake={brake} "
                    f"gamma={gamma} status={status} packet={packet}",
                    flush=True,
                )
