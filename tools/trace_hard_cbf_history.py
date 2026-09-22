#!/usr/bin/env python3
"""Mirror pre-solve geometry and check executed first-step decay residuals."""

import numpy as np
from probe_more_cbf_rows import run_trace, mim, resolve_scene, AXES, PLAN_DT


def trace(total, per_group, iterations=None):
    query = None
    rows = []
    q = v = a = None

    def before(mpc, cfg):
        nonlocal query, rows, q, v, a
        if query is None:
            query = mim.CollisionQuery()
            query.load_scene(
                resolve_scene(), cfg.collision, mim.default_excluded_devices(), True, 0
            )
        q = np.array(mpc.command_position())[:AXES]
        v = np.array(mpc.command_velocity())[:AXES]
        a = np.array(mpc.command_acceleration())[:AXES]
        rows = query.query_cbf_rows(q)

    def report(mpc, cfg, packet, failed=False):
        am = np.array(mpc.joint_limit().acceleration_max)[:AXES]
        jm = np.array(mpc.joint_limit().jerk_max)[:AXES]
        t = PLAN_DT
        lo = np.maximum(-jm, (-am - a) / t)
        hi = np.minimum(jm, (am - a) / t)
        dq = np.array(mpc.command_position())[:AXES] - q
        for row in rows:
            g = np.array(row.grad)[:AXES]
            gn = np.linalg.norm(g)
            if not row.active or gn < 1e-9:
                continue
            closing = max(0.0, -float(g @ v))
            h = row.h - closing**2 / (2 * min(am) * gn)
            best = float(
                g @ (v * t + 0.5 * a * t * t) + g @ np.where(g >= 0, hi, lo) * t**3 / 6
            )
            actual = float(g @ dq)
            print(
                f"TRACE total={total} packet={packet} failed={failed} link={row.link_index} "
                f"self={row.is_self_collision} h={row.h:.9f} eff={h:.9f} "
                f"closing={closing:.9f} best_residual={best + cfg.cbf.decay_gamma * h:.9f} "
                f"applied_residual={actual + cfg.cbf.decay_gamma * h:.9f} "
                f"grad={g.tolist()}",
                flush=True,
            )

    def after(mpc, cfg, step, packet):
        print(
            f"SOLVER total={total} budget={iterations} packet={packet} "
            f"status={step.solver_status} converged={step.solver_converged} "
            f"iterations={step.solver_iterations} residual={step.solver_primal_residual}",
            flush=True,
        )
        report(mpc, cfg, packet)

    status, packet = run_trace(
        total,
        per_group,
        0.5,
        failure_callback=lambda m, c, p: report(m, c, p, True),
        before_step_callback=before,
        after_step_callback=after,
        max_iterations=iterations,
    )
    print(f"END total={total} budget={iterations} status={status} packet={packet}")


if __name__ == "__main__":
    trace(12, 2)
    trace(24, 4)
    trace(12, 2, 10000)
    trace(24, 4, 10000)
