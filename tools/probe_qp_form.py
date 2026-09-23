#!/usr/bin/env python3
"""Audit of the non-CBF engineering choices in the MPCSolver window QP.

This tool re-implements the MPCSolver assembly (src/mpc/mpc_solver.cpp) in
Python over OSQP 1.0.5, adds switches for the choices the library hard-codes,
validates the replica against the C++ binding, and runs the A/B experiments
behind docs/qp_solver_backends.md §2.

Experiments:
  validate   replica vs microi_mpc.MPCSolver (Regulate, no CBF rows)
  scaling    variable normalization x row scaling: iterations / time / accuracy
  chord      position+velocity chord margins: 1 ms box violations vs settle cost
  warmstart  OSQP warm start on/off over a closed-loop P2P
  segments   constant jerk per window (M=1) vs finer prediction grids M=2/4
  units      cost unit scaling (v*T, a*T^2, j*T^3) vs raw units

Run:
  PYTHONPATH=build-clarabel python3 tools/probe_qp_form.py --experiment all
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import scipy.sparse as sp

try:
    import osqp
except ImportError as exc:  # pragma: no cover
    raise SystemExit("needs the Python osqp package") from exc


DT = 0.016
N = 16


def c12a_limit() -> dict:
    """The per-axis numbers of robot_model/jbt_c12a_limits.cpp (SI, radians)."""
    return {
        "dof": 6,
        "v_max": np.array([2.0, 2.0, 2.6, 3.14, 3.14, 3.14]),
        "a_max": np.array([6.0, 6.0, 8.0, 10.0, 10.0, 10.0]),
        "j_max": np.array([60.0, 60.0, 80.0, 100.0, 100.0, 100.0]),
        "q_min": np.array([-6.28, -1.48, -2.8, -1.48, -6.28, -6.28]),
        "q_max": np.array([6.28, 4.62, 2.8, 4.62, 6.28, 6.28]),
    }


def default_config() -> dict:
    """MpcConfig defaults that matter here (include/microi_mpc/mpc/mpc_config.h)."""
    return {
        "horizon": N,
        "dt": DT,
        "weight_tracking": 100.0,
        "weight_velocity": 0.0,
        "weight_acceleration": 0.0,
        "weight_jerk": 1.0,
        "weight_terminal_velocity": 10.0,
        "weight_terminal_acceleration": 1.0,
        "terminal_weight_factor": 5.0,
        "weight_track_velocity": 5.0,
        "weight_track_acceleration": 1.0,
        "weight_track_jerk": 0.1,
        "eps_abs": 1e-4,
        "eps_rel": 1e-4,
        "max_iter": 200,
        "polish": False,
        "scaling": 0,
        "rho": 0.1,
        "adaptive_rho": True,
        "warm_start": True,
    }


def default_variant() -> dict:
    """The choices this report audits; all True / 1 = current library form."""
    return {
        "normalize": True,  # decision w = j_max * w_tilde
        "row_scale": True,  # kinematic rows divided by their leading basis coeff
        "chord": True,  # knot boxes pulled in by max|f''| T^2 / 8
        "unit_scale": True,  # cost weights carry T, T^2, T^3 factors
        "segments": 1,  # constant jerk per 16 ms window
    }


def basis_at(k: int, i: int) -> tuple[float, float, float]:
    m = float(k - 1 - i)
    return 1.0 / 6.0 + 0.5 * m + 0.5 * m * m, m + 0.5, 1.0


def pulse(t_after: float, width: float) -> tuple[float, float, float]:
    """Contribution at `t_after` of a unit jerk pulse of `width` starting at 0."""
    if t_after <= 0.0:
        return 0.0, 0.0, 0.0
    if t_after <= width:
        return t_after**3 / 6.0, t_after**2 / 2.0, t_after
    return (
        width * t_after * t_after / 2.0
        - width * width * t_after / 2.0
        + width**3 / 6.0,
        width * t_after - width * width / 2.0,
        width,
    )


class WindowQp:
    """Replica of MPCSolver.compute() for Regulate / Track, no CBF rows."""

    def __init__(self, config: dict, limit: dict, variant: dict):
        self.cfg = config
        self.lim = limit
        self.var = variant
        self.n = limit["dof"]
        self.N = config["horizon"]
        self.dt = config["dt"]
        self.M = variant["segments"]
        self.s = limit["j_max"] if variant["normalize"] else np.ones(self.n)

    def build(self, x0, ref_pos, ref_state=None):
        cfg, lim, var = self.cfg, self.lim, self.var
        n, N, dt, M = self.n, self.N, self.dt, self.M
        s = self.s
        n_u = N * n * M
        q0, v0, a0 = x0
        width = dt / M

        rows, cols, vals = [], [], []

        def add(row, col, val):
            rows.append(row)
            cols.append(col)
            vals.append(val)

        # 3 * N * n kinematic rows + n_u jerk rows (the library's 4 * n_u layout
        # is this same block for M = 1).
        m_kin = 3 * N * n + n_u
        l = np.full(m_kin, -np.inf)
        u = np.full(m_kin, np.inf)

        for k in range(1, N + 1):
            t_k = k * dt
            pos_scale = basis_at(k, 0)[0] if var["row_scale"] else 1.0
            vel_scale = basis_at(k, 0)[1] if var["row_scale"] else 1.0
            for j in range(n):
                idx = (k - 1) * n + j
                ax = j
                pos_off = q0[ax] + v0[ax] * t_k + 0.5 * a0[ax] * t_k * t_k
                vel_off = v0[ax] + a0[ax] * t_k
                if var["chord"]:
                    qlo = lim["q_min"][j] + lim["a_max"][j] * dt * dt / 8.0
                    qhi = lim["q_max"][j] - lim["a_max"][j] * dt * dt / 8.0
                    vlim = lim["v_max"][j] - lim["j_max"][j] * dt * dt / 8.0
                    if not vlim > 0.0:
                        vlim = lim["v_max"][j]
                else:
                    qlo, qhi, vlim = lim["q_min"][j], lim["q_max"][j], lim["v_max"][j]
                pos_gain = s[j] * dt**3 * pos_scale
                vel_gain = s[j] * dt**2 * vel_scale
                acc_gain = s[j] * dt
                l[idx] = (qlo - pos_off) / pos_gain
                u[idx] = (qhi - pos_off) / pos_gain
                l[N * n + idx] = (-vlim - vel_off) / vel_gain
                u[N * n + idx] = (vlim - vel_off) / vel_gain
                l[2 * N * n + idx] = (-lim["a_max"][j] - a0[ax]) / acc_gain
                u[2 * N * n + idx] = (lim["a_max"][j] - a0[ax]) / acc_gain
                for i in range(k):
                    for mm in range(M):
                        # Dimensionless coefficient of the row (the library
                        # divides by the leading basis coefficient only; s and
                        # the T powers live in the bounds).
                        if M == 1:
                            bp, bv, ba = basis_at(k, i)
                        else:
                            t_after = t_k - (i + mm / M) * dt
                            pp, pv, pa = pulse(t_after, width)
                            bp, bv, ba = pp / dt**3, pv / dt**2, pa / dt
                        c = (i * M + mm) * n + j
                        add(idx, c, bp / (pos_scale if var["row_scale"] else 1.0))
                        add(
                            N * n + idx,
                            c,
                            bv / (vel_scale if var["row_scale"] else 1.0),
                        )
                        add(2 * N * n + idx, c, ba)

        for c in range(n_u):
            row_j = 3 * N * n + c
            add(row_j, c, 1.0)
            if var["normalize"]:
                l[row_j], u[row_j] = -1.0, 1.0
            else:
                j = c % n
                l[row_j], u[row_j] = -lim["j_max"][j], lim["j_max"][j]

        A = sp.csc_matrix(sp.coo_matrix((vals, (rows, cols)), shape=(m_kin, n_u)))

        # ---- cost ----
        P = sp.lil_matrix((n_u, n_u))
        q = np.zeros(n_u)
        track = ref_state is not None
        for k in range(1, N + 1):
            w_track = cfg["weight_tracking"] * (
                cfg["terminal_weight_factor"] if (k == N and not track) else 1.0
            )
            for j in range(n):
                w_vel_ref = (
                    cfg["weight_track_velocity"] if track else cfg["weight_velocity"]
                )
                w_acc_ref = (
                    cfg["weight_track_acceleration"]
                    if track
                    else cfg["weight_acceleration"]
                )
                if var["unit_scale"]:
                    w_pos, w_vel, w_acc = (
                        w_track,
                        w_vel_ref * dt * dt,
                        w_acc_ref * dt * dt,
                    )
                else:
                    w_pos, w_vel, w_acc = w_track, w_vel_ref, w_acc_ref
                if k == N and not track:
                    w_vel += cfg["weight_terminal_velocity"]
                    w_acc += cfg["weight_terminal_acceleration"] * (
                        dt * dt if var["unit_scale"] else 1.0
                    )
                if M == 1:
                    pos_gain, vel_gain, acc_gain = (
                        s[j] * dt**3,
                        s[j] * dt**2,
                        s[j] * dt,
                    )
                else:
                    pos_gain, vel_gain, acc_gain = s[j], s[j], s[j]
                ref = ref_pos[k - 1][j] if ref_pos is not None else q0[j]
                ref_v = ref_state[k - 1]["v"][j] if track else 0.0
                ref_a = ref_state[k - 1]["a"][j] if track else 0.0
                pos_off = q0[j] + v0[j] * (k * dt) + 0.5 * a0[j] * (k * dt) ** 2 - ref
                vel_off = (v0[j] + a0[j] * (k * dt)) - ref_v
                acc_off = a0[j] - ref_a
                for i in range(k):
                    for mm in range(M):
                        if M == 1:
                            bp, bv, ba = basis_at(k, i)
                        else:
                            bp, bv, ba = pulse(k * dt - (i + mm / M) * dt, width)
                        c_i = (i * M + mm) * n + j
                        for ll in range(k):
                            for nn in range(M):
                                if M == 1:
                                    blp, blv, bla = basis_at(k, ll)
                                else:
                                    blp, blv, bla = pulse(
                                        k * dt - (ll + nn / M) * dt, width
                                    )
                                c_l = (ll * M + nn) * n + j
                                P[c_i, c_l] += 2.0 * (
                                    w_pos * pos_gain**2 * bp * blp
                                    + w_vel * vel_gain**2 * bv * blv
                                    + w_acc * acc_gain**2 * ba * bla
                                )
                        q[c_i] += 2.0 * (
                            w_pos * pos_off * pos_gain * bp
                            + w_vel * vel_off * vel_gain * bv
                            + w_acc * acc_off * acc_gain * ba
                        )
        wj = cfg["weight_track_jerk"] if track else cfg["weight_jerk"]
        for c in range(n_u):
            j = c % n
            i, mm = divmod(c // n, M)
            jr = ref_state[i * M + mm]["j"][j] if track else 0.0
            gain = s[j] * dt
            P[c, c] += 2.0 * wj * gain * gain
            if track:
                q[c] += -2.0 * wj * gain * gain * (jr / s[j])

        return P.tocsc(), q, A, l, u, n_u


def solve_window(ctx, P, q, A, l, u, cfg, warm: bool, fresh=False, allow_cap=False):
    if ctx is None or fresh:
        prob = osqp.OSQP()
        prob.setup(
            P,
            q,
            A,
            l,
            u,
            eps_abs=cfg["eps_abs"],
            eps_rel=cfg["eps_rel"],
            max_iter=cfg["max_iter"],
            polish=cfg["polish"],
            scaling=cfg["scaling"],
            rho=cfg["rho"],
            adaptive_rho=cfg["adaptive_rho"],
            warm_starting=warm,
            verbose=False,
        )
        ctx = prob
    else:
        ctx.update(q=q, l=l, u=u)
    t0 = time.perf_counter()
    res = ctx.solve()
    wall = (time.perf_counter() - t0) * 1000.0
    if res.info.status_val not in (1, 2) and not allow_cap:
        raise RuntimeError("OSQP status %s" % res.info.status)
    return res.x, res.info.iter, wall, ctx


def physical_jerk(w_tilde, s):
    scale = np.tile(np.asarray(s), len(w_tilde) // len(s))
    return np.clip(w_tilde, -1.0, 1.0) * scale


def state_after(x, jerk, dt):
    q, v, a = x
    q1 = q + v * dt + (0.5 * a + jerk * (dt / 6.0)) * dt * dt
    v1 = v + a * dt + 0.5 * jerk * dt * dt
    a1 = a + jerk * dt
    return q1, v1, a1


def closed_loop(
    limit, cfg, var, goal, *, warm: bool, steps: int = 400, tight: bool = False
):
    """Regulate P2P through the replica; only M=1 is playable."""
    n = limit["dof"]
    lim2 = dict(limit)
    if tight:
        lim2["v_max"] = np.asarray(limit["v_max"]) * 0.5
    x = (np.zeros(n), np.zeros(n), np.zeros(n))
    ref_pos = [np.asarray(goal, dtype=float) for _ in range(N)]
    wp = WindowQp(cfg, lim2, var)
    wp.M = 1
    ctx = None
    iters_all, wall_all = [], []
    pos_viol = vel_viol = 0.0
    settle = None
    capped = 0
    for step_i in range(steps):
        P, q, A, l, u, _ = wp.build(x, ref_pos)
        w_tilde, iters, wall, ctx = solve_window(
            ctx, P, q, A, l, u, cfg, warm=warm, allow_cap=True
        )
        if iters >= cfg["max_iter"]:
            capped += 1
        jerk = physical_jerk(w_tilde, wp.s).reshape(N, n)[0]
        for sub in range(1, 17):
            t = sub * 1e-3
            qt = x[0] + x[1] * t + 0.5 * x[2] * t * t + jerk * t**3 / 6.0
            vt = x[1] + x[2] * t + 0.5 * jerk * t * t
            if not var["chord"]:
                pos_viol = max(
                    pos_viol,
                    float(np.max(np.asarray(lim2["q_min"]) - qt)),
                    float(np.max(qt - np.asarray(lim2["q_max"]))),
                )
                vel_viol = max(vel_viol, float(np.max(np.abs(vt) - lim2["v_max"])))
        x = state_after(x, jerk, cfg["dt"])
        iters_all.append(iters)
        wall_all.append(wall)
        if (
            settle is None
            and float(np.max(np.abs(x[0] - goal))) < 0.01
            and float(np.max(np.abs(x[1]))) < 0.05
        ):
            settle = step_i + 1
            break
    return dict(
        windows=settle if settle else steps,
        iters_mean=float(np.mean(iters_all)),
        iters_max=int(np.max(iters_all)),
        capped_windows=int(capped),
        wall_mean_ms=float(np.mean(wall_all)),
        pos_violation_rad=pos_viol,
        vel_violation_rad_s=vel_viol,
        final_pos=x[0].tolist(),
    )


# --------------------------------------------------------------------------- #
# Commands
# --------------------------------------------------------------------------- #


def cmd_validate(args) -> dict:
    import microi_mpc as mim

    limit = c12a_limit()
    rng = np.random.default_rng(7)
    rows = []
    for trial in range(8):
        x0 = (
            rng.uniform(-0.4, 0.4, limit["dof"]),
            rng.uniform(-0.1, 0.1, limit["dof"]),
            rng.uniform(-0.2, 0.2, limit["dof"]),
        )
        goal = rng.uniform(-0.5, 0.5, limit["dof"])
        ref_pos = [goal.copy() for _ in range(N)]
        cfg = default_config()
        var = default_variant()
        wp = WindowQp(cfg, limit, var)
        P, q, A, l, u, _ = wp.build(x0, ref_pos)
        xs, iters, _, _ = solve_window(None, P, q, A, l, u, cfg, warm=True, fresh=True)
        w0 = physical_jerk(xs, wp.s).reshape(N, limit["dof"])[0]
        q1 = x0[0] + x0[1] * DT + (0.5 * x0[2] + w0 * (DT / 6.0)) * DT * DT

        mlim = mim.get_jbt_c12a_default_limits()
        mcfg = mim.MpcConfig()
        mcfg.horizon = N
        mcfg.dt = DT
        mcfg.weight_tracking = 100.0
        mcfg.weight_jerk = 1.0
        mpc = mim.MPCSolver(mcfg, mlim, mim.CbfConfig())
        est = mim.StateEstimator(DT)
        est.set_command_state(x0[0].tolist(), x0[1].tolist(), x0[2].tolist())
        ref = mim.ReferenceBuffer()
        ref.set_reference([p.tolist() for p in ref_pos])
        out = mpc.compute(est, ref, 0, [])
        cmd = np.asarray(out.next_command)[: limit["dof"]]
        jerk = np.asarray(out.next_jerk)[: limit["dof"]]
        rows.append(
            dict(
                trial=trial,
                d_cmd=float(np.max(np.abs(q1 - cmd))),
                d_jerk=float(np.max(np.abs(w0 - jerk))),
                iters_replica=int(iters),
                iters_cpp=int(out.solver_iterations),
            )
        )
    return dict(
        experiment="validate",
        worst_d_cmd=max(r["d_cmd"] for r in rows),
        worst_d_jerk=max(r["d_jerk"] for r in rows),
        rows=rows,
    )


def cmd_scaling(args) -> dict:
    limit = c12a_limit()
    cfg = default_config()
    variants = {
        "normalize+rowscale": dict(default_variant()),
        "normalize only": dict(default_variant(), row_scale=False),
        "rowscale only": dict(default_variant(), normalize=False),
        "raw(neither)": dict(default_variant(), normalize=False, row_scale=False),
    }
    out = {}
    x = (np.array([0.3, -0.2, 0.25, 0.1, -0.3, 0.2]), np.zeros(6), np.zeros(6))
    ref = [np.zeros(6) for _ in range(N)]
    for name, var in variants.items():
        wp = WindowQp(cfg, limit, var)
        P, q, A, l, u, _ = wp.build(x, ref)
        fine = dict(cfg, eps_abs=1e-8, eps_rel=1e-8, max_iter=20000)
        try:
            xs_ref, _, _, _ = solve_window(
                None, P, q, A, l, u, fine, warm=True, fresh=True
            )
            ref_error = None
        except RuntimeError as exc:
            xs_ref = None
            ref_error = str(exc)
        ctx = None
        iters, walls = [], []
        for _ in range(6):
            xs, it, wall, ctx = solve_window(
                ctx, P, q, A, l, u, cfg, warm=True, allow_cap=True
            )
            iters.append(it)
            walls.append(wall)
        out[name] = dict(
            n_vars=int(P.shape[0]),
            iters_first=int(iters[0]),
            iters_mean=float(np.mean(iters[1:])),
            wall_mean_ms=float(np.mean(walls[1:])),
            max_w_abs=float(np.max(np.abs(xs))),
            n_outside=int(
                np.sum(
                    np.abs(xs)
                    > (1.0 if var["normalize"] else np.tile(limit["j_max"], 16)) + 1e-9
                )
            ),
            w_err=None if xs_ref is None else float(np.max(np.abs(xs - xs_ref))),
            reference_error=ref_error,
        )
    return dict(experiment="scaling", rows=out)


def cmd_chord(args) -> dict:
    limit = c12a_limit()
    goal = np.array([0.6, -0.4, 0.5, 0.2, -0.6, 0.4])
    out = {}
    for dt_name, dt in (("dt=16ms", 0.016), ("dt=64ms", 0.064)):
        for chord in (True, False):
            cfg = dict(default_config(), dt=dt)
            var = dict(default_variant(), chord=chord)
            out["%s chord=%s" % (dt_name, chord)] = closed_loop(
                limit, cfg, var, goal, warm=True, steps=200, tight=True
            )
    return dict(experiment="chord", rows=out)


def cmd_warmstart(args) -> dict:
    limit = c12a_limit()
    goal = np.array([0.6, -0.4, 0.5, 0.2, -0.6, 0.4])
    cfg = default_config()
    var = default_variant()
    out = {}
    for tight, name in ((False, "nominal"), (True, "tight")):
        for warm in (True, False):
            out["%s warm=%s" % (name, warm)] = closed_loop(
                limit, cfg, var, goal, warm=warm, steps=200, tight=tight
            )
    return dict(experiment="warmstart", rows=out)


def cmd_sparsity(args) -> dict:
    """Per-cycle value update (fixed pattern) vs full setup, same windows."""
    rng = np.random.default_rng(3)
    limit = c12a_limit()
    cfg = default_config()
    var = default_variant()
    x0 = (np.zeros(6), np.zeros(6), np.zeros(6))
    ref = [np.zeros(6) for _ in range(N)]
    wp = WindowQp(cfg, limit, var)
    P, q, A, l, u, _ = wp.build(x0, ref)
    states = []
    for _ in range(30):
        goal = rng.uniform(-0.6, 0.6, 6)
        s = (
            rng.uniform(-0.2, 0.2, 6),
            rng.uniform(-0.1, 0.1, 6),
            rng.uniform(-0.1, 0.1, 6),
        )
        P2, q2, A2, l2, u2, _ = wp.build(s, [goal.copy() for _ in range(N)])
        states.append((q2, l2, u2))
    # fixed pattern: one setup then update+solve
    _, _, _, ctx = solve_window(None, P, q, A, l, u, cfg, warm=True, fresh=True)
    t_update = []
    for q2, l2, u2 in states:
        t0 = time.perf_counter()
        ctx.update(q=q2, l=l2, u=u2)
        res = ctx.solve()
        t_update.append((time.perf_counter() - t0) * 1000.0)
    # rebuild: fresh setup+solve per window (same first-window state)
    t_setup = []
    for q2, l2, u2 in states:
        t0 = time.perf_counter()
        prob = osqp.OSQP()
        prob.setup(
            P,
            q2,
            A,
            l2,
            u2,
            eps_abs=cfg["eps_abs"],
            eps_rel=cfg["eps_rel"],
            max_iter=cfg["max_iter"],
            polish=cfg["polish"],
            scaling=cfg["scaling"],
            rho=cfg["rho"],
            adaptive_rho=cfg["adaptive_rho"],
            warm_starting=True,
            verbose=False,
        )
        prob.solve()
        t_setup.append((time.perf_counter() - t0) * 1000.0)
    return dict(
        experiment="sparsity",
        update_plus_solve_ms=dict(
            mean=float(np.mean(t_update)), p99=float(np.percentile(t_update, 99))
        ),
        setup_plus_solve_ms=dict(
            mean=float(np.mean(t_setup)), p99=float(np.percentile(t_setup, 99))
        ),
        n_nonzeros=int(A.nnz + P.nnz),
    )


def cmd_units(args) -> dict:
    """Unit scaling vs raw, same physical problem: is either cheaper?"""
    limit = c12a_limit()
    goal = np.array([0.6, -0.4, 0.5, 0.2, -0.6, 0.4])
    x = (np.array([0.3, -0.2, 0.25, 0.1, -0.3, 0.2]), np.zeros(6), np.zeros(6))
    ref = [goal.copy() for _ in range(N)]
    out = {}
    for name, var in (
        ("scaled units", default_variant()),
        ("raw units", dict(default_variant(), unit_scale=False)),
    ):
        wp = WindowQp(default_config(), limit, var)
        P, q, A, l, u, _ = wp.build(x, ref)
        xs, it, wall, _ = solve_window(
            None, P, q, A, l, u, default_config(), warm=True, fresh=True
        )
        w0 = physical_jerk(xs, wp.s).reshape(N, 6)[0]
        out[name] = dict(iters=int(it), wall_ms=float(wall), jerk0=w0.tolist())
    return dict(experiment="units", rows=out)


def cmd_segments(args) -> dict:
    limit = c12a_limit()
    goal = np.array([0.6, -0.4, 0.5, 0.2, -0.6, 0.4])
    cfg = default_config()
    x = (np.array([0.3, -0.2, 0.25, 0.1, -0.3, 0.2]), np.zeros(6), np.zeros(6))
    ref = [goal.copy() for _ in range(N)]
    out = {}
    for M in (1, 2, 4):
        var = dict(default_variant(), segments=M)
        wp = WindowQp(cfg, limit, var)
        t0 = time.perf_counter()
        P, q, A, l, u, n_u = wp.build(x, ref)
        build_ms = (time.perf_counter() - t0) * 1000.0
        xs, it, wall, _ = solve_window(None, P, q, A, l, u, cfg, warm=True, fresh=True)
        playable = physical_jerk(xs, wp.s).reshape(N * M, 6)[0]
        out["M=%d" % M] = dict(
            n_vars=int(n_u),
            nonzeros=int(A.nnz + P.nnz),
            build_ms=float(build_ms),
            iters=int(it),
            solve_ms=float(wall),
            jerk0=playable.tolist(),
        )
    return dict(experiment="segments", rows=out)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--experiment",
        default="all",
        choices=(
            "all",
            "validate",
            "scaling",
            "chord",
            "warmstart",
            "units",
            "segments",
            "sparsity",
        ),
    )
    p.add_argument("--output", type=Path, default=None)
    args = p.parse_args()
    runs = {
        "validate": cmd_validate,
        "scaling": cmd_scaling,
        "chord": cmd_chord,
        "warmstart": cmd_warmstart,
        "units": cmd_units,
        "segments": cmd_segments,
        "sparsity": cmd_sparsity,
    }
    names = list(runs) if args.experiment == "all" else [args.experiment]
    results = {}
    for name in names:
        results[name] = runs[name](args)
        print("== %s ==" % name)
        print(json.dumps(results[name], indent=2))
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(results, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
