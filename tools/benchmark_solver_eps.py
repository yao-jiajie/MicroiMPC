#!/usr/bin/env python3
"""Sweep MpcConfig::solver_eps_abs over the current example scenarios.

Each (case, backend, eps) pair runs the same short offline playback and records
solve time, solver status, jerk-box leaks, CBF slack and barrier clearance, so
the default eps can be chosen from data instead of the OSQP-era 1e-4.

OSQP gets `solver_eps_rel = eps` too; Clarabel only receives eps_abs (its
tolerance), because its solver ignores eps_rel (the value still enters the QP
acceleration inset, so it stays at the example default there).

Usage:
    python3 tools/benchmark_solver_eps.py
    python3 tools/benchmark_solver_eps.py --cases psf,dual6d,dual12d --packets 100 \
        --json /tmp/eps_sweep.json
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example" / "python"))

import microi_mpc as mim  # noqa: E402

import dual_arm as demo  # noqa: E402
import dual_arm_common as common  # noqa: E402
import realtime as psf  # noqa: E402

OSQP_EPS = (1e-3, 1e-4, 1e-5, 1e-6)
CLARABEL_EPS = (1e-4, 1e-6, 1e-8)
PIQP_EPS = (1e-4, 1e-6, 1e-8)
CASES = ("psf", "dual6d", "dual12d", "sgr")
BACKENDS = ("osqp", "clarabel", "piqp")


def new_stats() -> dict:
    return {
        "windows": 0,
        "rejected": None,
        "reached": False,
        "solve": [],
        "unconverged": 0,
        "status_hist": {},
        "last_iterations": 0,
        "w_outside_windows": 0,
        "active_windows": 0,
        "max_slack_m": 0.0,
        "min_h_m": float("inf"),
        "final_err": None,
    }


def add_step(st: dict, step) -> None:
    st["windows"] += 1
    st["solve"].append(float(step.solve_time_ms))
    st["last_iterations"] = int(step.solver_iterations)
    status = int(step.solver_status)
    st["status_hist"][str(status)] = st["status_hist"].get(str(status), 0) + 1
    if not step.solver_converged:
        st["unconverged"] += 1
    if int(step.n_w_outside) > 0:
        st["w_outside_windows"] += 1
    if step.active_cbf:
        st["active_windows"] += 1
    st["max_slack_m"] = max(st["max_slack_m"], float(step.max_slack))
    if np.isfinite(step.min_barrier_h):
        st["min_h_m"] = min(st["min_h_m"], float(step.min_barrier_h))


def finish(st: dict) -> dict:
    solve = np.asarray(st.pop("solve"), dtype=float)
    st["solve_mean_ms"] = float(solve.mean()) if solve.size else None
    st["solve_p99_ms"] = float(np.percentile(solve, 99)) if solve.size else None
    st["solve_max_ms"] = float(solve.max()) if solve.size else None
    if not np.isfinite(st["min_h_m"]):
        st["min_h_m"] = None
    return st


def run_psf(backend: str, eps: float, packets: int) -> dict:
    st = new_stats()
    start = np.asarray(psf.START, dtype=float)
    goal = np.asarray(psf.GOAL, dtype=float)
    mpc = psf.make_psf_stream(
        start,
        True,
        "direct",
        backend=backend,
        eps_abs=eps,
        eps_rel=eps if backend == "osqp" else None,
    )
    mpc.update_target(goal.tolist())
    for _ in range(packets):
        try:
            add_step(st, mpc.compute_step())
        except mim.Error as exc:
            st["rejected"] = str(exc)
            break
        dof = int(mpc.joint_limit().dof)
        q = np.asarray(mpc.command_position())[:dof]
        v = np.asarray(mpc.command_velocity())[:dof]
        if np.max(np.abs(q - goal)) < 0.01 and np.max(np.abs(v)) < 0.02:
            st["reached"] = True
            break
    dof = int(mpc.joint_limit().dof)
    st["final_err"] = float(
        np.max(np.abs(np.asarray(mpc.command_position())[:dof] - goal))
    )
    return finish(st)


def run_dual6d(backend: str, eps: float, packets: int) -> dict:
    st = new_stats()
    goals = [demo.LEFT_GOAL, demo.RIGHT_GOAL]
    arms = [
        common.make_arm(
            0,
            True,
            reference="direct",
            backend=backend,
            eps_abs=eps,
            eps_rel=eps if backend == "osqp" else None,
        ),
        common.make_arm(
            1,
            True,
            reference="direct",
            backend=backend,
            eps_abs=eps,
            eps_rel=eps if backend == "osqp" else None,
        ),
    ]
    for arm, goal in zip(arms, goals):
        arm.set_goal(goal)
    for _ in range(packets):
        q_before = [np.asarray(arm.command_position()) for arm in arms]
        for i in (0, 1):
            arms[i].set_external_robot_joints(1 - i, q_before[1 - i].tolist(), [0.0] * len(q_before[1 - i]))
        rejected = None
        for i, arm in enumerate(arms):
            try:
                add_step(st, arm.compute_step())
            except mim.Error as exc:
                rejected = "arm %d: %s" % (i, exc)
        if rejected is not None:
            st["rejected"] = rejected
            break
        if all(common.settled(arm, goal) for arm, goal in zip(arms, goals)):
            st["reached"] = True
            break
    st["final_err"] = max(
        float(
            np.max(
                np.abs(
                    np.asarray(arm.command_position())[: int(arm.joint_limit().dof)]
                    - np.asarray(goal)
                )
            )
        )
        for arm, goal in zip(arms, goals)
    )
    return finish(st)


def run_dual12d(backend: str, eps: float, packets: int) -> dict:
    st = new_stats()
    goal = np.asarray(demo.LEFT_GOAL + demo.RIGHT_GOAL, dtype=float)
    mpc = common.make_dual_arm12(
        True,
        mir=False,
        reference="direct",
        backend=backend,
        eps_abs=eps,
        eps_rel=eps if backend == "osqp" else None,
    )
    mpc.set_goal(goal.tolist())
    for _ in range(packets):
        try:
            add_step(st, mpc.compute_step())
        except mim.Error as exc:
            st["rejected"] = str(exc)
            break
        if common.settled(mpc, goal):
            st["reached"] = True
            break
    st["final_err"] = float(
        np.max(
            np.abs(
                np.asarray(mpc.command_position())[: int(mpc.joint_limit().dof)] - goal
            )
        )
    )
    return finish(st)


def run_sgr(backend: str, eps: float, packets: int) -> dict:
    st = new_stats()
    goal = np.asarray(demo.LEFT_GOAL, dtype=float)
    mpc = common.make_arm(
        0,
        True,
        reference="regulate",
        backend=backend,
        eps_abs=eps,
        eps_rel=eps if backend == "osqp" else None,
    )
    mpc.set_goal(goal.tolist())
    for _ in range(packets):
        try:
            add_step(st, mpc.compute_step())
        except mim.Error as exc:
            st["rejected"] = str(exc)
            break
        if common.settled(mpc, goal):
            st["reached"] = True
            break
    st["final_err"] = float(
        np.max(np.abs(np.asarray(mpc.command_position())[:6] - goal))
    )
    return finish(st)


RUNNERS = {
    "psf": run_psf,
    "dual6d": run_dual6d,
    "dual12d": run_dual12d,
    "sgr": run_sgr,
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", default=",".join(CASES))
    parser.add_argument("--backends", default=",".join(BACKENDS))
    parser.add_argument("--packets", type=int, default=100)
    parser.add_argument("--json", default="")
    args = parser.parse_args()

    cases = [c for c in args.cases.split(",") if c in RUNNERS]
    backends = [b for b in args.backends.split(",") if b in BACKENDS]
    records: list[dict] = []

    print(
        "%-8s %-8s %-7s %6s %5s %7s %7s %6s %6s %7s %8s %8s"
        % (
            "case",
            "backend",
            "eps",
            "win",
            "uncv",
            "w_out",
            "reject",
            "it",
            "mean",
            "p99",
            "maxslack",
            "minh",
        )
    )
    for case in cases:
        for backend in backends:
            eps_list = (
                OSQP_EPS
                if backend == "osqp"
                else PIQP_EPS
                if backend == "piqp"
                else CLARABEL_EPS
            )
            for eps in eps_list:
                st = RUNNERS[case](backend, eps, args.packets)
                records.append({"case": case, "backend": backend, "eps": eps, **st})
                print(
                    "%-8s %-8s %-7.0e %6d %5d %7d %7s %6d %6.2f %7.2f %8.2f %8s"
                    % (
                        case,
                        backend,
                        eps,
                        st["windows"],
                        st["unconverged"],
                        st["w_outside_windows"],
                        "yes" if st["rejected"] else "no",
                        st["last_iterations"],
                        st["solve_mean_ms"] or 0.0,
                        st["solve_p99_ms"] or 0.0,
                        st["max_slack_m"] * 1000.0,
                        "%.4f" % st["min_h_m"] if st["min_h_m"] is not None else "inf",
                    )
                )
                if st["rejected"]:
                    print("    rejected:", st["rejected"][:110])

    if args.json:
        Path(args.json).write_text(json.dumps(records, indent=2))
        print("wrote", args.json)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
