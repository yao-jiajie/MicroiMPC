#!/usr/bin/env python3
"""Offline horizon study of the existing dual-arm demo (no controller sockets).

Run with PYTHONPATH=build-py python3 tools/probe_dual_arm_horizon.py --help.
This wraps compute_step without changing the controller. Dense checks evaluate
the returned jerk analytically; they are not RecordingTransport wire samples.
The JSON records endpoint inconsistency rather than silently treating a clamped
position as the endpoint of the same cubic. Timing excludes geometry replay.
"""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example/python"))
import microi_mpc as mim
import dual_arm_common as common
import dual_arm as demo


def state(mpc):
    n = mpc.joint_limit().dof
    return np.array(
        [
            np.asarray(f())[:n]
            for f in (
                mpc.command_position,
                mpc.command_velocity,
                mpc.command_acceleration,
            )
        ]
    )


def limits(mpc):
    lim = mpc.joint_limit()
    return np.array(
        [
            np.asarray(getattr(lim, k))[: lim.dof]
            for k in (
                "position_min",
                "position_max",
                "velocity_max",
                "acceleration_max",
                "jerk_max",
            )
        ]
    )


def one_step_intervals(s, lim):
    """Exact N=1 hard-row intervals, including PositionMpc chord margins."""
    q, v, a = s
    qlo, qhi, vm, am, jm = lim
    dt = common.DT
    qp, vp = q + v * dt + a * dt**2 / 2, v + a * dt
    qlo, qhi = qlo + am * dt**2 / 8, qhi - am * dt**2 / 8
    vl = vm - jm * dt**2 / 8
    vl = np.where(vl > 0, vl, vm)
    lo = np.array([-jm, (qlo - qp) * 6 / dt**3, (-vl - vp) * 2 / dt**2, (-am - a) / dt])
    hi = np.array([jm, (qhi - qp) * 6 / dt**3, (vl - vp) * 2 / dt**2, (am - a) / dt])
    lower, upper = lo.max(axis=0), hi.min(axis=0)
    names = ("jerk", "position", "velocity", "acceleration")
    return [
        dict(
            axis=int(i),
            lower=float(lower[i]),
            upper=float(upper[i]),
            lower_from=names[lo[:, i].argmax()],
            upper_from=names[hi[:, i].argmin()],
            q=float(q[i]),
            v=float(v[i]),
            a=float(a[i]),
            vmax=float(vm[i]),
            amax=float(am[i]),
            jmax=float(jm[i]),
        )
        for i in np.flatnonzero(lower > upper + 1e-6)
    ]


def cubic(s, j, t):
    q, v, a = s
    return np.array(
        [q + v * t + a * t * t / 2 + j * t**3 / 6, v + a * t + j * t * t / 2, a + j * t]
    )


class Recorder:
    def __init__(self, mpc):
        self.mpc = mpc
        self.lim = limits(mpc)
        self.rows = []
        self.failures = []

    def __getattr__(self, key):
        return getattr(self.mpc, key)

    def compute_step(self):
        before = state(self.mpc)
        start = time.perf_counter()
        try:
            step = self.mpc.compute_step()
        except Exception as exc:
            self.failures.append(
                dict(
                    call=len(self.rows) + 1,
                    error=str(exc),
                    hard_conflicts=one_step_intervals(before, self.lim),
                    before=before.tolist(),
                )
            )
            raise
        wall_ms = 1000 * (time.perf_counter() - start)
        after = state(self.mpc)
        j = np.asarray(step.jerk)[: after.shape[1]].copy()
        self.rows.append(
            dict(
                before=before,
                after=after,
                jerk=j,
                wall_ms=wall_ms,
                slack=step.max_slack,
                backup=step.backup_valid,
                backup_message=step.backup_message,
                state=step.execution_state.name,
                converged=step.solver_converged,
                solve_ms=step.solve_time_ms,
                iters=step.solver_iterations,
                status=int(step.solver_status),
                pred_h=step.min_predicted_h,
                pred_knot=cubic(before, j, common.DT)[0],
            )
        )
        return step


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--horizon", type=int, default=1)
    p.add_argument("--mode", choices=("12d", "6d"), default="12d")
    p.add_argument("--policy", choices=("track", "sgr"), default="track")
    p.add_argument("--activation", type=float, default=0.25)
    p.add_argument(
        "--speed",
        type=float,
        default=None,
        help="Scale URDF v/a/j (QP, limiter, SGR, Track, MIR share this box). "
        "MIR speed_scale stays 1.0.",
    )
    p.add_argument("--gap", type=int, default=10)
    p.add_argument("--deviation", type=float, default=0.04)
    p.add_argument(
        "--limit-scale",
        type=float,
        default=1.0,
        help="Scale all controller v/a/j limits together",
    )
    p.add_argument("--velocity-weight", type=float, default=5.0)
    p.add_argument("--acceleration-weight", type=float, default=1.0)
    p.add_argument("--iterations", type=int, default=200)
    p.add_argument(
        "--solver-eps",
        type=float,
        default=None,
        help="Set solver_eps_abs/rel for both backends (OSQP ADMM / Clarabel IPM tolerance)",
    )
    p.add_argument("--packets", type=int, default=1250, help="20 seconds at 16 ms")
    p.add_argument(
        "--scenario",
        choices=("crossing", "reverse", "small", "left-only"),
        default="crossing",
    )
    p.add_argument(
        "--goal-offset",
        type=float,
        default=0.0,
        help="Opposite joint-1 goal perturbations in radians",
    )
    p.add_argument("--settle-velocity", type=float, default=0.05)
    p.add_argument("--settle-position", type=float, default=0.02)
    p.add_argument(
        "--stale-after",
        type=float,
        default=0.0,
        help="Wall-clock reference expiry; offline loop is not real-time paced",
    )
    p.add_argument("--no-cbf", action="store_true")
    p.add_argument(
        "--slack-stop",
        type=float,
        default=None,
        help="Override the demo 12D slack stop line [m] (None keeps the demo value)",
    )
    p.add_argument(
        "--scp",
        type=int,
        default=1,
        help="CBF re-linearization passes per window (1 = one q0 anchor)",
    )
    p.add_argument(
        "--scp-stride",
        type=int,
        default=1,
        help="Re-anchor every N-th constrained step (last step always included)",
    )
    p.add_argument(
        "--cbf-stride",
        type=int,
        default=None,
        help="CbfConfig::constrained_step_stride; None keeps the library default (4)",
    )
    p.add_argument(
        "--soft-min",
        type=float,
        default=None,
        help="CbfConfig::soft_min_temperature_m; None keeps the library default (0)",
    )
    p.add_argument("--decay-gamma", type=float, default=None)
    p.add_argument("--margin-growth", type=float, default=None)
    p.add_argument("--barrier-scale", type=float, default=None)
    p.add_argument("--slack-linear", type=float, default=None)
    p.add_argument("--slack-quadratic", type=float, default=None)
    p.add_argument(
        "--jerk-weight",
        type=float,
        default=None,
        help="mpc.weight_track_jerk; None keeps the library default",
    )
    p.add_argument(
        "--backend",
        choices=("osqp", "clarabel"),
        default="osqp",
        help="QP solver backend; clarabel needs a build with MICROI_MPC_BUILD_CLARABEL",
    )
    p.add_argument(
        "--dense", action="store_true", help="MORA replay at every analytic 1 ms sample"
    )
    p.add_argument(
        "--strict-stop",
        action="store_true",
        help="Stop experiment immediately on >5 mm slack (not a braking policy)",
    )
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    if args.mode == "6d" and args.policy != "track":
        p.error("existing 6d demo supports Track only")
    common.HORIZON = args.horizon
    common.ACTIVATION_M = args.activation
    common.REPLAN_MIN_GAP = args.gap
    common.DEVIATION_BUDGET_RAD = args.deviation
    common.SETTLE_VEL = args.settle_velocity
    common.SETTLE_RAD = args.settle_position
    home = list(common.DEFAULT_HOME)
    original_goal = demo.LEFT_GOAL + demo.RIGHT_GOAL
    if args.scenario == "small":
        demo.LEFT_GOAL = [home[0] + 0.1, *home[1:]]
        demo.RIGHT_GOAL = [home[0] - 0.1, *home[1:]]
    elif args.scenario == "left-only":
        demo.RIGHT_GOAL = home.copy()
    elif args.scenario == "reverse":
        demo.LEFT_GOAL, demo.RIGHT_GOAL = home.copy(), home.copy()
    demo.LEFT_GOAL[0] += args.goal_offset
    demo.RIGHT_GOAL[0] -= args.goal_offset
    speed = (
        args.speed if args.speed is not None else (0.25 if args.mode == "12d" else 0.6)
    )
    common.SPEED_SCALE = speed
    if args.slack_stop is not None:
        demo.SLACK_STOP_M = args.slack_stop
    original_config = common.base_config

    def config(*a, **kw):
        cfg = original_config(*a, **kw)
        cfg.mpc.weight_track_velocity = args.velocity_weight
        cfg.mpc.weight_track_acceleration = args.acceleration_weight
        cfg.mpc.max_solver_iterations = args.iterations
        if args.solver_eps is not None:
            cfg.mpc.solver_eps_abs = args.solver_eps
            cfg.mpc.solver_eps_rel = args.solver_eps
        cfg.track.stale_after_s = args.stale_after
        cfg.cbf.scp_iterations = args.scp
        cfg.cbf.scp_stride = args.scp_stride
        if args.cbf_stride is not None:
            cfg.cbf.constrained_step_stride = args.cbf_stride
        if args.soft_min is not None:
            cfg.cbf.soft_min_temperature_m = args.soft_min
        if args.decay_gamma is not None:
            cfg.cbf.decay_gamma = args.decay_gamma
        if args.margin_growth is not None:
            cfg.cbf.margin_growth_per_step_m = args.margin_growth
        if args.barrier_scale is not None:
            cfg.cbf.barrier_length_scale_m = args.barrier_scale
        if args.slack_linear is not None:
            cfg.cbf.slack_weight_linear = args.slack_linear
        if args.slack_quadratic is not None:
            cfg.cbf.slack_weight_quadratic = args.slack_quadratic
        if args.jerk_weight is not None:
            cfg.mpc.weight_track_jerk = args.jerk_weight
        cfg.mpc.qp_backend = (
            mim.QpBackend.CLARABEL if args.backend == "clarabel" else mim.QpBackend.OSQP
        )
        return cfg

    common.base_config = config
    original6, original12 = common.make_arm, common.make_dual_arm12
    recorders = []

    def wrap(m):
        if args.limit_scale != 1:
            initial = m.command_position()
            lim = m.joint_limit()
            for k in ("velocity_max", "acceleration_max", "jerk_max"):
                setattr(
                    lim, k, (np.asarray(getattr(lim, k)) * args.limit_scale).tolist()
                )
            m.set_joint_limit(lim)
            # The model setter alone does not rebuild QP/limiter limit copies.
            m.configure(
                config(
                    not args.no_cbf,
                    args.policy == "track",
                    max_rows=24 if lim.dof == 12 else 16,
                )
            )
            m.reset(initial)
        r = Recorder(m)
        recorders.append(r)
        return r

    def make6(index, *a, **kw):
        m = original6(index, *a, **kw)
        if args.scenario == "reverse":
            m.reset(original_goal[index * 6 : (index + 1) * 6])
        return wrap(m)

    def make12(*a, **kw):
        m = original12(*a, **kw)
        if args.scenario == "reverse":
            m.reset(original_goal)
        return wrap(m)

    common.make_arm, common.make_dual_arm12 = make6, make12
    # Optional observer stop only; it does not claim a verified braking exit.
    original_compute = Recorder.compute_step
    if args.strict_stop:

        def strict_compute(self):
            result = original_compute(self)
            if result.max_slack > demo.SLACK_STOP_M:
                raise RuntimeError(
                    "experiment stop: slack above 5 mm; brake not executed"
                )
            return result

        Recorder.compute_step = strict_compute
    summary = dict(parameters=vars(args).copy(), error=None)
    summary["parameters"]["output"] = str(args.output)
    try:
        run = (
            demo.run_12d(args.policy == "track", not args.no_cbf, args.packets)
            if args.mode == "12d"
            else demo.run_6d(not args.no_cbf, args.packets)
        )
        summary.update(reached=run.reached, blocked=run.blocked)
    except Exception as exc:
        summary.update(error=str(exc), reached=False, blocked=False)
    active = [r for r in recorders if r.rows or r.failures]
    summary["failures"] = [f for r in active for f in r.failures]
    rows = [x for r in active for x in r.rows]
    summary["windows_per_instance"] = [len(r.rows) for r in active]
    summary["backup_rejections"] = sum(not x["backup"] for x in rows)
    summary["backup_messages"] = sorted(
        set(x["backup_message"] for x in rows if x["backup_message"])
    )
    summary["states"] = {
        s: sum(x["state"] == s for x in rows)
        for s in sorted(set(x["state"] for x in rows))
    }
    summary["max_slack_m"] = max((x["slack"] for x in rows), default=0)
    summary["nonconverged_windows"] = sum(not x["converged"] for x in rows)
    summary["first_backup_rejection"] = (
        next((i for i, x in enumerate(active[0].rows) if not x["backup"]), None)
        if active
        else None
    )
    summary["first_slack_over_5mm"] = (
        next((i for i, x in enumerate(active[0].rows) if x["slack"] > 0.005), None)
        if active
        else None
    )
    summary["final_max_abs_velocity"] = max(
        (float(np.max(np.abs(r.rows[-1]["after"][1]))) for r in active if r.rows),
        default=0,
    )
    summary["final_goal_error_rad"] = (
        float(
            np.max(
                np.abs(
                    np.concatenate([r.rows[-1]["after"][0] for r in active if r.rows])
                    - np.array(demo.LEFT_GOAL + demo.RIGHT_GOAL)
                )
            )
        )
        if active and all(r.rows for r in active)
        else None
    )
    summary["solver_iterations"] = (
        dict(
            mean=float(np.mean([x["iters"] for x in rows])),
            p99=float(np.percentile([x["iters"] for x in rows], 99)),
            max=int(max(x["iters"] for x in rows)),
        )
        if rows
        else {}
    )
    summary["timing_ms"] = (
        {
            k: dict(
                mean=float(np.mean([x[k] for x in rows])),
                p99=float(np.percentile([x[k] for x in rows], 99)),
                max=float(max(x[k] for x in rows)),
            )
            for k in ("wall_ms", "solve_ms")
        }
        if rows
        else {}
    )
    # Linearized barrier (after the brake margin) at the constrained knots.
    predicted_h = [x["pred_h"] for x in rows if np.isfinite(x["pred_h"])]
    summary["predicted_min_h_m"] = min(predicted_h) if predicted_h else None
    # Window-to-window jerk jumps of the played first window, in units of
    # j_max: a full-box reversal is 2.0. Smoothness proxy for form changes.
    jerk_stats = []
    for r in active:
        if len(r.rows) < 2:
            continue
        jumps = np.asarray([x["jerk"] for x in r.rows])
        jm = r.lim[4][: jumps.shape[1]]
        delta = np.diff(jumps, axis=0) / jm
        signs = np.sign(jumps)
        flips = int(
            np.sum((signs[1:] * signs[:-1] < 0).any(axis=1))
        )
        jerk_stats.append(
            dict(
                axes=int(jumps.shape[1]),
                rms=float(np.sqrt(np.mean(delta**2))),
                max=float(np.max(np.abs(delta))),
                reversal_windows=flips,
            )
        )
    summary["jerk_step_delta"] = jerk_stats
    mismatch = np.zeros(3)
    ratios = np.zeros(3)
    position_violation = 0.0
    first_bad_end = None
    for r in active:
        qlo, qhi, vm, am, jm = r.lim
        for k, x in enumerate(r.rows):
            mismatch = np.maximum(
                mismatch,
                np.max(
                    np.abs(cubic(x["before"], x["jerk"], common.DT) - x["after"]),
                    axis=1,
                ),
            )
            for t in np.arange(1, 17) * 0.001:
                q, v, a = cubic(x["before"], x["jerk"], t)
                position_violation = max(
                    position_violation, float(np.max(qlo - q)), float(np.max(q - qhi))
                )
                ratios = np.maximum(
                    ratios,
                    [
                        np.max(np.abs(v) / vm),
                        np.max(np.abs(a) / am),
                        np.max(np.abs(x["jerk"]) / jm),
                    ],
                )
            bad = one_step_intervals(x["after"], r.lim)
            if bad and first_bad_end is None:
                first_bad_end = dict(
                    window=k, state=x["state"], backup=x["backup"], hard_conflicts=bad
                )
    summary.update(
        endpoint_mismatch_qva=mismatch.tolist(),
        analytic_max_vaj_ratios=ratios.tolist(),
        analytic_position_violation_rad=position_violation,
        first_infeasible_next_window=first_bad_end,
    )
    # Independent geometry replay: enlarge arm/environment search for auditing.
    common.ACTIVATION_M = 2.0

    def audit_config(*a, **kw):
        cfg = original_config(*a, **kw)
        # Keep the demo's self-collision threshold: minimum distance should not
        # be dominated by harmless self pairs outside that activation range.
        cfg.collision.max_rows = 256
        cfg.collision.max_rows_per_group = 32
        return cfg

    common.base_config = audit_config
    measurer = original12(True, False)
    minimum, min_h = float("inf"), float("inf")
    unknown = 0
    sample_count = 0
    paired = min((len(r.rows) for r in active), default=0)
    count = paired if args.mode == "6d" else (len(active[0].rows) if active else 0)
    for k in range(count):
        ticks = np.arange(1, 17) * 0.001 if args.dense else [common.DT]
        for t in ticks:
            if args.mode == "6d":
                q = np.concatenate(
                    [
                        cubic(r.rows[k]["before"], r.rows[k]["jerk"], t)[0]
                        for r in active[:2]
                    ]
                )
            else:
                q = cubic(active[0].rows[k]["before"], active[0].rows[k]["jerk"], t)[0]
            result = measurer.barrier_clearance_at(q.tolist())
            distance = result.signed_distance_m
            sample_count += 1
            if not np.isfinite(distance):
                unknown += 1
            else:
                minimum = min(minimum, distance)
                min_h = min(min_h, result.h)
    summary.update(
        geometry_samples=sample_count,
        geometry_unknown_samples=unknown,
        analytic_min_distance_m=minimum if np.isfinite(minimum) else None,
        analytic_min_barrier_h_m=min_h if np.isfinite(min_h) else None,
        unpaired_windows=(
            (max((len(r.rows) for r in active), default=0) - paired)
            if args.mode == "6d"
            else 0
        ),
    )
    # N=1: the whole plan is the first cubic, so the predicted knot the QP
    # linearized against can be replayed against true geometry. gap < 0 means
    # the row was optimistic about the clearance at that knot.
    if args.horizon == 1 and args.mode == "12d" and active and active[0].rows:
        gaps = []
        optimistic = 0
        for x in active[0].rows:
            result = measurer.barrier_clearance_at(np.asarray(x["pred_knot"]).tolist())
            if np.isfinite(result.h) and np.isfinite(x["pred_h"]):
                gap = float(result.h - x["pred_h"])
                gaps.append(gap)
                if gap < 0.0:
                    optimistic += 1
        summary["linearization_gap_m"] = dict(
            mean=float(np.mean(gaps)) if gaps else None,
            min=float(min(gaps)) if gaps else None,
            max=float(max(gaps)) if gaps else None,
            optimistic_windows=optimistic,
            samples=len(gaps),
            scp=args.scp,
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print("RESULT " + json.dumps(summary, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
