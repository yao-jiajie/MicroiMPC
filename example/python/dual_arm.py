#!/usr/bin/env python3
"""Dual-arm crossing P2P: direct baseline, per-arm 6-D planning, unified 12-D QP.

One scenario, three execution modes (chosen with --mode):

  direct  the 12-D straight line q(s) = (1-s) q_start + s q_goal, no controller.
          Both targets are collision-free, but the synchronized line puts the
          forearms through each other mid-path.
   6d      two independent MicroiMPC instances, one per arm. Each sees the
           partner through set_external_robot_joints(); two QPs per window,
           mutual geometry one window stale.
  12d     one MicroiMPC over q = [q_left, q_right]. One 12-axis QP per window;
          an arm-arm CBF row carries the left Jacobian in columns 0-5 and the
          right in columns 6-11, so the yield is decided inside the solve.

6d and 12d share `--reference`:
  regulate       SGR rest setpoint (set_goal)
  direct         internal MIR, direct Ruckig
  optimize-fast  internal MIR, fast prediction
  optimize       internal MIR, optimized prediction time search
`--no-cbf` drops the barrier. `--bench` times both architectures
on the same run. `--no-viz` skips the MORA replay (default on) and `--plot`
saves the matplotlib traces.

`--case N` selects one of the 100 predefined goal pairs from
`dual_arm_cases.py` (all modes); `--list-cases` prints them. `--no-brake-margin`
turns the Safety/Decay margin.brake_margin_knots masks off for the experiment.

Run:
    pip install -e .
    python3 example/python/dual_arm.py --mode all
    python3 example/python/dual_arm.py --mode 12d --reference direct --no-viz
    python3 example/python/dual_arm.py --mode 6d --reference optimize --no-cbf
    python3 example/python/dual_arm.py --bench --reference regulate
    python3 example/python/dual_arm.py --list-cases
    python3 example/python/dual_arm.py --mode 12d --case 17 --no-viz
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

import microi_mpc as mim

import dual_arm_cases as cases
import dual_arm_common as common

# --- edit these ---
HOME = list(common.DEFAULT_HOME)
# Crossing P2P: both targets clear (6.1 cm apart) and each reachable alone
# (>= 7 cm from the partner at home); the synchronized motion between them
# collides mid-path (-3 cm). This is the case that needs CBF coordination.
LEFT_GOAL = [1.0, 0.6, -2.0, 0.0, 0.5, 0.0]
RIGHT_GOAL = [-0.8, 0.3, -1.6, 0.0, 0.5, 0.0]
# Speed knob: common.SPEED_SCALE scales URDF v/a/j. MIR uses speed_scale=1.0.
# Reference: regulate | direct | optimize-fast | optimize | predictive. --reference overrides.
REFERENCE = "optimize"
PACKETS = 420
BENCH_PACKETS = 300
DUMP = str(Path(__file__).resolve().parent / "output" / "microi_mpc_dual_arm_modes")
# --- end knobs ---

AXES = common.AXES


# --------------------------------------------------------------------------- #
# Result record
# --------------------------------------------------------------------------- #


class Run:
    def __init__(self, label: str) -> None:
        self.label = label
        self.t: list[float] = []
        self.q12: list[np.ndarray] = []
        self.clearance: list[float] = []
        self.pair: list[str] = []
        self.cbf: list[int] = []
        self.slack: list[float] = []
        self.reached = False
        self.min_arm_clearance = float("inf")
        self.solve_ms: list[float] = []

    def push(self, k: int, q12, step, clearance: float, pair: str) -> None:
        self.t.append((k + 1) * common.DT)
        self.q12.append(np.asarray(q12))
        self.clearance.append(clearance)
        self.pair.append(pair)
        self.cbf.append(int(step.active_cbf))
        self.slack.append(step.max_slack)
        if "/robot1/" in pair:
            self.min_arm_clearance = min(self.min_arm_clearance, clearance)


class _FakeStep:
    """The straight line has no controller step; keep the log fields uniform."""

    active_cbf = False
    max_slack = 0.0


def measure12(measurer: mim.MicroiMPC, q12) -> tuple[float, str]:
    c = measurer.barrier_clearance_at(q12)
    return c.signed_distance_m, c.closest_pair


# --------------------------------------------------------------------------- #
# direct: 12-D straight line, no controller
# --------------------------------------------------------------------------- #


def run_direct(samples: int = 60) -> Run:
    run = Run("direct")
    measurer = common.make_dual_arm12(True, False)
    q0 = np.asarray(HOME + HOME, dtype=float)
    q1 = np.asarray(LEFT_GOAL + RIGHT_GOAL, dtype=float)
    for k, s in enumerate(np.linspace(0.0, 1.0, samples)):
        q = q0 + (q1 - q0) * s
        clearance, pair = measure12(measurer, q)
        run.push(k, q, _FakeStep(), clearance, pair)
    return run


# --------------------------------------------------------------------------- #
# 6d: two independent instances (shared runner)
# --------------------------------------------------------------------------- #


def run_6d(cbf: bool, packets: int, reference: str, backend: str) -> Run:
    runner = common.Runner(cbf, reference=reference, backend=backend)
    runner.set_goal(0, LEFT_GOAL)
    runner.set_goal(1, RIGHT_GOAL)
    runner.step(packets, "crossing", stop_when_converged=True)

    run = Run("6d")
    for k in range(len(runner.log["t"])):
        q12 = np.concatenate(
            [runner.log["q"][0][k][:AXES], runner.log["q"][1][k][:AXES]]
        )
        run.t.append(runner.log["t"][k])
        run.q12.append(q12)
        run.clearance.append(runner.log["clearance"][k])
        run.pair.append(runner.log["pair"][k])
        run.cbf.append(max(runner.log["cbf"][0][k], runner.log["cbf"][1][k]))
        run.slack.append(max(runner.log["slack"][0][k], runner.log["slack"][1][k]))
        run.solve_ms.append(runner.log["solve_ms"][k])
    run.reached = runner.converged(0) and runner.converged(1)
    for pair, clearance in zip(run.pair, run.clearance):
        if "/robot1/" in pair:
            run.min_arm_clearance = min(run.min_arm_clearance, clearance)
    return run


# --------------------------------------------------------------------------- #
# 12d: one unified instance
# --------------------------------------------------------------------------- #


def run_12d(cbf: bool, packets: int, reference: str, backend: str) -> Run:
    run = Run("12d")
    mpc = common.make_dual_arm12(cbf, mir=False, reference=reference, backend=backend)
    measurer = common.make_dual_arm12(True, mir=True) if not cbf else mpc
    goal12 = LEFT_GOAL + RIGHT_GOAL
    mpc.set_goal(goal12)

    for k in range(packets):
        step = mpc.compute_step()
        clearance, pair = measure12(measurer, mpc.command_position())
        run.push(k, mpc.command_position(), step, clearance, pair)
        run.solve_ms.append(step.solve_time_ms)
        if common.settled(mpc, goal12):
            run.reached = True
            break
    return run


# --------------------------------------------------------------------------- #
# Reporting / replay
# --------------------------------------------------------------------------- #


def summarize(run: Run) -> None:
    q = run.q12[-1] if run.q12 else np.zeros(2 * AXES)
    goal = np.asarray(LEFT_GOAL + RIGHT_GOAL)
    err = float(np.max(np.abs(q - goal)))
    finite = [c for c in run.clearance if np.isfinite(c)]
    print(
        "%-9s packets=%3d  min arm-arm=%+.4f m (%s)  reached=%s  final|q-goal|=%.4f  "
        "max slack=%.2f mm  cbf-active=%d"
        % (
            run.label,
            len(run.t),
            min(finite) if finite else float("nan"),
            run.pair[int(np.argmin(run.clearance))],
            run.reached,
            err,
            max(run.slack) * 1000.0,
            sum(run.cbf),
        )
    )


def plot_runs(runs: list[Run], no_cbf: bool) -> None:
    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(
        len(runs), 3, figsize=(12.5, 3.0 * len(runs)), squeeze=False
    )
    fig.suptitle(
        "dual-arm crossing P2P: %s"
        % ("CBF on" if not no_cbf else "CBF off (comparison)")
    )
    for row, run in enumerate(runs):
        t = np.asarray(run.t)
        q = np.asarray(run.q12)
        axes[row][0].plot(t, q[:, 0], lw=1.1, color="#2563eb", label="left q1")
        axes[row][0].plot(t, q[:, AXES], lw=1.1, color="#dc2626", label="right q1")
        axes[row][0].axhline(LEFT_GOAL[0], ls=":", lw=0.8, color="#2563eb")
        axes[row][0].axhline(RIGHT_GOAL[0], ls=":", lw=0.8, color="#dc2626")
        axes[row][0].set_ylabel("%s\nq1 [rad]" % run.label)
        axes[row][0].legend(loc="lower right", fontsize=7)

        axes[row][1].plot(
            t, np.asarray(run.clearance) * 1000.0, lw=1.1, color="#059669"
        )
        axes[row][1].axhline(
            common.SAFE_DISTANCE_M * 1000.0, ls=":", lw=0.8, color="#dc2626"
        )
        axes[row][1].axhline(0.0, ls="-", lw=0.6, color="#111827")
        axes[row][1].set_ylabel("clearance [mm]")

        axes[row][2].plot(t, run.cbf, lw=1.0, drawstyle="steps-post", color="#7c3aed")
        axes[row][2].set_yticks([0, 1], labels=["clear", "CBF"])
        axes[row][2].set_ylabel("active CBF")
        for ax in axes[row]:
            ax.grid(True, alpha=0.3)
    for ax in axes[-1]:
        ax.set_xlabel("time [s]")
    fig.tight_layout()
    Path(DUMP).parent.mkdir(parents=True, exist_ok=True)
    out = DUMP + ("_no_cbf" if no_cbf else "") + ".png"
    fig.savefig(out, dpi=140)
    print("plot saved:", out)
    if common.PLOT:
        plt.show()


def replay_in_mora(run: Run) -> int:
    from mim_demo import downsample_for_viz

    q, _ = downsample_for_viz(np.asarray(run.q12), 0.1, common.DT)
    left, right = common.write_two_track_csv(
        q, "%s_%s" % (DUMP, run.label.replace("-", "_"))
    )
    print("replaying %s in MORA" % run.label)
    return common.launch_track_replay(left, right)


def bench(reference: str, backend: str) -> None:
    """Same run, both architectures: is the 12-D QP slower in practice?"""
    print("reference:", reference, "backend:", backend)
    means = []
    for label, runner in (
        ("6d (two QPs)", lambda: run_6d(True, BENCH_PACKETS, reference, backend)),
        ("12d (one QP)", lambda: run_12d(True, BENCH_PACKETS, reference, backend)),
    ):
        wall_start = time.perf_counter()
        run = runner()
        wall_ms = 1000.0 * (time.perf_counter() - wall_start)
        t = np.asarray(run.solve_ms)
        print(
            "%-13s windows=%d  solve mean=%.2f  p50=%.2f  p95=%.2f  p99=%.2f  max=%.2f ms  "
            "wall/window=%.2f ms"
            % (
                label,
                len(t),
                t.mean(),
                np.percentile(t, 50),
                np.percentile(t, 95),
                np.percentile(t, 99),
                t.max(),
                wall_ms / max(1, len(t)),
            )
        )
        means.append(t.mean())
    if means[0] > 0:
        print("12D mean / 6D mean = %.2fx" % (means[1] / means[0]))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("direct", "6d", "12d", "all"), default="all")
    parser.add_argument(
        "--reference",
        choices=common.REFERENCES,
        default=REFERENCE,
        help="6d/12d reference: regulate (SGR), or internal MIR direct / optimize-fast / optimize",
    )
    parser.add_argument(
        "--backend",
        choices=common.BACKENDS,
        default="piqp",
        help="QP backend: piqp (default, product), osqp (warm start) or clarabel (one-shot IPM)",
    )
    parser.add_argument("--no-cbf", action="store_true")
    parser.add_argument("--packets", type=int, default=PACKETS)
    parser.add_argument(
        "--bench", action="store_true", help="time 6d vs 12d on the same run"
    )
    parser.add_argument("--plot", action="store_true")
    parser.add_argument("--no-viz", action="store_true")
    parser.add_argument(
        "--case",
        type=int,
        default=None,
        metavar="N",
        help="1..%d predefined goal pair from dual_arm_cases.py" % cases.COUNT,
    )
    parser.add_argument(
        "--list-cases", action="store_true", help="print the predefined cases and exit"
    )
    parser.add_argument(
        "--no-brake-margin",
        action="store_true",
        help="Safety/Decay margin.brake_margin_knots = NONE (brake-margin A/B)",
    )
    parser.add_argument(
        "--safety-policy",
        choices=("soft", "step1-hard", "full-hard"),
        default="soft",
        help="CBF safety policy: soft horizon, exact hard first step, or full-horizon hard",
    )
    args = parser.parse_args()
    if args.list_cases:
        print(cases.listing())
        return 0
    common.PLOT = args.plot
    if args.case is not None:
        try:
            case = cases.get(args.case)
        except IndexError as exc:
            parser.error(str(exc))
        LEFT_GOAL[:] = case["left"]
        RIGHT_GOAL[:] = case["right"]
        print(
            "case %d/%d %s [%s] goal barrier h=%.1f mm"
            % (
                args.case,
                cases.COUNT,
                case["name"],
                case["category"],
                case["barrier_h_m"] * 1000.0,
            )
        )
    if args.safety_policy != "soft":
        orig_config = common.base_config

        def with_safety_policy(*call_args, **kw):
            cfg = orig_config(*call_args, **kw)
            if args.safety_policy == "step1-hard":
                cfg.cbf.safety.hard_knots = mim.KnotSelection.FIRST
                cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.AFTER_FIRST
            elif args.safety_policy == "full-hard":
                cfg.cbf.safety.hard_knots = mim.KnotSelection.ALL
                cfg.cbf.decay.hard_knots = mim.KnotSelection.ALL
                cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
            return cfg

        common.base_config = with_safety_policy
        print(f"CBF safety policy: {args.safety_policy}")

    if args.no_brake_margin:
        base_config = common.base_config

        def without_brake_margin(*call_args, **kw):
            cfg = base_config(*call_args, **kw)
            cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
            cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.NONE
            return cfg

        common.base_config = without_brake_margin
        print("brake margin: off")
    if args.bench:
        bench(args.reference, args.backend)
        return 0
    print("reference:", args.reference, "backend:", args.backend)

    runs: list[Run] = []
    modes = ("direct", "6d", "12d") if args.mode == "all" else (args.mode,)
    for mode in modes:
        if mode == "direct":
            run = run_direct()
        elif mode == "6d":
            run = run_6d(not args.no_cbf, args.packets, args.reference, args.backend)
        else:
            run = run_12d(not args.no_cbf, args.packets, args.reference, args.backend)
        summarize(run)
        runs.append(run)
        if not args.no_viz:
            replay_in_mora(run)
    if common.PLOT:
        plot_runs(runs, args.no_cbf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
