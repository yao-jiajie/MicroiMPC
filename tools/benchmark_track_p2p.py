#!/usr/bin/env python3
"""P2P benchmark: internal MIR DIRECT reference on the standard C12A cell.

Samples collision-free joint start/end pairs (endpoint true clearance at least
the CBF air gap), runs each pair offline at 1x speed through the PSF runtime
with the standard tracking/CBF configuration, and reports:

  - step failures (compute_step raised);
  - the true signed clearance sampled along every executed cubic (1 ms fill,
    every --check-stride ms), so a breach between QP knots is caught;
  - solver diagnostics (unconverged windows, max slack) and arrival.

The reference is generated inside C++: update_target() only publishes the goal.

Usage:
    python3 tools/benchmark_track_p2p.py --pairs 50 --seed 7
    python3 tools/benchmark_track_p2p.py --pairs 10 --dump /tmp/opencode/p2p.json
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example" / "python"))

import microi_mpc as mim  # noqa: E402
from mim_demo import resolve_scene  # noqa: E402

PLAN_DT = 0.016
POINTS = int(mim.constants.AGILEBOT_POINTS_PER_SEGMENT)
SAMPLE_DT = float(mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS)
HORIZON = 16

SAFE = 0.02
ACTIVATION = 0.5
CBF_MAX_ROWS = 24
MAX_ROWS_PER_GROUP = 4


def mode_of(name: str) -> mim.MirTrackingMode:
    if name == "direct":
        return mim.MirTrackingMode.DIRECT
    if name == "fast":
        return mim.MirTrackingMode.PREDICTIVE_FAST
    if name == "optimize":
        return mim.MirTrackingMode.PREDICTIVE_OPTIMIZED
    if name == "predictive":
        return mim.MirTrackingMode.PREDICTIVE
    raise SystemExit(f"unknown mode: {name}")


def standard_config(
    mode: str, speed_scale: float, brake_margin: bool = True
) -> mim.MicroiMPCConfig:
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = HORIZON
    cfg.reference_strategy = mim.ReferenceStrategy.MIR
    cfg.mir.mode = mode_of(mode)
    cfg.mir.speed_scale = speed_scale
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.mpc.polish = False
    cfg.cbf.enabled = True
    cfg.cbf.slack.weight_quadratic = 1e6
    cfg.cbf.slack.weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.0
    cfg.cbf.safety.margin.brake_margin_knots = (
        mim.KnotSelection.ALL if brake_margin else mim.KnotSelection.NONE
    )
    cfg.cbf.decay.margin.brake_margin_knots = (
        mim.KnotSelection.ALL if brake_margin else mim.KnotSelection.NONE
    )
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.max_rows = CBF_MAX_ROWS
    cfg.collision.safe_distance_m = SAFE
    cfg.collision.activation_distance_m = ACTIVATION
    cfg.collision.max_rows = CBF_MAX_ROWS
    cfg.collision.max_rows_per_group = MAX_ROWS_PER_GROUP
    return cfg


def joint_limits(stream: mim.MicroiMPC) -> tuple[np.ndarray, np.ndarray]:
    limit = stream.joint_limit()
    n = int(limit.dof)
    return (
        np.asarray(limit.position_min, dtype=float)[:n],
        np.asarray(limit.position_max, dtype=float)[:n],
    )


def sample_config(
    rng: np.random.Generator, park: np.ndarray, lo: np.ndarray, hi: np.ndarray
) -> np.ndarray:
    if rng.random() < 0.7:
        q = park + rng.normal(0.0, 0.4, size=park.shape)
    else:
        q = rng.uniform(lo, hi)
    return np.clip(q, lo, hi)


def endpoint_barrier(measurer: mim.MicroiMPC, q: np.ndarray) -> float:
    """Barrier h = true distance minus the deducted air gap [m]; h > 0 is clear."""
    return float(measurer.barrier_clearance_at(q.tolist()).h)


def sample_pair(
    rng: np.random.Generator,
    measurer: mim.MicroiMPC,
    park: np.ndarray,
    lo: np.ndarray,
    hi: np.ndarray,
    min_travel_rad: float,
    min_barrier_m: float,
    tries: int = 4000,
) -> tuple[np.ndarray, np.ndarray] | None:
    for _ in range(tries):
        start = sample_config(rng, park, lo, hi)
        goal = sample_config(rng, park, lo, hi)
        if float(np.max(np.abs(goal - start))) < min_travel_rad:
            continue
        if endpoint_barrier(measurer, start) < min_barrier_m:
            continue
        if endpoint_barrier(measurer, goal) < min_barrier_m:
            continue
        return start, goal
    return None


def cubic_samples(
    before: np.ndarray, jerk: np.ndarray, stride: int
) -> list[np.ndarray]:
    """1 ms samples of the executed window, every `stride`-th plus the last."""
    q0, v0, a0 = before
    step = max(1, stride)
    indices = list(range(step - 1, POINTS, step))
    if POINTS - 1 not in indices:
        indices.append(POINTS - 1)
    out = []
    for k in indices:
        t = float(k + 1) * SAMPLE_DT
        out.append(q0 + v0 * t + 0.5 * a0 * t * t + jerk * t * t * t / 6.0)
    return out


def run_pair(
    stream: mim.MicroiMPC,
    start: np.ndarray,
    goal: np.ndarray,
    args: argparse.Namespace,
) -> dict:
    stream.reset(start.tolist())
    stream.update_target(goal.tolist())

    record: dict = {
        "start": start.tolist(),
        "goal": goal.tolist(),
        "windows": 0,
        "reached": False,
        "failure": "",
        "timeout": False,
        "min_signed_distance_m": float("inf"),
        "min_barrier_h": float("inf"),
        "min_clearance_pair": "",
        "max_slack": 0.0,
        "unconverged_windows": 0,
        "active_cbf_windows": 0,
        "clamped_windows": 0,
        "settle_error_rad": float("inf"),
    }

    limit = stream.joint_limit()
    n = int(limit.dof)
    q_min = np.asarray(limit.position_min, dtype=float)[:n]
    q_max = np.asarray(limit.position_max, dtype=float)[:n]

    max_windows = int(round(args.max_seconds / PLAN_DT))
    for _ in range(max_windows):
        q0 = np.asarray(stream.command_position(), dtype=float)[:n]
        v0 = np.asarray(stream.command_velocity(), dtype=float)[:n]
        a0 = np.asarray(stream.command_acceleration(), dtype=float)[:n]
        try:
            step = stream.compute_step()
        except mim.Error as exc:
            record["failure"] = str(exc)
            return record

        jerk = np.asarray(step.jerk, dtype=float)[:n]
        record["windows"] += 1
        record["max_slack"] = max(record["max_slack"], float(step.max_slack))
        if not step.solver_converged:
            record["unconverged_windows"] += 1
        if step.active_cbf:
            record["active_cbf_windows"] += 1

        end_q = (
            q0 + v0 * PLAN_DT + 0.5 * a0 * PLAN_DT * PLAN_DT + jerk * PLAN_DT**3 / 6.0
        )
        if (
            float(np.max(np.abs(np.asarray(step.command_rad, dtype=float)[:n] - end_q)))
            > 1e-9
        ):
            record["clamped_windows"] += 1

        for sample in cubic_samples((q0, v0, a0), jerk, args.check_stride):
            if np.any(sample < q_min - 1e-9) or np.any(sample > q_max + 1e-9):
                record["failure"] = "cubic sample outside the position box"
                return record
            clearance = stream.barrier_clearance_at(sample.tolist())
            if clearance.signed_distance_m < record["min_signed_distance_m"]:
                record["min_signed_distance_m"] = float(clearance.signed_distance_m)
                record["min_clearance_pair"] = clearance.closest_pair
            record["min_barrier_h"] = min(record["min_barrier_h"], float(clearance.h))

        command = np.asarray(stream.command_position(), dtype=float)[:n]
        velocity = np.asarray(stream.command_velocity(), dtype=float)[:n]
        record["settle_error_rad"] = float(np.max(np.abs(command - goal)))
        if record["settle_error_rad"] < 0.01 and float(np.max(np.abs(velocity))) < 0.02:
            record["reached"] = True
            return record

    record["timeout"] = True
    return record


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--pairs", type=int, default=30, help="start/end pairs to sample"
    )
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument(
        "--mode", choices=("direct", "fast", "optimize", "predictive"), default="direct"
    )
    parser.add_argument("--speed-scale", type=float, default=1.0)
    parser.add_argument(
        "--max-seconds", type=float, default=20.0, help="give up on one pair"
    )
    parser.add_argument(
        "--check-stride", type=int, default=4, help="sample the 1 ms fill every N ms"
    )
    parser.add_argument("--min-travel-rad", type=float, default=0.3)
    parser.add_argument(
        "--min-endpoint-barrier-m",
        type=float,
        default=0.001,
        help="endpoint barrier h = distance - deducted gap required (self gap is 1 mm)",
    )
    parser.add_argument(
        "--no-brake-margin",
        action="store_true",
        help="Safety/Decay margin.brake_margin_knots = NONE (brake-margin A/B)",
    )
    parser.add_argument("--dump", type=str, default="")
    args = parser.parse_args()

    if not (0.0 < args.speed_scale <= 1.0):
        print("speed-scale must be in (0, 1]", file=sys.stderr)
        return 2

    stream = mim.MicroiMPC()
    stream.configure(
        standard_config(args.mode, args.speed_scale, not args.no_brake_margin)
    )
    info = stream.load_scene(resolve_scene())
    print(
        f"scene  cell={info.cell_id}  safe={SAFE * 1e3:.0f} mm  "
        f"act={ACTIVATION * 1e3:.0f} mm  rows={CBF_MAX_ROWS}  mode={args.mode}  "
        f"speed_scale={args.speed_scale:g}  brake_margin="
        f"{'off' if args.no_brake_margin else 'on'}"
    )

    measurer = stream  # same configured instance: barrier_clearance_at() is stateless
    limit = stream.joint_limit()
    n = int(limit.dof)
    park = np.asarray(mim.constants.DEFAULT_C12A_PARK, dtype=float)[:n]
    lo = np.asarray(limit.position_min, dtype=float)[:n] + 0.05
    hi = np.asarray(limit.position_max, dtype=float)[:n] - 0.05
    rng = np.random.default_rng(args.seed)

    pairs: list[tuple[np.ndarray, np.ndarray]] = []
    while len(pairs) < args.pairs:
        pair = sample_pair(
            rng,
            measurer,
            park,
            lo,
            hi,
            args.min_travel_rad,
            args.min_endpoint_barrier_m,
        )
        if pair is None:
            print("could not sample a barrier-clear pair; stopping", file=sys.stderr)
            break
        pairs.append(pair)

    results = []
    t0 = time.perf_counter()
    for index, (start, goal) in enumerate(pairs, start=1):
        result = run_pair(stream, start, goal, args)
        results.append(result)
        status = (
            "FAIL" if result["failure"] else ("timeout" if result["timeout"] else "ok")
        )
        print(
            f"pair {index:3d}/{len(pairs)}  {status:7s}  windows={result['windows']:4d}  "
            f"reached={int(result['reached'])}  slack={result['max_slack'] * 1e3:7.3f} mm  "
            f"min_d={result['min_signed_distance_m'] * 1e3:8.3f} mm"
            + (f"  error={result['failure']}" if result["failure"] else "")
        )
    wall = time.perf_counter() - t0

    failures = [r for r in results if r["failure"]]
    timeouts = [r for r in results if r["timeout"]]
    reached = [r for r in results if r["reached"]]
    collisions = [r for r in results if r["min_signed_distance_m"] < 0.0]
    breaches = [r for r in results if r["min_barrier_h"] < 0.0]
    global_min = min(
        (r["min_signed_distance_m"] for r in results), default=float("inf")
    )
    global_min_h = min((r["min_barrier_h"] for r in results), default=float("inf"))
    max_slack = max((r["max_slack"] for r in results), default=0.0)

    print()
    print(
        f"summary  pairs={len(results)}  reached={len(reached)}  step_failures={len(failures)}  "
        f"timeouts={len(timeouts)}  collisions={len(collisions)}  barrier_breaches={len(breaches)}"
    )
    print(
        f"         wall={wall:.1f} s  min_signed_distance={global_min * 1e3:.3f} mm  "
        f"min_barrier_h={global_min_h * 1e3:.3f} mm  max_slack={max_slack * 1e3:.3f} mm"
    )
    for r in failures:
        print(f"  failure: {r['failure']}")
    for r in collisions:
        print(
            f"  collision: min_d={r['min_signed_distance_m'] * 1e3:.3f} mm  pair={r['min_clearance_pair']}"
        )
    for r in breaches:
        print(
            f"  barrier breach: h={r['min_barrier_h'] * 1e3:.3f} mm  "
            f"pair={r['min_clearance_pair']}  reached={int(r['reached'])}  timeout={int(r['timeout'])}"
        )

    if args.dump:
        Path(args.dump).parent.mkdir(parents=True, exist_ok=True)
        Path(args.dump).write_text(
            json.dumps(
                {
                    "seed": args.seed,
                    "mode": args.mode,
                    "speed_scale": args.speed_scale,
                    "brake_margin": not args.no_brake_margin,
                    "safe_distance_m": SAFE,
                    "pairs": len(results),
                    "reached": len(reached),
                    "step_failures": len(failures),
                    "timeouts": len(timeouts),
                    "collisions": len(collisions),
                    "barrier_breaches": len(breaches),
                    "min_signed_distance_m": (
                        None if global_min == float("inf") else global_min
                    ),
                    "min_barrier_h": (
                        None if global_min_h == float("inf") else global_min_h
                    ),
                    "max_slack": max_slack,
                    "wall_s": wall,
                    "results": results,
                },
                indent=2,
            )
        )
        print(f"wrote {args.dump}")

    return 1 if (failures or collisions) else 0


if __name__ == "__main__":
    sys.exit(main())
