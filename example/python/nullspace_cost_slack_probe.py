#!/usr/bin/env python3
"""When CBF slack rises, how much of (q_pref - q) survives P_G.

Offline diagnostic on the realtime.py regulate configuration (poses, 16 ms x 16,
SAFE, nullspace_cost enabled). Every window the script re-queries the
geometry itself (the runtime does not expose its rows) and measures how much
of the preference direction delta = q_pref - q survives the closest-row
projector P_1 = I - gg'/(g'g) and the stacked active-row projector
P_G = I - G^+ G, then compares the clipped theoretical tangent step against
the value the QP actually applied (tangent_cost_norm_rad).

Readout:
  r_G ~ 0 at slack windows  -> the common nullspace has no room left along
                               the preference: the cost has nothing to pull.
  r_G large but cost << clip -> the mechanism is budget/yield limited, not
                               idle.
  r_1 >> r_G                 -> the closest row overestimates the available
                               tangent (common nullspace is conservative).
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import microi_mpc as mim

sys.path.insert(0, str(Path(__file__).resolve().parent))

import realtime as demo  # noqa: E402

PREFERRED = np.array(
    [1.53518, 2.22961, -2.29365, 0.693947, -0.107332, -1.56964], dtype=float
)
HOLD_MM = mim.constants.BARRIER_HOLD_M * 1000.0
N = len(mim.constants.DEFAULT_C12A_PARK)
COST_GAIN = 50.0
COST_STEP = 1.0e-2
COST_YIELD = 0.1


def projector_closest(grad: np.ndarray) -> np.ndarray:
    g = np.asarray(grad, dtype=float)
    gg = float(g @ g)
    if gg <= 0.0:
        return np.eye(N)
    return np.eye(N) - np.outer(g, g) / gg


def projector_stacked(grads: list[np.ndarray]) -> np.ndarray:
    G = np.vstack(grads)
    return np.eye(N) - np.linalg.pinv(G) @ G


def project_stats(P: np.ndarray, delta: np.ndarray) -> tuple[float, float, float]:
    raw = float(np.linalg.norm(delta))
    tan = float(np.linalg.norm(P @ delta))
    ratio = tan / raw if raw > 0.0 else 0.0
    return raw, tan, ratio


def main() -> int:
    start = demo.arr(demo.START)
    goal = demo.arr(demo.GOAL)
    stream = demo.make_regulate_stream(start, goal)

    qcfg = mim.CollisionQueryConfig()
    qcfg.safe_distance_m = demo.SAFE
    qcfg.witness_hysteresis_m = 0.0
    query = mim.CollisionQuery()
    query.load_scene(demo.resolve_scene(), qcfg, exclude=demo.EXCLUDE)

    print(
        f"recipe  start={np.array2string(start, precision=5)}  "
        f"goal={np.array2string(goal, precision=5)}"
    )
    print(
        f"cost    enabled gain={COST_GAIN}  step={COST_STEP} rad  "
        f"yield={COST_YIELD}  safe={demo.SAFE * 1000:.0f} mm  speed={demo.SPEED}"
    )
    print(
        f"{'k':>5} {'slack_mm':>9} {'h_mm':>8} {'rows':>4}  "
        f"{'||d||':>7} {'||P1 d||':>8} {'r1':>6} "
        f"{'||PG d||':>8} {'rG':>6} {'clip':>7} {'cost':>7}"
    )

    slack_rows = []
    first_slack = None
    q = start.copy()
    max_steps = int(demo.MAX_S / demo.PLAN_DT)
    for k in range(max_steps):
        rows = query.query_cbf_rows(q)
        active = [r for r in rows if r.active]
        delta = PREFERRED - q
        raw = float(np.linalg.norm(delta))
        tan1 = ratio1 = tanG = ratioG = 0.0
        if active:
            closest = min(active, key=lambda r: r.h)
            _, tan1, ratio1 = project_stats(projector_closest(closest.grad), delta)
            _, tanG, ratioG = project_stats(
                projector_stacked([np.asarray(r.grad, dtype=float) for r in active]),
                delta,
            )
        clip = min(tanG, COST_STEP) if tanG > 0 else 0.0

        step = stream.compute_step()
        slack_mm = step.max_slack * 1000.0
        h_mm = step.min_barrier_h * 1000.0
        rec = {
            "k": k,
            "slack_mm": slack_mm,
            "h_mm": h_mm,
            "rows": step.active_cbf_rows,
            "raw": raw,
            "tan1": tan1,
            "ratio1": ratio1,
            "tanG": tanG,
            "ratioG": ratioG,
            "clip": clip,
            "cost": step.tangent_cost_norm_rad,
            "err": float(np.max(np.abs(np.asarray(step.command_rad) - goal))),
        }
        if slack_mm > 0.0:
            slack_rows.append(rec)
            if first_slack is None:
                first_slack = rec
            print(
                f"{k:5d} {slack_mm:9.3f} {h_mm:8.3f} {step.active_cbf_rows:4d}  "
                f"{raw:7.3f} {tan1:8.3f} {ratio1:6.3f} "
                f"{tanG:8.3f} {ratioG:6.3f} {clip:7.4f} {step.tangent_cost_norm_rad:7.4f}"
            )
        q = np.asarray(step.command_rad, dtype=float)
        if rec["err"] < mim.constants.GOAL_SETTLE_RAD:
            print(f"settled at window {k}  err={rec['err'] * 1000:.2f} mrad")
            break
        if slack_mm > HOLD_MM:
            print(
                f"safety-stop at window {k}  slack={slack_mm:.3f} mm > {HOLD_MM:.0f} mm"
            )
            break

    def summarize(name, key):
        xs = np.array([r[key] for r in slack_rows], dtype=float)
        if xs.size == 0:
            return
        print(
            f"  {name:10s}  n={xs.size:3d}  min={xs.min():.4f}  "
            f"med={np.median(xs):.4f}  max={xs.max():.4f}  mean={xs.mean():.4f}"
        )

    print()
    print(f"slack>0 windows: {len(slack_rows)} / ran")
    if first_slack:
        print(
            f"first slack  k={first_slack['k']}  slack={first_slack['slack_mm']:.3f} mm  "
            f"h={first_slack['h_mm']:.3f} mm  "
            f"||d||={first_slack['raw']:.3f}  "
            f"||P_closest d||={first_slack['tan1']:.3f} ({first_slack['ratio1'] * 100:.1f}%)  "
            f"||P_G d||={first_slack['tanG']:.3f} ({first_slack['ratioG'] * 100:.1f}%)  "
            f"clipped={first_slack['clip']:.4f}  "
            f"cost_norm={first_slack['cost']:.4f}"
        )
    if slack_rows:
        print("over slack>0 windows:")
        summarize("||d||", "raw")
        summarize("||P1 d||", "tan1")
        summarize("r1", "ratio1")
        summarize("||PG d||", "tanG")
        summarize("rG", "ratioG")
        summarize("clip step", "clip")
        summarize("cost norm", "cost")
        last = slack_rows[-1]
        print(
            f"last slack   k={last['k']}  slack={last['slack_mm']:.3f} mm  "
            f"err={last['err'] * 1000:.1f} mrad"
        )
    else:
        print("no slack this run — barrier never bought a relaxation")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
