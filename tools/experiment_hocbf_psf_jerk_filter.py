#!/usr/bin/env python3
"""Experiment: HOCBF-PSF route with Hard CBF and Jerk Filtering.

This script implements and benchmarks the user-proposed control pipeline:
1. Track route (Predictive Safety Filter, PSF) with timed nominal reference (MIR).
2. CBF enforced as an absolute HARD constraint (hard_cbf = True, slack == 0).
3. HOCBF relative-degree 3 handling (Brake Margin / Viability Kernel) vs Naive Hard CBF.
4. Jerk Filtering:
   - Post-filtering: Low-pass filter / slew-rate limit on the QP-generated jerk.
     Evaluates whether phase lag compromises the hard safety guarantee.
   - In-the-loop filtering: QP-internal jerk continuity / deviation regularization.
     Evaluates smoothness vs safety feasibility.
"""

from __future__ import annotations

import argparse
import copy
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

import microi_mpc as mim

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example/python"))
from mim_demo import resolve_scene, scale_limits

# --- Test Scenario (C12A CNC machine cell) ---
START = [2.23518, 1.361, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [1.61787, 0.588721, -1.46917, 2.68441, 1.54869, -1.59173]
SPEED = 1.0
SAMPLE_DT = mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS  # 1 ms
POINTS = mim.constants.AGILEBOT_POINTS_PER_SEGMENT  # 16 points / window
PLAN_DT = SAMPLE_DT * POINTS  # 16 ms QP window
AXES = len(mim.constants.DEFAULT_C12A_PARK)
CBF_MAX_ROWS = 12
SAFE_DISTANCE = 0.01  # 10 mm air gap
ACTIVATION_DISTANCE = 0.15


@dataclass
class ExperimentResult:
    name: str
    description: str
    completed: bool = False
    infeasible_packet: Optional[int] = None
    infeasible_reason: str = ""
    total_packets: int = 0
    duration_s: float = 0.0
    min_h_m: float = float("inf")
    min_predicted_h_m: float = float("inf")
    max_slack_mm: float = 0.0
    final_error_rad: float = 0.0
    final_velocity_rad_s: float = 0.0

    # Jerk & smoothness metrics
    mean_jerk_jump: float = 0.0  # Mean |w_k - w_{k-1}| across windows
    max_jerk_jump: float = 0.0  # Max |w_k - w_{k-1}|
    jerk_flip_count: int = 0  # Sign changes of jerk across windows
    max_acc_rad_s2: float = 0.0
    max_jerk_rad_s3: float = 0.0
    mean_solve_ms: float = 0.0
    p99_solve_ms: float = 0.0

    # Time history for analysis
    t: list[float] = field(default_factory=list)
    h: list[float] = field(default_factory=list)
    jerk: list[np.ndarray] = field(default_factory=list)
    acc: list[np.ndarray] = field(default_factory=list)
    vel: list[np.ndarray] = field(default_factory=list)
    slack: list[float] = field(default_factory=list)


def build_mpc(
    hard_cbf: bool,
    enable_brake_margin: bool,
    weight_track_jerk: float = 0.1,
    qp_backend: mim.QpBackend = mim.QpBackend.OSQP,
) -> mim.MicroiMPC:
    mpc = mim.MicroiMPC()
    mpc.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))

    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.collision.safe_distance_m = SAFE_DISTANCE
    # Activation distance must be large enough to cover the brake stopping distance
    # so the system never enters the active set when already beyond the braking boundary!
    cfg.collision.activation_distance_m = 0.50
    cfg.collision.max_rows = CBF_MAX_ROWS
    cfg.collision.max_rows_per_group = 2

    cfg.cbf.enabled = True
    if hard_cbf:
        cfg.cbf.safety.hard_knots = mim.KnotSelection.ALL
        cfg.cbf.decay.hard_knots = mim.KnotSelection.ALL
        cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
    else:
        cfg.cbf.safety.hard_knots = mim.KnotSelection.NONE
        cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
        cfg.cbf.safety.margin.brake_margin_knots = (
            mim.KnotSelection.ALL if enable_brake_margin else mim.KnotSelection.NONE
        )
    cfg.cbf.decay.margin.brake_margin_knots = (
        mim.KnotSelection.ALL if enable_brake_margin else mim.KnotSelection.NONE
    )
    cfg.cbf.slack.weight_quadratic = 1e6
    cfg.cbf.slack.weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.005
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.max_rows = CBF_MAX_ROWS

    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = weight_track_jerk
    cfg.mpc.qp_backend = qp_backend

    cfg.reference_strategy = mim.ReferenceStrategy.EXTERNAL_WINDOW
    cfg.track.stale_after_s = 0.0

    mpc.configure(cfg)
    mpc.load_scene(resolve_scene(), exclude=mim.default_excluded_devices())
    mpc.reset(START)
    return mpc


def run_experiment(
    name: str,
    description: str,
    hard_cbf: bool,
    enable_brake_margin: bool,
    post_filter_alpha: float = 1.0,  # 1.0 means no post-filtering, < 1.0 is low-pass
    weight_track_jerk: float = 0.1,
    max_packets: int = 250,
) -> ExperimentResult:
    print(f"\n=======================================================")
    print(f"Running Experiment: {name}")
    print(f"Description: {description}")
    print(
        f"Config: hard_cbf={hard_cbf}, brake_margin={enable_brake_margin}, "
        f"post_filter_alpha={post_filter_alpha}, weight_track_jerk={weight_track_jerk}"
    )
    print(f"=======================================================")

    result = ExperimentResult(name=name, description=description)
    mpc = build_mpc(
        hard_cbf=hard_cbf,
        enable_brake_margin=enable_brake_margin,
        weight_track_jerk=weight_track_jerk,
    )

    # 1. Plan initial MIR nominal window
    source_cfg = mim.MirNominalSourceConfig()
    source_cfg.dt = PLAN_DT
    source_cfg.speed_scale = 1.0
    source = mim.MirNominalSource(mpc.joint_limit(), source_cfg)
    planned = source.plan_to_goal(
        START,
        np.zeros(AXES),
        np.zeros(AXES),
        GOAL,
        1,
    )
    mpc.submit_track_reference(planned)

    solve_times = []
    prev_jerk = np.zeros(AXES)
    filtered_jerk = np.zeros(AXES)
    jerk_jumps = []
    flips = 0

    for packet_idx in range(max_packets):
        t_now = packet_idx * PLAN_DT

        # Call compute_step
        t0 = time.perf_counter()
        try:
            step_val = mpc.compute_step()
        except Exception as exc:
            result.infeasible_packet = packet_idx
            result.infeasible_reason = str(exc)
            print(
                f"  [!] QP Infeasible/Failed at packet {packet_idx} (t={t_now:.3f}s): {exc}"
            )
            break

        solve_ms = (time.perf_counter() - t0) * 1000.0
        solve_times.append(solve_ms)

        raw_jerk = np.asarray(step_val.jerk)[:AXES]

        # Apply user's post-filtering idea if alpha < 1.0
        if post_filter_alpha < 1.0:
            if packet_idx == 0:
                applied_jerk = raw_jerk.copy()
            else:
                applied_jerk = (
                    1.0 - post_filter_alpha
                ) * filtered_jerk + post_filter_alpha * raw_jerk
            filtered_jerk = applied_jerk.copy()
        else:
            applied_jerk = raw_jerk.copy()

        # Record metrics
        h_val = step_val.min_barrier_h
        result.min_h_m = min(result.min_h_m, h_val)
        result.min_predicted_h_m = min(
            result.min_predicted_h_m, step_val.min_predicted_h
        )
        result.max_slack_mm = max(result.max_slack_mm, step_val.max_slack * 1000.0)

        # Jerk smoothness
        if packet_idx > 0:
            jump = np.max(np.abs(applied_jerk - prev_jerk))
            jerk_jumps.append(jump)
            # Count sign flips
            flips += int(
                np.sum(
                    (applied_jerk * prev_jerk < -1e-3)
                    & (np.abs(applied_jerk - prev_jerk) > 5.0)
                )
            )

        prev_jerk = applied_jerk.copy()

        result.t.append(t_now)
        result.h.append(h_val)
        result.jerk.append(applied_jerk)
        result.acc.append(np.asarray(mpc.command_acceleration())[:AXES])
        result.vel.append(np.asarray(mpc.command_velocity())[:AXES])
        result.slack.append(step_val.max_slack * 1000.0)

        # Check convergence
        q_cur = np.asarray(mpc.command_position())[:AXES]
        v_cur = np.asarray(mpc.command_velocity())[:AXES]
        err = np.max(np.abs(q_cur - np.array(GOAL)))
        vel_norm = np.max(np.abs(v_cur))

        if packet_idx % 25 == 0:
            print(
                f"  packet {packet_idx:3d} (t={t_now:5.3f}s): h={h_val * 1000:6.1f}mm, "
                f"slack={step_val.max_slack * 1000:6.2f}mm, err={err:6.4f}rad, |v|={vel_norm:6.4f}rad/s, "
                f"max_jerk={np.max(np.abs(applied_jerk)):6.1f}rad/s^3"
            )

        if err < 0.005 and vel_norm < 0.01 and packet_idx > 50:
            result.completed = True
            result.total_packets = packet_idx + 1
            result.duration_s = t_now
            result.final_error_rad = err
            result.final_velocity_rad_s = vel_norm
            print(
                f"  [+] Target reached and settled at packet {packet_idx} ({t_now:.3f}s)!"
            )
            break
    else:
        result.total_packets = max_packets
        result.duration_s = max_packets * PLAN_DT
        result.final_error_rad = np.max(
            np.abs(np.asarray(mpc.command_position())[:AXES] - np.array(GOAL))
        )
        result.final_velocity_rad_s = np.max(
            np.abs(np.asarray(mpc.command_velocity())[:AXES])
        )

    if jerk_jumps:
        result.mean_jerk_jump = float(np.mean(jerk_jumps))
        result.max_jerk_jump = float(np.max(jerk_jumps))
    result.jerk_flip_count = flips

    if result.acc:
        result.max_acc_rad_s2 = float(np.max(np.abs(np.array(result.acc))))
    if result.jerk:
        result.max_jerk_rad_s3 = float(np.max(np.abs(np.array(result.jerk))))

    if solve_times:
        result.mean_solve_ms = float(np.mean(solve_times))
        result.p99_solve_ms = float(np.percentile(solve_times, 99))

    return result


def main():
    experiments = [
        # 1. Baseline: Soft CBF with default slack penalty
        dict(
            name="1_Baseline_Soft_CBF",
            description="Default SCM Track: Soft CBF with quadratic/linear slack penalties",
            hard_cbf=False,
            enable_brake_margin=True,
            post_filter_alpha=1.0,
            weight_track_jerk=0.1,
        ),
        # 2. Naive Hard CBF without HOCBF Brake Margin
        dict(
            name="2_Naive_Hard_CBF_No_Margin",
            description="Pure 1st-order Hard CBF (slack=0), NO brake margin (Relative degree 3 ignored)",
            hard_cbf=True,
            enable_brake_margin=False,
            post_filter_alpha=1.0,
            weight_track_jerk=0.1,
        ),
        # 3. HOCBF-PSF Hard CBF (with Brake Margin / Viability Kernel)
        dict(
            name="3_HOCBF_Hard_CBF_Raw_Jerk",
            description="HOCBF-PSF: Hard CBF (slack=0) with relative-degree 3 brake margin, raw jerk output",
            hard_cbf=True,
            enable_brake_margin=True,
            post_filter_alpha=1.0,
            weight_track_jerk=0.1,
        ),
        # 4. User proposal: Hard CBF + Post-filtering the generated jerk (moderate alpha=0.5)
        dict(
            name="4_Hard_CBF_PostFilter_Alpha_0.5",
            description="Hard CBF + Moderate Post-Filter on generated jerk (alpha=0.5)",
            hard_cbf=True,
            enable_brake_margin=True,
            post_filter_alpha=0.5,
            weight_track_jerk=0.1,
        ),
        # 5. User proposal: Hard CBF + Post-filtering the generated jerk (aggressive alpha=0.2)
        dict(
            name="5_Hard_CBF_PostFilter_Alpha_0.2",
            description="Hard CBF + Strong Post-Filter on generated jerk (alpha=0.2)",
            hard_cbf=True,
            enable_brake_margin=True,
            post_filter_alpha=0.2,
            weight_track_jerk=0.1,
        ),
        # 6. Alternative: In-the-loop Jerk Regularization (Smooth QP inside PSF)
        dict(
            name="6_Hard_CBF_InLoop_Smooth_Jerk",
            description="Hard CBF + In-the-loop Jerk Smoothness (weight_track_jerk=2.0)",
            hard_cbf=True,
            enable_brake_margin=True,
            post_filter_alpha=1.0,
            weight_track_jerk=2.0,
        ),
    ]

    results = []
    for exp in experiments:
        res = run_experiment(**exp)
        results.append(res)

    print("\n" + "=" * 105)
    print(f"{'EXPERIMENT COMPARISON SUMMARY':^105}")
    print("=" * 105)
    header = (
        f"{'Experiment':<32} | {'Status':<11} | {'Min h(mm)':<10} | {'Slack(mm)':<10} | "
        f"{'Max ΔJerk':<10} | {'Flips':<6} | {'Max |J|':<8} | {'Solve(ms)':<9}"
    )
    print(header)
    print("-" * 105)

    for r in results:
        status_str = (
            "Completed"
            if r.completed
            else (f"Fail@{r.infeasible_packet}" if r.infeasible_packet else "Timeout")
        )
        min_h_str = f"{r.min_h_m * 1000.0:7.2f}" if r.min_h_m < 1e5 else "N/A"
        print(
            f"{r.name:<32} | {status_str:<11} | {min_h_str:<10} | {r.max_slack_mm:10.2f} | "
            f"{r.max_jerk_jump:10.2f} | {r.jerk_flip_count:6d} | {r.max_jerk_rad_s3:8.1f} | {r.mean_solve_ms:9.2f}"
        )
    print("=" * 105)


if __name__ == "__main__":
    main()
