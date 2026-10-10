#!/usr/bin/env python3
"""Isolate MIR tracking from the QP using the demo's exact ball signal.

Execute only sample 1 (16 ms) each cycle; report on a common post-envelope
interval. Optional CSV includes every axis and the actual MIR tau / duration.

With ``--qp`` also run the complete MIM MIR path, with CBF disabled, and report
command/reference state errors on the same time grid.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "example" / "python"))
import ball_track_demo as demo
import microi_mpc as mim


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--look-ahead-time", type=float, nargs="+", default=[0.016, 0.05, 0.1, 0.16, 0.32],
                        help="MIR prediction horizons in seconds")
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--qp", action="store_true", help="also run MIM's MIR+QP path")
    parser.add_argument(
        "--weight-set",
        action="append",
        default=[],
        metavar="V,A,J",
        help="QP tracking weights to scan, e.g. 5,1,0.1; implies --qp",
    )
    args = parser.parse_args()
    if (not np.isfinite(args.duration) or args.duration <= demo.ENVELOPE_S
            or any(not np.isfinite(t) or t < 0.0 for t in args.look_ahead_time)):
        parser.error("duration must exceed the envelope and look-ahead times must be finite and non-negative")
    model = mim.MicroiMPC()
    model.load_robot_model(str(demo.common.ARM_URDF))
    demo.common.apply_speed_scale(model, demo.SPEED_SCALE)
    rows = []
    print("look_ahead_s arm tau_ms T_mean_ms T_p95_ms error_mrad model_mrad lag_ms residual_mrad")
    for look_ahead_time in args.look_ahead_time:
        for arm, spec in enumerate(demo.BALLS):
            cfg = mim.MirRealtimeSourceConfig()
            cfg.dt = demo.DT
            cfg.horizon = 1
            cfg.speed_scale = demo.MIR_SPEED_SCALE
            cfg.mode = mim.MirTrackingMode.PREDICTIVE_FAST
            cfg.look_ahead_time = look_ahead_time
            cfg.adaptive_horizon = False
            source = mim.MirRealtimeSource(model.joint_limit(), cfg)
            q = np.asarray(demo.ARM_START)
            v = np.zeros(demo.AXES)
            a = np.zeros(demo.AXES)
            errors, speeds, durations, model_errors = [], [], [], []
            for k in range(int(args.duration / demo.DT)):
                t = k * demo.DT
                target = demo.ball_state(t, spec)
                window = source.track_to(*[x.tolist() for x in (*target[:3], q, v, a)], k + 1)
                d = source.diagnostics()
                s = window.samples[1]
                q, v, a = [np.asarray(x)[:demo.AXES] for x in (s.position, s.velocity, s.acceleration)]
                truth = demo.ball_state(t + demo.DT, spec)
                error = truth[0] - q
                tau = d["prediction_time_s"]
                model_error = np.asarray(d["predicted_position"])[:demo.AXES] - demo.ball_state(t + tau, spec)[0]
                if t >= demo.ENVELOPE_S:
                    errors.append(error)
                    speeds.append(truth[1])
                    durations.append(d["segment_duration_s"])
                    model_errors.append(np.linalg.norm(model_error))
                if args.csv:
                    for axis in range(demo.AXES):
                        rows.append([look_ahead_time, arm, axis, t + demo.DT, tau, d["segment_duration_s"],
                                     q[axis], truth[0][axis], truth[1][axis], error[axis], model_error[axis]])
            e, velocity = np.asarray(errors), np.asarray(speeds)
            # Least-squares signed lag avoids division by zero at turning points.
            lag = float(np.sum(e * velocity) / np.sum(velocity**2))
            residual = np.linalg.norm(e - lag * velocity, axis=1).mean()
            print(f"{look_ahead_time:12.3f} {arm:3d} {tau*1000:6.1f} {np.mean(durations)*1000:9.1f} "
                  f"{np.percentile(durations,95)*1000:8.1f} {np.linalg.norm(e,axis=1).mean()*1000:10.3f} "
                  f"{np.mean(model_errors)*1000:10.3f} {lag*1000:7.2f} {residual*1000:13.3f}")
    weight_sets = [(5.0, 1.0, 0.1)]
    if args.weight_set:
        weight_sets = []
        for text in args.weight_set:
            try:
                values = tuple(float(x) for x in text.split(","))
            except ValueError as exc:
                parser.error(f"invalid --weight-set {text!r}: {exc}")
            if len(values) != 3 or any(not np.isfinite(x) or x < 0.0 for x in values):
                parser.error("--weight-set must be V,A,J with three non-negative numbers")
            weight_sets.append(values)
    if args.qp or args.weight_set:
        print("\nqp weights look_ahead_s arm q_err_mrad v_err_mrad a_err_mrad nominal_q_mrad tau_ms T_mean_ms")
        for look_ahead_time in args.look_ahead_time:
            for weights in weight_sets:
                demo.LOOK_AHEAD_TIME = look_ahead_time
                demo.ADAPTIVE_HORIZON = False
                arms = [demo.make_track_arm(i, False, "fast", track_weights=weights) for i in range(2)]
                qp_rows = [[] for _ in range(2)]
                failure = None
                for k in range(int(args.duration / demo.DT)):
                    for i, spec in enumerate(demo.BALLS):
                        t = k * demo.DT
                        target = demo.ball_state(t, spec)
                        arms[i].update_target(*[x.tolist() for x in target[:3]])
                    try:
                        steps = [arm.compute_step() for arm in arms]
                    except mim.Error as exc:
                        failure = f"packet={k} time_s={k * demo.DT:.6f}: {exc}"
                        break
                    if k * demo.DT < demo.ENVELOPE_S:
                        continue
                    for i, (arm, step) in enumerate(zip(arms, steps)):
                        q = np.asarray(arm.command_position())[:demo.AXES]
                        v = np.asarray(arm.command_velocity())[:demo.AXES]
                        a = np.asarray(arm.command_acceleration())[:demo.AXES]
                        tq, tv, ta, _ = demo.ball_state((k + 1) * demo.DT, demo.BALLS[i])
                        qn = np.asarray(step.nominal_position)[:demo.AXES]
                        vn = np.asarray(step.nominal_velocity)[:demo.AXES]
                        an = np.asarray(step.nominal_acceleration)[:demo.AXES]
                        qp_rows[i].append((np.linalg.norm(q-tq), np.linalg.norm(v-tv), np.linalg.norm(a-ta),
                                           np.linalg.norm(q-qn), step.mir_prediction_time_s,
                                           step.mir_segment_duration_s, np.linalg.norm(v-vn), np.linalg.norm(a-an)))
                if failure is not None:
                    print(f"FAILED weights={weights} look_ahead_time={look_ahead_time} {failure}")
                    # One arm may already have committed: abandon the entire pair.
                    # Partial trajectories must not enter successful-run statistics.
                    continue
                for i, values in enumerate(qp_rows):
                    arr = np.asarray(values)
                    if not values:
                        continue
                    print(f"{weights[0]:.3g},{weights[1]:.3g},{weights[2]:.3g} {look_ahead_time:12.3f} {i:3d} "
                          f"{arr[:,0].mean()*1000:10.3f} {arr[:,1].mean()*1000:10.3f} "
                          f"{arr[:,2].mean()*1000:10.3f} {arr[:,3].mean()*1000:13.3f} "
                          f"{arr[:,4].mean()*1000:6.1f} {arr[:,5].mean()*1000:10.1f} "
                          f"nominal_v_rad_s={arr[:,6].mean():.6g} nominal_a_rad_s2={arr[:,7].mean():.6g}")
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["look_ahead_time_s", "arm", "axis", "time_s", "tau_s", "segment_duration_s",
                             "command_rad", "ball_rad", "ball_velocity", "signed_error_rad", "model_error_rad"])
            writer.writerows(rows)


if __name__ == "__main__":
    main()
