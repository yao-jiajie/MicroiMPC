"""Measure identical obstacle-free MPCs and an optional static-scene local move.

Run with the freshly built module on PYTHONPATH. Timings include Python dispatch,
reference preparation and acceptance checks; scene loading is excluded. No robot
transport is opened. The scene case has a different constraint policy from the
legacy backends and is deliberately reported separately.
"""

import argparse
import json
import time

import numpy as np
import microi_mpc as mim


def stats(values):
    return {"median_ms": float(np.median(values)), "p99_ms": float(np.percentile(values, 99)),
            "max_ms": float(np.max(values))}


def make_stream(backend, horizon, scene):
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = cfg.mpc.dt = 0.016
    cfg.mpc.horizon = horizon
    cfg.mpc.qp_backend = backend
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = scene
    cfg.cbf.max_rows = 200
    cfg.collision.max_rows = cfg.collision.max_rows_per_group = 4096
    cfg.cbf.prediction.max_iterations = 3
    cfg.cbf.prediction.segment_samples = 4
    cfg.collision.safe_distance_m = 0.042
    cfg.collision.activation_distance_m = 0.060
    cfg.collision.self_activation_distance_m = 0.020
    stream = mim.MicroiMPC()
    stream.configure(cfg)
    start = list(mim.constants.DEFAULT_C12A_PARK) if scene else [0.0] * 6
    if scene:
        stream.load_scene(mim.resolve_scene_dir())
    stream.reset(start)
    goal = start.copy()
    goal[0] += 0.005 if scene else 0.1
    stream.set_goal(goal)
    return stream


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=100)
    parser.add_argument("--horizons", type=int, nargs="+", default=[16, 32, 64])
    parser.add_argument("--scene", action="store_true")
    parser.add_argument("--scene-samples", type=int, default=10)
    args = parser.parse_args()
    if args.samples < 1 or args.scene_samples < 1 or min(args.horizons) < 1:
        parser.error("samples and horizons must be positive")
    for horizon in args.horizons:
        for name, backend in [("piqp", mim.QpBackend.PIQP), ("hpipm", mim.QpBackend.HPIPM)]:
            stream = make_stream(backend, horizon, False)
            for _ in range(5):
                stream.prepare_step()
            elapsed = []
            for _ in range(args.samples):
                begin = time.perf_counter()
                out = stream.prepare_step()
                elapsed.append((time.perf_counter() - begin) * 1000)
                assert out.solver_success and out.max_slack == 0
            print(json.dumps({"case": "identical_obstacle_free", "backend": name, "horizon": horizon,
                              "samples": len(elapsed), **stats(elapsed)}), flush=True)
        if args.scene:
            stream = make_stream(mim.QpBackend.HPIPM, horizon, True)
            elapsed, queries, iterations, clearance = [], [], [], []
            for _ in range(args.scene_samples):
                begin = time.perf_counter()
                out = stream.compute_step()
                elapsed.append((time.perf_counter() - begin) * 1000)
                queries.append(out.geometry_queries)
                iterations.append(out.geometry_iterations)
                clearance.append(out.min_geometry_h)
                assert out.max_slack == 0 and out.min_geometry_h >= -1e-5
            print(json.dumps({"case": "static_scene_local_move", "horizon": horizon,
                              "samples": len(elapsed), "min_geometry_h_m": min(clearance),
                              "max_queries": max(queries), "max_outer_iterations": max(iterations),
                              **stats(elapsed)}), flush=True)


if __name__ == "__main__":
    main()
