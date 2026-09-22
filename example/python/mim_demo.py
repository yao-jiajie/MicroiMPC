#!/usr/bin/env python3
"""Shared helpers for the example scripts.

The scripts under example/python/ run directly, not as a package, so this
module sits next to them and is imported by name. Nothing here binds to a
running controller: it only slices joint arrays, scales limits, resolves the
scene / viewer paths and downsamples a finished command for scene_viz.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

import microi_mpc as mim

AXES = len(mim.constants.DEFAULT_C12A_PARK)


def arr(values) -> np.ndarray:
    """The arm axes of a joint vector, as float; extra axes are dropped."""
    return np.asarray(values, dtype=float)[:AXES]


def scale_limits(limit, speed: float):
    limit.velocity_max = arr(limit.velocity_max) * speed
    limit.acceleration_max = arr(limit.acceleration_max) * speed
    limit.jerk_max = arr(limit.jerk_max) * speed
    return limit


def resolve_scene() -> str:
    scene = mim.resolve_scene_dir()
    if not scene:
        raise SystemExit("edit config/scene.local.json")
    return scene


def find_scene_viz(explicit: str = "") -> Path | None:
    """Locate `microi_mpc_scene_viz`: explicit path, env var, then build dirs."""
    if explicit:
        path = Path(explicit)
        return path if path.is_file() else None
    env = os.environ.get("MICROI_MPC_SCENE_VIZ")
    if env and Path(env).is_file():
        return Path(env)
    here = Path(__file__).resolve()
    for path in (
        here.parents[2] / "build" / "example" / "microi_mpc_scene_viz",
        Path.cwd() / "build" / "example" / "microi_mpc_scene_viz",
        here.parents[2] / "build-viz" / "example" / "microi_mpc_scene_viz",
        Path.cwd() / "build-viz" / "example" / "microi_mpc_scene_viz",
    ):
        if path.is_file():
            return path
    return None


def downsample_for_viz(commands, period_s: float, sample_dt: float):
    """Stride a finished command to about `period_s`.

    Returns `(samples, times_s)`; the last sample is always kept so the path
    reaches its endpoint.
    """
    q = np.asarray(commands, dtype=float)
    if q.ndim != 2 or len(q) == 0:
        return q, np.asarray([], dtype=float)
    if len(q) == 1 or period_s <= 0.0:
        return q, np.arange(len(q), dtype=float) * sample_dt
    stride = max(1, int(round(period_s / sample_dt)))
    idx = list(range(0, len(q), stride))
    if idx[-1] != len(q) - 1:
        idx.append(len(q) - 1)
    return q[idx], np.asarray(idx, dtype=float) * sample_dt
