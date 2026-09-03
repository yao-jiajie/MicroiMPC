#!/usr/bin/env python3
"""Open the MORA teaching pendant on the C12A cell.

Edit the uppercase knobs below, then:

    python3 example/python/teach_pendant.py

Python only finds the scene and launches `microi_mpc_scene_viz --teach`.
Jog in the window, Space / P records joints (rad) to DUMP. Close / Esc finishes.

This is not a controller: it only records joints, nothing reaches the cabinet.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import microi_mpc as mim

# --- edit these ---
START = list(mim.constants.DEFAULT_C12A_PARK)
DUMP = "/tmp/microi_mpc_taught.csv"
SAFE = 0.005
EXCLUDE = mim.default_excluded_devices()
VIZ_BIN = ""  # empty => look next to the build tree
# --- end knobs ---


def find_scene_viz(explicit: str) -> Path | None:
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
    ):
        if path.is_file():
            return path
    return None


def main() -> int:
    scene = mim.resolve_scene_dir()
    if not scene:
        print(
            "edit config/scene.local.json, or set " "config/scene.local.json",
            file=sys.stderr,
        )
        return 1
    binary = find_scene_viz(VIZ_BIN)
    if binary is None:
        print(
            "scene_viz not found. Build with -DMICROI_MPC_BUILD_VIZ=ON.",
            file=sys.stderr,
        )
        return 1

    Path(DUMP).parent.mkdir(parents=True, exist_ok=True)
    pose = ",".join(f"{v:.10g}" for v in START[: mim.constants.NUM_ARM_AXES])
    cmd = [
        str(binary),
        scene,
        "--teach",
        "--pose",
        pose,
        "--dump",
        DUMP,
        "--safe",
        str(SAFE),
    ]
    if EXCLUDE:
        cmd.extend(["--exclude", ",".join(EXCLUDE)])

    print(f"scene  {scene}", flush=True)
    print(f"dump   {DUMP}", flush=True)
    print("opening MORA teaching pendant on the C12A cell.", flush=True)
    print("  1-6 / Shift+1-6  jog joints", flush=True)
    print("  A/D Q/E S/W      jog TCP; hold Shift to rotate", flush=True)
    print("  R                switch jog frame    H help", flush=True)
    print("  Space or P       record current joints", flush=True)
    print("  Backspace        undo last waypoint", flush=True)
    print("  close / Esc      finish and write DUMP", flush=True)
    print("  " + " ".join(cmd), flush=True)
    return subprocess.call(cmd)


if __name__ == "__main__":
    sys.exit(main())
