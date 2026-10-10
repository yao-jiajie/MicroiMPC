#!/usr/bin/env python3
"""Load a checkpoint cell and open it in scene_viz.

The checkpoint ``config.json`` is not the machine-cell schema SceneLoader
reads (``devices``, ``device_<id>/robot_link.urdf``,
``coord_design_transformation`` / ``tool2flange``). This script rewrites a
temporary cell from the components whose URDF files are actually on disk,
then ``microi_mpc_scene_viz`` loads that cell. The arm and flange tools use
``kMixGroup`` (each URDF ``<convex>`` piece). Close the window to exit.

``machine.json`` is the platform component DTO. Geometry comes from
``config.json``; the DTO is only summarized so a missing download is visible.

    python3 example/python/load_checkpoint.py
    python3 example/python/load_checkpoint.py assets/checkpoint_2059524607785832448
    python3 example/python/load_checkpoint.py --no-viz
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

from mim_demo import find_scene_viz

REPO = Path(__file__).resolve().parents[2]
DEFAULT_CHECKPOINT = REPO / "assets" / "checkpoint_2059524607785832448"

# SceneLoader treats is_enabled == 1 as disabled. 2 matches the shipped cells.
_ENABLED = 2


def _pose6(value) -> list[float]:
    if not isinstance(value, list) or len(value) != 6:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    out = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        out.append(float(item))
    return out


def _components(config: dict) -> list[dict]:
    groups = config.get("components")
    if not isinstance(groups, dict):
        raise SystemExit("config.json has no components object")
    rows = []
    for category, entries in groups.items():
        if not isinstance(entries, list):
            continue
        for entry in entries:
            if isinstance(entry, dict) and entry.get("id"):
                rows.append((str(category), entry))
    return rows


def _stage_device(stage: Path, comp_dir: Path, device_id: str, urdf_name: str, arm: bool) -> None:
    """Mirror one comp directory as device_<id>, which is what SceneLoader opens."""
    device = stage / f"device_{device_id}"
    device.mkdir()
    for child in comp_dir.iterdir():
        (device / child.name).symlink_to(child.resolve())
    if arm and urdf_name != "robot_link.urdf":
        (device / "robot_link.urdf").symlink_to((comp_dir / urdf_name).resolve())


def _machine_ids(checkpoint: Path) -> set[str]:
    path = checkpoint / "machine.json"
    if not path.is_file():
        print("machine.json: absent")
        return set()
    machine = json.loads(path.read_text())
    comps = machine.get("machine_comp_dto_list") or []
    ids = {str(item.get("comp_id")) for item in comps if isinstance(item, dict) and item.get("comp_id")}
    print(
        f"machine.json: machine_id={machine.get('machine_id')} "
        f"checkpoint={machine.get('checkpoint')} status={machine.get('status')} "
        f"components={len(ids)}"
    )
    return ids


def build_scene(checkpoint: Path, stage: Path, load_tools: bool) -> dict:
    config = json.loads((checkpoint / "config.json").read_text())
    print(f"checkpoint: {checkpoint}")
    print(f"config.json id={config.get('id')}")
    dto_ids = _machine_ids(checkpoint)

    rows = _components(config)
    by_id = {entry["id"]: (category, entry) for category, entry in rows}
    arm_ids = {entry["id"] for category, entry in rows if category == "robot_arm"}

    devices: dict[str, list] = {"robot_arm": [], "static_obstacle": [], "tools": []}
    referenced_dirs: set[Path] = set()

    print("\ncomponents:")
    for category, entry in rows:
        name = entry.get("name") or entry.get("id")
        urdf_rel = entry.get("urdf_path") or ""
        mounted = entry.get("mounted_component_id") or ""
        parent_link = entry.get("parent_link_name") or ""
        pose = _pose6(entry.get("design_pose"))
        prefix = f"  {category:16} {entry['id']}  {name}"

        if not urdf_rel:
            print(f"{prefix}  (no urdf)")
            continue

        urdf_path = (checkpoint / urdf_rel).resolve()
        referenced_dirs.add(urdf_path.parent)
        if not urdf_path.is_file():
            print(f"{prefix}  MISSING {urdf_rel}")
            continue
        if category == "tools" and not load_tools:
            print(f"{prefix}  skipped (--no-tools)")
            continue

        _stage_device(stage, urdf_path.parent, entry["id"], urdf_path.name, category == "robot_arm")
        in_dto = "dto" if entry["id"] in dto_ids else "not-in-machine.json"

        if category == "robot_arm":
            devices["robot_arm"].append(
                {
                    "id": entry["id"],
                    "name": name,
                    "parameters": {"coord_design_transformation": pose},
                }
            )
            params = entry.get("parameters", {}).get("device", {}).get("device_parameters", {})
            home = params.get("home_joints")
            shown = [float(v) for v in home] if isinstance(home, list) else []
            # Fanuc stores J3 relative to J2. MRMP adds them before SetJointPosition.
            if str(params.get("device_brand", "")).lower() == "fanuc" and len(shown) >= 3:
                shown[2] = shown[1] + shown[2]
            devices["robot_arm"][-1]["home_joints"] = shown
            home_text = ""
            if shown:
                home_text = "  home=[" + ", ".join(f"{v:.4f}" for v in shown) + "]"
            print(f"{prefix}  arm  {urdf_rel}  {in_dto}{home_text}")
            continue

        if mounted in arm_ids:
            if not parent_link:
                parent_link = "link6"
            devices["tools"].append(
                {
                    "id": entry["id"],
                    "name": name,
                    "is_enabled": _ENABLED,
                    "file_property": {"format": "urdf", "path": urdf_path.name},
                    "mount": {
                        "parent_assembly_device_id": mounted,
                        "parent_assembly_device_link": parent_link,
                    },
                    "parameters": {"tool2flange": pose},
                }
            )
            print(f"{prefix}  tool on {mounted}/{parent_link}  {urdf_rel}  {in_dto}")
            continue

        devices["static_obstacle"].append(
            {
                "id": entry["id"],
                "name": name,
                "is_enabled": _ENABLED,
                "file_property": {"format": "urdf", "path": urdf_path.name},
                "parameters": {"coord_design_transformation": pose},
            }
        )
        note = ""
        if mounted:
            parent_name = by_id.get(mounted, (None, {}))[1].get("name", mounted)
            note = f"  pose is relative to {parent_name}, placed as a world pose"
        print(f"{prefix}  static  {urdf_rel}  {in_dto}{note}")

    orphans = []
    for comp in sorted(checkpoint.glob("comp_*")):
        if comp.is_dir() and comp.resolve() not in referenced_dirs:
            urdfs = sorted(p.name for p in comp.glob("*.urdf"))
            orphans.append(f"  {comp.name}  urdf={urdfs or 'none'}")
    if orphans:
        print("\ncomp directories not referenced by config.json urdf_path:")
        print("\n".join(orphans))

    if not devices["robot_arm"]:
        raise SystemExit("no robot_arm URDF on disk; SceneLoader will not load this cell")

    homes = [list(arm.pop("home_joints", [])) for arm in devices["robot_arm"]]
    staged = {
        "machine_id": config.get("id", checkpoint.name),
        "name": checkpoint.name,
        "devices": devices,
    }
    (stage / "config.json").write_text(json.dumps(staged, ensure_ascii=False, indent=2))
    staged["arm_homes"] = homes
    return staged


def _csv(values: list[float]) -> str:
    return ",".join(f"{v:.10g}" for v in values)


def show_scene(stage: Path, homes: list[list[float]], load_tools: bool) -> int:
    """Open the staged cell. The window process is the SceneLoader load."""
    binary = find_scene_viz()
    if binary is None:
        print(
            "scene_viz not found. Build with -DMICROI_MPC_BUILD_VIZ=ON.",
            file=sys.stderr,
        )
        return 1
    cmd = [str(binary), str(stage)]
    if homes and homes[0]:
        cmd.extend(["--pose", _csv(homes[0])])
    for index, home in enumerate(homes):
        if index == 0 or not home:
            continue
        cmd.extend(["--partner", f"{index}:{_csv(home)}"])
    if not load_tools:
        cmd.append("--no-tools")
    print(f"opening {binary.name}; close the window to exit")
    return subprocess.call(cmd)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", nargs="?", type=Path, default=DEFAULT_CHECKPOINT)
    parser.add_argument("--no-tools", action="store_true", help="leave flange tools out")
    parser.add_argument("--no-viz", action="store_true", help="stage and report only; do not open the viewer")
    args = parser.parse_args()

    sys.stdout.reconfigure(line_buffering=True)
    checkpoint = args.checkpoint.resolve()
    if not (checkpoint / "config.json").is_file():
        print(f"missing {checkpoint / 'config.json'}", file=sys.stderr)
        return 2

    with tempfile.TemporaryDirectory(prefix="microi_checkpoint_") as tmp:
        # SceneLoader reports the directory basename as the cell id.
        stage = Path(tmp) / checkpoint.name
        stage.mkdir()
        staged = build_scene(checkpoint, stage, load_tools=not args.no_tools)
        arms = staged["devices"]["robot_arm"]
        print(
            f"\nstaged cell: {len(arms)} arms, "
            f"{len(staged['devices']['static_obstacle'])} static devices, "
            f"{len(staged['devices']['tools'])} tools"
        )
        if args.no_viz:
            return 0
        return show_scene(stage, staged["arm_homes"], load_tools=not args.no_tools)


if __name__ == "__main__":
    raise SystemExit(main())
