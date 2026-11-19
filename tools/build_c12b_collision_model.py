#!/usr/bin/env python3
"""Export conservative C12B convex proxies for virtual-geometry integration.

Connectivity is delegated to the existing geometry comparison project. Each
connected visual component receives its library convex hull; cavities can be
filled. This is an explicitly approximate reference, not factory collision CAD.
No decomposition, scene ingestion or extra scene graph enters the runtime.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
import trimesh


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", type=Path, required=True)
    parser.add_argument("--reference-project", type=Path,
                        default=Path("/home/yjj/geometry-simplification-comparison"))
    args = parser.parse_args()
    root = args.model_dir.resolve()
    metadata = json.loads((root / "model_source.json").read_text())
    if metadata["robot_model"] != "GBT-C12B" or metadata.get("collision_ready"):
        raise ValueError("require an unmodified C12B visual/kinematic export")
    urdf_path = root / "robot_link.urdf"
    if sha(urdf_path) != metadata["urdf_sha256"]:
        raise ValueError("source URDF changed")
    sys.path.insert(0, str(args.reference_project.resolve()))
    from methods.method_01_spheres.connected_batch import connected_faces
    import inspect
    reference_source = Path(inspect.getsourcefile(connected_faces))
    xml = ET.parse(urdf_path)
    links = {link.attrib["name"]: link for link in xml.getroot().findall("link")}
    output = root / "collision"
    output.mkdir(exist_ok=False)
    records = []
    for name, inventory in metadata["mesh_inventory"].items():
        source = root / "meshes" / f"{name}.STL"
        if sha(source) != inventory["mesh_sha256"]:
            raise ValueError("source visual mesh changed")
        mesh = trimesh.load_mesh(source, process=True)
        if len(mesh.faces) != inventory["triangles"]:
            raise ValueError("mesh processing changed the original triangle count")
        _, groups = connected_faces(mesh)
        collision = ET.SubElement(links[name], "collision")
        ET.SubElement(collision, "origin", xyz="0 0 0", rpy="0 0 0")
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(geometry, "mesh", filename=f"meshes/{name}.STL")
        parts = []
        for index, face_indices in enumerate(groups):
            # No source faces are discarded, including open or reversed shells.
            component = mesh.submesh([face_indices], append=True, repair=False)
            points = np.asarray(component.vertices)
            centered = points - points.mean(axis=0)
            _, singular, axes = np.linalg.svd(centered, full_matrices=False)
            rank = int(np.sum(singular > 1e-12))
            added_thickness = 0.0
            if rank < 3:
                # A finite 10 um envelope around a zero-volume source component
                # supplies a loadable convex body without omitting its faces.
                added_thickness = .00001
                expanded = [points]
                for axis in axes[rank:]:
                    expanded += [points + added_thickness * axis, points - added_thickness * axis]
                points = np.concatenate(expanded)
            proxy = trimesh.convex.convex_hull(points)
            target = output / f"{name}_{index:03d}.STL"
            proxy.export(target)
            saved = trimesh.load_mesh(target, process=True)
            if not saved.is_volume:
                raise ValueError(f"serialized convex proxy is not a closed solid: {target}")
            hull = ConvexHull(saved.vertices)
            # A convex set containing every source vertex also contains every
            # complete source triangle and each bounded closed source interior.
            excess = float(np.max(component.vertices @ hull.equations[:, :3].T + hull.equations[:, 3]))
            if excess > 1e-8:
                raise ValueError(f"serialized convex proxy omitted a source triangle: {target}: {excess}")
            path = target.relative_to(root).as_posix()
            ET.SubElement(geometry, "convex", filename=path)
            parts.append({"path": path, "sha256": sha(target), "source_triangles": len(face_indices),
                          "source_volume_m3": float(component.volume),
                          "source_watertight": bool(component.is_watertight),
                          "source_rank": rank, "degenerate_envelope_m": added_thickness,
                          "vertex_halfspace_excess_m": excess, "proxy_volume_m3": float(saved.volume)})
        if sum(part["source_triangles"] for part in parts) != len(mesh.faces):
            raise ValueError("source face coverage changed")
        records.append({"link": name, "source_sha256": sha(source), "source_triangles": len(mesh.faces),
                        "convex_parts": parts, "all_source_faces_covered": True})
        print(name, "convex_parts", len(parts), "all_source_triangles_covered", flush=True)
    ET.indent(xml.getroot(), space="  ")
    updated = ET.tostring(xml.getroot(), encoding="unicode") + "\n"
    report = {"schema": "microimpc.c12b-visual-convex-proxy.v1", "passed": True,
              "source_urdf_sha256": metadata["urdf_sha256"],
              "urdf_sha256": hashlib.sha256(updated.encode()).hexdigest(),
              "connectivity_source": str(reference_source), "connectivity_source_sha256": sha(reference_source),
              "numeric_containment_allowance_m": 1e-8, "links": records,
              "reference": "union of convex outer hulls of every connected device visual component",
              "cavities_may_be_filled": True, "physical_geometry_validated": False,
              "visual_solid_outward_bound_m": None,
              "scope": "complete source-triangle enclosure under floating-point checks; factory CAD equivalence and an outward bound to the visual solid are unverified"}
    (root / "collision_validation.json").write_text(json.dumps(report, indent=2) + "\n")
    urdf_path.write_text(updated)
    metadata.update(urdf_sha256=sha(urdf_path), collision_ready=True,
                    collision_validation_sha256=sha(root / "collision_validation.json"),
                    physical_collision_geometry_validated=False,
                    scope="kinematics and virtual convex collision proxy; factory geometry equivalence and sphere binding unverified",
                    collision_reference=report["reference"])
    (root / "model_source.json").write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    main()
