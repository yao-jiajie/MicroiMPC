#!/usr/bin/env python3
"""Remove strictly contained convex proxies from the C12B virtual model.

Original component files and triangle-coverage records are retained. A removed
convex body has every serialized vertex strictly inside one retained body of
the same rigid link. No source surface or external envelope is refitted here.
"""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
import trimesh


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", type=Path, required=True)
    args = parser.parse_args()
    root = args.model_dir.resolve()
    metadata_path, report_path = root / "model_source.json", root / "collision_validation.json"
    metadata, report = (json.loads(path.read_text()) for path in (metadata_path, report_path))
    urdf = root / "robot_link.urdf"
    if metadata["robot_model"] != "GBT-C12B" or not report["passed"] or not metadata["collision_ready"]:
        raise ValueError("require a checked C12B convex proxy export")
    if sha(urdf) != metadata["urdf_sha256"] or sha(report_path) != metadata["collision_validation_sha256"]:
        raise ValueError("C12B source identity changed")
    if "containment_reduction" in report:
        raise ValueError("model is already reduced; run the preflight validator")
    xml = ET.parse(urdf)
    count_before = count_after = 0
    margins = []
    for link in report["links"]:
        parts = link["convex_parts"]
        meshes, hulls = [], []
        for part in parts:
            path = root / part["path"]
            if sha(path) != part["sha256"]:
                raise ValueError("convex proxy changed")
            mesh = trimesh.load_mesh(path, process=True)
            if not mesh.is_volume:
                raise ValueError("require closed convex source")
            meshes.append(mesh)
            hulls.append(ConvexHull(mesh.vertices).equations)
        retained = []
        for index in sorted(range(len(parts)), key=lambda i: (-meshes[i].volume, i)):
            for other in retained:
                planes = hulls[other]
                excess = float(np.max(meshes[index].vertices @ planes[:, :3].T + planes[:, 3]))
                # A strict 10 nm inset avoids removing touching or numerically
                # ambiguous components. Actual stored margins are much larger.
                if excess <= -1e-8:
                    parts[index].update(retained=False, contained_by=parts[other]["path"],
                                        containment_margin_m=-excess)
                    margins.append(-excess)
                    break
            else:
                retained.append(index)
                parts[index]["retained"] = True
        active = {parts[i]["path"] for i in retained}
        node = xml.getroot().find(f"link[@name='{link['link']}']")
        for geometry in node.findall("collision/geometry"):
            for element in list(geometry.findall("convex")):
                if element.attrib["filename"] not in active:
                    geometry.remove(element)
        link["declared_convex_parts"] = len(retained)
        count_before += len(parts)
        count_after += len(retained)
        print(link["link"], len(parts), "->", len(retained), flush=True)
    ET.indent(xml.getroot(), space="  ")
    text = ET.tostring(xml.getroot(), encoding="unicode") + "\n"
    report["containment_reduction"] = {
        "method": "strict single-hull containment of every serialized component vertex within the same rigid link",
        "input_parts": count_before, "retained_parts": count_after,
        "required_inset_m": 1e-8, "smallest_recorded_margin_m": min(margins),
        "pre_pruning_urdf_sha256": metadata["urdf_sha256"], "tool_sha256": sha(Path(__file__)),
        "source_component_files_retained": True, "formal_interval_certificate": False}
    report["urdf_sha256"] = hashlib.sha256(text.encode()).hexdigest()
    urdf.write_text(text)
    report_path.write_text(json.dumps(report, indent=2) + "\n")
    metadata.update(urdf_sha256=sha(urdf), collision_validation_sha256=sha(report_path),
                    declared_convex_parts=count_after)
    metadata_path.write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    main()
