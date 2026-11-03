#!/usr/bin/env python3
"""Numerical solid-cover and level-set geometry audit of the offline field.

This compares the corrected field's zero set with the MORA-exported convex
union. Surface distances are observed lower bounds on the maximum deviation;
solid coverage is checked adaptively using coefficient-derived derivative
bounds. Double precision and numerical guards are not interval certification.
"""
from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

import igl
import numpy as np

from build_environment_bspline import ASSET, EXTERNAL, NATIVE, external_module, sha
from build_c12a_sphere_model import REPO, read_json, write_json


class ConvexUnion:
    def __init__(self, geometry_path: Path, project: Path):
        self.parsed, self.vertices, self.faces = external_module(project).geometry(geometry_path)
        self.tree = igl.AABB()
        self.tree.init(self.vertices, self.faces)

    def distance(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Distance to the solid union, including zero for points inside it."""
        squared, _, nearest = self.tree.squared_distance(self.vertices, self.faces, points)
        distances = np.sqrt(np.maximum(squared, 0))
        for _, _, planes, bounds in self.parsed:
            chosen = np.flatnonzero(np.all((points >= bounds[0]-1e-10) & (points <= bounds[1]+1e-10), axis=1))
            if not len(chosen):
                continue
            inside = np.max(points[chosen] @ planes[:, :3].T+planes[:, 3], axis=1) <= 1e-10
            selected = chosen[inside]
            distances[selected] = 0
            nearest[selected] = points[selected]
        return distances, nearest


def run_native(directory: Path, name: str, request: dict) -> dict:
    executable = NATIVE / "bspline_geometry_audit"
    request_path = directory / (name+"_request.json")
    report_path = directory / (name+"_native.json")
    request = {**request, "report_json": str(report_path)}
    write_json(request_path, request)
    identity = {"request_sha256": sha(request_path), "binary_sha256": sha(executable)}
    identity_path = directory / (name+"_identity.json")
    cached = read_json(identity_path) if identity_path.exists() else {}
    valid = report_path.exists() and all(cached.get(k) == v for k, v in identity.items())
    if "points_binary" in request:
        points_path = Path(request["points_binary"])
        valid = valid and points_path.exists() and cached.get("points_sha256") == sha(points_path)
    if not valid:
        print(f"Running {name}; progress in {directory / (name+'.log')}", flush=True)
        with (directory / (name+".log")).open("w") as log:
            subprocess.run([str(executable), str(request_path)], check=True, stdout=log, stderr=subprocess.STDOUT)
        if "points_binary" in request:
            identity["points_sha256"] = sha(Path(request["points_binary"]))
        write_json(identity_path, identity)
    return read_json(report_path)


def evaluate_surface(path: Path, union: ConvexUnion) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    points = np.fromfile(path, dtype="<f8").reshape(-1, 3)
    if not len(points):
        raise ValueError("no zero-set crossings found")
    distances = np.empty(len(points))
    nearest = np.empty_like(points)
    for begin in range(0, len(points), 65536):
        end = min(begin+65536, len(points))
        distances[begin:end], nearest[begin:end] = union.distance(points[begin:end])
    return points, distances, nearest


def refinement_regions(points: np.ndarray, distances: np.ndarray, lower: np.ndarray,
                       upper: np.ndarray, maximum: int = 24) -> list[dict]:
    # Distinct 4 mm bins retain several worst regions instead of repeatedly
    # refining nearly identical adjacent edge roots.
    selected, regions = set(), []
    for index in np.argsort(distances)[::-1]:
        key = tuple(np.floor(points[index]/.004).astype(int))
        if key in selected:
            continue
        selected.add(key)
        regions.append({"lower_m": np.maximum(lower, points[index]-.003).tolist(),
                        "upper_m": np.minimum(upper, points[index]+.003).tolist()})
        if len(regions) >= maximum:
            break
    return regions


HTML = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>静态环境样条：几何误差检查</title><style>
body{margin:0;background:#f4f6f8;color:#172c42;font:15px system-ui,sans-serif}
main{max-width:1300px;margin:auto;padding:20px}h1{font-size:24px}p{line-height:1.65}
canvas{width:100%;height:70vh;min-height:360px;background:white;border:1px solid #cbd5df;touch-action:none}
button{padding:6px 12px;margin:6px}.note{font-size:13px;color:#52657a}
</style><main><h1>静态环境 B 样条：修正零等值面</h1>
<p>灰色：MORA 静态源几何；彩色点：减去 2.001 mm 后的零等值面采样。
蓝→橙表示外凸 0→__MAX_MM__ mm。红点及连线标记最大观测外凸与最近源几何点。</p>
<p>最大观测外凸 <b>__MAX_MM__ mm</b>；自适应实体覆盖：__COVER__。
等值面边采样不是全局外凸最大值认证，体积覆盖使用双精度数值界。</p>
<label><input id="mesh" type="checkbox" checked>源几何</label>
<label><input id="cloud" type="checkbox" checked>样条边界点</label>
<button id="reset">重置视角</button><canvas id="view"></canvas>
<p class="note">拖动旋转，滚轮缩放。预览对点云作显示抽稀；报告使用全部查询点。
仅验证声明查询区域，未接入在线 MPC；不含工具、自碰撞或动态障碍物。</p>
</main><script>const data=__DATA__;
const cv=document.querySelector('#view'),ctx=cv.getContext('2d');let yaw=-.65,pitch=.5,zoom=1,drag=null;
const center=data.center;
function project(p){let x=p[0]-center[0],y=p[1]-center[1],z=p[2]-center[2];
let a=Math.cos(yaw)*x-Math.sin(yaw)*y,b=Math.sin(yaw)*x+Math.cos(yaw)*y;
let c=Math.cos(pitch)*b-Math.sin(pitch)*z,d=Math.sin(pitch)*b+Math.cos(pitch)*z;
let s=Math.min(cv.width,cv.height)*.64*zoom;return [cv.width/2+a*s,cv.height/2-d*s,c]}
function draw(){cv.width=cv.clientWidth*devicePixelRatio;cv.height=cv.clientHeight*devicePixelRatio;
ctx.clearRect(0,0,cv.width,cv.height);if(document.querySelector('#mesh').checked){ctx.strokeStyle='#b8c1ca';ctx.lineWidth=.5*devicePixelRatio;
for(const f of data.faces){let p=f.map(i=>project(data.vertices[i]));ctx.beginPath();ctx.moveTo(p[0][0],p[0][1]);
ctx.lineTo(p[1][0],p[1][1]);ctx.lineTo(p[2][0],p[2][1]);ctx.closePath();ctx.stroke()}}
if(document.querySelector('#cloud').checked){for(const p of data.points){let q=project(p),t=p[3]/data.maximum;
ctx.fillStyle=`rgb(${Math.round(40+200*t)},${Math.round(145-45*t)},${Math.round(205-170*t)})`;
ctx.fillRect(q[0],q[1],1.4*devicePixelRatio,1.4*devicePixelRatio)}}
let a=project(data.witness),b=project(data.nearest);ctx.strokeStyle='#c21829';ctx.lineWidth=2*devicePixelRatio;
ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();ctx.fillStyle='#c21829';
ctx.beginPath();ctx.arc(a[0],a[1],4*devicePixelRatio,0,Math.PI*2);ctx.fill()}
cv.onpointerdown=e=>{drag=[e.clientX,e.clientY];cv.setPointerCapture(e.pointerId)};
cv.onpointermove=e=>{if(!drag)return;yaw+=(e.clientX-drag[0])*.008;pitch=Math.max(-1.5,Math.min(1.5,pitch+(e.clientY-drag[1])*.008));drag=[e.clientX,e.clientY];draw()};
cv.onpointerup=()=>drag=null;cv.onwheel=e=>{e.preventDefault();zoom=Math.max(.3,Math.min(20,zoom*Math.exp(-e.deltaY*.001)));draw()};
for(const id of ['mesh','cloud'])document.getElementById(id).onchange=draw;
document.querySelector('#reset').onclick=()=>{yaw=-.65;pitch=.5;zoom=1;draw()};window.onresize=draw;draw();</script></html>'''


def preview(union: ConvexUnion, points: np.ndarray, distances: np.ndarray, nearest: np.ndarray,
            covered: bool, lower: np.ndarray, upper: np.ndarray) -> None:
    rng = np.random.default_rng(20261029)
    chosen = rng.choice(len(points), min(len(points), 40000), replace=False)
    worst = int(np.argmax(distances))
    data = {"vertices": np.round(union.vertices, 6).tolist(), "faces": union.faces.tolist(),
            "points": np.round(np.column_stack((points[chosen], distances[chosen])), 6).tolist(),
            "maximum": float(distances[worst]), "witness": points[worst].tolist(),
            "nearest": nearest[worst].tolist(), "center": ((lower+upper)/2).tolist()}
    html = HTML.replace("__MAX_MM__", f"{distances[worst]*1000:.6f}")
    html = html.replace("__COVER__", "通过，未发现漏包" if covered else "未通过，请查报告")
    (ASSET / "geometry_preview.html").write_text(html.replace("__DATA__", json.dumps(data, separators=(",", ":"))))


def audit(project: Path) -> dict:
    manifest_path = ASSET / "manifest.json"
    manifest = read_json(manifest_path)
    validation = read_json(ASSET / "validation.json")
    if not validation["passed"] or validation["source_manifest_sha256"] != sha(manifest_path):
        raise ValueError("run the existing field validator before the geometry audit")
    directory = REPO / manifest["cache_directory"]
    for path, expected in [(directory/"geometry.json", manifest["geometry_sha256"]),
                           (directory/"field.json", manifest["field_metadata_sha256"]),
                           (directory/"controls.float64.bin", manifest["control_data_sha256"])]:
        if sha(path) != expected:
            raise ValueError("field or geometry identity mismatch")
    for item in manifest["objects"]:
        if sha(REPO/item["mesh"]) != item["mesh_sha256"] or sha(REPO/item["urdf"]) != item["urdf_sha256"]:
            raise ValueError("MORA source geometry changed")
    for source, expected in manifest["external_source_hashes"].items():
        if sha(project/source) != expected:
            raise ValueError("external field source changed")
    union = ConvexUnion(directory/"geometry.json", project)
    geometry = read_json(directory/"geometry.json")
    lower, upper = np.asarray(manifest["query_lower_m"]), np.asarray(manifest["query_upper_m"])
    common = {"field_metadata": str(directory/"field.json"), "shift_m": manifest["lower_estimate_shift_m"],
              "field_metadata_sha256": manifest["field_metadata_sha256"],
              "control_data_sha256": manifest["control_data_sha256"],
              "source_manifest_sha256": sha(manifest_path)}
    pieces = [{"name": raw["name"], "lower_m": (box[0]-1e-10).tolist(),
               "upper_m": (box[1]+1e-10).tolist(), "planes": planes.tolist()}
              for raw, (_, _, planes, box) in zip(geometry["parts"], union.parsed)]
    volume = run_native(directory, "geometry_volume", {**common, "mode": "volume", "pieces": pieces,
                                                      "minimum_extent_m": .000125})
    covered = bool(volume["pieces"]) and all(p["passed"] for p in volume["pieces"])
    coarse_path = directory/"geometry_surface.float64.bin"
    surface = run_native(directory, "geometry_surface", {**common, "mode": "surface", "extent_m": .002,
        "hidden_extent_m": .00025, "points_binary": str(coarse_path)})
    print("Evaluating coarse level-set points against the convex union", flush=True)
    points, distances, nearest = evaluate_surface(coarse_path, union)
    regions = refinement_regions(points, distances, lower, upper)
    fine_path = directory/"geometry_refined.float64.bin"
    refined = run_native(directory, "geometry_refined", {**common, "mode": "surface", "extent_m": .00025,
        "hidden_extent_m": .000125, "regions": regions, "points_binary": str(fine_path)})
    fine_points, fine_distances, fine_nearest = evaluate_surface(fine_path, union)
    points = np.vstack((points, fine_points))
    distances = np.concatenate((distances, fine_distances))
    nearest = np.vstack((nearest, fine_nearest))
    worst = int(np.argmax(distances))
    theoretical_outward = manifest["lower_estimate_shift_m"]+manifest["resolution_m"]
    if distances[worst] > theoretical_outward+1e-7:
        raise ValueError("observed outward deviation exceeds the ideal reference bound")
    report = {"passed": covered, "scope": "bounded offline corrected-field geometry audit",
        "reference": "union of the 56 MORA-exported declared convex solids; queries restricted to the declared region",
        "source_manifest_sha256": sha(manifest_path), "point_validation_sha256": sha(ASSET/"validation.json"),
        "field_metadata_sha256": manifest["field_metadata_sha256"], "control_data_sha256": manifest["control_data_sha256"],
        "native_audit_binary_sha256": sha(NATIVE/"bspline_geometry_audit"),
        "native_audit_source_sha256": sha(REPO/"tools/environment_bspline/bspline_geometry_audit.cpp"),
        "audit_source_sha256": sha(Path(__file__)), "query_lower_m": lower.tolist(), "query_upper_m": upper.tolist(),
        "shift_m": common["shift_m"], "surface_points": len(points), "refinement_regions": regions,
        "maximum_observed_outward_m": float(distances[worst]),
        "outward_is_global_maximum_certificate": False,
        "ideal_outward_upper_m": theoretical_outward,
        "maximum_inward_numerical_upper_m": 0.0 if covered else None,
        "numerical_volume_cover_checked": covered, "formal_interval_certificate": False,
        "outward_witness": {"point_world_m": points[worst].tolist(), "nearest_source_point_world_m": nearest[worst].tolist()},
        "outward_percentiles_m": {str(p): float(np.percentile(distances, p)) for p in (0,50,95,99,100)},
        "volume": volume, "surface": surface, "refined_surface": refined,
        "coarse_points_sha256": sha(coarse_path), "refined_points_sha256": sha(fine_path),
        "runtime_integrated": False}
    preview(union, points, distances, nearest, covered, lower, upper)
    report["geometry_preview_sha256"] = sha(ASSET/"geometry_preview.html")
    write_json(ASSET/"geometry_error.json", report)
    print(json.dumps({k:v for k,v in report.items() if k not in ("volume","surface","refined_surface","refinement_regions")}, indent=2))
    if not covered:
        raise ValueError("solid coverage was not established; inspect geometry_error.json")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance-project", type=Path, default=EXTERNAL)
    parser.add_argument("--asset-dir", type=Path, default=ASSET)
    args = parser.parse_args()
    ASSET = args.asset_dir.resolve()
    audit(args.distance_project)
