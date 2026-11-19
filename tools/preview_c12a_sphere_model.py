#!/usr/bin/env python3
"""Export a standalone offline preview of declared convex pieces and spheres."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from build_c12a_sphere_model import REPO, origin, read_json, transform

PARK = [2.28517646, 1.42961299, -2.49365042, 1.09394666, -.15733236, -1.56964306]


def link_poses(urdf: Path, q: list[float]) -> dict[str, np.ndarray]:
    """Evaluate the original URDF chain for an offline display, in URDF world."""
    root = ET.parse(urdf).getroot()
    joints = root.findall("joint")
    moving = [j for j in joints if j.get("type") != "fixed"]
    if len(q) != len(moving):
        raise ValueError("joint state length differs from URDF")
    coordinates = dict(zip((j.get("name") for j in moving), q))
    children = {j.find("child").get("link") for j in joints}
    poses = {link.get("name"): np.eye(4) for link in root.findall("link") if link.get("name") not in children}
    pending = joints.copy()
    while pending:
        ready = [j for j in pending if j.find("parent").get("link") in poses]
        if not ready:
            raise ValueError("URDF joint chain contains a cycle")
        for joint in ready:
            rotation = np.eye(4)
            if joint.get("type") in ("revolute", "continuous"):
                axis = [float(v) for v in joint.find("axis").get("xyz").split()]
                rotation = trimesh.transformations.rotation_matrix(coordinates[joint.get("name")], axis)
            elif joint.get("type") != "fixed":
                raise ValueError("unsupported offline preview joint type")
            poses[joint.find("child").get("link")] = poses[joint.find("parent").get("link")] @ \
                origin(joint.find("origin")) @ rotation
            pending.remove(joint)
    return poses


HTML = r'''<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>C12A 离线球模型</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f4f6f8;color:#172c42;font:15px system-ui,sans-serif}
main{max-width:1400px;margin:auto;padding:20px}h1{font-size:24px;margin:0 0 10px}
p{margin:8px 0;line-height:1.6}.controls{display:flex;gap:18px;flex-wrap:wrap;align-items:center;margin:14px 0}
select,button{padding:6px 9px;border:1px solid #bac6d3;border-radius:5px;background:white;color:inherit}
canvas{width:100%;height:68vh;min-height:340px;border:1px solid #ced7e1;border-radius:8px;background:white;touch-action:none}
.note{color:#52657a;font-size:13px}#legend{display:flex;gap:15px;flex-wrap:wrap;margin:10px 0}.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:5px}
</style><main><h1>C12A 本体：离线球分解</h1>
<p>__BODY_COUNT__ 个连杆（含底座），__PIECE_COUNT__ 个声明凸块，__SPHERE_COUNT__ 个球。球心存于各连杆局部坐标系，长度单位为 m。</p>
<div class="controls">
<label>姿态 <select id="pose"><option value="zero">URDF 零位</option><option value="park">示例 PARK</option></select></label>
<label>连杆 <select id="body"><option value="all">全部</option></select></label>
<label><input id="mesh" type="checkbox" checked> 原始声明凸块</label>
<label><input id="spheres" type="checkbox" checked> 球集</label>
<label>半径 <select id="radius"><option value="covered">覆盖检查后</option><option value="raw">保留球的 ASD 原半径</option></select></label>
<button id="reset">重置视角</button></div>
<canvas id="view" aria-label="可旋转的 C12A 凸块与球集对比"></canvas>
<div id="legend"></div><p id="status"></p>
<p class="note">拖动旋转，滚轮缩放。灰色为声明的凸块表面，彩色圆为球的正交投影。
当前不含挂载工具；__COVERAGE_NOTE__ __REDUCTION_NOTE__
数值覆盖检查不等于区间算术证书，ASD 的 __OUTWARD_MM__ mm 外扩参数也不是最终模型的已认证外形误差。此预览不运行 MPC。</p>
</main><script>
const data=__MODEL_DATA__;
const colors=['#526c9c','#bb6544','#287c71','#8a5ba6','#bf8217','#2484a5','#a34c6f'];
const canvas=document.querySelector('#view'), ctx=canvas.getContext('2d');
const controls=Object.fromEntries(['pose','body','mesh','spheres','radius'].map(id=>[id,document.getElementById(id)]));
let yaw=.65,pitch=.3,zoom=1,drag=null,queued=false;
function requestDraw(){if(!queued){queued=true;requestAnimationFrame(()=>{queued=false;draw()})}}
data.bodies.forEach((b,i)=>{
 const option=document.createElement('option');option.value=b.id;option.textContent=b.id;controls.body.append(option);
 const span=document.createElement('span'), dot=document.createElement('span');dot.className='dot';dot.style.background=colors[i];
 span.append(dot,document.createTextNode(`${b.id} · ${b.balls.length}`));document.querySelector('#legend').append(span);
});
function world(p,t){return [0,1,2].map(r=>t[r][0]*p[0]+t[r][1]*p[1]+t[r][2]*p[2]+t[r][3])}
function draw(){
 const w=canvas.clientWidth,h=canvas.clientHeight,dpr=window.devicePixelRatio||1;
 canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
 const bodies=data.bodies.filter(b=>controls.body.value==='all'||b.id===controls.body.value);
 const balls=[],triangles=[];
 bodies.forEach(b=>{
  const color=colors[data.bodies.indexOf(b)],t=b.poses[controls.pose.value];
  b.balls.forEach(s=>balls.push({p:world(s.slice(0,3),t),r:s[controls.radius.value==='raw'?4:3],color}));
  b.meshes.forEach(m=>{const vs=m.vertices.map(p=>world(p,t));m.faces.forEach(f=>triangles.push(f.map(i=>vs[i])))});
 });
 const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
 balls.forEach(b=>b.p.forEach((p,i)=>{lo[i]=Math.min(lo[i],p-b.r);hi[i]=Math.max(hi[i],p+b.r)}));
 const center=lo.map((v,i)=>(v+hi[i])/2),extent=Math.max(...hi.map((v,i)=>v-lo[i]));
 const scale=Math.min(w,h)*.72/Math.max(extent,.01)*zoom;
 function project(p){const [x,y,z]=p.map((v,i)=>v-center[i]),a=Math.cos(yaw)*x-Math.sin(yaw)*y,b=Math.sin(yaw)*x+Math.cos(yaw)*y;
  return [w/2+scale*a,h/2-scale*(Math.cos(pitch)*z-Math.sin(pitch)*b),Math.cos(pitch)*b+Math.sin(pitch)*z]}
 const shapes=[];
 if(controls.mesh.checked)triangles.forEach(t=>{const ps=t.map(project);shapes.push({type:'mesh',ps,z:ps.reduce((s,p)=>s+p[2],0)/3})});
 if(controls.spheres.checked)balls.forEach(b=>{const p=project(b.p);shapes.push({type:'ball',p,r:b.r*scale,color:b.color,z:p[2]})});
 shapes.sort((a,b)=>a.z-b.z);
 shapes.forEach(s=>{
  if(s.type==='mesh'){
   ctx.globalAlpha=.55;ctx.fillStyle='#9faab5';ctx.strokeStyle='#596a78';ctx.lineWidth=.25;
   ctx.beginPath();s.ps.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]));ctx.closePath();ctx.fill();ctx.stroke();
  }else{
   ctx.beginPath();ctx.arc(s.p[0],s.p[1],s.r,0,2*Math.PI);ctx.fillStyle=s.color;ctx.globalAlpha=.11;ctx.fill();
   ctx.strokeStyle=s.color;ctx.lineWidth=.7;ctx.globalAlpha=.65;ctx.stroke();
  }
 });ctx.globalAlpha=1;
 const bar=.1*scale;ctx.strokeStyle='#172c42';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(22,h-30);ctx.lineTo(22+bar,h-30);ctx.stroke();
 ctx.fillStyle='#172c42';ctx.font='12px system-ui';ctx.fillText('100 mm',22,h-39);
 document.querySelector('#status').textContent=`${balls.length} 个球 · ${triangles.length} 个源网格三角面 · ${controls.pose.options[controls.pose.selectedIndex].text}`;
}
Object.values(controls).forEach(e=>e.addEventListener('change',requestDraw));
canvas.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId)});
canvas.addEventListener('pointermove',e=>{if(drag){yaw+=(e.clientX-drag[0])*.008;pitch=Math.max(-1.5,Math.min(1.5,pitch+(e.clientY-drag[1])*.008));drag=[e.clientX,e.clientY];requestDraw()}});
canvas.addEventListener('pointerup',()=>drag=null);canvas.addEventListener('pointercancel',()=>drag=null);
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.2,Math.min(8,zoom*Math.exp(-e.deltaY*.001)));requestDraw()},{passive:false});
document.querySelector('#reset').onclick=()=>{yaw=.65;pitch=.3;zoom=1;requestDraw()};
window.addEventListener('resize',requestDraw);requestDraw();
</script></html>'''


def preview(model_path: Path, destination: Path) -> None:
    model = read_json(model_path)
    poses = {name: link_poses(REPO / model["arm_urdf"], q) for name, q in (("zero", [0] * 6), ("park", PARK))}
    bodies = []
    for body in model["bodies"]:
        meshes = []
        for piece in body["pieces"]:
            mesh = trimesh.load_mesh(REPO / piece["path"], process=True)
            vertices = transform(mesh.vertices, np.asarray(piece["T_body_mesh"]))
            meshes.append({"vertices": vertices.tolist(), "faces": mesh.faces.tolist()})
        bodies.append({"id": body["id"], "poses": {p: t[body["id"]].tolist() for p, t in poses.items()},
                       "meshes": meshes,
                       "balls": [[*b["center_m"], b["radius_m"], b["raw_radius_m"]] for b in body["spheres"]]})
    if "precision_cover" in model:
        settings = model["precision_cover"]
        coverage_note = (f"半径按源凸体的 {settings['maximum_outward_m'] * 1000:g} mm 外凸预算计算，"
                         f"预留 {settings['numeric_reserve_m'] * 1000:g} mm；"
                         "覆盖采用自适应空间盒体积复核，不统一增大所有球的半径。")
    else:
        padding = [p["coverage"]["radius_padding_m"] * 1000 for b in model["bodies"] for p in b["pieces"]]
        settings = model.get("radius_cap") or model.get("reduction") or {}
        default_spacing = settings.get("coverage_spacing_m", model["parameters"]["spacing_m"])
        spacings = [default_spacing, *settings.get("coverage_spacing_by_body_m", {}).values()]
        spacing_text = (f"{min(spacings) * 1000:g}–{max(spacings) * 1000:g}" if min(spacings) != max(spacings)
                        else f"{default_spacing * 1000:g}")
        coverage_note = (f"初版覆盖增裕为每球约 {min(padding):.1f}–{max(padding):.1f} mm。"
                         f"当前覆盖复核间距为 {spacing_text} mm。")
    reduction_note = (f"精简阶段从 {model['reduction']['input_sphere_count']} 球删除至 {model['sphere_count']} 球，未改变球心与半径。"
                      if "reduction" in model else "")
    if "radius_cap" in model:
        cap = model["radius_cap"]
        reduction_note += (f"此后对 {cap['changed_ball_count']} 个球缩径，最大缩小 "
                           f"{cap['maximum_radius_shrink_m'] * 1000:.3f} mm，外凸限制为 "
                           f"{cap['requested_max_outward_m'] * 1000:g} mm；球心和总球数保持不变。")
    if "selection" in model:
        reduction_note = (f"从新的 {model['selection']['input_sphere_count']} 个候选中保留 "
                           f"{model['sphere_count']} 球；选择阶段不移动球心或改变已分配半径。")
    values = {"BODY_COUNT": len(bodies), "PIECE_COUNT": sum(len(b["pieces"]) for b in model["bodies"]),
              "SPHERE_COUNT": model["sphere_count"], "COVERAGE_NOTE": coverage_note,
              "REDUCTION_NOTE": reduction_note,
              "OUTWARD_MM": f"{model['parameters']['outward_m'] * 1000:g}",
              "MODEL_DATA": json.dumps({"bodies": bodies}, separators=(",", ":"))}
    html = HTML.replace("C12A", "C12B") if model["robot"] == "Agilebot_GBT_C12B" else HTML
    for key, value in values.items():
        html = html.replace(f"__{key}__", str(value))
    destination.write_text(html)
    print(f"Preview: {destination}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=REPO / "assets/sphere_models/c12a_10mm/model.json")
    args = parser.parse_args()
    preview(args.model, args.model.parent / "preview.html")
