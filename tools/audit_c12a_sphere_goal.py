"""Audit the current sphere asset against the exact static environment at goal."""
import json
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from build_c12a_sphere_model import digest, read_json, transform, write_json
from build_environment_bspline import ASSET, EXTERNAL, external_module, endpoint_literals, example_safe_distance
from preview_c12a_sphere_model import link_poses

folder = ROOT / 'assets/sphere_models/c12a_10mm'
model_path = folder / 'model.json'
model = read_json(model_path)
manifest = read_json(ASSET / 'manifest.json')
geometry_path = ROOT / manifest['cache_directory'] / 'geometry.json'
assert digest(geometry_path) == manifest['geometry_sha256']
assert digest(ROOT / model['arm_urdf']) == model['arm_urdf_sha256']
reference_path = ASSET / 'goal_geometry_attribution_shift_0p1mm.json'
reference = read_json(reference_path)
_, goal = endpoint_literals()
safe = example_safe_distance()
assert reference['goal_q_rad'] == goal
assert reference['exact_environment_geometry_sha256'] == manifest['geometry_sha256']
source = EXTERNAL / 'methods/method_05_bspline/signed_field.py'
assert digest(source) == manifest['external_source_hashes']['methods/method_05_bspline/signed_field.py']
module = external_module(EXTERNAL)
parts, vertices, faces = module.geometry(geometry_path)
frames = link_poses(ROOT / model['arm_urdf'], goal)
rows = []
for body in model['bodies']:
    if body['id'] == 'base_link':
        continue
    points = transform([s['center_m'] for s in body['spheres']], frames[body['id']])
    distance = module.direct_signed(points, parts, vertices, faces)
    h = distance - [s['radius_m'] for s in body['spheres']] - safe
    index = int(h.argmin())
    outside = np.any((points < manifest['query_lower_m']) | (points > manifest['query_upper_m']), axis=1)
    rows.append({'body': body['id'], 'sphere_count': len(points), 'minimum_h_m': float(h[index]),
                 'minimum_surface_clearance_m': float(h[index] + safe),
                 'winning_sphere_id': body['spheres'][index]['id'],
                 'violating_sphere_count': int(np.sum(h < 0)),
                 'centers_outside_old_field_query_domain': int(np.sum(outside))})
worst = min(rows, key=lambda row: row['minimum_h_m'])
report = {'scope': 'current per-link sphere asset against original static environment; offline goal audit',
          'model_sha256': digest(model_path), 'tool_sha256': digest(Path(__file__)),
          'exact_environment_geometry_sha256': digest(geometry_path), 'goal_q_rad': goal,
          'safe_distance_m': safe, 'minimum_h_m': worst['minimum_h_m'],
          'minimum_surface_clearance_m': worst['minimum_surface_clearance_m'],
          'original_robot_h_m_reused_from_mora_reference': reference['original_robot_mora_minimum_surface_clearance_m']-safe,
          'mora_reference_report_sha256': digest(reference_path),
          'violating_sphere_count': sum(r['violating_sphere_count'] for r in rows), 'bodies': rows,
          'notes': ['No B-spline evaluation or MPC execution; finite endpoint audit only',
                    'An outward cap of 10 mm alone does not preserve every originally feasible goal']}
write_json(folder / 'goal_geometry.json', report)
print(json.dumps(report, indent=2))
