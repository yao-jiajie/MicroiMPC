"""Geometry inputs of the example; sender settings do not define a field."""
import ast
import math
from pathlib import Path


def verify_example_inputs(path: Path, manifest: dict) -> None:
    values = {}
    for node in ast.parse(path.read_text()).body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id in ('START', 'GOAL', 'SAFE'):
                    values[target.id] = ast.literal_eval(node.value)
    for key, field in [('START', 'start_q_rad'), ('GOAL', 'goal_q_rad')]:
        value = values.get(key)
        if not isinstance(value, list) or len(value) != 6 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value):
            raise ValueError(f'example requires six finite {key} joint literals')
        if value != manifest[field]:
            raise ValueError(f'binding example geometry input changed: {key}')
    safe = values.get('SAFE')
    if isinstance(safe, bool) or not isinstance(safe, (int, float)) or not math.isfinite(safe) or safe != manifest['safe_distance_m']:
        raise ValueError('binding example geometry input changed: SAFE')
