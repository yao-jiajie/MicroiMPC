#!/usr/bin/env python3
"""High-budget hard-CBF follow-up; no soft-min, fixed reference."""
from probe_more_cbf_rows import run_trace

for horizon, gamma, brake, speed in (
    (16, .05, True, 1.), (32, .05, True, 1.),
    (16, 1., True, 1.), (32, 1., True, 1.),
    (16, 1., False, 1.), (32, 1., False, 1.),
    (16, .05, True, .5), (16, .05, True, .25),
):
    status, packet = run_trace(24, 4, .5, brake, gamma,
                              max_iterations=10000, horizon=horizon, speed=speed)
    print(f'GUARDED horizon={horizon} gamma={gamma} brake={brake} speed={speed} '
          f'status={status} packet={packet}', flush=True)
