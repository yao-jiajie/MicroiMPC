#!/usr/bin/env python3
"""High-budget hard-CBF follow-up; no soft-min, fixed reference."""

from probe_more_cbf_rows import run_trace

for horizon, gamma, brake, speed in (
    (16, 0.05, True, 1.0),
    (32, 0.05, True, 1.0),
    (16, 1.0, True, 1.0),
    (32, 1.0, True, 1.0),
    (16, 1.0, False, 1.0),
    (32, 1.0, False, 1.0),
    (16, 0.05, True, 0.5),
    (16, 0.05, True, 0.25),
):
    status, packet = run_trace(
        24, 4, 0.5, brake, gamma, max_iterations=10000, horizon=horizon, speed=speed
    )
    print(
        f"GUARDED horizon={horizon} gamma={gamma} brake={brake} speed={speed} "
        f"status={status} packet={packet}",
        flush=True,
    )
