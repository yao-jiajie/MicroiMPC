#!/usr/bin/env python3
from probe_more_cbf_rows import run_trace

for eps in (1e-4, 1e-5, 1e-6, 1e-7, 1e-8):
    status, packet = run_trace(
        24,
        4,
        0.5,
        False,
        0.05,
        max_iterations=100000,
        row_switches=(True, False),
        solver_eps=eps,
    )
    print(f"SAFETY_PRECISION eps={eps:g} status={status} packet={packet}", flush=True)
