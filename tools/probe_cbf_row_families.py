#!/usr/bin/env python3
"""High-budget CBF row-family matrix, soft-min off."""

import time
from probe_more_cbf_rows import run_trace

for full in (False, True):
    for safety, decay in ((False, False), (True, False), (False, True), (True, True)):
        for brake in (False, True):
            starts = []

            def before(mpc, cfg):
                starts.append(time.perf_counter())

            times = []

            def after(mpc, cfg, step, packet):
                times.append((time.perf_counter() - starts[-1]) * 1000.0)

            # Use the existing runner, then override family switches through
            # a small callback-compatible config hook below.
            status, packet = run_trace(
                24,
                4,
                0.5,
                brake,
                0.05,
                max_iterations=10000,
                full_decay=full,
                before_step_callback=before,
                after_step_callback=after,
                row_switches=(safety, decay),
            )
            print(
                f"FAMILY full={full} safety={safety} decay={decay} brake={brake} "
                f"status={status} packet={packet} max_ms={max(times, default=0.0):.3f}",
                flush=True,
            )
