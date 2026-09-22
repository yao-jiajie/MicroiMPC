#!/usr/bin/env python3
"""Compare first-step and adjacent-knot hard decay, soft-min off."""

import time
from probe_more_cbf_rows import run_trace

for full in (False, True):
    for brake in (False, True):
        for budget in (200, 10000):
            stats = []
            window_times = []
            tick = [0.0]

            def before(mpc, cfg):
                tick[0] = time.perf_counter()

            def after(mpc, cfg, step, packet):
                window_times.append((time.perf_counter() - tick[0]) * 1000.0)
                stats.append((step.solver_converged, step.solver_iterations))

            start = time.perf_counter()
            status, packet = run_trace(
                24,
                4,
                0.5,
                brake,
                0.05,
                after_step_callback=after,
                before_step_callback=before,
                max_iterations=budget,
                full_decay=full,
            )
            print(
                f"FULL_DECAY full={full} brake={brake} budget={budget} "
                f"status={status} packet={packet} "
                f"unconverged={sum(not s[0] for s in stats)} "
                f"max_iter={max((s[1] for s in stats), default=0)} "
                f"max_accepted_window_ms={max(window_times, default=0.0):.3f} "
                f"run_wall_s={time.perf_counter() - start:.3f}",
                flush=True,
            )
