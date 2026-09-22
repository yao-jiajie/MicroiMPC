#!/usr/bin/env python3
"""Independent HiGHS feasibility check of diagnostic A/l/u dumps."""

import numpy as np
from scipy.optimize import linprog

for packet in (0, 14, 15, 19):
    path = f"/tmp/opencode/qp_{packet}.txt"
    with open(path) as stream:
        m, n, safety, decay, slack = map(int, stream.readline().split())
        data = np.loadtxt(stream)
    lower, upper, a = data[:, 0], data[:, 1], data[:, 2:]
    for name in ("all", "no_decay", "no_safety", "boxes_only"):
        keep = np.ones(m, dtype=bool)
        if name in ("no_decay", "boxes_only"):
            keep[decay:slack] = False
        if name in ("no_safety", "boxes_only"):
            keep[safety:decay] = False
        low = keep & (lower > -1e20)
        high = keep & (upper < 1e20)
        aa = np.concatenate((-a[low], a[high]))
        bb = np.concatenate((-lower[low], upper[high]))
        result = linprog(
            np.zeros(n), A_ub=aa, b_ub=bb, bounds=[(None, None)] * n, method="highs"
        )
        residual = float(np.max(aa @ result.x - bb)) if result.success else None
        print(
            f"LP packet={packet} variant={name} status={result.status} residual={residual}"
        )
