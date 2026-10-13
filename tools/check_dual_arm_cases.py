#!/usr/bin/env python3
"""Pre-run the predefined dual-arm P2P cases and report pass/fail.

Runs `dual_arm.run_12d` / `dual_arm.run_6d` over `dual_arm_cases.CASES` with
the demo configuration (`--reference direct`, PIQP) and records, per case:

  * reached and window count,
  * smallest true clearance along the committed commands,
  * smallest arm-arm clearance (the CBF pair of interest),
  * peak slack and final goal error,
  * any compute_step exception.

A case passes when it reaches, never penetrates (min clearance >= 0) and does
not raise. `--no-brake-margin` repeats the matrix with
Safety/Decay `margin.brake_margin_knots = NONE`.

Usage:
    python3 tools/check_dual_arm_cases.py                       # all 100, 12d
    python3 tools/check_dual_arm_cases.py --mode 6d --cases 1-10
    python3 tools/check_dual_arm_cases.py --mode both --out /tmp/opencode/cases.json
    python3 tools/check_dual_arm_cases.py --no-brake-margin --out /tmp/opencode/cases_nobm.json
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example" / "python"))

import dual_arm as demo  # noqa: E402
import dual_arm_cases as cases  # noqa: E402
import dual_arm_common as common  # noqa: E402


def parse_spec(spec: str, count: int) -> list[int]:
    if spec.strip() in ("", "all"):
        return list(range(1, count + 1))
    wanted: set[int] = set()
    for part in spec.split(","):
        part = part.strip()
        if "-" in part:
            first, last = part.split("-", 1)
            wanted.update(range(int(first), int(last) + 1))
        elif part:
            wanted.add(int(part))
    out = sorted(i for i in wanted if 1 <= i <= count)
    if not out:
        raise SystemExit("case selection is empty")
    return out


def run_one(index: int, mode: str, args: argparse.Namespace) -> dict:
    case = cases.get(index)
    demo.LEFT_GOAL[:] = case["left"]
    demo.RIGHT_GOAL[:] = case["right"]
    goal12 = np.asarray(case["left"] + case["right"], dtype=float)

    record = {
        "case": index,
        "name": case["name"],
        "category": case["category"],
        "mode": mode,
        "goal_barrier_h_m": case["barrier_h_m"],
        "reached": False,
        "windows": 0,
        "min_clearance_m": float("inf"),
        "min_arm_clearance_m": float("inf"),
        "min_pair": "",
        "max_slack_m": 0.0,
        "final_error_rad": float("inf"),
        "cbf_windows": 0,
        "error": "",
        "wall_s": 0.0,
    }
    t0 = time.perf_counter()
    try:
        if mode == "12d":
            run = demo.run_12d(True, args.packets, args.reference, args.backend)
        else:
            run = demo.run_6d(True, args.packets, args.reference, args.backend)
    except Exception as exc:  # noqa: BLE001 - report, keep going
        record["error"] = str(exc)
        record["wall_s"] = time.perf_counter() - t0
        return record

    finite = [c for c in run.clearance if np.isfinite(c)]
    record["windows"] = len(run.t)
    record["reached"] = bool(run.reached)
    if finite:
        record["min_clearance_m"] = float(min(finite))
        record["min_pair"] = run.pair[int(np.argmin(run.clearance))]
    else:
        record["min_clearance_m"] = None
    record["min_arm_clearance_m"] = (
        float(run.min_arm_clearance) if np.isfinite(run.min_arm_clearance) else None
    )
    record["max_slack_m"] = float(max(run.slack)) if run.slack else 0.0
    record["cbf_windows"] = int(sum(run.cbf))
    if run.q12:
        record["final_error_rad"] = float(
            np.max(np.abs(np.asarray(run.q12[-1]) - goal12))
        )
    record["wall_s"] = time.perf_counter() - t0
    return record


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--mode", choices=("12d", "6d", "both"), default="12d")
    parser.add_argument("--cases", default="all", help="all | N | A-B | list")
    parser.add_argument("--reference", choices=common.REFERENCES, default="direct")
    parser.add_argument("--backend", choices=common.BACKENDS, default="piqp")
    parser.add_argument("--packets", type=int, default=420)
    parser.add_argument("--no-brake-margin", action="store_true")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument(
        "--min-clearance-m",
        type=float,
        default=0.0,
        help="fail a case when the min true clearance is below this [m]",
    )
    args = parser.parse_args()

    if args.no_brake_margin:
        base_config = common.base_config

        def without_brake_margin(*call_args, **kw):
            cfg = base_config(*call_args, **kw)
            cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
            cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.NONE
            return cfg

        common.base_config = without_brake_margin

    indices = parse_spec(args.cases, cases.COUNT)
    modes = ("12d", "6d") if args.mode == "both" else (args.mode,)
    print(
        "cases=%d mode=%s reference=%s backend=%s brake_margin=%s packets=%d"
        % (
            len(indices),
            args.mode,
            args.reference,
            args.backend,
            "off" if args.no_brake_margin else "on",
            args.packets,
        )
    )

    results = []
    for mode in modes:
        for index in indices:
            record = run_one(index, mode, args)
            failures = []
            if record["error"]:
                failures.append("error")
            if not record["reached"]:
                failures.append("unreached")
            if record["min_clearance_m"] is None:
                failures.append("no-clearance")
            elif record["min_clearance_m"] < args.min_clearance_m:
                failures.append("clearance")
            record["fail"] = failures
            results.append(record)
            status = "FAIL" if failures else "ok"
            min_d = record["min_clearance_m"]
            min_arm = record["min_arm_clearance_m"]
            print(
                "%s %-4s case %3d %-13s windows=%3d reached=%d "
                "min_d=%s mm min_arm=%s mm slack=%7.3f mm err=%.4f%s"
                % (
                    mode,
                    status,
                    index,
                    record["name"],
                    record["windows"],
                    int(record["reached"]),
                    "  n/a  " if min_d is None else "%+8.3f" % (min_d * 1000.0),
                    "  n/a  " if min_arm is None else "%+8.3f" % (min_arm * 1000.0),
                    record["max_slack_m"] * 1000.0,
                    record["final_error_rad"],
                    (
                        "  "
                        + ",".join(failures)
                        + (": " + record["error"] if record["error"] else "")
                    ),
                )
            )

    failed = [r for r in results if r["fail"]]
    print()
    print(
        "summary runs=%d passed=%d failed=%d"
        % (len(results), len(results) - len(failed), len(failed))
    )
    for r in failed:
        print(
            "  %-4s case %3d %-13s %s %s"
            % (r["mode"], r["case"], r["name"], ",".join(r["fail"]), r["error"])
        )

    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(
            json.dumps(
                {
                    "mode": args.mode,
                    "reference": args.reference,
                    "backend": args.backend,
                    "brake_margin": not args.no_brake_margin,
                    "packets": args.packets,
                    "passed": len(results) - len(failed),
                    "failed": len(failed),
                    "results": results,
                },
                indent=1,
            )
        )
        print("wrote", args.out)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
