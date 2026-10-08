#!/usr/bin/env python3
"""Generate the predefined dual-arm P2P cases for `dual_arm.py --case N`.

Deterministic: seed 20260928. For each candidate the generator samples a goal
pair around DEFAULT_HOME, then keeps it only if

  * every joint is inside the C12A position box with a 50 mrad margin;
  * the left or right arm actually moves (travel >= 0.20 rad);
  * the arm-arm / self barrier at the pair is clear: h >= 10 mm, where
    h = signed distance - deducted air gap, measured by a CBF-configured
    12-axis instance on `assets/dual_demo`;
  * the goal pair is at least 0.25 rad (max norm) away from every earlier case.

Categories: cross (30), left-only (20), right-only (20), same (15), deep (15).
Case 1 is the original `dual_arm.py` crossing default so old traces remain
comparable; the rest are generated.

`--repair` is how the shipped module is produced: after the static pass every
entry is pre-run in `--mode 12d` and `--mode 6d` (direct reference, PIQP, 420
windows). An entry that raises, misses the goal or penetrates is replaced by a
fresh same-category candidate that passes both modes. `--check` keeps the
static generation only and prints the summary.

Usage:
    python3 tools/gen_dual_arm_cases.py --check            # static summary only
    python3 tools/gen_dual_arm_cases.py --repair           # verify + repair + write
    python3 tools/gen_dual_arm_cases.py                    # write the static list
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "example" / "python"))

import microi_mpc as mim  # noqa: E402
import dual_arm_common as common  # noqa: E402

HOME = np.asarray(common.DEFAULT_HOME, dtype=float)
OUTPUT = ROOT / "example" / "python" / "dual_arm_cases.py"

DEMO_CASE = {
    "name": "demo-cross",
    "category": "cross",
    "left": [1.0, 0.6, -2.0, 0.0, 0.5, 0.0],
    "right": [-0.8, 0.3, -1.6, 0.0, 0.5, 0.0],
}

QUOTAS = (("cross", 30), ("left-only", 20), ("right-only", 20), ("same", 15), ("deep", 15))


def sample(rng: np.random.Generator, category: str) -> tuple[np.ndarray, np.ndarray]:
    q_l = HOME.copy()
    q_r = HOME.copy()
    if category == "cross":
        q_l[0] = rng.uniform(0.35, 1.10)
        q_r[0] = rng.uniform(-1.00, -0.35)
        for j, s in ((1, 0.18), (2, 0.28), (3, 0.15), (4, 0.20), (5, 0.20)):
            q_l[j] += rng.normal(0.0, s)
            q_r[j] += rng.normal(0.0, s)
    elif category == "same":
        sign = 1.0 if rng.random() < 0.5 else -1.0
        q_l[0] = sign * rng.uniform(0.30, 0.95)
        q_r[0] = sign * rng.uniform(0.30, 0.95)
        for j, s in ((1, 0.15), (2, 0.22), (3, 0.12), (4, 0.18), (5, 0.18)):
            q_l[j] += rng.normal(0.0, s)
            q_r[j] += rng.normal(0.0, s)
    elif category == "left-only":
        q_l[0] = rng.uniform(-1.10, 1.10)
        for j, s in ((1, 0.25), (2, 0.35), (3, 0.18), (4, 0.25), (5, 0.25)):
            q_l[j] += rng.normal(0.0, s)
    elif category == "right-only":
        q_r[0] = rng.uniform(-1.10, 1.10)
        for j, s in ((1, 0.25), (2, 0.35), (3, 0.18), (4, 0.25), (5, 0.25)):
            q_r[j] += rng.normal(0.0, s)
    elif category == "deep":
        q_l[0] = rng.uniform(-1.10, 1.10)
        q_r[0] = rng.uniform(-1.10, 1.10)
        for j, s in ((1, 0.30), (2, 0.40), (3, 0.22), (4, 0.28), (5, 0.28)):
            q_l[j] += rng.normal(0.0, s)
            q_r[j] += rng.normal(0.0, s)
    else:
        raise ValueError(category)
    return q_l, q_r


def static_filter(measurer, lo, hi, category, q_l, q_r, accepted):
    """The static acceptance rule; returns the entry or None."""
    if np.any(q_l < lo) or np.any(q_l > hi) or np.any(q_r < lo) or np.any(q_r > hi):
        return None
    if max(np.max(np.abs(q_l - HOME)), np.max(np.abs(q_r - HOME))) < 0.20:
        return None
    q12 = np.concatenate([q_l, q_r])
    clearance = measurer.barrier_clearance_at(q12.tolist())
    if not np.isfinite(clearance.h) or clearance.h < 0.010:
        return None
    if accepted:
        keep = np.asarray([a["q12"] for a in accepted])
        if np.max(np.abs(keep - q12), axis=1).min() < 0.25:
            return None
    return {
        "category": category,
        "q12": q12,
        "h": float(clearance.h),
        "pair": clearance.closest_pair,
        "left": q_l.tolist(),
        "right": q_r.tolist(),
    }


def generate() -> list[dict]:
    rng = np.random.default_rng(20260928)
    measurer = common.make_dual_arm12(True, False)
    lim = measurer.joint_limit()
    lo = np.asarray(lim.position_min, dtype=float)[:6] + 0.05
    hi = np.asarray(lim.position_max, dtype=float)[:6] - 0.05

    demo_l = np.asarray(DEMO_CASE["left"])
    demo_r = np.asarray(DEMO_CASE["right"])
    accepted = [static_filter(measurer, lo, hi, "cross", demo_l, demo_r, [])]
    accepted[0]["name"] = DEMO_CASE["name"]
    counters = {"cross": 1}

    tries = 0
    while len(accepted) < 100 and tries < 400000:
        tries += 1
        remaining = [(n, q - sum(1 for a in accepted if a["category"] == n)) for n, q in QUOTAS]
        remaining = [(n, r) for n, r in remaining if r > 0]
        if not remaining:
            break
        total = sum(r for _, r in remaining)
        names = [n for n, _ in remaining]
        category = str(rng.choice(names, p=[r / total for _, r in remaining]))
        q_l, q_r = sample(rng, category)
        entry = static_filter(measurer, lo, hi, category, q_l, q_r, accepted)
        if entry is None:
            continue
        counters[category] = counters.get(category, 0) + 1
        entry["name"] = "%s-%02d" % (category, counters[category])
        accepted.append(entry)
    if len(accepted) < 100:
        raise SystemExit("only generated %d cases" % len(accepted))
    return accepted


def verify(case: dict, packets: int, reference: str, backend: str) -> tuple[bool, str]:
    """Pre-run one case in 12d and 6d; passing means reached, no penetration."""
    import dual_arm as demo

    demo.LEFT_GOAL[:] = case["left"]
    demo.RIGHT_GOAL[:] = case["right"]
    for mode in ("12d", "6d"):
        try:
            run = (
                demo.run_12d(True, packets, reference, backend)
                if mode == "12d"
                else demo.run_6d(True, packets, reference, backend)
            )
        except Exception as exc:  # noqa: BLE001 - report and keep going
            return False, "%s raised: %s" % (mode, exc)
        finite = [c for c in run.clearance if np.isfinite(c)]
        min_d = min(finite) if finite else float("inf")
        if not run.reached:
            return False, "%s unreached" % mode
        if min_d < 0.0:
            return False, "%s penetration %.4f m" % (mode, min_d)
    return True, "ok"


def repair(cases: list[dict], packets: int, reference: str, backend: str) -> tuple[list[dict], list[str]]:
    measurer = common.make_dual_arm12(True, False)
    lim = measurer.joint_limit()
    lo = np.asarray(lim.position_min, dtype=float)[:6] + 0.05
    hi = np.asarray(lim.position_max, dtype=float)[:6] - 0.05
    log: list[str] = []
    for index, case in enumerate(cases):
        passed, reason = verify(case, packets, reference, backend)
        if passed:
            print("case %3d %-13s ok" % (index + 1, case["name"]))
            continue
        print("case %3d %-13s REPLACE (%s)" % (index + 1, case["name"], reason))
        others = [c for i, c in enumerate(cases) if i != index]
        rng = np.random.default_rng(20260928 + index)
        replacement = None
        for attempt in range(400):
            q_l, q_r = sample(rng, case["category"])
            candidate = static_filter(measurer, lo, hi, case["category"], q_l, q_r, others)
            if candidate is None:
                continue
            candidate["name"] = case["name"]
            passed, candidate_reason = verify(candidate, packets, reference, backend)
            if passed:
                replacement = candidate
                break
            if attempt % 25 == 0:
                print("   attempt %d: %s" % (attempt, candidate_reason))
        if replacement is None:
            raise SystemExit("could not replace case %d %s" % (index + 1, case["name"]))
        cases[index] = replacement
        log.append(
            "case %d %s replaced: %s -> left %s right %s"
            % (
                index + 1,
                replacement["name"],
                reason,
                np.round(replacement["left"], 4).tolist(),
                np.round(replacement["right"], 4).tolist(),
            )
        )
        print("case %3d %-13s replaced" % (index + 1, replacement["name"]))
    return cases, log


def format_module(cases: list[dict], replacements: list[str]) -> str:
    lines = [
        '"""Predefined dual-arm P2P cases for `dual_arm.py --case N`.',
        "",
        "Generated by `tools/gen_dual_arm_cases.py` (seed 20260928) and then",
        "pre-run in `--mode 12d` and `--mode 6d` (`--reference direct --backend",
        "piqp`, 420 windows); entries that raised, missed the goal or penetrated",
        "were replaced by fresh same-category candidates that pass both modes.",
        "Each entry is a joint-space goal pair for `assets/dual_demo`;",
        "`barrier_h_m` is the arm-arm / self barrier at the goal measured on a",
        "CBF-configured 12-axis instance (h = signed distance - deducted air gap),",
        "so h > 0 means the goal itself is outside the barrier.",
        "",
        "Categories: cross, left-only, right-only, same, deep.",
        '"""',
        "",
        "from __future__ import annotations",
        "",
        "CASES: tuple[dict, ...] = (",
    ]
    for c in cases:
        lines.append(
            '    {"name": %r, "category": %r, "left": %s, "right": %s, "barrier_h_m": %.6f, "closest_pair": %r},'
            % (
                c["name"],
                c["category"],
                "[%s]" % ", ".join("%.6f" % v for v in c["left"]),
                "[%s]" % ", ".join("%.6f" % v for v in c["right"]),
                c["h"],
                c["pair"],
            )
        )
    lines += [
        ")",
        "",
        "COUNT = len(CASES)",
        "",
    ]
    if replacements:
        lines += ["# Pre-run replacements recorded when the module was published:"]
        lines += ["# " + line for line in replacements]
        lines += [""]
    lines += [
        "",
        "def get(index: int) -> dict:",
        '    """1-based case lookup; raises IndexError outside 1..COUNT."""',
        "    if not 1 <= index <= COUNT:",
        '        raise IndexError("case %d out of range 1..%d" % (index, COUNT))',
        "    return CASES[index - 1]",
        "",
        "",
        "def listing() -> str:",
        "    return \"\\n\".join(",
        '        "%3d  %-12s %-10s  h=%5.1f mm  %s"',
        "        % (i, c[\"name\"], c[\"category\"], c[\"barrier_h_m\"] * 1000.0, c[\"closest_pair\"])",
        "        for i, c in enumerate(CASES, start=1)",
        "    )",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="print the static summary only")
    parser.add_argument(
        "--repair", action="store_true", help="pre-run both modes, replace failures, then write"
    )
    parser.add_argument("--packets", type=int, default=420)
    parser.add_argument("--reference", default="direct")
    parser.add_argument("--backend", default="piqp")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()

    cases = generate()
    counts = {}
    for c in cases:
        counts[c["category"]] = counts.get(c["category"], 0) + 1
    print("cases:", len(cases), counts)
    print(
        "barrier h: min %.1f mm  mean %.1f mm"
        % (
            min(c["h"] for c in cases) * 1000.0,
            float(np.mean([c["h"] for c in cases])) * 1000.0,
        )
    )
    replacements: list[str] = []
    if args.repair:
        cases, replacements = repair(cases, args.packets, args.reference, args.backend)
        failing = len(replacements)
        print("repair: %d replaced" % failing)
    if not args.check:
        args.output.write_text(format_module(cases, replacements))
        print("wrote", args.output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
