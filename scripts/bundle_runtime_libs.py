#!/usr/bin/env python3
"""Copy a shared-library closure next to the Python extension for local wheels.

Skips glibc / multiarch distro libs (libstdc++, libassimp, libtbb, ...).
Keeps manually installed trees such as /usr/local and /usr/lib/libMORA.so.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path


_SKIP_NAME_PREFIXES = (
    "linux-vdso",
    "ld-linux",
    "ld-linux-x86-64",
    "libc.so",
    "libm.so",
    "libdl.so",
    "libpthread.so",
    "librt.so",
    "libgcc_s.so",
    "libstdc++.so",
    "libgomp.so",
    "libgfortran.so",
    "libquadmath.so",
    "libz.so",
    "libbz2.so",
    "liblzma.so",
    "libresolv.so",
)


def _is_distro_multiarch(path: Path) -> bool:
    text = str(path.resolve())
    return any(
        p in text
        for p in (
            "/lib/x86_64-linux-gnu/",
            "/usr/lib/x86_64-linux-gnu/",
            "/lib64/",
            "/lib/aarch64-linux-gnu/",
            "/usr/lib/aarch64-linux-gnu/",
        )
    )


def _should_skip(soname: str, path: Path | None) -> bool:
    if any(soname.startswith(p) for p in _SKIP_NAME_PREFIXES):
        return True
    if path is None:
        return True
    if _is_distro_multiarch(path):
        return True
    return False


def _ldd(path: Path) -> list[tuple[str, Path | None]]:
    out = subprocess.check_output(
        ["ldd", str(path)], text=True, stderr=subprocess.STDOUT
    )
    deps: list[tuple[str, Path | None]] = []
    for line in out.splitlines():
        line = line.strip()
        m = re.match(r"(\S+)\s+=>\s+(\S+)", line)
        if m:
            name, loc = m.group(1), m.group(2)
            if loc == "not found":
                deps.append((name, None))
            else:
                deps.append((name, Path(loc)))
            continue
        m = re.match(r"(\S+)\s+\(", line)
        if m and m.group(1).startswith("/"):
            p = Path(m.group(1))
            deps.append((p.name, p))
    return deps


def collect(roots: list[Path]) -> dict[str, Path]:
    """Map installed filename -> source path."""
    selected: dict[str, Path] = {}
    queue: list[Path] = []
    for root in roots:
        root = root.resolve()
        if not root.is_file():
            raise FileNotFoundError(f"bundle root missing: {root}")
        # Static archives are already linked into the extension; ldd cannot
        # walk them and they must not be copied next to the module.
        if root.suffix in {".a", ".lib"}:
            continue
        queue.append(root)
        selected[root.name] = root

    seen: set[Path] = set()
    while queue:
        cur = queue.pop(0)
        if cur in seen:
            continue
        seen.add(cur)
        for soname, dep in _ldd(cur):
            if dep is None:
                print(
                    f"warning: unresolved dependency {soname} (from {cur})",
                    file=sys.stderr,
                )
                continue
            dep = dep.resolve()
            if _should_skip(soname, dep):
                continue
            # Prefer real file name in destination (libfoo.so.1.2), but also
            # ensure the DT_NEEDED soname basename is available via symlink later.
            selected[dep.name] = dep
            if soname not in selected:
                selected[soname] = dep
            if dep not in seen:
                queue.append(dep)
    return selected


def install_libs(selected: dict[str, Path], dest: Path) -> None:
    dest.mkdir(parents=True, exist_ok=True)
    # Copy unique source files once.
    copied_sources: dict[Path, Path] = {}
    for name, src in sorted(selected.items(), key=lambda kv: kv[0]):
        src = src.resolve()
        if src not in copied_sources:
            target = dest / src.name
            shutil.copy2(src, target)
            # Make writable so later packaging tools can touch if needed.
            mode = target.stat().st_mode
            target.chmod(mode | 0o200)
            copied_sources[src] = target
            print(f"bundled {src} -> {target}")
        # Ensure DT_NEEDED soname exists next to the extension.
        link_path = dest / name
        real_target = copied_sources[src]
        if link_path.resolve() == real_target.resolve():
            continue
        if link_path.exists() or link_path.is_symlink():
            link_path.unlink()
        link_path.symlink_to(real_target.name)
        print(f"symlink {link_path.name} -> {real_target.name}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dest", type=Path, required=True)
    parser.add_argument("--roots", nargs="+", type=Path, required=True)
    args = parser.parse_args()

    selected = collect(args.roots)
    install_libs(selected, args.dest)
    print(
        f"bundled {len(set(p.resolve() for p in selected.values()))} unique libraries into {args.dest}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
