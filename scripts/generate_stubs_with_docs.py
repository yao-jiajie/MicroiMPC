#!/usr/bin/env python3
"""Generate microi_mpc .pyi stubs (MIR-style).

Mirrors MicroiRuckig's scripts/generate_stubs_with_docs.py:
  1) pybind11-stubgen → stubs/microi_mpc/__init__.pyi (+ submodule stubs)
  2) best-effort docstring injection from the built extension

Usage (usually via CMake POST_BUILD):
  MICROI_MPC_MODULE_DIR=<dir-with-.so> \\
    python scripts/generate_stubs_with_docs.py microi_mpc <output_dir>
"""

from __future__ import annotations

import importlib
import os
import re
import subprocess
import sys


def build_module_env(module_dir: str | None) -> dict[str, str]:
    env = os.environ.copy()
    if module_dir:
        existing = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = (
            module_dir if not existing else module_dir + os.pathsep + existing
        )
    return env


def run_stubgen(module_name: str, output_dir: str, module_dir: str | None) -> bool:
    print(f"[1/3] Generating base stubs for {module_name}...")
    cmd = [
        sys.executable,
        "-m",
        "pybind11_stubgen",
        module_name,
        "-o",
        output_dir,
        "--root-suffix",
        "",
    ]
    try:
        subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            check=True,
            env=build_module_env(module_dir),
        )
        return True
    except subprocess.CalledProcessError as exc:
        print(f"[Error] pybind11-stubgen failed (Exit code {exc.returncode}):")
        print("STDOUT:", exc.stdout)
        print("STDERR:", exc.stderr)
        return False


def extract_docs(module_name: str, module_dir: str | None) -> dict[str, str]:
    if module_dir and module_dir not in sys.path:
        sys.path.insert(0, module_dir)

    module = importlib.import_module(module_name)
    print(f"[Info] Successfully imported module from: {module.__file__}")

    docs: dict[str, str] = {}
    for name in dir(module):
        if name.startswith("_"):
            continue
        obj = getattr(module, name)
        if isinstance(obj, type):
            if getattr(obj, "__doc__", None):
                docs[name] = obj.__doc__.strip()
            for attr in dir(obj):
                if attr.startswith("_") and attr != "__init__":
                    continue
                try:
                    val = getattr(obj, attr)
                except Exception:
                    continue
                if getattr(val, "__doc__", None):
                    docs[f"{name}.{attr}"] = val.__doc__.strip()
    return docs


def add_docs_to_stub(stub_file: str, docs: dict[str, str]) -> None:
    if not os.path.exists(stub_file):
        print(f"[Error] Stub file not found: {stub_file}")
        return

    with open(stub_file, "r", encoding="utf-8") as handle:
        lines = handle.read().split("\n")

    new_lines: list[str] = []
    current_class: str | None = None
    i = 0
    while i < len(lines):
        line = lines[i]
        new_lines.append(line)

        match = re.match(r"^class\s+(\w+)", line)
        if match:
            current_class = match.group(1)
            if i + 1 < len(lines) and not lines[i + 1].strip().startswith('"""'):
                if current_class in docs:
                    new_lines.append(f'    """{docs[current_class]}"""')

        if current_class and line.strip().startswith("def "):
            func_match = re.search(r"def\s+(\w+)", line)
            if func_match:
                key = f"{current_class}.{func_match.group(1)}"
                if key in docs and i + 1 < len(lines) and "..." in lines[i + 1]:
                    indent = line[: len(line) - len(line.lstrip())] + "    "
                    new_lines.append(f'{indent}"""{docs[key]}"""')

        i += 1

    with open(stub_file, "w", encoding="utf-8") as handle:
        handle.write("\n".join(new_lines))


def main() -> None:
    if len(sys.argv) < 3:
        print("Usage: generate_stubs_with_docs.py <module_name> <output_dir>")
        sys.exit(1)

    module = sys.argv[1]
    out_dir = sys.argv[2]
    module_dir = os.environ.get("MICROI_MPC_MODULE_DIR")

    if not run_stubgen(module, out_dir, module_dir):
        sys.exit(1)

    try:
        docs = extract_docs(module, module_dir)
        stub_path = os.path.join(out_dir, module, "__init__.pyi")
        add_docs_to_stub(stub_path, docs)
        print(f"[Success] Processed {stub_path}")
    except Exception as exc:  # noqa: BLE001 — keep base stubs even if docs fail
        print(f"[Warning] Doc injection failed: {exc}")


if __name__ == "__main__":
    main()
