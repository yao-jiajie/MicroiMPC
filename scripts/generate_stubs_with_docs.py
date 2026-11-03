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

import ast
import importlib
import importlib.machinery
import importlib.util
import keyword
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
    # An editable install can intercept imports before PathFinder. Load the
    # requested build explicitly so stubs cannot silently describe an old wheel.
    bootstrap = (
        "import sys; "
        "from generate_stubs_with_docs import load_module; "
        "load_module(sys.argv.pop(1), sys.argv.pop(1)); "
        "from pybind11_stubgen import main; main()"
    )
    env = build_module_env(module_dir)
    env["PYTHONPATH"] = os.path.dirname(os.path.abspath(__file__)) + os.pathsep + env.get("PYTHONPATH", "")
    cmd = [
        sys.executable, "-c", bootstrap, module_name, module_dir or "",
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
            env=env,
        )
        return True
    except subprocess.CalledProcessError as exc:
        print(f"[Error] pybind11-stubgen failed (Exit code {exc.returncode}):")
        print("STDOUT:", exc.stdout)
        print("STDERR:", exc.stderr)
        return False


def load_module(module_name: str, module_dir: str | None):
    if module_dir:
        spec = importlib.machinery.PathFinder.find_spec(module_name, [os.path.abspath(module_dir)])
        if spec is None or spec.loader is None:
            raise ImportError(f"Cannot find {module_name} in requested build {module_dir}")
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
        return module
    return importlib.import_module(module_name)


def extract_docs(module_name: str, module_dir: str | None) -> dict[str, str]:
    module = load_module(module_name, module_dir)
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


def validate_stub(stub_file: str) -> None:
    with open(stub_file, "r", encoding="utf-8") as handle:
        source = handle.read()

    def valid_enum_member(match: re.Match[str]) -> str:
        name = match.group(2)
        if keyword.iskeyword(name):
            # Runtime compatibility retains members such as RrtSimplifyLevel
            # "None". Python accesses them through getattr or __members__.
            return f'{match.group(1)}# Keyword member {name!r}: use getattr or __members__.'
        return match.group(0)

    source = re.sub(r"^(\s*)(\w+): typing\.ClassVar\[[^\n]+$", valid_enum_member, source, flags=re.MULTILINE)
    ast.parse(source, filename=stub_file)
    with open(stub_file, "w", encoding="utf-8") as handle:
        handle.write(source)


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
    except Exception as exc:  # noqa: BLE001 — keep base stubs even if docs fail
        print(f"[Warning] Doc injection failed: {exc}")

    # Syntax errors are build failures, including in generated submodules.
    for root, _, files in os.walk(os.path.join(out_dir, module)):
        for name in sorted(files):
            if name.endswith(".pyi"):
                stub_path = os.path.join(root, name)
                validate_stub(stub_path)
                print(f"[Success] Validated {stub_path}")


if __name__ == "__main__":
    main()
