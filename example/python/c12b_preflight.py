#!/usr/bin/env python3
"""C12B 只读适配核对入口。默认读取控制器，--offline 完全不访问网络。"""
from pathlib import Path
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]

if __name__ == "__main__":
    raise SystemExit(subprocess.call([sys.executable, str(REPO / "tools/run_c12b_preflight.py"), *sys.argv[1:]], cwd=REPO))
