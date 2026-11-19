#!/usr/bin/env python3
"""Test the verified build without an older editable install redirecting imports."""
import argparse
import importlib.util
import os
from pathlib import Path
import sys
import unittest

from optimized_realtime_build import BUILD, REPO, verify
import optimized_realtime_build as artifacts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--loopback', action='store_true', help='explicitly run localhost TCP integration tests')
    parser.add_argument('--build-dir', type=Path, default=BUILD,
                        help='matching product-install/native/smoke build layout')
    args, extra = parser.parse_known_args()
    build = args.build_dir.resolve()
    verify(build)
    artifacts.BUILD = build
    module_path = next((build/'product-install').glob('microi_mpc*.so')).resolve()
    existing = sys.modules.get('microi_mpc')
    if existing is not None and Path(existing.__file__).resolve() != module_path:
        raise RuntimeError('another microi_mpc module was already imported')
    if existing is None:
        spec = importlib.util.spec_from_file_location('microi_mpc', module_path)
        module = importlib.util.module_from_spec(spec)
        sys.modules['microi_mpc'] = module
        spec.loader.exec_module(module)
    print('Testing Python binding: '+str(module_path), flush=True)
    if args.loopback:
        if extra:
            parser.error('pytest arguments apply only without --loopback')
        os.environ['MICROI_MPC_TEST_LOOPBACK'] = '1'
        suite = unittest.defaultTestLoader.discover(str(REPO/'tests/offline'), 'test_optimized_realtime_wire.py')
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    import pytest
    return pytest.main([str(REPO/'tests/python'), *extra])


if __name__ == '__main__':
    raise SystemExit(main())
