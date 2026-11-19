"""Record and check the matching product/native artifacts of this entry."""
from pathlib import Path
import argparse
import hashlib
import json

REPO = Path(__file__).resolve().parents[1]
BUILD = REPO / 'build-deps/optimized-realtime'


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            value.update(block)
    return value.hexdigest()


def inputs():
    paths = [REPO/'CMakeLists.txt', *sorted((REPO/'src').rglob('*.cpp')), *sorted((REPO/'src').rglob('*.h')),
             *sorted((REPO/'include/microi_mpc').rglob('*.h'))]
    return {str(path.relative_to(REPO)): sha(path) for path in paths}


def snapshot(build=BUILD):
    binary = build/'native/run_optimized_realtime'
    product = build/'product-install/lib/libmicroi_mpc.so'
    modules = list((build/'product-install').glob('microi_mpc*.so'))
    if len(modules) != 1:
        raise ValueError('expected one matching installed Python module')
    result = {'schema': 'microimpc-optimized-realtime-build-v1', 'product_sources': inputs(),
            'entry_sources': {name:sha(REPO/name) for name in
                ('tools/run_optimized_realtime.py', 'tools/agilebot_hardware.py',
                 'tools/agilebot_model_check.py', 'config/virtual_realtime_low_latency_native.json')},
            'native_build_inputs': json.loads((build/'native/build_inputs.json').read_text()),
            'native_sha256': sha(binary), 'product_sha256': sha(product),
            'python_module_sha256': sha(modules[0])}
    helper=build/'cpu_idle_residency'
    probe=build/'native/robot_hardware_probe'
    if probe.is_file():
        result['hardware_probe_sha256']=sha(probe)
    if helper.is_file():
        result['residency_helper']={'binary_sha256':sha(helper),
                                   'source_sha256':sha(REPO/'tools/cpu_idle_residency.cpp')}
    return result


def verify(build=BUILD):
    saved = json.loads((build/'build_identity.json').read_text())
    actual = snapshot(build)
    if saved != actual:
        raise ValueError('product/native build changed; rerun bash tools/build_optimized_realtime.sh')
    for name, digest in saved['native_build_inputs']['sources'].items():
        if sha(REPO/'tools/environment_bspline'/name) != digest:
            raise ValueError(f'native source changed: {name}; rebuild before sending')
    for name, digest in saved['native_build_inputs']['public_headers'].items():
        if sha(REPO/'include'/name) != digest or sha(build/'product-install/include'/name) != digest:
            raise ValueError(f'product/header mismatch: {name}')
    return saved


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--build-dir', type=Path, default=BUILD)
    args = parser.parse_args()
    build = args.build_dir.resolve()
    if args.record:
        (build/'build_identity.json').write_text(json.dumps(snapshot(build), indent=2)+'\n')
    else:
        verify(build)
