"""Build the speed-and-gap recovery runtime for the offline benchmark."""

import json
from pathlib import Path
import shlex
import subprocess
from tempfile import TemporaryDirectory

from optimized_realtime_build import sha


def build_recovery_overlay(root, output, product, verified, verified_identity, *, deadline_optimization=False):
    parent = root / 'build-deps/c12b-qp20-combo-latency'
    parent_identity = parent / 'identity.json'
    prediction = parent / 'source/prediction_geometry.cpp'
    solver = verified / 'source/hpipm_solver.cpp'
    patches = [Path(__file__).with_name('prediction_recovery.patch')]
    solver_patch = None
    if deadline_optimization:
        patches.append(Path(__file__).with_name('deadline_optimization.patch'))
        solver_patch = Path(__file__).with_name('deadline_solver.patch')
    parent_files = {part['path']: part['sha256'] for part in json.loads(parent_identity.read_text())['files']}
    for path, files in ((prediction, parent_files), (solver, verified_identity['files'])):
        if sha(path) != files[str(path.relative_to(root))]:
            raise ValueError(f'benchmark recovery source differs from the recorded build: {path}')

    product_build = product / 'product-build'
    commands_path = product_build / 'compile_commands.json'
    link_path = product_build / 'CMakeFiles/microi_mpc_shared.dir/link.txt'
    commands = json.loads(commands_path.read_text())
    link = shlex.split(link_path.read_text())
    reference_headers = root.parent / 'distance-query-method-comparison/methods/method_05_bspline/native'
    units = (
        ('src/runtime/prediction_geometry.cpp',
         ('src/runtime', 'tools/c12b_stop_regularization', 'tools/c12b_tail_damping', 'tools/environment_bspline')),
        ('src/mpc/hpipm_solver.cpp', ('src/mpc', 'tools/c12b_stop_regularization')),
    )
    files = [Path(__file__), *patches, parent_identity, prediction, solver, commands_path, link_path]
    if solver_patch is not None:
        files.append(solver_patch)
    files.extend(product_build / arg for arg in link if arg.endswith('.o'))
    files.extend(reference_headers.glob('*.h'))
    for _, includes in units:
        for include in includes:
            files.extend((root / include).glob('*.h'))
    inputs = {str(path): sha(path) for path in dict.fromkeys(files)}

    output.mkdir(parents=True, exist_ok=True)
    library = output / 'libmicroi_mpc.so'
    source = output / prediction.name
    stamp = output / 'identity.json'
    if stamp.is_file() and source.is_file() and library.is_file():
        previous = json.loads(stamp.read_text())
        if previous == {'inputs': inputs, 'source_sha256': sha(source), 'library_sha256': sha(library)}:
            return output, [stamp, source, library]

    with TemporaryDirectory(dir=output) as staging, (output / 'build.log').open('w') as log:
        temp = Path(staging)
        generated = temp / prediction.name
        previous_source = prediction
        for index, patch_file in enumerate(patches):
            next_source = temp / f'prediction-{index}.cpp'
            subprocess.run(['patch', '--batch', '--fuzz=0', '-o', str(next_source),
                            str(previous_source), str(patch_file)],
                           stdout=log, stderr=subprocess.STDOUT, check=True)
            previous_source = next_source
        previous_source.rename(generated)
        solver_source = solver
        if solver_patch is not None:
            solver_source = temp / solver.name
            subprocess.run(['patch', '--batch', '--fuzz=0', '-o', str(solver_source),
                            str(solver), str(solver_patch)], stdout=log, stderr=subprocess.STDOUT, check=True)
        for (filename, includes), replacement in zip(units, (generated, solver_source), strict=True):
            command = next(row['command'] for row in commands
                           if row['file'] == str(root / filename) and 'microi_mpc_shared.dir' in row['command'])
            argv = shlex.split(command)
            object_index = argv.index('-o') + 1
            base_object = argv[object_index]
            argv[object_index] = str(temp / Path(base_object).name)
            argv[argv.index('-c') + 1] = str(replacement)
            argv.extend(f'-I{root / include}' for include in includes)
            argv.append(f'-I{reference_headers}')
            subprocess.run(argv, cwd=product_build, stdout=log, stderr=subprocess.STDOUT, check=True)
            link[link.index(base_object)] = argv[object_index]
        built = temp / library.name
        link[link.index('-o') + 1] = str(built)
        subprocess.run(link, cwd=product_build, stdout=log, stderr=subprocess.STDOUT, check=True)
        identity = {'inputs': inputs, 'source_sha256': sha(generated), 'library_sha256': sha(built)}
        temp_stamp = temp / stamp.name
        temp_stamp.write_text(json.dumps(identity, indent=2) + '\n')
        generated.replace(source)
        built.replace(library)
        temp_stamp.replace(stamp)
    return output, [stamp, source, library]
