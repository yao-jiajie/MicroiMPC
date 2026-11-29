#!/usr/bin/env python3
"""Generate the four-row variant from the verified three-row geometry sources."""
import hashlib
import json
from pathlib import Path
import sys


CHANGES = {
    'experimental_bspline_provider.cpp': (
        ('rows_per_link > 3', 'rows_per_link > 4'),
        ('require 1..3 environment rows', 'require 1..4 environment rows'),
        ('up to three point/normal rows', 'up to four point/normal rows'),
    ),
    'fused_bspline_query.cpp': (
        ('count > 3', 'count > 4'),
        ('requires 1..3 rows', 'requires 1..4 rows'),
    ),
    'fused_bspline_query.h': (
        ('std::array<Minimum, 3> selected', 'std::array<Minimum, 4> selected'),
        ('std::array<std::size_t, 3> previous_witnesses', 'std::array<std::size_t, 4> previous_witnesses'),
    ),
    'fused_bspline_finish.inc': (
        ('std::array<Minimum, 3> best', 'std::array<Minimum, 4> best'),
        ('std::array<Stencil, 6>', 'std::array<Stencil, 8>'),
        ('std::array<std::size_t, 6> saved_indices', 'std::array<std::size_t, 8> saved_indices'),
        ('At most three required plus three nearest supports', 'At most four required plus four nearest supports'),
        ('newly nearest three', 'newly nearest four'),
        ('upper bound for K<=3', 'upper bound for K<=4'),
    ),
    'selection_buffer.h': (
        ('Nearest-three insertion needs one temporary fourth entry',
         'Nearest-four insertion needs one temporary fifth entry'),
        ('nearest-three storage overflow', 'nearest-four storage overflow'),
        ('std::array<Value,4>', 'std::array<Value,5>'),
    ),
}


def generate(source, manifest, destination):
    verified = json.loads(manifest.read_text())['sources']
    destination.mkdir(parents=True, exist_ok=True)
    for name, replacements in CHANGES.items():
        data = (source / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != verified[name]:
            raise ValueError(f'geometry source differs from the verified build: {name}')
        code = data.decode()
        for old, new in replacements:
            if code.count(old) != 1:
                raise ValueError(f'unexpected geometry source in {name}: {old}')
            code = code.replace(old, new)
        (destination / name).write_text(code)


if __name__ == '__main__':
    generate(*map(Path, sys.argv[1:]))
