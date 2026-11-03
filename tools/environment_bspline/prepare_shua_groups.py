#!/usr/bin/env python3
"""Generate a local range-query extension from the pinned SHUA CPU kernel.

The external checkout stays immutable. Only preparation and pair-loop bounds
change; sphere arithmetic, BVH pruning and result reduction remain upstream.
"""
import hashlib
from pathlib import Path
import sys


def generate(source: Path, destination: Path) -> None:
    code = source.read_text()
    expected = "6be06e2b1077bba7d6e0300639127dfe7849cec68b0304385849e5562bb0bb12"
    if hashlib.sha256(source.read_bytes()).hexdigest() != expected:
        raise ValueError("SHUA query source changed; review the local range extension before rebuilding")
    old = """void Context::geometry(Scratch &s, const shua_config_v1 &c, shua_result_v1 &r,
                       shua_contact_v1 *out) {
  initialize(r);"""
    new = """void geometryRange(Context &context, Scratch &s, const shua_config_v1 &c,
                   shua_result_v1 &r, shua_contact_v1 *out,
                   size_t first, size_t last, bool update) {
  auto &model = context.model;
  auto &maps = context.maps;
  auto &pair_maps = context.pair_maps;
  const bool int16_filter = context.int16_filter, nearest_filter = context.nearest_filter;
  context.initialize(r);"""
    changes = [(old, new), ("  refit(*model, s);", "  if (update) refit(*model, s);"),
               ("if (use_seed && s.seed_pair >= 0)",
                "if (use_seed && s.seed_pair >= int(first) && s.seed_pair < int(last))"),
               ("for (size_t pi = 0; pi < model->pairs.size() && !early; ++pi)",
                "for (size_t pi = first; pi < last && !early; ++pi)")]
    for before, after in changes:
        if code.count(before) != 1:
            raise ValueError("unexpected SHUA source anchor: " + before)
        code = code.replace(before, after)
    suffix = "} // namespace shua::detail"
    assert code.count(suffix) == 1
    code = code.replace(suffix, """void Context::geometry(Scratch &s, const shua_config_v1 &c, shua_result_v1 &r,
                       shua_contact_v1 *out) {
  geometryRange(*this, s, c, r, out, 0, model->pairs.size(), true);
}
""" + suffix)
    destination.write_text(code)


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
