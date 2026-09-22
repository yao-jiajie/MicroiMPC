# Vendored third-party solvers

These trees build into `microi_mpc` so a fresh clone needs no network for
the interior-point backends. OSQP stays a normal system / vcpkg dependency
(`find_package(osqp)`).

| Directory | Upstream | Revision | Role |
| --- | --- | --- | --- |
| `Clarabel.cpp/` | https://github.com/oxfordcontrol/Clarabel.cpp | `v0.11.1` | Cone-form IPM backend (current default) |
| `Clarabel.cpp/Clarabel.rs/` | https://github.com/oxfordcontrol/Clarabel.rs | `v0.11.1` (`25540f5`) | Rust crate for Clarabel.cpp |
| `piqp/` | https://github.com/PREDICT-EPFL/piqp | `v0.6.4` | Proximal IPM with native range rows; `QpBackend::kPiqp` |

Both trees are trimmed to what the build needs: upstream CI configs, docs,
examples and unit-test suites are removed, and Clarabel.cpp's own
CMakeLists.txt is not used (MIM invokes cargo directly and consumes the
checked-in headers). PIQP builds through its own CMake as a static library
(`piqp::piqp`, header-only C++ plus compiled template instantiations; no
Python/Matlab interface, no Blasfeo, no network). Keep `LICENSE`,
`README`/`CHANGELOG` and all `include/` + `src/` when re-vendoring.

## Clarabel (Rust) build

Clarabel is a Rust static library behind a C++ wrapper. The tree ships the
generated headers, so MIM only runs:

```bash
cd thirdparty/Clarabel.cpp/rust_wrapper
cargo build --release --locked
```

Requirements:

- `cargo` / `rustc` >= 1.70 (Clarabel.rs MSRV; tested with 1.75).
- No `cbindgen` install and no crates.io access: `rust_wrapper/vendor/`
  contains every registry crate in `Cargo.lock` (48 vendored; the two path
  packages `clarabel`/`clarabel_c` live in the tree), and
  `rust_wrapper/.cargo/config.toml` redirects `crates-io` to it.

`libclarabel_c.a` lands in `rust_wrapper/target/` (gitignored). MIM's CMake
builds it through the `microi_mpc_clarabel_cargo` target and always links the
imported static library; `MpcConfig::qp_backend` selects it at runtime. The
vendored build was verified offline with an empty `CARGO_HOME`.

## Updating a vendored tree

1. Replace the directory from a clean upstream checkout (keep `LICENSE`).
2. For Clarabel: refresh `rust_wrapper/Cargo.lock` if needed, then from
   `rust_wrapper/` run `cargo vendor vendor` (network once) and commit the
   result together with `.cargo/config.toml`.
3. Re-verify an offline build:
   `env CARGO_HOME=$(mktemp -d) CARGO_NET_OFFLINE=true cargo build --release --locked`
4. Re-run the full C++ tests and note the upstream revision in the table above.
