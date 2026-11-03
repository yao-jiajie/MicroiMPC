#!/usr/bin/env python3
"""Build pinned official HPIPM/BLASFEO into an isolated workspace prefix."""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess
import tarfile
import urllib.request

REPO = Path(__file__).resolve().parents[1]
SOURCES = {
    "blasfeo": ("0a3df8683c6bf9d98168d616e0c5d05938c9d51c", "731544773c6b1a4d638049a1d79d6dbd0e51a4df5d86467e36abfd67dcb95762"),
    "hpipm": ("a8a0e0df038e9e06bf23539626c7a9dd7ea52ef8", "2a71555abccc93e4076ec1595f40d457fbf95713d93dcd3134b1c754ee2b8b71"),
}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=REPO/"build-deps/hpipm-modern")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--verify-only", action="store_true", help="verify cached archives and unmodified upstream sources without rebuilding")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    root = args.directory.resolve()
    root.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for name, (commit, expected) in SOURCES.items():
        archive = root/f"{name}-{commit}.tar.gz"
        url = f"https://codeload.github.com/giaf/{name}/tar.gz/{commit}"
        if not archive.exists():
            with urllib.request.urlopen(url, timeout=90) as response:
                archive.write_bytes(response.read())
        actual = hashlib.sha256(archive.read_bytes()).hexdigest()
        if actual != expected:
            raise ValueError(f"{name}: archive hash mismatch")
        source = root/"src"/f"{name}-{commit}"
        with tarfile.open(archive) as tar:
            members = tar.getmembers()
            safe_members = []
            ignored_links = []
            for entry in members:
                path = Path(entry.name)
                if path.is_absolute() or ".." in path.parts:
                    raise ValueError("unsupported archive member")
                if entry.issym() or entry.islnk():
                    # The pinned HPIPM archive contains a personal bibliography
                    # symlink in experimental notes. It is not a build input.
                    ignored_links.append(entry.name)
                    continue
                if not (entry.isfile() or entry.isdir()):
                    raise ValueError("unsupported archive member type")
                safe_members.append(entry)
            if not source.exists():
                tar.extractall(root/"src", members=safe_members)
            # Refuse a locally edited source tree rather than attributing its
            # output to the archived upstream commit.
            for entry in safe_members:
                if entry.isfile():
                    local = root/"src"/entry.name
                    if not local.is_file() or local.read_bytes() != tar.extractfile(entry).read():
                        raise ValueError(f"local source differs from pinned archive: {local}")
        manifest[name] = {"commit": commit, "archive_sha256": actual, "url": url, "source": str(source),
                          "ignored_nonbuild_links": ignored_links}
    if args.verify_only:
        print(json.dumps(manifest, indent=2))
        return
    prefix = root/"install"
    wrapper = root/"blasfeo-wrapper"
    wrapper.mkdir(exist_ok=True)
    # The pinned upstream CMake list omits this existing generic SP kernel.
    # Add it in a wrapper; keep the archived upstream sources unchanged.
    b = manifest["blasfeo"]["source"]
    (wrapper/"CMakeLists.txt").write_text(
        'cmake_minimum_required(VERSION 3.18)\nproject(microimpc_blasfeo LANGUAGES C ASM)\n'
        f'add_subdirectory("{b}" upstream)\n'
        f'target_sources(blasfeo PRIVATE "{b}/kernel/generic/kernel_sgemv_4_lib.c")\n')
    stages = [
        (wrapper, root/"build-blasfeo-fixed", ["-DTARGET=X64_INTEL_HASWELL", "-DBLASFEO_TESTING=OFF", "-DBLASFEO_EXAMPLES=OFF"]),
        (Path(manifest["hpipm"]["source"]), root/"build-hpipm", ["-DTARGET=AVX", "-DHPIPM_TESTING=OFF", f"-DBLASFEO_PATH={prefix}", f"-DCMAKE_PREFIX_PATH={prefix}"]),
    ]
    for source, build, options in stages:
        subprocess.run(["cmake", "-S", str(source), "-B", str(build), "-DCMAKE_BUILD_TYPE=Release",
                        "-DBUILD_SHARED_LIBS=ON", "-DCMAKE_INSTALL_RPATH=$ORIGIN", f"-DCMAKE_INSTALL_PREFIX={prefix}", *options], check=True)
        subprocess.run(["cmake", "--build", str(build), "-j", str(args.jobs)], check=True)
        subprocess.run(["cmake", "--install", str(build)], check=True)
    for name in ("hpipm", "blasfeo"):
        manifest[name]["library_sha256"] = hashlib.sha256((prefix/f"lib/lib{name}.so").read_bytes()).hexdigest()
    manifest["blasfeo_cmake_workaround"] = "add existing kernel/generic/kernel_sgemv_4_lib.c through a separate wrapper"
    (root/"source_manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    print(prefix)

if __name__ == "__main__":
    main()
