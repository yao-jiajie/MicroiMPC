#!/usr/bin/env bash
# Install the C++ SDKs required to build microi_mpc in Linux CI containers.
#
# MORA: generic-package .deb from cpp_mora (project 385), unless
# MORA_SDK_ROOT points to an already extracted SDK.
# microi_ruckig 1.4+: build the latest stable tagged source
# (override with MIR_DEB_URL if a matching deb appears).
#
# Override via CI variables:
#   MORA_DEB_URL / MIR_DEB_URL   full download URLs (highest precedence)
#   MORA_VERSION / MORA_PROJECT_ID / MIR_VERSION / MIR_PROJECT_ID
#   DEP_REGISTRY_TOKEN           token with read access to those registries,
#                                used when the CI_JOB_TOKEN cross-project
#                                allowlist is not configured
set -euo pipefail

api_v4="${CI_API_V4_URL:-https://gitlab.svfactory.com/api/v4}"

auth=(-H "JOB-TOKEN: ${CI_JOB_TOKEN:-}")
if [ -n "${DEP_REGISTRY_TOKEN:-}" ]; then
  auth=(-H "PRIVATE-TOKEN: ${DEP_REGISTRY_TOKEN}")
fi

mora_project_id="${MORA_PROJECT_ID:-385}"
mir_project_id="${MIR_PROJECT_ID:-151}"
deps_prefix="${MICROI_MPC_DEPS_PREFIX:-/usr}"

resolve_latest_tag() {
  local project_id="$1" project_name="$2"
  curl --fail --silent --show-error --location --retry 3 "${auth[@]}" \
    "${api_v4}/projects/${project_id}/repository/tags?per_page=100&order_by=version&sort=desc" |
    python3 -c '
import json
import re
import sys

project_name = sys.argv[1]
tags = json.load(sys.stdin)
candidates = []
for item in tags:
    match = re.fullmatch(r"v?(\d+(?:\.\d+)+)", item["name"])
    if match:
        candidates.append((tuple(map(int, match.group(1).split("."))), item["name"]))
if not candidates:
    raise SystemExit(f"{project_name} has no stable semantic-version tag")
print(max(candidates)[1])
' "${project_name}"
}

if [ -n "${MORA_VERSION:-}" ]; then
  mora_tag="${MORA_VERSION}"
  [[ "${mora_tag}" == v* ]] || mora_tag="v${mora_tag}"
else
  mora_tag="$(resolve_latest_tag "${mora_project_id}" MORA)"
fi
mora_version="${mora_tag#v}"
mora_url="${MORA_DEB_URL:-${api_v4}/projects/${mora_project_id}/packages/generic/mora/${mora_version}/Micro-I-MORA-${mora_version}-x86_64-Release.deb}"

if [ -n "${MIR_VERSION:-}" ]; then
  mir_tag="${MIR_VERSION}"
  [[ "${mir_tag}" == v* ]] || mir_tag="v${mir_tag}"
else
  mir_tag="$(resolve_latest_tag "${mir_project_id}" MIR)"
fi
mir_version="${mir_tag#v}"

download() {
  local url="$1" out="$2"
  echo "Downloading ${url}"
  curl --fail --silent --show-error --location --retry 3 "${auth[@]}" \
    --output "${out}" "${url}"
}

install_mir_from_source() {
  local src="/tmp/microi_ruckig-src"
  local build="/tmp/microi_ruckig-build"
  local archive="/tmp/microi_ruckig.tar.gz"
  local archive_url="${api_v4}/projects/${mir_project_id}/repository/archive.tar.gz?sha=${mir_tag}"
  rm -rf "${src}" "${build}"
  mkdir -p "${src}"
  download "${archive_url}" "${archive}"
  tar -xzf "${archive}" -C "${src}" --strip-components=1
  cmake -S "${src}" -B "${build}" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DMICROI_BUILD_TESTS=OFF \
    -DMICROI_BUILD_PYTHON_MODULE=OFF \
    -DCMAKE_INSTALL_PREFIX="${deps_prefix}"
  cmake --build "${build}" --parallel
  cmake --install "${build}"
  rm -rf "${archive}" "${src}" "${build}"
}

if [ -n "${MIR_DEB_URL:-}" ]; then
  download "${MIR_DEB_URL}" /tmp/microi_ruckig.deb
  apt-get install -y --no-install-recommends /tmp/microi_ruckig.deb
  rm -f /tmp/microi_ruckig.deb
else
  echo "Building latest microi_ruckig release ${mir_tag} from source"
  install_mir_from_source
fi

# MORAConfig needs MIR on the prefix first; MicroiMPC requires MIR >= 1.4.
if [ -n "${MORA_SDK_ROOT:-}" ]; then
  test -f "${MORA_SDK_ROOT}/lib/cmake/MORA/MORAConfig.cmake"
  echo "Using extracted MORA SDK at ${MORA_SDK_ROOT}"
else
  download "${mora_url}" /tmp/mora.deb
  apt-get install -y --no-install-recommends /tmp/mora.deb
  rm -f /tmp/mora.deb
  ldconfig
fi
