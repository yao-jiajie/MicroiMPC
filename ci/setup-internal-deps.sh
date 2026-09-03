#!/usr/bin/env bash
# Install the internal C++ SDK debs (MORA, microi_ruckig) required to build
# microi_mpc. Downloads come from the GitLab generic package registries of the
# cpp_mora and MicroiRuckig projects.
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

mora_version="${MORA_VERSION:-1.5.0.0}"
mora_project_id="${MORA_PROJECT_ID:-385}"
mora_url="${MORA_DEB_URL:-${api_v4}/projects/${mora_project_id}/packages/generic/mora/${mora_version}/Micro-I-MORA-${mora_version}-x86_64-Release.deb}"

mir_version="${MIR_VERSION:-1.2.1}"
mir_project_id="${MIR_PROJECT_ID:-151}"
mir_url="${MIR_DEB_URL:-${api_v4}/projects/${mir_project_id}/packages/generic/release_deb/x86/microi_ruckig-${mir_version}-Linux-x86_64.deb}"

download() {
  local url="$1" out="$2"
  echo "Downloading ${url}"
  curl --fail --silent --show-error --location --retry 3 "${auth[@]}" \
    --output "${out}" "${url}"
}

download "${mora_url}" /tmp/mora.deb
download "${mir_url}" /tmp/microi_ruckig.deb

# apt resolves the debs' runtime dependencies (OSG, fcl, ...) itself.
apt-get install -y --no-install-recommends /tmp/mora.deb /tmp/microi_ruckig.deb
rm -f /tmp/mora.deb /tmp/microi_ruckig.deb
ldconfig
