#!/usr/bin/env bash
# Fetch the manylinux SDK and vcpkg artifacts from the latest stable MORA tag.
set -euo pipefail

api_v4="${CI_API_V4_URL:-https://gitlab.svfactory.com/api/v4}"
project_id="${MORA_PROJECT_ID:-385}"

auth=(-H "JOB-TOKEN: ${CI_JOB_TOKEN:-}")
if [ -n "${DEP_REGISTRY_TOKEN:-}" ]; then
  auth=(-H "PRIVATE-TOKEN: ${DEP_REGISTRY_TOKEN}")
fi

resolve_latest_tag() {
  curl --fail --silent --show-error --location --retry 3 "${auth[@]}" \
    "${api_v4}/projects/${project_id}/repository/tags?per_page=100&order_by=version&sort=desc" |
    python3 -c '
import json
import re
import sys

tags = json.load(sys.stdin)
candidates = []
for item in tags:
    match = re.fullmatch(r"v?(\d+(?:\.\d+)+)", item["name"])
    if match:
        candidates.append((tuple(map(int, match.group(1).split("."))), item["name"]))
if not candidates:
    raise SystemExit("MORA has no stable semantic-version tag")
print(max(candidates)[1])
'
}

if [ -n "${MORA_VERSION:-}" ]; then
  mora_tag="${MORA_VERSION}"
  [[ "${mora_tag}" == v* ]] || mora_tag="v${mora_tag}"
else
  mora_tag="$(resolve_latest_tag)"
fi
mora_version="${mora_tag#v}"
echo "Using latest MORA release: ${mora_tag}"

download_job_artifacts() {
  local job="$1" output="$2"
  curl --fail --silent --show-error --location --retry 3 "${auth[@]}" \
    --get --data-urlencode "job=${job}" \
    --output "${output}" \
    "${api_v4}/projects/${project_id}/jobs/artifacts/${mora_tag}/download"
}

rm -rf ci-artifacts
mkdir -p ci-artifacts build-ci
download_job_artifacts "build:linux:wheel-sdk" /tmp/mora-wheel-sdk.zip
download_job_artifacts "deps:linux:wheel" /tmp/mora-vcpkg.zip
unzip -q /tmp/mora-wheel-sdk.zip -d .
unzip -q /tmp/mora-vcpkg.zip -d .
rm -f /tmp/mora-wheel-sdk.zip /tmp/mora-vcpkg.zip
printf 'export MORA_VERSION=%q\nexport MORA_TAG=%q\n' \
  "${mora_version}" "${mora_tag}" > build-ci/mora-version.env