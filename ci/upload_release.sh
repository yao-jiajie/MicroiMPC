#!/usr/bin/env bash
# microi_mpc release helper (mirrors MicroiRuckig's upload_mir_release.sh):
#   --validate-only  check that a release tag matches the project versions
#   --tag vX.Y.Z      upload dist/*.whl to the internal PyPI registry
set -Eeuo pipefail

PROJECT_ID="${MIM_PROJECT_ID:-${CI_PROJECT_ID:-}}"
API_V4_URL="${MIM_API_V4_URL:-${CI_API_V4_URL:-https://gitlab.svfactory.com/api/v4}}"
REPOSITORY_URL="${MIM_PYPI_REPOSITORY_URL:-${TWINE_REPOSITORY_URL:-}}"
TAG="${RELEASE_TAG:-${CI_COMMIT_TAG:-}}"
TWINE_USER="${MIM_PYPI_USERNAME:-${TWINE_USERNAME:-}}"
TWINE_PASS="${MIM_PYPI_PASSWORD:-${TWINE_PASSWORD:-}}"
DRY_RUN=0
VALIDATE_ONLY=0
ARTIFACTS=()

usage() {
  cat <<'EOF'
Usage:
  ./ci/upload_release.sh --tag vX.Y.Z [--validate-only] [--repository-url URL] [wheel...]

Uploads wheel artifacts to the GitLab PyPI package registry:
  $CI_API_V4_URL/projects/$CI_PROJECT_ID/packages/pypi

Options:
  --tag TAG             Release tag. Must match vX.Y.Z.
  --validate-only       Validate tag against CMakeLists.txt / pyproject.toml.
  --repository-url URL  PyPI upload URL.
  --username USER       Twine username (default: gitlab-ci-token).
  --password PASS       Twine password/token (default: $CI_JOB_TOKEN).
  --dry-run             Print upload targets without uploading.
  -h, --help            Show this help.
EOF
}

die() {
  echo "ERROR: $*" >&2
  exit 1
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --tag)
      [ "$#" -ge 2 ] || die "--tag requires a value"
      TAG="$2"
      shift 2
      ;;
    --repository-url)
      [ "$#" -ge 2 ] || die "--repository-url requires a value"
      REPOSITORY_URL="${2%/}"
      shift 2
      ;;
    --username)
      [ "$#" -ge 2 ] || die "--username requires a value"
      TWINE_USER="$2"
      shift 2
      ;;
    --password | --token)
      [ "$#" -ge 2 ] || die "--password requires a value"
      TWINE_PASS="$2"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --validate-only)
      VALIDATE_ONLY=1
      shift
      ;;
    -h | --help)
      usage
      exit 0
      ;;
    --)
      shift
      while [ "$#" -gt 0 ]; do
        ARTIFACTS+=("$1")
        shift
      done
      ;;
    -*)
      die "unknown option: $1"
      ;;
    *)
      ARTIFACTS+=("$1")
      shift
      ;;
  esac
done

[ -n "$TAG" ] || die "release tag is required; pass --tag vX.Y.Z or set CI_COMMIT_TAG"
[[ "$TAG" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "tag must match vX.Y.Z, got: $TAG"

VERSION="${TAG#v}"
API_V4_URL="${API_V4_URL%/}"
if [ -z "$REPOSITORY_URL" ]; then
  REPOSITORY_URL="$API_V4_URL/projects/$PROJECT_ID/packages/pypi"
fi

read_first_match() {
  local pattern=$1
  local file=$2
  sed -n "$pattern" "$file" | head -n 1
}

PYPROJECT_VERSION="$(read_first_match 's/^version = "\([^"]*\)"/\1/p' pyproject.toml)"
CMAKE_VERSION="$(read_first_match 's/^project(microi_mpc VERSION \([0-9.]*\).*/\1/p' CMakeLists.txt)"

[ -n "$PYPROJECT_VERSION" ] || die "could not read project.version from pyproject.toml"
[ -n "$CMAKE_VERSION" ] || die "could not read project version from CMakeLists.txt"
[ "$PYPROJECT_VERSION" = "$VERSION" ] || die "tag $TAG does not match pyproject.toml version $PYPROJECT_VERSION"
[ "$CMAKE_VERSION" = "$VERSION" ] || die "tag $TAG does not match CMakeLists.txt version $CMAKE_VERSION"

echo "Release tag: $TAG"
echo "Release version: $VERSION"
echo "PyPI repository: $REPOSITORY_URL"

if [ "$VALIDATE_ONLY" -eq 1 ]; then
  echo "Validation passed."
  exit 0
fi

if [ "${#ARTIFACTS[@]}" -eq 0 ]; then
  for dir in dist wheelhouse; do
    if [ -d "$dir" ]; then
      while IFS= read -r artifact; do
        ARTIFACTS+=("$artifact")
      done < <(find "$dir" -type f -name '*.whl' | sort)
    fi
  done
fi

[ "${#ARTIFACTS[@]}" -gt 0 ] || die "no .whl artifacts found"

PYTHON_BIN="${PYTHON_BIN:-}"
if [ -z "$PYTHON_BIN" ]; then
  if command -v python3 >/dev/null 2>&1; then
    PYTHON_BIN="python3"
  elif command -v python >/dev/null 2>&1; then
    PYTHON_BIN="python"
  else
    die "python is required to run twine"
  fi
fi

if [ -z "$TWINE_PASS" ] && [ -n "${CI_JOB_TOKEN:-}" ]; then
  [ -z "$TWINE_USER" ] && TWINE_USER="gitlab-ci-token"
  TWINE_PASS="$CI_JOB_TOKEN"
fi

for artifact in "${ARTIFACTS[@]}"; do
  [ -f "$artifact" ] || die "artifact does not exist: $artifact"

  file_name="$(basename "$artifact")"
  case "$file_name" in
    *.whl) ;;
    *) die "unsupported artifact type: $file_name" ;;
  esac

  if [[ "$file_name" != *"-${VERSION}-"* ]]; then
    die "artifact version does not match $VERSION: $file_name"
  fi

  echo "Uploading $artifact"
  if [ "$DRY_RUN" -eq 1 ]; then
    continue
  fi

  if [ -n "$TWINE_USER" ]; then
    "$PYTHON_BIN" -m twine upload --repository-url "$REPOSITORY_URL" \
      --username "$TWINE_USER" --password "$TWINE_PASS" "$artifact"
  else
    "$PYTHON_BIN" -m twine upload --repository-url "$REPOSITORY_URL" \
      --username __token__ --password "$TWINE_PASS" "$artifact"
  fi
done

echo "Release upload complete."
