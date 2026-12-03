#!/usr/bin/env bash
# Runs the local CI (Tools/scripts/ma_local_ci.sh) in Docker, so it can be run from Windows
# (Git Bash with Docker Desktop) or a Mac without opening Ubuntu.
#
#   Tools/scripts/ma_docker_ci.sh                   quick checks on HEAD
#   Tools/scripts/ma_docker_ci.sh --full            also the board builds and the MA autotests
#   Tools/scripts/ma_docker_ci.sh --airframes       only fly the T150 and T400 airframes
#   MA_CI_COMMIT=<sha> Tools/scripts/ma_docker_ci.sh    another commit (the pre-push hook does this)
#
# It tests a commit, not the working tree: uncommitted changes are left out. The first run builds
# the image and fetches the submodules (allow 20-30 minutes); later runs reuse them, the build
# directory and ccache, which live in Docker volumes (ma-ci-work, ma-ci-ccache). A pass is recorded
# in this clone's .git/ma_local_ci.passed, which the pre-push hook reads. Logs of the last run are
# in .git/ma_ci_logs.

set -euo pipefail
export MSYS_NO_PATHCONV=1      # stop Git Bash rewriting the paths inside the container

root="$(git rev-parse --show-toplevel)"
cd "$root"
if [ ! -d .git ]; then
    echo "run this from the main clone, not a git worktree (the container needs the .git folder)"
    exit 2
fi
commit="$(git rev-parse --verify "${MA_CI_COMMIT:-HEAD}^{commit}")"

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker isn't installed (on Windows: Docker Desktop with the WSL 2 backend)"
    exit 2
fi
if ! docker info >/dev/null 2>&1; then
    echo "Docker isn't running, start Docker Desktop and try again"
    exit 2
fi

mode=quick
case "${1:-}" in
    --full) mode=full ;;
    --airframes) mode=airframes ;;
    "") ;;
    *) echo "unknown option $1 (use --full or --airframes)"; exit 2 ;;
esac

if [ -z "${MA_CI_COMMIT:-}" ] && [ -n "$(git status --porcelain --untracked-files=no)" ]; then
    echo "note: uncommitted changes aren't tested, this runs on the commit $(git rev-parse --short HEAD)"
fi

# the image tag follows the Dockerfile, so changing it rebuilds the image
dockerfile=Tools/scripts/ma_ci.Dockerfile
tag="ma-ci:$(git hash-object "$dockerfile" | cut -c1-12)"
if ! docker image inspect "$tag" >/dev/null 2>&1; then
    echo "building the CI image $tag (first time only, several minutes)"
    docker build -t "$tag" -f "$dockerfile" Tools/scripts
fi

# Docker Desktop wants Windows paths (C:/Users/...); pwd -W gives them in Git Bash
host_path() {
    (cd "$1" && { pwd -W 2>/dev/null || pwd; })
}
logs=.git/ma_ci_logs
mkdir -p "$logs"

echo "testing $(git log -1 --format='%h %s' "$commit") in Docker ($mode)"
start=$SECONDS
rc=0
# the script is piped in from this checkout; on Windows it may have CRLF line endings, which
# bash in the container can't run, hence the tr
tr -d '\r' < Tools/scripts/ma_docker_ci_inner.sh | docker run --rm -i \
    -v "$(host_path "$root"):/src:ro" \
    -v "$(host_path "$logs"):/logs" \
    -v ma-ci-work:/work \
    -v ma-ci-ccache:/ccache \
    -e COMMIT="$commit" \
    "$tag" bash -s -- "$@" || rc=$?

if [ $rc -ne 0 ]; then
    echo "local CI failed in Docker after $((SECONDS - start))s, logs in $logs"
    exit $rc
fi
if [ "$mode" = airframes ]; then
    # only part of the checks, so it doesn't count as a local CI pass
    echo "airframe flights passed in Docker ($((SECONDS - start))s)"
    exit 0
fi
echo "$commit $mode $(date -u +%Y-%m-%dT%H:%M:%SZ) docker" >> .git/ma_local_ci.passed
echo "local CI passed in Docker on $(git rev-parse --short "$commit") ($((SECONDS - start))s), recorded for the pre-push hook"
