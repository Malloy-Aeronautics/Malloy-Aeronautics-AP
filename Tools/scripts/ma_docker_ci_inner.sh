#!/usr/bin/env bash
# The part of ma_docker_ci.sh that runs inside the container. Checks the commit out of the clone
# mounted at $SRC into a work tree kept in a Docker volume, then runs that commit's
# Tools/scripts/ma_local_ci.sh with the arguments given. Not meant to be run by hand.
#
#   SRC      the host clone, mounted read-only        (default /src)
#   WORK     the work tree, kept between runs          (default /work/repo)
#   COMMIT   the commit to test
#   LOGS     where the step logs and autotest logs go  (default /logs)

set -euo pipefail

SRC="${SRC:-/src}"
WORK="${WORK:-/work/repo}"
LOGS="${LOGS:-/logs}"
: "${COMMIT:?COMMIT not set}"

if [ ! -d "$WORK/.git" ]; then
    echo "first run: copying the repository into the work volume"
    git clone --quiet --no-checkout "$SRC" "$WORK"
fi
cd "$WORK"

# the host clone's branches, and its origin/* refs so the lint can find the base it compares with
git fetch --quiet --force "$SRC" \
    "+refs/heads/*:refs/remotes/host/*" \
    "+refs/remotes/origin/*:refs/remotes/origin/*" \
    "+HEAD:refs/remotes/host/HEAD"
git checkout --quiet --force --detach "$COMMIT"
# leave the build directory and submodules, they are what makes the next run quick
git clean -ffdxq -e build/ -e modules/

# submodules come from the host clone's own copies where it has them, from GitHub otherwise
git submodule sync --quiet
git config -f .gitmodules --get-regexp '^submodule\..*\.path$' | while read -r key _path; do
    name="${key#submodule.}"
    name="${name%.path}"
    if [ -d "$SRC/.git/modules/$name" ]; then
        git config "submodule.$name.url" "$SRC/.git/modules/$name"
    fi
done
if ! git submodule update --init --recursive --quiet; then
    echo "the host clone's submodules don't have every commit this one needs, fetching from GitHub"
    git submodule sync --quiet --recursive
    git submodule update --init --recursive --quiet
fi

echo "testing $(git log -1 --format='%h %s')"
rc=0
Tools/scripts/ma_local_ci.sh "$@" || rc=$?

# copy the step logs and autotest logs out, so a failure can be read on the host. They are
# written to /tmp first because the host mount is slow for the compiler's temporary files.
mkdir -p "$LOGS"
for d in /tmp/ma_local_ci /tmp/buildlogs; do
    if [ -d "$d" ]; then
        rm -rf "${LOGS:?}/$(basename "$d")"
        cp -r "$d" "$LOGS/"
    fi
done
exit $rc
