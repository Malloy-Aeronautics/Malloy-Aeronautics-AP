#!/usr/bin/env bash
# Runs Tools/scripts/ma_local_ci.sh on a commit in WSL Ubuntu, from Git Bash on Windows.
#
#   Tools/scripts/ma_wsl_ci.sh               quick checks on HEAD
#   Tools/scripts/ma_wsl_ci.sh --full        also both flight controller builds and the SITL autotests
#   MA_CI_COMMIT=<sha> Tools/scripts/ma_wsl_ci.sh    another commit (the pre-push hook does this)
#
# The checks run in their own clone on the Ubuntu disk (~/ma-ci-work), not in your Ubuntu clone
# and not in this one: each run fetches the commit into it, checks it out and runs the checks
# there. Your working trees, including the tracked build/*/bin/arducopter.apj files, are never
# touched, and only the committed state is tested. When the checks pass, the commit is recorded in
# this clone's .git/ma_local_ci.passed, which the pre-push hook reads.
#
# Needs WSL with Ubuntu set up for building (Python 3.10, the build packages; see MA_CI.md). If the
# checks need anything set up first (a Python venv for waf, for example), put those lines in
# ~/.ma_ci_env in Ubuntu; it's sourced before the checks run. Without WSL, use ma_docker_ci.sh.
#
#   MA_WSL_DISTRO      WSL distribution to use (default: the WSL default)
#   MA_UBUNTU_CLONE    your clone in Ubuntu, used for objects and submodules (default ~/Malloy-Aeronautics-AP)
#   MA_CI_WORK         the CI clone in Ubuntu (default ~/ma-ci-work)

set -euo pipefail

repo=$(git rev-parse --show-toplevel)
commit=$(git rev-parse --verify "${MA_CI_COMMIT:-HEAD}^{commit}")

if [ -z "${MA_CI_COMMIT:-}" ] && [ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]; then
    echo "note: you have uncommitted changes; only the commit $(git rev-parse --short HEAD) is tested"
fi

if ! command -v wsl.exe >/dev/null 2>&1; then
    echo "WSL isn't available here (this is for Git Bash on Windows); use Tools/scripts/ma_docker_ci.sh"
    exit 2
fi

# keep Git Bash / MSYS2 from rewriting the Linux paths below
export MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*'

# C:/Users/... -> /mnt/c/Users/... (worked out here, so no backslashes go through wsl.exe)
win=$(cygpath -m "$repo")
drive=$(printf '%s' "${win:0:1}" | tr '[:upper:]' '[:lower:]')
src="/mnt/$drive${win:2}"

distro=()
[ -n "${MA_WSL_DISTRO:-}" ] && distro=(-d "$MA_WSL_DISTRO")

wsl.exe "${distro[@]}" -e bash -l -s -- "$src" "$commit" "$@" <<'INSIDE'
set -euo pipefail
src=$1; commit=$2; shift 2
work=${MA_CI_WORK:-$HOME/ma-ci-work}
ubuntu_clone=${MA_UBUNTU_CLONE:-$HOME/Malloy-Aeronautics-AP}
# shellcheck disable=SC1091
[ -f "$HOME/.ma_ci_env" ] && source "$HOME/.ma_ci_env"

# the Windows clone shows up with a different owner in WSL; trust it for this run only
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0='*'

if [ ! -d "$work/.git" ]; then
    echo "first run: making the CI clone in $work (takes a while once)"
    if [ -d "$ubuntu_clone/.git" ]; then
        git clone --no-checkout "$ubuntu_clone" "$work"    # fast: objects from the Ubuntu disk
    else
        git clone --no-checkout "$src" "$work"
    fi
fi
cd "$work"

# your branches, your copy of origin's branches (lint compares against them) and the tags
echo "fetching $(echo "$commit" | cut -c1-10) from your Windows clone"
git fetch -q -f --no-recurse-submodules "$src" '+refs/heads/*:refs/remotes/src/*' '+refs/remotes/origin/*:refs/remotes/origin/*' '+refs/tags/*:refs/tags/*'

# the tracked firmware files get rebuilt by --full; let git ignore that here so a passing run
# still counts as a clean commit
tracked_fw=$(git ls-files build)
if [ -n "$tracked_fw" ]; then
    # shellcheck disable=SC2086
    git update-index --no-skip-worktree $tracked_fw 2>/dev/null || true
fi
git checkout -q -f --detach "$commit"
tracked_fw=$(git ls-files build)
if [ -n "$tracked_fw" ]; then
    # shellcheck disable=SC2086
    git update-index --skip-worktree $tracked_fw
fi

# submodules from copies already on this machine, so checking one out the first time needs no
# download. The sync comes first: it resets every URL to the one in .gitmodules, so run after the
# overrides it would undo them. Local URLs need protocol.file.allow on git 2.38.1 and newer.
git submodule sync -q --recursive
for name in $(git config -f .gitmodules --name-only --get-regexp '\.path$' | sed 's/^submodule\.//; s/\.path$//'); do
    if [ -d "$ubuntu_clone/.git/modules/$name" ]; then
        git config "submodule.$name.url" "$ubuntu_clone/.git/modules/$name"
    elif [ -d "$src/.git/modules/$name" ]; then
        git config "submodule.$name.url" "$src/.git/modules/$name"
    fi
done
echo "updating submodules"
if ! git -c protocol.file.allow=always submodule update --init --recursive; then
    echo "the local copies don't have every submodule commit this one needs, fetching from GitHub"
    git submodule sync -q --recursive
    git submodule update --init --recursive
fi

echo "testing $(git log -1 --format='%h %s')"
echo "full output of each step goes to ${TMPDIR:-/tmp}/ma_local_ci/ in Ubuntu"
Tools/scripts/ma_local_ci.sh "$@"

record=$(git rev-parse --git-path ma_local_ci.passed)
if grep -q "^$commit " "$record" 2>/dev/null; then
    grep "^$commit " "$record" | tail -1 >> "$src/.git/ma_local_ci.passed"
    echo "recorded in your Windows clone: $(echo "$commit" | cut -c1-10) passed"
elif [ "${1:-}" != "--airframes" ]; then
    # a branch from before ma_local_ci.sh recorded passes, or the tree wasn't clean after the run
    echo "the checks passed but weren't recorded: this commit's ma_local_ci.sh doesn't record passes,"
    echo "or the run left tracked files changed (git status in $work shows which)"
fi
INSIDE
