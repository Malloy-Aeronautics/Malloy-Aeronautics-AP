#!/usr/bin/env bash
# Local version of the CI checks, run before pushing.
#
#   Tools/scripts/ma_local_ci.sh          quick: lint, SITL build, unit tests, param docs   (~10 min, most of it unit tests)
#   Tools/scripts/ma_local_ci.sh --airframes   only fly the T150 and T400, empty and with payload
#   Tools/scripts/ma_local_ci.sh --full   also both flight controller builds, the speed limiter
#                                         SITL autotests on the T150 with the evidence report in
#                                         evidence/, and the airframe flights          (~45+ min)
#
# The full run flies the speed limiter tests at the T150's own limit (SPD_LIM_VAL in
# Tools/autotest/models/T150_sim.param), as CI does. For other limits:
# MA_CI_LIMITS="5 17" Tools/scripts/ma_local_ci.sh --full
#
# Run it from the repo root on Ubuntu (WSL). It stops at the first failure.

set -euo pipefail

FULL=0
[ "${1:-}" = "--full" ] && FULL=1

BOARDS="CubeOrange mRoControlZeroOEMH7"     # keep in step with ma_ci.yml
LINT_BASE="${MA_LINT_BASE:-origin/MA-4.3.0.X}"   # or the branch your PR targets
LOG_DIR="${TMPDIR:-/tmp}/ma_local_ci"
mkdir -p "$LOG_DIR"

step() {
    local name="$1"; shift
    local log
    log="$LOG_DIR/$(echo "$name" | tr ' /' '__').log"
    printf '%-40s' "$name"
    local start=$SECONDS
    if "$@" > "$log" 2>&1; then
        echo "ok ($((SECONDS - start))s)"
    else
        echo "FAILED, see $log"
        tail -20 "$log"
        exit 1
    fi
}

if [ ! -f waf ] || [ ! -d libraries ]; then
    echo "run this from the root of the repo"
    exit 1
fi

if [ "$(uname -s)" != "Linux" ]; then
    echo "local CI needs Ubuntu (WSL), skipping on $(uname -s)"
    exit 0
fi

python3 -c 'import sys; sys.exit(sys.version_info >= (3, 11))' || {
    echo "waf in this tree needs Python 3.10 or older, activate the right venv first"
    exit 1
}

# A SITL binary from another machine (one was committed to the repo at one point) only runs where
# the system libraries match, and waf won't relink it while its inputs are unchanged. Relinking is
# quick, so always start from a fresh one.
fresh_sitl_build() {
    rm -f build/sitl/bin/arducopter
    ./waf copter
}

if [ "${1:-}" = "--airframes" ]; then
    # just fly the airframes, e.g. after changing their parameter files or models
    step "configure sitl"        ./waf configure --board sitl
    step "build copter sitl"     fresh_sitl_build
    Tools/scripts/ma_airframe_tests.sh
    exit $?
fi

step "lint changed lines"    python3 Tools/scripts/ma_lint.py --base "$LINT_BASE"

python3 -c 'import lxml' 2>/dev/null || {
    echo "param docs check needs lxml:  python3 -m pip install lxml"
    exit 1
}

step "param docs"            python3 Tools/autotest/param_metadata/param_parse.py --vehicle ArduCopter
step "configure sitl"        ./waf configure --board sitl
# recompile the C/C++ files this branch touches so their warnings end up in the build log
git diff --name-only "$(git merge-base "$LINT_BASE" HEAD)" -- '*.cpp' '*.c' | xargs -r touch
step "build copter sitl"     fresh_sitl_build
step "compiler warnings"     python3 Tools/scripts/ma_lint.py --base "$LINT_BASE" --build-log "$LOG_DIR/build_copter_sitl.log"
step "unit tests"            ./waf check

if [ $FULL -eq 1 ]; then
    for b in $BOARDS; do
        step "build copter $b"   bash -c "./waf configure --board $b && ./waf copter"
    done
    # put SITL back so the autotests use it
    step "reconfigure sitl"      ./waf configure --board sitl
    step "build copter sitl"     fresh_sitl_build
    # the same as the speed-limit job in ma_ci.yml, so a local run leaves the same report. Only on
    # branches that have the tests; with no test names autotest.py would run its whole default list
    if grep -q 'def SpeedLimit' Tools/autotest/arducopter.py && [ -f Tools/scripts/ma_test_evidence.py ]; then
        t150_limit=$(awk -F, '$1 == "SPD_LIM_VAL" {gsub(/\r/, "", $2); print $2}' Tools/autotest/models/T150_sim.param)
        # shellcheck disable=SC2086
        step "speed limiter autotests" python3 Tools/scripts/ma_test_evidence.py --skip-unit \
            --limits ${MA_CI_LIMITS:-$t150_limit} --out evidence
    else
        echo "speed limiter autotests                 none on this branch, skipped"
    fi
    step "airframe flights"        Tools/scripts/ma_airframe_tests.sh
fi

# param_parse writes its output files into the repo root, tidy them up
rm -f Parameters*.rst Parameters*.html Parameters*.md apm.pdef.xml apm.pdef.json 2>/dev/null || true

# remember which commit passed, so the pre-push hook doesn't ask again for it
if [ -z "$(git status --porcelain --untracked-files=no)" ]; then
    mode=quick
    [ $FULL -eq 1 ] && mode=full
    echo "$(git rev-parse HEAD) $mode $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$(git rev-parse --git-path ma_local_ci.passed)"
    echo "all local checks passed, recorded for $(git rev-parse --short HEAD)"
else
    echo "all local checks passed (not recorded: there are uncommitted changes, so this wasn't a test of a commit)"
fi
