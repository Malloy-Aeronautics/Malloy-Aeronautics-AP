# MA local CI

The same checks as the MA CI on GitHub (lint, parameter docs, SITL build, unit tests, and with
`--full` the board builds and the MA autotests), run before pushing.

## Turn on the pre-push hook (once per clone)

    git config core.hooksPath .githooks

From then on `git push` checks whether the local CI has passed on the commits being pushed, and
if not offers to run it, push anyway or cancel. `MA_LOCAL_CI=quick|full|skip git push` answers
without asking; `git push --no-verify` skips the hook.

## Three ways to run it

| Where you are | Command | Notes |
| --- | --- | --- |
| Ubuntu or WSL, repo root, Python 3.10 venv active | `Tools/scripts/ma_local_ci.sh` (`--full`) | tests the working tree |
| Windows Git Bash or a Mac, Docker Desktop running | `Tools/scripts/ma_docker_ci.sh` (`--full`) | tests the commit checked out; nothing to install but Docker |
| Just the airframe flights | add `--airframes` to either | doesn't count as a pass for the hook |

The hook picks the first one on Ubuntu and the Docker one elsewhere (`MA_LOCAL_CI_DOCKER=1` uses
Docker on Ubuntu too). A pass from either is recorded in `.git/ma_local_ci.passed`.

## Docker notes

- Docker Desktop on Windows needs the WSL 2 backend.
- The first run builds the image from `Tools/scripts/ma_ci.Dockerfile` and fetches the
  submodules, which takes a while. Later runs reuse the image, the build directory and ccache
  (Docker volumes `ma-ci-work` and `ma-ci-ccache`) and take about as long as a WSL run.
- Changing `ma_ci.Dockerfile` rebuilds the image on the next run.
- Logs of the last run are in `.git/ma_ci_logs`, including the autotest logs.
- To start from scratch: `docker volume rm ma-ci-work ma-ci-ccache`.
