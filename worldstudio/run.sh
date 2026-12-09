#!/usr/bin/env bash
# Run worldstudio and robotnode (runner, controller) with the right Python and paths.
#
#   worldstudio/run.sh setup                 the sim venv (MuJoCo, Pinocchio, Coal) and fastmq with broadcast mode
#   worldstudio/run.sh verify  [CONFIG]      verify the model, the report in the terminal (exit 1 on an error)
#   worldstudio/run.sh studio  [CONFIG | WORKSPACE | PROJECT_DIR] ...  the page, http://$HOST:$PORT; a folder: the
#                                            studio on a workspace, running the open project's nodes (--no-run:
#                                            not; extra args: --verify, --no-link, --new NAME)
#   worldstudio/run.sh runner     [CONFIG] ...  robotnode runner: the robot (MuJoCo; --backend isaac|hardware)
#   worldstudio/run.sh controller [CONFIG] ...  robotnode controller: the motion (reach: exits when done)
#   worldstudio/run.sh bringup    [CONFIG] ...  robotnode bringup: the real motors checked (--hold S)
#   worldstudio/run.sh demo    [CONFIG]      studio + runner + controller; studio and runner stay up until Ctrl-C
#   worldstudio/run.sh drive   [CONFIG]      studio + runner, no controller: drive the robot from the sliders
#   worldstudio/run.sh project [PROJECT_DIR | WORKSPACE]  the studio on a workspace: a project folder (default
#                                            robotnode/examples/two_arm_cell: the UR5e and the FANUC CRX-10iA, a
#                                            line), its neighbours open from the page; the studio starts the open
#                                            project's nodes (the cell or runners, the line, the fieldbus, the
#                                            controllers) and switches them with the project (tasks, teleop: the same)
#   worldstudio/run.sh selftest [CONFIG]     robotnode selftest: runner and controller in one process, as fast as it
#                                            goes, simulated (a check)
#   worldstudio/run.sh isaac   [CONFIG]      the same in Isaac Sim
#   (the old names: sim = runner, control = controller, local = selftest)
#   worldstudio/run.sh new NAME [WORKSPACE]  a new project folder (a ground) in the workspace (default
#                                            robotnode/examples), opened in the studio
#   worldstudio/run.sh test                  worldstudio, robotnode and linkmsg tests
#
# WORKSPACE: a folder of projects (worldstudio/workspace.py); PROJECT_DIR: a project, a folder with project.yaml
# (robotnode/project.py); the robots' configs a workspace's projects share: its robots/ (robotnode/examples/README.md).
# CONFIG: a robotnode config (one robot, no project); default robotnode/examples/robots/ur5e_reach.yaml.
# Settings (environment):
#   STUDIO_PY  the page's Python (viser, pinocchio, coal)        default ~/.venv-studio/bin/python
#   SIM_VENV   the runner's and controller's venv (setup makes it) default ~/.venv-robotnode
#   ISAAC_PY   Isaac Sim's Python                                default ~/.venv-isaac/bin/python
#   FASTMQ     fastmq with broadcast mode: its source; the build's python/ goes on PYTHONPATH
#                                                                default ~/dev/fastmq-multi, else ~/dev/fastmq
#                                                                (a fastmq pip-installed into SIM_VENV needs no build)
#   ACCESS_KEY the studio's sign-in key (--access-key): needed when the browser is not on this machine's own
#                                                                loopback, e.g. a Windows browser on a WSL studio
#   HOST, PORT the page                                          default 127.0.0.1, 8090 (the main studio's too: set PORT
#                                                                to run both)
#   STUDIO_LINK_NS  the topics' prefix                           default studio
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$HERE")"
STUDIO_PY="${STUDIO_PY:-$HOME/.venv-studio/bin/python}"
SIM_VENV="${SIM_VENV:-$HOME/.venv-robotnode}"
SIM_PY="$SIM_VENV/bin/python"
ISAAC_PY="${ISAAC_PY:-$HOME/.venv-isaac/bin/python}"
if [[ -z "${FASTMQ:-}" ]]; then
  for d in "$HOME/dev/fastmq-multi" "$HOME/dev/fastmq"; do [[ -f "$d/CMakeLists.txt" ]] && { FASTMQ="$d"; break; }; done
fi
FASTMQ="${FASTMQ:-$HOME/dev/fastmq-multi}"
FASTMQ_PY="$FASTMQ/build/python"
# no build, but fastmq is installed in the sim venv (pip install -e fastmq): nothing to put on PYTHONPATH
if [[ ! -d "$FASTMQ_PY/fastmq" && -x "$SIM_PY" ]] && "$SIM_PY" -c "import fastmq" 2>/dev/null; then FASTMQ_PY=""; fi
KEYARG=()
[[ -z "${ACCESS_KEY:-}" ]] || KEYARG=(--access-key "$ACCESS_KEY")
HOST="${HOST:-127.0.0.1}"
PORT="${PORT:-8090}"
DEFAULT_CONFIG="$REPO/robotnode/examples/robots/ur5e_reach.yaml"

say() { echo "[run.sh] $*" >&2; }
die() { say "$*"; exit 1; }

# the config: the first argument when it is a file, else the example
CONFIG="$DEFAULT_CONFIG"
cmd="${1:-help}"; shift || true
if [[ $# -gt 0 && -f "$1" ]]; then CONFIG="$(realpath "$1")"; shift; fi
EXTRA=("$@")

need() { [[ -x "$1" ]] || die "$2"; }
need_fastmq() {
  [[ -z "$FASTMQ_PY" || -d "$FASTMQ_PY/fastmq" ]] || die "no fastmq build in $FASTMQ_PY: run '$0 setup' (or set FASTMQ)"
}
sim_env() {  # the runner and the controller
  need "$SIM_PY" "no sim venv at $SIM_VENV: run '$0 setup' (or set SIM_VENV)"
  need_fastmq
  export PYTHONPATH="$REPO/robotnode/src:$REPO/linkmsg/src${FASTMQ_PY:+:$FASTMQ_PY}${PYTHONPATH:+:$PYTHONPATH}"
}
studio_env() {
  need "$STUDIO_PY" "no studio Python at $STUDIO_PY (set STUDIO_PY)"
  need_fastmq
  export PYTHONPATH="$HERE/src${FASTMQ_PY:+:$FASTMQ_PY}${PYTHONPATH:+:$PYTHONPATH}"
}

wait_port() {  # the page is up: a real HTTP request (a bare TCP connect makes viser log "opening handshake failed")
  for _ in $(seq 1 100); do
    "$STUDIO_PY" -c "import sys, urllib.request
try:
    urllib.request.urlopen(sys.argv[1], timeout=1)
except urllib.error.HTTPError:
    pass  # it answered (a sign-in page)
" "http://$HOST:$PORT/" 2>/dev/null && return 0
    sleep 0.2
  done
  die "the studio did not come up on $HOST:$PORT"
}

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
start_bg() {  # name, command...: in the background, its output prefixed
  local name="$1"; shift
  ( "$@" 2>&1 | sed -u "s/^/[$name] /" ) &
  PIDS+=($!)
}

case "$cmd" in
  setup)
    command -v uv >/dev/null || die "uv is needed (https://docs.astral.sh/uv/)"
    if [[ ! -x "$SIM_PY" ]]; then
      say "creating $SIM_VENV"
      uv venv --python 3.12 "$SIM_VENV"
    fi
    uv pip install --python "$SIM_PY" "mujoco>=4" pin coal pydantic pyyaml numpy trimesh pillow pycollada pytest pybind11
    if [[ -n "$FASTMQ_PY" && ! -d "$FASTMQ_PY/fastmq" ]] && ! "$SIM_PY" -c "import fastmq" 2>/dev/null; then
      [[ -f "$FASTMQ/CMakeLists.txt" ]] || die "no fastmq source at $FASTMQ (git worktree of fastmq, branch multi-consumer)"
      say "building fastmq in $FASTMQ/build"
      cmake -S "$FASTMQ" -B "$FASTMQ/build" -DCMAKE_BUILD_TYPE=Release -DFASTMQ_BUILD_PYTHON=ON \
        -DPython_EXECUTABLE="$SIM_PY" -Dpybind11_DIR="$("$SIM_PY" -m pybind11 --cmakedir)"
      cmake --build "$FASTMQ/build" -j
    fi
    PYTHONPATH="$FASTMQ_PY" "$SIM_PY" -c "import fastmq, mujoco, pinocchio; print('sim venv ok: mujoco', mujoco.__version__, 'pinocchio', pinocchio.__version__)"
    PYTHONPATH="$FASTMQ_PY" "$STUDIO_PY" -c "import fastmq, viser; print('studio ok: viser', viser.__version__)" \
      || say "the studio's Python ($STUDIO_PY) is missing viser or cannot load fastmq"
    ;;
  verify)
    studio_env
    exec "$STUDIO_PY" -m worldstudio verify "$CONFIG" "${EXTRA[@]}"
    ;;
  studio)
    studio_env
    if [[ ${#EXTRA[@]} -gt 0 && -d "${EXTRA[0]}" ]]; then  # a workspace or a project folder: its nodes run too
      TARGET="$(realpath "${EXTRA[0]}")"; EXTRA=("${EXTRA[@]:1}")
      export WORLDSTUDIO_SIM_PY="$SIM_PY" FASTMQ_PY="$FASTMQ_PY" ISAAC_PY="$ISAAC_PY"
      exec "$STUDIO_PY" -m worldstudio "$TARGET" --host "$HOST" --port "$PORT" "${KEYARG[@]}" "${EXTRA[@]}"
    fi
    exec "$STUDIO_PY" -m worldstudio "$CONFIG" --host "$HOST" --port "$PORT" "${KEYARG[@]}" "${EXTRA[@]}"
    ;;
  new)  # a new project folder in a workspace, opened
    [[ ${#EXTRA[@]} -gt 0 ]] || die "new NAME [WORKSPACE]"
    NAME="${EXTRA[0]}"; WS="${EXTRA[1]:-$REPO/robotnode/examples}"
    studio_env
    export WORLDSTUDIO_SIM_PY="$SIM_PY" FASTMQ_PY="$FASTMQ_PY" ISAAC_PY="$ISAAC_PY"
    exec "$STUDIO_PY" -m worldstudio "$(realpath "$WS")" --new "$NAME" --host "$HOST" --port "$PORT" "${KEYARG[@]}"
    ;;
  runner|sim)
    sim_env
    exec "$SIM_PY" -m robotnode runner "$CONFIG" "${EXTRA[@]}"
    ;;
  controller|control)
    sim_env
    exec "$SIM_PY" -m robotnode controller "$CONFIG" "${EXTRA[@]}"
    ;;
  selftest|local)
    sim_env
    exec "$SIM_PY" -m robotnode selftest "$CONFIG" "${EXTRA[@]}"
    ;;
  bringup)
    sim_env
    exec "$SIM_PY" -m robotnode bringup "$CONFIG" "${EXTRA[@]}"
    ;;
  isaac)
    need "$ISAAC_PY" "no Isaac Python at $ISAAC_PY (set ISAAC_PY)"
    export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$REPO/robotnode/src:$REPO/linkmsg/src${PYTHONPATH:+:$PYTHONPATH}"
    exec "$ISAAC_PY" -m robotnode selftest "$CONFIG" --backend isaac "${EXTRA[@]}"
    ;;
  tasks|teleop|project)
    # the studio on a workspace (worldstudio/workspace.py): a project folder (its parent the workspace: its other
    # projects open from the page) or a workspace folder. The studio starts the open project's nodes (the cell or the
    # runners, the line, the fieldbus, the controllers: worldstudio/nodes.py) and switches them with the project.
    trap cleanup EXIT INT TERM
    TARGET="$REPO/robotnode/examples/two_arm_cell"
    if [[ "$CONFIG" != "$DEFAULT_CONFIG" && "$(basename "$CONFIG")" == project.yaml ]]; then TARGET="$(dirname "$CONFIG")"; fi
    if [[ ${#EXTRA[@]} -gt 0 && -d "${EXTRA[0]}" ]]; then TARGET="$(realpath "${EXTRA[0]}")"; EXTRA=("${EXTRA[@]:1}"); fi
    need "$SIM_PY" "no sim venv at $SIM_VENV: run '$0 setup' (or set SIM_VENV)"
    ( studio_env; export PYTHONUNBUFFERED=1 WORLDSTUDIO_SIM_PY="$SIM_PY" FASTMQ_PY="$FASTMQ_PY" ISAAC_PY="$ISAAC_PY"
      exec "$STUDIO_PY" -m worldstudio "$TARGET" --host "$HOST" --port "$PORT" "${KEYARG[@]}" "${EXTRA[@]}" ) \
      > >(sed -u "s/^/[studio] /") 2>&1 &
    PIDS+=($!)
    wait_port
    say "studio: http://$HOST:$PORT"
    say "the project's name in the top bar: the workspace's projects; Run / Stop: its nodes (Ctrl-C to stop all)"
    wait
    ;;
  demo|drive)
    trap cleanup EXIT INT TERM
    ( studio_env; export PYTHONUNBUFFERED=1
      exec "$STUDIO_PY" -m worldstudio "$CONFIG" --host "$HOST" --port "$PORT" "${KEYARG[@]}" "${EXTRA[@]}" ) \
      > >(sed -u "s/^/[studio] /") 2>&1 &
    PIDS+=($!)
    wait_port
    say "studio: http://$HOST:$PORT"

    ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode runner "$CONFIG" ) > >(sed -u "s/^/[runner] /") 2>&1 &
    PIDS+=($!)
    sleep 3  # the runner publishing before the controller starts
    if [[ "$cmd" == demo ]]; then
      ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode controller "$CONFIG" ) 2>&1 | sed -u "s/^/[controller] /" \
        || say "the controller failed"
      say "the controller is done; studio and runner stay up (Ctrl-C to stop)"
    else
      say "no controller: on the page, tick 'Drive the robot' and move the sliders (Ctrl-C to stop)"
    fi
    wait
    ;;
  test)
    need "$STUDIO_PY" "no studio Python at $STUDIO_PY"
    sim_env
    PYTHONPATH="$FASTMQ_PY" "$STUDIO_PY" -m pytest -q -p no:cacheprovider "$HERE/tests"
    cd "$REPO" && "$SIM_PY" -m pytest -q -p no:cacheprovider linkmsg/tests robotnode/tests -k "not isaac"
    ;;
  help|-h|--help)
    sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
    ;;
  *)
    die "unknown command '$cmd' ($0 help)"
    ;;
esac
