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
#                                            examples/two_arm_cell: the UR5e and the FANUC CRX-10iA, a
#                                            line), its neighbours open from the page; the studio starts the open
#                                            project's nodes (the cell or runners, the line, the fieldbus, the
#                                            controllers) and switches them with the project (tasks, teleop: the same)
#   worldstudio/run.sh list                  the example projects (examples/*/project.yaml); `project NAME` opens one by name,
#                                            e.g. project rebot_b601_rs_mit (the reBot on MIT-mode drives)
#   worldstudio/run.sh design  [SPEC] [ARGS] the design check of a robot (worldstudio/design_check.py): the mass and torque
#                                            budget, the strength of each link (finite elements), a lighter link's
#                                            trade-off; SPEC default examples/design/crx10ia.design.yaml, the
#                                            report beside it (reports/NAME.md, .json); ARGS: --no-fem, --sweep LINK=T1,T2,
#                                            --samples N. The same in the studio's Design tab (project fea_crx10ia)
#   worldstudio/run.sh selftest [CONFIG]     robotnode selftest: runner and controller in one process, as fast as it
#                                            goes, simulated (a check)
#   worldstudio/run.sh isaac   [CONFIG]      the same in Isaac Sim
#   (the old names: sim = runner, control = controller, local = selftest)
#   worldstudio/run.sh new NAME [WORKSPACE]  a new project folder (a ground) in the workspace (default
#                                            examples), opened in the studio
#   worldstudio/run.sh test                  worldstudio, robotnode and linkmsg tests
#
# WORKSPACE: a folder of projects (worldstudio/workspace.py); PROJECT_DIR: a project, a folder with project.yaml
# (robotnode/project.py); the robots' configs a workspace's projects share: its robots/ (examples/README.md).
# CONFIG: a robotnode config (one robot, no project); default examples/robots/ur5e_reach.yaml.
# Settings (environment):
# Two Python environments, nothing else: MuJoCo's (the page with its 3D viewer, the MuJoCo runner, the controllers) and Isaac Sim's.
#   SIM_VENV   MuJoCo's environment (setup makes it)              default ~/.venv, else ~/.venv-mujoco4
#   STUDIO_PY  the page's Python, when it is to be another       default SIM_VENV's
#   ISAAC_PY   Isaac Sim's Python                                default ~/.venv-isaac/bin/python
#   FASTMQ     fastmq with broadcast mode: its source; the build's python/ goes on PYTHONPATH
#                                                                default ~/dev/fastmq-multi, else ~/dev/fastmq
#                                                                (a fastmq pip-installed into SIM_VENV needs no build)
#   ACCESS_KEY the studio's sign-in key (--access-key): needed when the browser is not on this machine's own
#                                                                loopback, e.g. a Windows browser on a WSL studio
#   HOST, PORT the page                                          default 127.0.0.1, 8090 (the main studio's too: set PORT
#                                                                to run both). 8090 stuck on Windows: the next free one, and it says so
#   STUDIO_LINK_NS  the topics' prefix                           default studio
#   LD_LIBRARY_PATH in WSL, /usr/lib/wsl/lib (Windows' NVIDIA driver) is put first, for all this script starts: a Linux
#                                                                driver installed in WSL sees no card (docs/project-workflow.md, 5)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$HERE")"
# WSL: the card's driver is Windows' own, in /usr/lib/wsl/lib. A Linux NVIDIA driver package installed beside it puts another libcuda.so on
# the system's path, which sees no card, and Warp (Steel, MuJoCo Warp) opens that one. Elsewhere this folder is not there: nothing changes.
WSL_DRIVER=/usr/lib/wsl/lib
if [[ -e "$WSL_DRIVER/libcuda.so.1" && ":${LD_LIBRARY_PATH:-}:" != *":$WSL_DRIVER:"* ]]; then
  export LD_LIBRARY_PATH="$WSL_DRIVER${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [[ -z "${SIM_VENV:-}" ]]; then SIM_VENV="$HOME/.venv"; [[ -x "$SIM_VENV/bin/python" ]] || SIM_VENV="$HOME/.venv-mujoco4"; fi
SIM_PY="$SIM_VENV/bin/python"
STUDIO_PY="${STUDIO_PY:-$SIM_PY}"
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
PORT_ASKED="${PORT:-}"
PORT="${PORT:-8090}"
DEFAULT_CONFIG="$REPO/examples/robots/ur5e_reach.yaml"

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

# WSL: Windows reaches this port through its relay (wslrelay). A browser tab that was asleep when a studio stopped keeps the relay's old end of
# the port: Windows still accepts connections there and nobody answers, also when a new studio runs. Seen from here: nothing listens in WSL, and
# Windows accepts all the same.
WIN_CURL=/mnt/c/Windows/System32/curl.exe
port_stuck() {  # PORT: taken on Windows, by nothing that listens in WSL
  [[ -x "$WIN_CURL" && "$HOST" == 127.0.0.1 ]] || return 1
  (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null && return 1   # a program of WSL's: starting the studio says so itself
  local rc
  for _ in 1 2 3 4; do   # (a studio stopped a moment ago: the relay needs a second or two to let go)
    rc=0; "$WIN_CURL" -s -o NUL --connect-timeout 1 -m 1 "http://127.0.0.1:$1/" >/dev/null 2>&1 </dev/null || rc=$?
    [[ $rc != 7 ]] || return 1   # 7: refused, so free
    [[ $rc -lt 126 ]] || return 1   # Windows' programs cannot run from here: nothing to tell
    sleep 0.7
  done
  return 0
}
pick_port() {
  local p="$PORT"
  port_stuck "$p" || return 0
  say "port $p is stuck on Windows: a browser tab of an earlier studio, asleep, still holds it (or another Windows program does)."
  say "to free it: close every browser tab of 127.0.0.1:$p and localhost:$p."
  [[ -z "$PORT_ASKED" ]] || { say "PORT=$p was asked for: starting there, but Windows' browsers may not reach it"; return 0; }
  for p in $(seq $((PORT + 1)) $((PORT + 9))); do
    (exec 3<>"/dev/tcp/127.0.0.1/$p") 2>/dev/null && continue
    port_stuck "$p" && continue
    PORT="$p"
    say "using port $p this time:  http://127.0.0.1:$p"
    return 0
  done
}

wait_port() {  # the page is up: a real HTTP request (a bare TCP connect makes viser log "opening handshake failed")
  for _ in $(seq 1 100); do
    "$STUDIO_PY" -c "import sys, urllib.request
try:
    urllib.request.urlopen(sys.argv[1], timeout=5)   # (a busy studio answers in more than one second)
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

case "$cmd" in studio|project|tasks|teleop|demo|drive|new) pick_port ;; esac

case "$cmd" in
  setup)
    command -v uv >/dev/null || die "uv is needed (https://docs.astral.sh/uv/)"
    if [[ ! -x "$SIM_PY" ]]; then
      say "creating $SIM_VENV"
      uv venv --python 3.12 "$SIM_VENV"
    fi
    uv pip install --python "$SIM_PY" "mujoco>=4" pin coal pydantic pyyaml numpy trimesh pillow pycollada pytest pybind11 "viser>=1.1" scipy xacro yourdfpy ezdxf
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
  design|design-check)  # the design check in the terminal: SPEC (a *.design.yaml) -> reports/NAME.md and .json beside it
    studio_env
    SPEC="$REPO/examples/design/crx10ia.design.yaml"
    if [[ "$CONFIG" != "$DEFAULT_CONFIG" ]]; then SPEC="$CONFIG"; fi   # the first argument, a file, is CONFIG above
    [[ -f "$SPEC" ]] || die "no design spec $SPEC"
    # a model too fine for the memory must fail alone, not take the machine (WSL's VM) down: 70% of the RAM at most
    # (DESIGN_MEM_KB=unlimited: no limit; a GPU solver that cannot reserve its address space falls back to the CPU one)
    ulimit -v "${DESIGN_MEM_KB:-$(awk '/MemTotal/ {print int($2 * 0.7)}' /proc/meminfo)}" || true
    NAME="$(basename "$SPEC" .design.yaml)"; OUT="$(dirname "$SPEC")/reports"; mkdir -p "$OUT"
    say "design check $SPEC -> $OUT/$NAME.md (a few minutes with the strength: --no-fem for the budget alone)"
    "$STUDIO_PY" -m worldstudio design-check "$SPEC" --out "$OUT/$NAME.md" --json "$OUT/$NAME.json" "${EXTRA[@]}" || rc=$?
    echo "[run.sh] report: $OUT/$NAME.md" >&2
    exit "${rc:-0}"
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
  list|projects)  # the example projects (examples/*/project.yaml): the names `project NAME` takes
    for f in "$REPO"/examples/*/project.yaml; do echo "$(basename "$(dirname "$f")")"; done
    ;;
  new)  # a new project folder in a workspace, opened
    [[ ${#EXTRA[@]} -gt 0 ]] || die "new NAME [WORKSPACE]"
    NAME="${EXTRA[0]}"; WS="${EXTRA[1]:-$REPO/examples}"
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
    TARGET="$REPO/examples/two_arm_cell"
    if [[ "$CONFIG" != "$DEFAULT_CONFIG" && "$(basename "$CONFIG")" == project.yaml ]]; then TARGET="$(dirname "$CONFIG")"; fi
    if [[ ${#EXTRA[@]} -gt 0 && -d "${EXTRA[0]}" ]]; then TARGET="$(realpath "${EXTRA[0]}")"; EXTRA=("${EXTRA[@]:1}")
    elif [[ ${#EXTRA[@]} -gt 0 && -f "$REPO/examples/${EXTRA[0]}/project.yaml" ]]; then  # a bare name: an example project
      TARGET="$REPO/examples/${EXTRA[0]}"; EXTRA=("${EXTRA[@]:1}"); fi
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
    PYTHONPATH="$HERE/src:$PYTHONPATH" "$STUDIO_PY" -m pytest -q -p no:cacheprovider "$HERE/tests"
    cd "$REPO" && "$SIM_PY" -m pytest -q -p no:cacheprovider linkmsg/tests robotnode/tests -k "not isaac"
    ;;
  help|-h|--help)
    sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
    ;;
  *)
    die "unknown command '$cmd' ($0 help)"
    ;;
esac
