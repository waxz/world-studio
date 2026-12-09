#!/usr/bin/env bash
# Run worldstudio and robotnode (runner, controller) with the right Python and paths.
#
#   worldstudio/run.sh setup                 the sim venv (MuJoCo, Pinocchio, Coal) and fastmq with broadcast mode
#   worldstudio/run.sh verify  [CONFIG]      verify the model, the report in the terminal (exit 1 on an error)
#   worldstudio/run.sh studio  [CONFIG] ...  the page, http://$HOST:$PORT (extra args: --verify, --no-link)
#   worldstudio/run.sh runner     [CONFIG] ...  robotnode runner: the robot (MuJoCo; --backend isaac|hardware)
#   worldstudio/run.sh controller [CONFIG] ...  robotnode controller: the motion (reach: exits when done)
#   worldstudio/run.sh bringup    [CONFIG] ...  robotnode bringup: the real motors checked (--hold S)
#   worldstudio/run.sh demo    [CONFIG]      studio + runner + controller; studio and runner stay up until Ctrl-C
#   worldstudio/run.sh drive   [CONFIG]      studio + runner, no controller: drive the robot from the sliders
#   worldstudio/run.sh tasks   [PROJECT | CONFIG ...]  studio + a runner and a controller per robot of a project
#                                            (default robotnode/examples/two_arm_cell.yaml: the UR5e and the FANUC
#                                            CRX-10iA in one world), or of the configs given; tasks from the Tasks tab;
#                                            a project's line: robotnode line too; a project's cell: robotnode cell
#                                            and what it leaves out standalone (MuJoCo, Isaac, the real motors)
#                                            (project, teleop: the same)
#   worldstudio/run.sh selftest [CONFIG]     robotnode selftest: runner and controller in one process, as fast as it
#                                            goes, simulated (a check)
#   worldstudio/run.sh isaac   [CONFIG]      the same in Isaac Sim
#   (the old names: sim = runner, control = controller, local = selftest)
#   worldstudio/run.sh test                  worldstudio, robotnode and linkmsg tests
#
# CONFIG: a robotnode config; default robotnode/examples/ur5e_reach.yaml. Settings (environment):
#   STUDIO_PY  the page's Python (viser, pinocchio, coal)        default ~/.venv-studio/bin/python
#   SIM_VENV   the runner's and controller's venv (setup makes it) default ~/.venv-robotnode
#   ISAAC_PY   Isaac Sim's Python                                default ~/.venv-isaac/bin/python
#   FASTMQ     fastmq with broadcast mode: its source; the build's python/ goes on PYTHONPATH
#                                                                default ~/dev/fastmq-multi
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
FASTMQ="${FASTMQ:-$HOME/dev/fastmq-multi}"
FASTMQ_PY="$FASTMQ/build/python"
HOST="${HOST:-127.0.0.1}"
PORT="${PORT:-8090}"
DEFAULT_CONFIG="$REPO/robotnode/examples/ur5e_reach.yaml"

say() { echo "[run.sh] $*" >&2; }
die() { say "$*"; exit 1; }

# the config: the first argument when it is a file, else the example
CONFIG="$DEFAULT_CONFIG"
cmd="${1:-help}"; shift || true
if [[ $# -gt 0 && -f "$1" ]]; then CONFIG="$(realpath "$1")"; shift; fi
EXTRA=("$@")

need() { [[ -x "$1" ]] || die "$2"; }
need_fastmq() {
  [[ -d "$FASTMQ_PY/fastmq" ]] || die "no fastmq build in $FASTMQ_PY: run '$0 setup' (or set FASTMQ)"
}
sim_env() {  # the runner and the controller
  need "$SIM_PY" "no sim venv at $SIM_VENV: run '$0 setup' (or set SIM_VENV)"
  need_fastmq
  export PYTHONPATH="$REPO/robotnode/src:$REPO/linkmsg/src:$FASTMQ_PY${PYTHONPATH:+:$PYTHONPATH}"
}
studio_env() {
  need "$STUDIO_PY" "no studio Python at $STUDIO_PY (set STUDIO_PY)"
  need_fastmq
  export PYTHONPATH="$HERE/src:$FASTMQ_PY${PYTHONPATH:+:$PYTHONPATH}"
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
    if [[ ! -d "$FASTMQ_PY/fastmq" ]]; then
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
    exec "$STUDIO_PY" -m worldstudio "$CONFIG" --host "$HOST" --port "$PORT" "${EXTRA[@]}"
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
    trap cleanup EXIT INT TERM
    CONFIGS=()
    [[ "$CONFIG" != "$DEFAULT_CONFIG" ]] && CONFIGS+=("$CONFIG")
    for x in "${EXTRA[@]}"; do [[ -f "$x" ]] && CONFIGS+=("$(realpath "$x")"); done
    if [[ ${#CONFIGS[@]} -eq 0 ]]; then
      CONFIGS=("$REPO/robotnode/examples/two_arm_cell.yaml")
    fi
    PROJECT_ARGS=()
    if [[ ${#CONFIGS[@]} -eq 1 ]] && (studio_env; "$STUDIO_PY" -c "import sys, worldstudio; from robotnode.project import is_project; sys.exit(0 if is_project(sys.argv[1]) else 1)" "${CONFIGS[0]}"); then
      PROJECT="${CONFIGS[0]}"
      PROJECT_ARGS=(--project "$PROJECT")
      mapfile -t ROBOTS < <(studio_env; "$STUDIO_PY" -c "import sys, worldstudio; from robotnode.project import load_project; print(*[r.config for r in load_project(sys.argv[1]).robots], sep=chr(10))" "$PROJECT")
      say "project $(basename "$PROJECT"): ${#ROBOTS[@]} robots"
    else
      ROBOTS=("${CONFIGS[@]}")
    fi
    ( studio_env; export PYTHONUNBUFFERED=1
      exec "$STUDIO_PY" -m worldstudio "${CONFIGS[@]}" --host "$HOST" --port "$PORT" ) \
      > >(sed -u "s/^/[studio] /") 2>&1 &
    PIDS+=($!)
    wait_port
    say "studio: http://$HOST:$PORT (the Tasks and Monitor tabs)"
    PLAN=()
    if [[ -n "${PROJECT:-}" ]] && (studio_env; "$STUDIO_PY" -c "import sys, worldstudio; from robotnode.project import load_project; sys.exit(0 if load_project(sys.argv[1]).cell else 1)" "$PROJECT"); then
      mapfile -t PLAN < <(sim_env; "$SIM_PY" -m robotnode cell "$PROJECT" --plan)  # the project's cell: what runs where
    else  # no cell: each robot in its own runner, the line in its own
      for c in "${ROBOTS[@]}"; do PLAN+=("runner config $c"); done  # each in its config's runner.kind
      if [[ -n "${PROJECT:-}" ]] && (studio_env; "$STUDIO_PY" -c "import sys, worldstudio; from robotnode.project import load_project; sys.exit(0 if load_project(sys.argv[1]).line else 1)" "$PROJECT"); then
        PLAN+=("line")
        mapfile -t -O "${#PLAN[@]}" PLAN < <(sim_env; "$SIM_PY" -m robotnode cell "$PROJECT" --plan | grep -E "^(gateway|plc) ")
      fi
    fi
    for item in "${PLAN[@]}"; do
      read -r what kind c <<< "$item"
      case "$what" in
        cell)
          ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode cell "$PROJECT" ) > >(sed -u "s/^/[cell] /") 2>&1 &
          PIDS+=($!)
          say "the cell: its robots and line in one MuJoCo (robotnode cell)" ;;
        runner)
          n="$(basename "$c" .yaml)"
          if [[ "$kind" == isaac ]]; then
            need "$ISAAC_PY" "no Isaac Python at $ISAAC_PY (set ISAAC_PY)"
            ( need_fastmq; export OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 PYTHONPATH="$REPO/robotnode/src:$REPO/linkmsg/src:$FASTMQ_PY${PYTHONPATH:+:$PYTHONPATH}"
              exec "$ISAAC_PY" -m robotnode runner "$c" --backend isaac "${PROJECT_ARGS[@]}" ) > >(sed -u "s/^/[isaac $n] /") 2>&1 &
          else  # MuJoCo, or the real robot (hardware: motorlab's motors, robotnode/runner/hardware.py)
            RUNNER_ARGS=(); [[ "$kind" != config ]] && RUNNER_ARGS=(--backend "$kind")
            tag="runner $n"; [[ "$kind" == hardware ]] && tag="hw $n"
            ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode runner "$c" "${RUNNER_ARGS[@]}" "${PROJECT_ARGS[@]}" ) > >(sed -u "s/^/[$tag] /") 2>&1 &
          fi
          PIDS+=($!) ;;
        line)
          ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode line "$PROJECT" ) > >(sed -u "s/^/[line] /") 2>&1 &
          PIDS+=($!)
          say "the line: its conveyors moving parcels (the Line tab)" ;;
        gateway)  # the line's fieldbus on TCP: a port per channel (robotnode/fieldbus)
          ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode.fieldbus.gateway "$PROJECT" ) > >(sed -u "s/^/[fieldbus] /") 2>&1 &
          PIDS+=($!)
          say "the fieldbus gateway: the line's I/O images on TCP (the Fieldbus tab)" ;;
        plc)  # robotnode's PLC stand-in on a channel: read "plc <channel> <program>"
          ch="$kind"; prog="$c"; cfgf="$(sim_env; "$SIM_PY" -m robotnode cell "$PROJECT" --plan --fieldbus-config)"
          ( sim_env; export PYTHONUNBUFFERED=1; sleep 2
            exec "$SIM_PY" -m robotnode.fieldbus.plc_mock --config "$cfgf" --channel "$ch" --program "$prog" ) > >(sed -u "s/^/[plc $ch] /") 2>&1 &
          PIDS+=($!) ;;
      esac
    done
    sleep 3  # the runners publishing before the controllers start
    for c in "${ROBOTS[@]}"; do
      n="$(basename "$c" .yaml)"
      ( sim_env; export PYTHONUNBUFFERED=1; exec "$SIM_PY" -m robotnode controller "$c" "${PROJECT_ARGS[@]}" ) > >(sed -u "s/^/[controller $n] /") 2>&1 &
      PIDS+=($!)
    done
    say "tasks: choose a robot (the bar under the title), start hold, home, teleop or replay; disturb or record alongside (Ctrl-C to stop)"
    wait
    ;;
  demo|drive)
    trap cleanup EXIT INT TERM
    ( studio_env; export PYTHONUNBUFFERED=1
      exec "$STUDIO_PY" -m worldstudio "$CONFIG" --host "$HOST" --port "$PORT" "${EXTRA[@]}" ) \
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
