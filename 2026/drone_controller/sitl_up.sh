#!/usr/bin/env bash
# One command for a SITL test on the Jetson: starts SITL (start_sitl.sh) and,
# once SITL is listening on SERIAL2, the Jetson code (run_sitl.py), in one tmux
# window: SITL on top, the Jetson code below. A dropped SSH session stops neither.
#
#   ./drone_controller/sitl_up.sh                                   # defaults
#   ./drone_controller/sitl_up.sh --wipe --name sitl-lock           # reset SITL's params/mission first
#   ./drone_controller/sitl_up.sh --home 35.05,-118.15,837,0 --target 35.0495,-118.1513
#
# Options for SITL: --wipe, --home LAT,LON,ALT,HEADING. Everything else goes to
# run_sitl.py (--name, --target, --hide-after, --check-only, ...).
# Then connect Mission Planner (TCP, the Jetson, port 5760), load the mission and fly.
#
# Detach: Ctrl-b then d.  Reattach: tmux attach -t sitl.  Stop both: tmux kill-session -t sitl
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$HERE/.."
SESSION="${SESSION:-sitl}"
## SITL's SERIAL2 port, as in sitl_config.SITL_DEVICE.
PORT=5763
## How long to wait for SITL to open the port, seconds.
WAIT_S="${SITL_WAIT_S:-60}"

# Internal: the bottom pane. Waits for SITL, then runs run_sitl.py.
if [ "${1:-}" = "__runner" ]; then
    shift
    echo "Waiting for SITL on 127.0.0.1:$PORT ..."
    deadline=$((SECONDS + WAIT_S))
    until ss -ltn 2>/dev/null | grep -q "[:.]$PORT\b"; do
        if [ "$SECONDS" -ge "$deadline" ]; then
            echo "SITL didn't open port $PORT within ${WAIT_S}s: check the SITL pane above." >&2
            exit 1
        fi
        sleep 0.5
    done
    echo "SITL is up; starting run_sitl.py"
    cd "$ROOT"
    exec python3 drone_controller/run_sitl.py "$@"
fi

SITL_ARGS=()
RUN_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --wipe) SITL_ARGS+=(--wipe); shift ;;
        --home)
            [ $# -ge 2 ] || { echo "--home needs LAT,LON,ALT,HEADING" >&2; exit 2; }
            export SITL_HOME="$2"; shift 2 ;;
        --home=*) export SITL_HOME="${1#--home=}"; shift ;;
        *) RUN_ARGS+=("$1"); shift ;;
    esac
done

if [ ! -f /etc/nv_tegra_release ]; then
    echo "sitl_up.sh runs on the Jetson only." >&2
    exit 2
fi
for tool in tmux ss; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "$tool is not installed: sudo apt install ${tool/ss/iproute2}" >&2
        exit 1
    fi
done
if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "A '$SESSION' session is already running; attaching to it." \
         "Stop it first (tmux kill-session -t $SESSION) to start fresh." >&2
    if [ -n "${TMUX:-}" ]; then exec tmux switch-client -t "$SESSION"; fi
    exec tmux attach -t "$SESSION"
fi

HOLD="; echo; echo 'Exited. Press Enter to close this pane.'; read -r _"
SITL_CMD="$(printf '%q ' "$HERE/start_sitl.sh" ${SITL_ARGS[@]+"${SITL_ARGS[@]}"})"
if [ -n "${SITL_HOME:-}" ]; then
    SITL_CMD="env $(printf '%q' "SITL_HOME=$SITL_HOME") $SITL_CMD"
fi
RUN_CMD="$(printf '%q ' "$HERE/sitl_up.sh" __runner ${RUN_ARGS[@]+"${RUN_ARGS[@]}"})"

TMUX= tmux new-session -d -s "$SESSION" -c "$ROOT" "$SITL_CMD$HOLD"
tmux split-window -v -t "$SESSION" -c "$ROOT" "$RUN_CMD$HOLD"
if [ -n "${TMUX:-}" ]; then exec tmux switch-client -t "$SESSION"; fi
exec tmux attach -t "$SESSION"
