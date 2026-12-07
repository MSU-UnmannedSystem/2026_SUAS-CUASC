#!/usr/bin/env bash
# Starts run_flight.py on the Jetson inside tmux, so it keeps running if the SSH
# connection over the hotspot drops. Arguments go to run_flight.py:
#
#   ./mission_controller/fly.sh --name field-test-1
#   ./mission_controller/fly.sh --check-only
#
# Detach (leave it running): Ctrl-b then d.  Reattach after reconnecting: tmux attach -t flight
# Stop it: reattach, then Ctrl-C (the FC keeps flying its mission).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION="${SESSION:-flight}"
CMD="python3 mission_controller/run_flight.py $(printf '%q ' "$@")"

if [ -n "${TMUX:-}" ]; then
    # Already inside tmux: just run it here.
    cd "$HERE/.."
    exec python3 mission_controller/run_flight.py "$@"
fi
if ! command -v tmux >/dev/null 2>&1; then
    echo "tmux is not installed: sudo apt install tmux" >&2
    exit 1
fi
if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "A '$SESSION' session is already running; attaching to it." >&2
    exec tmux attach -t "$SESSION"
fi
# The window stays open after the run ends, so its last lines (RUN SUMMARY, Log files) stay readable.
exec tmux new-session -s "$SESSION" -c "$HERE/.." \
    "$CMD; echo; echo 'run_flight.py exited. Press Enter to close.'; read -r _"
