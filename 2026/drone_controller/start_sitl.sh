#!/usr/bin/env bash
# Starts ArduCopter SITL on the Jetson for drone_controller. Ctrl-C stops it.
#
#   Mission Planner (laptop): TCP, host = the Jetson (10.42.0.1 on its hotspot), port 5760
#   run_sitl.py (Jetson):     tcp:127.0.0.1:5763 (SITL's SERIAL2, like TELEM2 on the Cube)
#
# Settings (environment variables):
#   ARDUPILOT_DIR  ArduPilot checkout with a SITL build (default: ~/ardupilot)
#   SITL_HOME      start location lat,lon,alt,heading (default: sitl_config.py)
#   SITL_SPEEDUP   simulation speed (default: 1, real time)
# Extra arguments go to the SITL binary, e.g. --wipe to reset its parameters and mission.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
SITL_HOME="${SITL_HOME:-$(python3 -c 'import sys; sys.path.insert(0, sys.argv[1]); import sitl_config; print(sitl_config.SITL_HOME)' "$HERE")}"
BIN="$ARDUPILOT_DIR/build/sitl/bin/arducopter"
DEFAULTS="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$HERE/sitl/jetson_sitl.parm"

if [ ! -f /etc/nv_tegra_release ]; then
    echo "start_sitl.sh runs on the Jetson only." >&2
    exit 2
fi
if [ ! -x "$BIN" ]; then
    echo "No SITL build at $BIN. Build it once (see drone_controller/README.md):" >&2
    echo "  cd $ARDUPILOT_DIR && ./waf configure --board sitl && ./waf copter" >&2
    exit 1
fi

# SITL keeps its parameters (eeprom.bin), mission and dataflash logs in the
# folder it runs in: keep them with the run logs, out of git.
RUN_DIR="$HERE/logs/sitl-state"
mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

IPS="$(hostname -I 2>/dev/null || true)"
echo "SITL starting at $SITL_HOME"
echo "  Mission Planner: TCP, host one of [ ${IPS}], port 5760"
echo "  Jetson code:     python3 drone_controller/run_sitl.py   (tcp:127.0.0.1:5763)"

# --serial0 tcp:0 instead of SITL's default tcp:0:wait, so SITL runs (and
# run_sitl.py can connect on SERIAL2) before Mission Planner connects.
exec "$BIN" --model + --speedup "${SITL_SPEEDUP:-1}" --home "$SITL_HOME" \
    --defaults "$DEFAULTS" --serial0 tcp:0 --serial2 tcp:3 "$@"
