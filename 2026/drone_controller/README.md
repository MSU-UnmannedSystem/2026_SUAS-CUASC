# drone_controller: SITL testing on the Jetson

`drone_controller/` is for local testing only. It runs `mission_controller`'s flight code,
unchanged, against ArduPilot SITL instead of the Cube. Both run on the Jetson, and Mission Planner
on the laptop flies the mission exactly as it will on the field:

```
Laptop (Mission Planner) --UAS-Jetson Wi-Fi, TCP 10.42.0.1:5760--> SITL SERIAL0   (the GCS link)
Jetson (run_sitl.py)     --TCP 127.0.0.1:5763-------------------> SITL SERIAL2   (like TELEM2)
```

The only differences from a real flight (`mission_controller/run_flight.py`):

| | `mission_controller` (hardware) | `drone_controller` (SITL) |
|---|---|---|
| Flight controller | Cube Orange+ on `/dev/ttyTHS1` (TELEM2) | SITL on `tcp:127.0.0.1:5763` (SERIAL2) |
| Camera | Checked, then finds the target | Checked, then closed |
| Target | What the camera sees | Simulated at a GPS point (`--target`), drawn into the image from the SITL drone's position and attitude |
| Logs | `mission_controller/logs/` | `drone_controller/logs/` |
| Refuses | Network devices, non-Jetson hosts | Serial devices, non-Jetson hosts |

Everything else (handover, guidance, hand-back, release confirmation, logging, settings in
`mission_controller/config/flight_params.py`) is the same code. Only `run_sitl.py`,
`sim_detector.py` and `sitl_config.py` are SITL-specific, so a SITL run always tests what flies.

## One-time Jetson setup

The Jetson needs internet for this (Ethernet, or campus Wi-Fi instead of its hotspot).

1. **ArduPilot, at the Cube's firmware version** (4.6.3), in `~/ardupilot`:
   ```bash
   git clone --recurse-submodules -b Copter-4.6.3 https://github.com/ArduPilot/ardupilot.git ~/ardupilot
   ```
2. **Build tools only.** Don't run ArduPilot's `install-prereqs-ubuntu.sh` on the Jetson: on
   Ubuntu 22.04 it installs `opencv-python` with pip, which can break JetPack's OpenCV (the
   camera check needs it). Install just what the SITL build needs:
   ```bash
   sudo apt install -y git build-essential python3-dev python3-pip libxml2-dev libxslt1-dev
   python3 -m pip install --user empy==3.3.4 pexpect future lxml dronecan
   ```
   If `waf` later stops on a missing Python module, `pip install --user` that one module.
3. **Build SITL** (20-40 min on the Orin Nano):
   ```bash
   cd ~/ardupilot && ./waf configure --board sitl && ./waf copter
   ```
   The result is `~/ardupilot/build/sitl/bin/arducopter`. Elsewhere? Set `ARDUPILOT_DIR`.
4. **Mission files on the laptop:** Mission Planner loads the missions from the laptop, so keep a
   copy of this repo there too (`drone_controller/missions/`).

## Running a SITL test

Laptop on the `UAS-Jetson` Wi-Fi. Use `tmux` on the Jetson so a dropped SSH doesn't stop anything.

**One command (replaces steps 1 and 4):** from `2026` on the Jetson,
```bash
./drone_controller/sitl_up.sh --name sitl-lock
```
starts SITL in the top half of a tmux window and, once SITL is listening on SERIAL2, the Jetson
code (`run_sitl.py`) in the bottom half. `--wipe` and `--home LAT,LON,ALT,HEADING` go to SITL;
every other option goes to `run_sitl.py` (`--target`, `--hide-after`, `--check-only`, ...).
Detach with Ctrl-b then d, reattach with `tmux attach -t sitl`, stop both with
`tmux kill-session -t sitl`. Then do steps 2, 3 and 5 from Mission Planner. For the competition
mission (`comp_handover.waypoints`), start SITL at the competition field instead:
```bash
./drone_controller/sitl_up.sh --wipe --home 35.0510337,-118.1547681,837.58,0 --target 35.049565,-118.151335 --name sitl-comp
```

Or start them separately:

1. **Start SITL** (Jetson, terminal 1, from the `2026` folder):
   ```bash
   ./drone_controller/start_sitl.sh
   ```
   It prints the addresses to use. Ctrl-C stops it. `./drone_controller/start_sitl.sh --wipe`
   resets SITL's parameters and mission.
2. **Connect Mission Planner:** top right, choose **TCP**, Connect, host `10.42.0.1`, port `5760`.
3. **Load the mission:** Plan tab → Load WP File → `drone_controller/missions/handover_test.waypoints`
   → Write WPs. Reset the release output: Servo/Relay tab, servo 7 → Low (1100). The Jetson only
   counts a release if the output *changes* to 1900, so a leftover 1900 can't fake one.
4. **Start the Jetson code** (Jetson, terminal 2, from `2026`):
   ```bash
   python3 drone_controller/run_sitl.py --name sitl-lock
   ```
   Wait for `READY` and "Waiting for the vehicle to arm". It reads the mission again every
   time the vehicle arms, so you can write or change the mission before or after starting it
   (but not while armed).
5. **Fly it from Mission Planner:** mode GUIDED → Arm → right-click the map → Takeoff (15 m) → at
   ~15 m, mode AUTO. The FC flies to the target and descends to 7.62 m; the Jetson centres, hands
   back, the FC releases (servo 7 → 1900) and finishes the mission.
6. **Read the result:** the run summary at the end, and the files in `drone_controller/logs/`.
   SITL's own dataflash logs are in `drone_controller/logs/sitl-state/logs/`.

To fly it again after landing, set the mission back to item 1 (Flight Data → Actions →
Set WP 1) and reset servo 7.

### The three standard cases

| Case | Jetson command | Mission | Expect |
|---|---|---|---|
| Lock → release | `run_sitl.py --name sitl-lock` | `handover_test.waypoints` | Locks, hands back at item 7, FC releases (`servo7_raw` → 1900), mission continues |
| Lost lock | `run_sitl.py --hide-after 3 --name sitl-lostlock` | `handover_test.waypoints` | Target vanishes; holds 10 s, hands back at item 8; servo 7 unchanged |
| Jetson killed | `run_sitl.py --name sitl-killed`, then Ctrl-C ~2 s into the handover | `handover_fallback_test.waypoints` | FC holds, ends the handover at the 15 s limits timeout, jumps past the release; servo 7 unchanged |

The Jetson's logs stop at the kill, so check the FC's fallback in SITL's dataflash log.

### Options

```bash
python3 drone_controller/run_sitl.py --target 35.0610,-118.1570   # target position (default: sitl_config.py)
python3 drone_controller/run_sitl.py --hide-after 3               # lost-lock test
python3 drone_controller/run_sitl.py --check-only                 # log the mission and SITL settings, exit
python3 drone_controller/run_sitl.py --camera 1                   # a different camera to check
SITL_HOME=35.0605,-118.156,850,0 ./drone_controller/start_sitl.sh # different start point
```

The SITL start point (`SITL_HOME`) and the target (`TARGET_LAT/LON`) are in `sitl_config.py`.
They must match the mission: plan missions from the SITL home, with the target where the
`GUIDED_ENABLE` waypoint puts the drone (within about ±2.7 m forward/back and ±4.9 m sideways at
7.62 m, or the camera can't "see" it).

## The SITL missions (`missions/`)

`handover_test.waypoints`:
1. Takeoff to 15 m.
2. A waypoint 2.0 m N / 1.5 m E of the simulated target at 35.0610, -118.1570, at 15 m.
3. The same point at 7.62 m.
4. `DO_GUIDED_LIMITS` (120 s, 5-12 m, 25 m).
5. `GUIDED_ENABLE`.
6. `DO_JUMP` to item 8, repeat −1 (the guard).
7. `DO_SET_SERVO` 7 1900.
8. A waypoint, then RTL.

`handover_fallback_test.waypoints` is the same mission with a **15 s** limits timeout, for the
"Jetson killed" case.

`comp_handover.waypoints` is the competition mission (`newcomp.waypoints`) with the handover
block in place of its land-and-takeoff at the target (35.049578, -118.151348):
1. Takeoff to 15 m, then the target point at 15 m and at 7.62 m.
2. `DO_GUIDED_LIMITS` (60 s, 5-12 m, 10 m), `GUIDED_ENABLE`, `DO_JUMP` to item 8 (repeat −1),
   `DO_SET_SERVO` 7 1900.
3. Item 8 climbs back to 15 m over the target, then items 9-15 fly `newcomp`'s course unchanged.
   Like `newcomp`, it has no RTL or LAND at the end: the copter holds at the last waypoint.

It is planned from the competition field, not the SITL home, so it is for the real drone only.
`tests/test_sitl_setup.py` checks its handover layout and that it matches `newcomp`.

`sitl/jetson_sitl.parm` sets SITL up like the Cube (`SERIAL2_BAUD` 921, `SERVO7_FUNCTION` 0, ...),
so the parameter checks in the run log read the same as on the real drone.

## SITL results so far

These were run with SITL on the laptop (WSL), before the SITL code moved here from
`mission_controller` (where the simulated target was `run_flight.py --sim-target`).

Results on 2026-11-03 (ArduPilot master after 4.6.0-beta1), current flow:

- **Lock → FC release:** the FC descended to 7.62 m. The Jetson centred from 2.44 m away, horizontal
  only (altitude stayed 7.62–7.64 m), and locked after 2 s, about 7 s in. It handed back at item 6,
  and the FC fired the release: `servo7_raw 1100 -> 1900 us`. The FC continued at item 7, then
  RTL, and landed.
- **Lost lock (`--sim-hide-after 3`, now `--hide-after 3`):** the target vanished 1.8 m off. The drone held at
  7.63–7.64 m for 10 s, then the Jetson handed back at item 7, skipping the release. Servo 7 was
  still 1100 µs after landing.

Results with the guard `DO_JUMP` (2026-11-03 and 2026-11-05):

- **Lock → release through the guard:** the Jetson centred from 2.45 m to 0.12 m in 6 s at
  7.64 m and handed back at item 7 (the `DO_SET_SERVO`). The FC released (`servo7_raw 0 -> 1900`),
  continued at item 8 without taking the jump, then RTL'd and landed.
- **Jetson crash → no release (`handover_fallback_test.waypoints`):** the Jetson code was killed with
  SIGKILL 2 s into the handover. The FC held at 7.63 m on item 5 and, at the 15 s limits timeout,
  went straight to "Mission: 8 WP", following the guard past the release. It RTL'd and landed.
  Servo 7 stayed at 0 in all 144 one-second samples.

Results with the flight logging, bench mode and camera changes (2026-11-05, dataflash
`00000021.BIN`, run logs `sitl-lock`, `sitl-lostlock`, `sitl-killed`):

- **Lock → release:** centred from 2.47 m to 0.07 m at 7.63–7.65 m and locked after 2 s, about
  4.4 s in. It handed back at item 7. The FC released (`servo7_raw 0 -> 1900`), continued at item 8,
  then RTL'd and landed. Summary: `handover locked, release confirmed`.
- **Lost lock (`--sim-hide-after 3`, now `--hide-after 3`):** the target vanished 1.9 m off. Commands went to zero, and
  it held at 7.63 m for 10 s, then handed back at item 8. The FC went 5 → 8 without running the
  release item. Summary: `gave_up, release not attempted`. (Servo 7 was left at 1900 from the run
  before, so this run shows the skip only in the mission log: reset it first.)
- **Jetson killed (`handover_fallback_test.waypoints`, Ctrl-C 3.5 s into the handover):** the FC
  kept flying the last velocity setpoint (0.5 m/s) for about 3 s (`GUID_TIMEOUT`), about 1.9 m,
  then held at 7.63 m. It jumped to item 8 exactly 15.0 s after GuidedEnable, then RTL'd and
  landed. Servo 7 stayed at 1100.
- The Jetson's logs end at the kill, so the FC's fallback has to be checked in the dataflash log.
  The `wall_time` column jumped backwards twice in the lock run (WSL2 clock correction). `t_s` is
  monotonic and was unaffected.

Earlier SITL results (2026-11-02) were for the previous flow, where the Jetson descended and
released itself.

**Found and fixed during that testing:** the Jetson code used to quit when ArduPilot auto-disarmed
on the ground before takeoff (`DISARM_DELAY`). It now only stops waiting on a disarm after the
vehicle has flown.


## Tests

```bash
python3 -m pytest 2026/mission_controller/tests 2026/drone_controller/tests -v
```

`tests/test_run_sitl.py` runs whole SITL sessions through `run_sitl.main()` against a simulated
vehicle: lock → release, lost lock, `--check-only`, a missing camera, and the refusals (serial
device, non-Jetson host). It reuses `mission_controller/tests`' fakes and helpers. The tests run
anywhere; only the real entry points insist on the Jetson.
