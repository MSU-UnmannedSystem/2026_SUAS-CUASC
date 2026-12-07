# First real-drone handover test: checklist

What still has to happen before `run_flight.py` takes over a real Cube Orange Plus
(ArduCopter 4.6.3). The software items at the bottom are done; everything else is
setup and testing that has to be done by hand.

Commands below are run from `2026/` on the Jetson unless noted.

## 1. Cube parameters

- [ ] Load `mission_controller/cube_jetson.param` in Mission Planner
      (Config → Full Parameter List → Load from file → check the listed changes → Write Params).
- [ ] Reboot the Cube (SERIAL2_* changes only take effect after a reboot).
- [ ] The saved `drone_controller/missions/Latest Param.param` differs from what the Jetson needs.
      The file fixes these three:
  - `SERIAL2_BAUD` is `115`; it needs to be `921` (921600, what the Jetson opens).
  - `BRD_SER2_RTSCTS` is `2` (auto flow control); it needs to be `0` (the Jetson UART has no RTS/CTS wired).
  - `SERVO7_FUNCTION` is `56`; it needs to be `0` so the mission's DO_SET_SERVO 7 can move the release.
- [ ] Decide on `FS_GCS_ENABLE` as a team. The file does not set it. With it on, losing the
      Jetson's heartbeat (SYSID_MYGCS 255) can trigger the GCS failsafe mid-mission.
- [ ] Re-save the full parameter list over `Latest Param.param` so the repo matches the Cube.

## 2. Mission layout

`newcomp.waypoints` has **no handover** (no NAV_GUIDED_ENABLE). It also lands at
item 3 and takes off again. Use `drone_controller/missions/handover_test.waypoints` as the
template; its handover block is:

| # | Command | Params | Why |
|---|---------|--------|-----|
| 4 | DO_GUIDED_LIMITS (222) | timeout 120 s, min alt 5 m, max alt 12 m, horiz 25 m | FC takes control back if the Jetson strays or stalls |
| 5 | NAV_GUIDED_ENABLE (92) | 1 | Hands control to the Jetson |
| 6 | DO_JUMP (177) | to item 8, repeat -1 | Guard: skips the release if the handover ends without a hand-back |
| 7 | DO_SET_SERVO (183) | servo 7, 1900 µs | Release (the Jetson hands back to here on a lock) |
| 8 | NAV_WAYPOINT | resume point | Rest of the mission |

- [x] Build the competition mission with this block over the target, at drop altitude:
      `drone_controller/missions/comp_handover.waypoints` (newcomp with its land-and-takeoff at
      the target replaced by the handover; limits 60 s, 5-12 m, 10 m).
- [ ] Confirm the target point (35.049578, -118.151348, newcomp's old LAND point) is the drop target.
- [ ] Decide how the mission ends. Like newcomp, it has no RTL/LAND after item 15, so the copter holds there.
- [ ] For the first flights, consider shortening the DO_GUIDED_LIMITS timeout (item 4, param1) below 60 s.
- [ ] Upload it, then run `./mission_controller/fly.sh --check-only` and confirm:
  - [ ] the handover layout line lists the items above;
  - [ ] there's no `RELEASE WITHOUT A LOCK` warning (it means the guard DO_JUMP is missing or wrong);
  - [ ] no other warnings about Cube settings.

## 3. Hardware checks (ground, props off)

- [ ] **Jetson tests pass:**
      `python3 -m pip install -r mission_controller/requirements.txt`, then
      `python3 -m pytest mission_controller/tests drone_controller/tests -q`.
- [ ] **`--check-only` is clean** (section 2).
- [ ] **UART pull test:** with `fly.sh` running, unplug the TELEM2 cable for a few seconds and
      plug it back in. The log should show a reconnect ("silence: nothing from sysid …") and
      then normal telemetry again, and the FC should
      do whatever your FS_GCS_ENABLE choice says.
- [ ] **Release bench test:** run a ground mission (or Mission Planner Servo tab) that sets
      servo 7 to 1900, and check that the release opens. Set servo 7 back to **1100** before loading the payload.
- [ ] **Camera sign check:** `./mission_controller/fly.sh --bench --bench-alt 1.5`, holding a red
      target under the camera:
  - [ ] target towards the nose → `fwd > 0`;
  - [ ] target to the right → `right > 0`.
  If either sign is wrong, remount the camera (image top must face the nose, image right the
  drone's right; see `guidance/camera_geometry.py`). There is no orientation setting in the config.
- [ ] **Measure the camera FOV.** The config uses 65° × 39.4° at 1920×1080. Put a ruler at a known
      distance and update `camera_hfov_deg` / `camera_vfov_deg` if it differs; a wrong FOV scales every correction.
- [ ] **SITL rehearsal on the Jetson:** run the SITL handover test (`drone_controller/README.md`)
      on the Jetson itself, so the same Python, camera code and timing get exercised.

## 4. Flight day

- [ ] Start with `./mission_controller/fly.sh --name <test-name>` (runs in tmux; a dropped SSH
      session doesn't stop it). Reattach with `tmux attach -t flight`.
- [ ] Wait for `Waiting for the vehicle to arm` before arming.
- [ ] Don't re-upload the mission while armed. The mission is re-read at each arming, so
      re-uploading after a ground disarm is fine.
- [ ] Safety pilot holds the mode switch and takes over in LOITER/STABILIZE if anything looks wrong.
- [ ] Clear area: no other red objects in the camera's view around the target.
- [ ] Keep the default speed and gains for the first flights.
- [ ] Afterwards, read the `RUN SUMMARY` line in the tmux window, then copy the logs off:
      `scp -r <jetson>:<path>/2026/mission_controller/logs ./`

## Already handled in software

- [x] The mission is re-read at every arming (a mission uploaded after start, or after a ground disarm, is used).
- [x] `cube_jetson.param` holds the Jetson-side Cube settings, and a test checks it passes `--check-only`.
- [x] `fly.sh` starts the run in tmux and keeps the window open to show the summary.
- [x] Telemetry takes one last sample on stop, so the final `DISARMED` line is always in the log.
