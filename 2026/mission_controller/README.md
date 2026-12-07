# mission_controller: Jetson code for real flights

`mission_controller/` is what runs on the Jetson during a flight, talking to the Cube Orange+ over
the TELEM2 UART. It's hardware only: it runs only on the Jetson, and only over a serial port.

`drone_controller/` (next to it) is for local testing with ArduPilot SITL, also on the Jetson. It
runs this same code, unchanged, against SITL instead of the Cube, with a simulated target in place
of what the camera sees. See its README. The 2025-era `drone_simulator` (where the Jetson flew the
whole mission) is archived in `2025/drone_simulator_archive/`.

## Who does what

| | Flight controller (ArduPilot, Cube) | Jetson (this code) |
|---|---|---|
| Mission | Flies the mission uploaded from **Mission Planner** in AUTO | Downloads it read-only and checks it; never uploads |
| Arm / takeoff / modes | Pilot / Mission Planner | Never arms, takes off or changes mode |
| Stabilisation, failsafes | Always | Sends a GCS heartbeat (sysid 255) the whole flight |
| Handover limits | Enforces `DO_GUIDED_LIMITS` (timeout, min/max alt, distance) | Stays inside them |
| Descent to drop altitude | Flies it as mission waypoints | Checks it's within 1 m of 7.62 m before centring |
| Final guidance | Accepts velocity setpoints only during `NAV_GUIDED_ENABLE` | Horizontal corrections only, until locked |
| Release | Runs the mission's `DO_SET_SERVO` when the Jetson hands back | Never fires the servo; only hands back at the right item |

## Building the mission in Mission Planner (one target per flight)

```
...  WAYPOINT          rough position over the target (any altitude)
     WAYPOINT          same position at the drop altitude, 7.62 m (the FC descends)
     DO_GUIDED_LIMITS  p1 timeout s (e.g. 120) | p2 min alt m (e.g. 5, must be < 7.62)
                       p3 max alt m (0 = none, else above 7.62) | p4 max horizontal m (e.g. 25)
     GUIDED_ENABLE     p1 = 1   (MAV_CMD_NAV_GUIDED_ENABLE): the Jetson centres here
     DO_JUMP           p1 = the resume WAYPOINT's number, p2 (repeat) = -1: the guard
     DO_SET_SERVO      servo 7, PWM 1900: the FC releases
     WAYPOINT ...      resume: the rest of the mission
```

Mission Planner does the pre-flight checks, so `run_flight.py` doesn't validate the mission. It
only finds the items it needs and logs the layout it found:
- the first `GUIDED_ENABLE` (p1 = 1): where it guides;
- the first `DO_SET_SERVO` on servo 7 after it: where it hands back on a lock (the release);
- the first waypoint after that: where it hands back on lost lock (release skipped).

If there's no `GUIDED_ENABLE` (or nothing after it), it logs a warning and only records the
flight, sending nothing. If there's no release item, a lock hands back past it and nothing is
released. Without a working guard, an FC fallback (limits timeout, dead Jetson) runs the
release, so a missing guard, a guard after the release, a guard that jumps to or before the
release, or one that repeats 0 times is logged as a **"RELEASE WITHOUT A LOCK"** warning (the run
still carries on). The `DO_GUIDED_LIMITS` values aren't checked. Check the layout line in the log
(`NAV_GUIDED_ENABLE 5 -> guard DO_JUMP 6 -> release 7 ... -> resume 8`).

The Jetson checks the real altitude when the handover starts.

**The rough waypoint has to be close.** At 7.62 m, the camera (65° × 39.4°, straight down) sees only
about **5.5 m nose-to-tail × 9.7 m side-to-side** of ground: ±2.7 m forward/back and ±4.9 m
sideways. For comparison, it's 10.7 × 19.1 m at 15 m. If the waypoint leaves the target outside
that, the Jetson never acquires it and hands back after 10 s without releasing.

The `DO_GUIDED_LIMITS` altitudes are measured from ArduPilot's EKF origin, which is normally
close to home but not guaranteed to be the same. Leave margin.

**Cube parameters (ArduCopter 4.6.3 on the Cube Orange Plus, Jetson on TELEM2 = SERIAL2):**

| Parameter | Value | Why |
|---|---|---|
| `SERIAL2_PROTOCOL` | 2 | MAVLink2 |
| `SERIAL2_BAUD` | 921 | 921600, matches `--baud` (921600 also works) |
| `BRD_SER2_RTSCTS` | 0 | No flow control: the Jetson link is 3-wire TX/RX/GND |
| `SERIAL2_OPTIONS` | 0 | The value the team's 3-wire link is known to work with |
| `SYSID_MYGCS` | 255 | The Jetson's heartbeat counts as a GCS (4.7+ renames it `MAV_GCS_SYSID`) |
| `SERVO7_FUNCTION` | 0 | Disabled. Otherwise ArduPilot rejects DO_SET_SERVO and **the release never fires** |
| `GUID_TIMEOUT` | 3 (default) | How long without a Jetson setpoint before the drone stops and holds |
| `FS_GCS_ENABLE` | team decision | The Jetson's heartbeat keeps this failsafe from firing even if Mission Planner drops |

`mission_controller/cube_jetson.param` has these values (not `FS_GCS_ENABLE`, which is the
team's call): in Mission Planner, Config → Full Parameter List → **Load from file**, check the
list of changes, **Write Params**, then reboot the Cube.

Every run reads all of these from the Cube and logs them. Anything that looks wrong is logged as
a warning, and the run carries on: none of them stops it.

## The handover (`guidance/handover.py`)

The Jetson stays silent until AUTO reaches `GUIDED_ENABLE` while armed. ArduCopter stays in AUTO
but accepts the Jetson's body-frame velocity setpoints. Then the Jetson:

1. **Checks altitude.** If it's not within **1.0 m** of **7.62 m**, it hands straight back,
   skipping the release.
2. **ALIGN:** bounded horizontal velocity from the pixel error (gain × ground offset, clamped to
   **0.5 m/s**). Vertical velocity is always 0, and the heading is held.
3. **LOCKED:** once the target has been **≤ 0.5 m for 2 s**, it hands back by making the
   `DO_SET_SERVO` item current. ArduPilot starts that DO item immediately, bypassing the guard
   before it: **the FC releases**, then flies the rest of the mission. The Jetson then watches `SERVO_OUTPUT_RAW` to confirm the
   release and logs it.

| If… | Then |
|---|---|
| Target not seen (or frame > 0.5 s old) | Hold position and keep looking. After **10 s** without it: hand back at the NAV item after the `DO_SET_SERVO`, so **the release is skipped** |
| Not near the drop altitude at the start | Hand back at once, release skipped |
| Mode is no longer AUTO (pilot / GCS took over) | Stop sending immediately; the pilot has it |
| Mission moved past `GUIDED_ENABLE` (FC limit breached) | Stop sending immediately. The FC continues via the guard, **no release** |
| Link lost (no heartbeat 3 s) | Stop. The FC holds after `GUID_TIMEOUT`, then continues at the limits timeout via the guard, **no release** |
| Jetson crashes / stops | Same: FC holds, then continues on its own, **no release** |

**Why the guard works.** When ArduPilot advances a mission, it follows a `DO_JUMP` only if it
actually reads it (`AP_Mission::get_next_cmd`). When the FC ends the handover itself, it advances
from the item after `GUIDED_ENABLE`, reads the `DO_JUMP` first, and jumps to the resume waypoint,
so the release is never read. The Jetson's hand-back sets the `DO_SET_SERVO` as current, so the
search starts at the release and never sees the jump. Repeat −1 means "always", so the guard can't
run out on a re-flown mission. **Only the Jetson's lock can trigger the release.**

## Jetson setup (Orin Nano, JetPack 6.2.1 / L4T R36.4.7, Ubuntu 22.04, Python 3.10)

```bash
cd 2026
python3 -m pip install -r mission_controller/requirements.txt
python3 -c "import cv2; print(cv2.__version__)"     # OpenCV, see below
sudo usermod -aG dialout,video $USER                # serial port + camera; log out and back in
ls -l /dev/ttyTHS* /dev/video*                      # find the UART and the camera
python3 -m pytest mission_controller/tests -v       # all pass, camera tests included
```

- **OpenCV:** use JetPack's (`sudo apt install python3-opencv` if `import cv2` fails). If you
  `pip install opencv-python` instead, keep numpy below 2 if anything else on the Jetson uses
  JetPack's OpenCV. Don't install both.
- **UART:** the default is `/dev/ttyTHS1`. On some Orin carrier boards / JetPack versions, the
  40-pin header's pins 8/10 are `/dev/ttyTHS0`. Use `--device` if yours is. The Orin's serial
  console is `ttyTCU0`, so the `ttyTHS` ports are normally free.
- **Camera:** the ELP USB12MP02AF is a USB camera (its red/white/green/black lead is USB power,
  D-, D+ and ground), so it shows up as `/dev/video0`. Use `--camera 1` or `--camera /dev/video2`
  if it's elsewhere. `v4l2-ctl --list-devices` (package `v4l-utils`) lists the cameras.

## Running it

On the Jetson, from the `2026` folder (or by full path). The defaults are `/dev/ttyTHS1` @ 921600
and camera 0. It refuses to start anywhere but a Jetson, and refuses a network `--device`
(`tcp:`/`udp:`): SITL goes through `drone_controller`.

```bash
python3 mission_controller/run_flight.py --check-only               # log the Cube setup, then exit
python3 mission_controller/run_flight.py --bench --bench-alt 1.5    # on the ground, sends nothing
python3 mission_controller/run_flight.py --name field-test-1        # flight
```

It reads the mission when it starts (for the log and `--check-only`), and **again every time
the vehicle arms**, so the mission it guides is the one the FC is about to fly, even if you
uploaded or changed it after starting the program. A disarm on the ground goes back to waiting
for the next arming (and reads the mission again). **Don't re-upload the mission while armed.**

For flights, start it with `./mission_controller/fly.sh` (same arguments) instead: it runs
inside tmux, so a dropped SSH connection doesn't stop it. Reattach with `tmux attach -t flight`.

- **`--check-only`:** connects, downloads the mission and logs the handover it found, reads and
  logs the Cube's settings (with warnings), prints `CHECK DONE` and exits. It doesn't open the
  camera. Use it to test the link.
- **Flight (no flag):** the same, then the camera must deliver a frame within 5 s, or it stops
  (`CAMERA FAILED`). That's the only check that stops a run. Then `READY`, and it waits silently for AUTO to reach
  `GUIDED_ENABLE`, runs the handover, confirms the FC's release, and keeps recording until the
  vehicle disarms.
- **`--bench`:** for checking the camera and the Jetson <-> Cube data flow without flying (props
  off). It connects to the real Cube and camera and runs the real guidance loop continuously. It
  uses the Cube's live attitude, and `--bench-alt` (camera height above the target, in m) in place
  of altitude. **It sends nothing that moves anything**: no setpoints, no hand-back. Each second
  it logs the target offset and the velocity it *would* command. When it would lock, or give up,
  it logs which mission item it would hand back at, then starts again. Ctrl-C stops it.

## Logs: one set of files per run

Every run, including failed connections and `--check-only`, writes its own files to
`mission_controller/logs/` (or `--log-dir`). They're named with the date, time and `--name`
(default `flight`, `check` or `bench`):

```
logs/2026-11-05_14-32-10_field-test-1.log             everything: checks, FC params, the loaded
                                                      mission, FC messages (STATUSTEXT), every
                                                      mode / arm / mission item / link change,
                                                      the handover, the release, the summary
logs/2026-11-05_14-32-10_field-test-1_telemetry.csv   the FC's state at 2 Hz for the whole run:
                                                      mode, armed, mission item, lat/lon/alt,
                                                      attitude, speed, GPS, battery, servo 7
logs/2026-11-05_14-32-10_field-test-1_handover.csv    one row per guidance tick (10 Hz): camera
                                                      pixel and frame size, detection age,
                                                      ground offset, velocity commanded, whether
                                                      it was sent, centred/lost timers
```

Lines are flushed as they're written, so a crash or power cut loses at most one line. The
console shows INFO and up; the `.log` file also has DEBUG. The logs folder is git-ignored, so
copy the runs you want to keep. Keep the Cube's dataflash log of the same flight too. The date
comes from the Jetson's clock: without network time or an RTC battery it can be wrong, but the
files never collide.

## Settings (`config/flight_params.py`)

**Decided by the team:**
- drop altitude 7.62 m, with the FC descending;
- FC releases ball on servo 7 @ 1900 µs (mission item), guarded by a `DO_JUMP` so only the
  Jetson's lock reaches it;
- 0.5 m/s max horizontal speed;
- locked = ≤ 0.5 m for 2 s;
- 10 s lost-lock search, then hand back without release;
- camera straight down, image top = nose, 65° × 39.4° FOV, captured at 1920x1080 MJPG.

**TUNE (starting points, not flight-tested):**
- `drop_alt_tolerance_m = 1.0`;
- `horizontal_gain_per_s = 0.5` (m/s per m of offset);
- `command_rate_hz = 10`;
- `detection_max_age_s = 0.5`;
- `telemetry_max_age_s = 1.0`.

## Vision

`vision/camera.py` is the working red-bullseye `VisionPipeline` from
`2025/competition/jetson_rescue/camera.py`, with its detection code unchanged. It implements
`vision/detector.py`'s `TargetDetector`, and it records frame times so a frozen camera reads as "no
target". It asks the camera for **1920x1080 MJPG**, the size the 65° × 39.4° FOV was measured at.
It logs what the camera actually gives, and warns if that isn't 1920x1080 or isn't 16:9: the FOV,
and so every ground offset, would be wrong. If reads start failing mid-flight (cable), it logs a
warning every 5 s and guidance sees "no target". A YOLO detector replaces it by implementing
`detect()` / `close()`.

## Testing in SITL

SITL testing lives in `drone_controller/`: ArduPilot SITL and this code both run on the Jetson,
and Mission Planner on the laptop flies the mission, as for a real flight. Its README has the
SITL missions, the commands, and the SITL results so far.

## Hardware test order

Don't move on until each stage passes. Keep every stage's log files.

1. **Jetson:** the setup above; all tests pass, camera tests included.
2. **Cube (Mission Planner):** set the parameters above; upload a mission with the required layout.
   If Mission Planner won't take `GUIDED_ENABLE` or a `DO_JUMP` with repeat -1, stop: everything
   depends on them.
3. **Link (props off):** `--check-only`. Pass: `CHECK DONE`, the handover line shows
   `NAV_GUIDED_ENABLE 5 -> guard DO_JUMP 6 -> release 7 (servo 7, PWM 1900) -> resume 8`, no
   `FC param` warnings.
   Then run the flight command and leave it waiting 10 min. Pass: no setpoints or mission changes
   (it only sends heartbeats, stream requests, and the start-up mission/param reads). Pull the
   UART wire for 10 s and reconnect. Pass: `Link ... down (silence ...)`, then `recovered`, then
   `Link UP again`, with no crash.
4. **Release (props off):** fire servo 7 to 1900 from Mission Planner's Servo/Relay tab, check the
   mechanism, reset it to 1100. The telemetry CSV's `release_servo_us` column must follow it
   (`--check-only` or `--bench` records it); the Jetson's release confirmation depends on it.
5. **Camera (props off):** `--bench --bench-alt <measured camera height>` with the target under
   the camera. Pass: `Camera OK: frames are 1920x1080`, no 16:9 warning. Moving the target towards
   the nose gives fwd > 0; moving it right gives right > 0. The commanded velocity points the same
   way. Tilt the drone: the Cube's roll/pitch show in the handover CSV, and the offset corrects
   for them. Measure where the image edges fall on the ground at that height, against 65° × 39.4°.
6. **SITL rehearsal on the Jetson** (`drone_controller`): lock → release, lost lock, and the
   Jetson killed, with the same Mission Planner steps you'll use in the field. Then **flights**,
   in order: no target and no payload
   (expect lost lock, hand-back past the release, servo 7 unchanged); pilot takeover to LOITER
   (expect `pilot_takeover`, Jetson stops at once); target without payload (expect lock, FC
   release, mission continues); then with payload.

After a pilot takeover, switching back to AUTO puts the FC back on `GUIDED_ENABLE` with nobody
steering it. It holds there until the `DO_GUIDED_LIMITS` timeout, then the guard skips the
release. That's safe, but the safety pilot should expect the hover.

## Tests

```bash
python3 -m pytest 2026/mission_controller/tests 2026/drone_controller/tests -v
```

The tests run anywhere (laptop or Jetson), without hardware or SITL. They include closed-loop handover runs against a
simulated `NAV_GUIDED_ENABLE` vehicle that handles hand-back like ArduPilot:
- lock → FC release;
- lost lock → release skipped;
- regained lock;
- a frozen camera;
- wrong altitude;
- a target outside the drop-altitude view;
- pilot takeover;
- the FC ending the handover (without releasing);
- link loss;
- bench mode, which sends nothing.

They also run whole sessions through `run_flight.main()`: a check-only run, bench mode, a missing
camera, a network link and a non-Jetson host (both refused). Each checks the log files it writes.
They also cover finding the handover in the mission (with warnings when the guard DO_JUMP
wouldn't stop an FC fallback from releasing), the Cube settings report, the camera maths
and capture start-up, the per-run log files and telemetry recorder, and the Link, command and
param code. `drone_controller/tests` runs whole SITL sessions through `run_sitl.main()` (lock →
release, lost lock, pilot takeover, ...) and checks that the SITL missions, `jetson_sitl.parm` and
`start_sitl.sh` agree with the flight code. Tests never write into `logs/`. `test_camera.py` is skipped where OpenCV
isn't installed.

## Code documentation

Every class, member and function has Doxygen comments (`"""!` docstrings with `@brief`,
`@param`, `@return`, `@throws`, and `##` comments on variables). To build browsable HTML, run
this from the `2026` folder (install it first with `sudo apt install doxygen`):

```bash
doxygen Doxyfile
```

Then open `2026/docs/html/index.html`. The `docs/` folder is git-ignored.
