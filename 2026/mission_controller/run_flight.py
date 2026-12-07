"""!
@file
@brief Jetson entry point for a real flight on the Cube (hardware only).

The pilot / Mission Planner uploads the mission, arms, takes off and starts
AUTO; the FC flies to the target and down to the drop altitude. This script
connects to the Cube, logs the Cube settings and checks the camera, then waits
for the vehicle to arm. At every arming it re-reads the mission the FC is
about to fly (so a mission uploaded after start, or re-uploaded after a ground
disarm, is the one used; don't re-upload while armed) and finds the handover
in it. It then sends nothing until AUTO reaches the
NAV_GUIDED_ENABLE item. Mission Planner does the pre-flight checks: the Cube
settings and the mission layout are only logged and warned about here. It
then centres over the target (see guidance/handover.py) and hands back; the
FC fires the release (the mission's DO_SET_SERVO) and flies the rest. It stays
connected, recording, until the vehicle disarms.

Every run writes its own files to `mission_controller/logs/` (see
flight_log.py), named `<date>_<time>_<name>`:
@verbatim
python3 mission_controller/run_flight.py                    # flight
python3 mission_controller/run_flight.py --name field-test-1
python3 mission_controller/run_flight.py --check-only       # log the Cube setup, then exit
python3 mission_controller/run_flight.py --bench --bench-alt 1.5   # camera + data flow on the ground
@endverbatim

`--bench` runs guidance against the real Cube and camera on the ground, using
`--bench-alt` as the height, and sends nothing (no setpoints, no hand-back).

It runs only on the Jetson, and only over a serial port. For ArduPilot SITL use
`drone_controller/run_sitl.py`, which runs this same code against SITL.
"""

import argparse
import logging
import os
import platform
import sys
import time
from typing import Callable, Dict, List, Optional, Union

# Run as a plain script: put the "2026" folder on sys.path for the package imports.
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from mission_controller import flight_log  # noqa: E402
from mission_controller.config.flight_params import HandoverConfig  # noqa: E402
from mission_controller.guidance.handover import (  # noqa: E402
    FLOWN_ALT_M, LINK_LOST, LOCKED, TRACE_FIELDS, HandoverController)
from mission_controller.vehicle import commands, params  # noqa: E402
from mission_controller.vehicle.link import (  # noqa: E402
    Link, LinkConfig, LinkStreamError, LinkTimeoutError, is_network_device)
from mission_controller.vehicle.mission import (  # noqa: E402
    HandoverPlan, MissionError, download_items, find_handover)
from mission_controller.vision.detector import TargetDetector  # noqa: E402

## Logger for this entry point.
logger = logging.getLogger("run_flight")

## Builds the run's target detector once the FC is connected; raises
## RuntimeError if the camera fails its check.
DetectorFactory = Callable[[Link, HandoverConfig], TargetDetector]

## A per-tick handover trace callback (a CsvLog's write).
TraceFn = Callable[[Dict[str, object]], None]

## SERVOn_FUNCTION values for which ArduPilot honours MAV_CMD_DO_SET_SERVO
## (AP_ServoRelayEvents::do_set_servo): disabled, RCPassThru, sprayer pump and
## spinner, gripper, RCIN1-16 and RCIN1-16 mapped.
DO_SET_SERVO_FUNCTIONS = {0, 1, 22, 23, 28} | set(range(51, 67)) | set(range(140, 156))


def on_jetson() -> bool:
    """!
    @brief Whether this is an NVIDIA Jetson.
    @return True if L4T's /etc/nv_tegra_release exists or the device-tree model says Jetson.
    """
    if os.path.exists("/etc/nv_tegra_release"):
        return True
    try:
        with open("/proc/device-tree/model", "rb") as f:
            return b"jetson" in f.read().lower()
    except OSError:
        return False


def load_handover(link: Link, config: HandoverConfig) -> Optional[HandoverPlan]:
    """!
    @brief Downloads the mission, logs it, and finds the handover items. Never fails the run.
    @param link    Connected link.
    @param config  Release servo channel and PWM.
    @return The handover plan, or None if the mission couldn't be read or has no
            handover (the Jetson then only records this flight).
    """
    try:
        items = download_items(link)
    except MissionError as e:
        logger.warning("Could not download the mission (%s): the Jetson won't guide this flight",
                       e)
        return None
    logger.info("Mission loaded on the Cube: %d items", len(items))
    for seq, item in enumerate(items):
        logger.debug("  item %d: %s p1=%g p2=%g p3=%g p4=%g lat=%.7f lon=%.7f alt=%.2f", seq,
                     commands.enum_name("MAV_CMD", item.command), item.param1, item.param2,
                     item.param3, item.param4, item.lat_deg, item.lon_deg, item.alt_m)
    return find_handover(items, config.servo_channel, config.servo_release_pwm_us)


def log_fc_setup(link: Link, config: HandoverConfig) -> List[str]:
    """!
    @brief Reads and logs the Cube settings this setup depends on; warns about suspicious ones.

    Read-only, and never fails the run: they're reported for the log and the
    operator, and the run carries on with whatever the Cube has.

    @param link    Connected link.
    @param config  The Jetson's port, baud and release servo.
    @return The warnings logged.
    """
    port = config.fc_serial_port
    # SERIALn_BAUD is normally in kbaud (921 = 921600); ArduPilot also takes the full rate.
    baud_codes = (config.baud // 1000, config.baud)
    servo = "SERVO%d_FUNCTION" % config.servo_channel
    checks = [
        (("SERIAL%d_PROTOCOL" % port,), lambda v: v == 2,
         "should be 2 (MAVLink2) on the Jetson's port (SERIAL%d)" % port),
        (("SERIAL%d_BAUD" % port,), lambda v: v in baud_codes,
         "should be %d to match the Jetson's %d baud" % (baud_codes[0], config.baud)),
        (("BRD_SER%d_RTSCTS" % port,), lambda v: v == 0,
         "should be 0 (no flow control) for a 3-wire TX/RX/GND UART"),
        (("SERIAL%d_OPTIONS" % port,), lambda v: v == 0,
         "is not 0; 0 is the value the team's 3-wire UART is known to work with"),
        (("MAV_GCS_SYSID", "SYSID_MYGCS"), lambda v: v == link.source_system,
         "should be %d, or the FC won't count the Jetson's heartbeat as a GCS"
         % link.source_system),
        ((servo,), lambda v: int(v) in DO_SET_SERVO_FUNCTIONS,
         "is assigned to another function: ArduPilot will reject the mission's DO_SET_SERVO, so "
         "the release won't fire. Set it to 0 (Disabled)"),
        (("GUID_TIMEOUT",), None, None),
        (("FS_GCS_ENABLE",), None, None),
        (("FS_GCS_TIMEOUT",), None, None),
    ]
    warnings = []
    for names, ok, problem in checks:
        value = params.read_param(link, *names, timeout_s=1.0, retries=1)
        if value is None:
            logger.info("FC param %s: not on this firmware/board", " / ".join(names))
            continue
        if ok is not None and not ok(value.value):
            message = "FC param %s = %g %s" % (value.name, value.value, problem)
            logger.warning("%s", message)
            warnings.append(message)
        else:
            logger.info("FC param %s = %g", value.name, value.value)
    return warnings


def servo_output_us(link: Link, channel: int) -> Optional[int]:
    """!
    @brief Current PWM of a servo output, from a fresh SERVO_OUTPUT_RAW.
    @param link     Connected link.
    @param channel  Servo output, 1-16.
    @return The PWM in microseconds, or None if SERVO_OUTPUT_RAW is stale or lacks it.
    """
    msg = link.latest_fresh("SERVO_OUTPUT_RAW", 1.0)
    return None if msg is None else getattr(msg, "servo%d_raw" % channel, None)


def confirm_fc_release(link: Link, channel: int, pwm_us: int, before_us: Optional[int],
                       timeout_s: float = 5.0) -> bool:
    """!
    @brief Watches SERVO_OUTPUT_RAW for the FC's DO_SET_SERVO release; logs the result.

    The FC fires the release, so this is only a report: nothing is sent. A
    release only counts if the output *changes* to `pwm_us`: if it was
    already there before the handover, the release can't be confirmed.

    @param link       Connected link.
    @param channel    Release servo output.
    @param pwm_us     Release PWM (the mission's DO_SET_SERVO value), microseconds.
    @param before_us  The output's PWM when the handover started (None = unknown).
    @param timeout_s  How long to watch, seconds.
    @return True if servo `channel` changed to `pwm_us` within `timeout_s` seconds.
    """
    field = "servo%d_raw" % channel
    if before_us is None or before_us == pwm_us:
        logger.warning("Release can't be confirmed: %s was %s before the handover", field,
                       "unknown" if before_us is None else "%d us already" % before_us)
        return False
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = link.latest_fresh("SERVO_OUTPUT_RAW", 1.0)
        if msg is not None and getattr(msg, field, None) == pwm_us:
            logger.info("FC released the payload: %s %d -> %d us", field, before_us, pwm_us)
            return True
        time.sleep(0.1)
    logger.warning("Release not seen: %s did not show %d us within %.0f s (SERVO_OUTPUT_RAW "
                   "may not be streaming)", field, pwm_us, timeout_s)
    return False


## Polling period of wait_for_arm() and wait_for_disarm(), seconds.
_STATE_POLL_S = 0.2
## Progress is logged this often while waiting, seconds.
_PROGRESS_LOG_S = 5.0


def _log_progress(link: Link, last_report: float) -> float:
    """!
    @brief Logs the mode and mission item at most every _PROGRESS_LOG_S.
    @param link         Connected link.
    @param last_report  `time.monotonic()` of the previous report.
    @return The time of the latest report.
    """
    if time.monotonic() - last_report < _PROGRESS_LOG_S:
        return last_report
    logger.info("Mode %s, mission item %s, %s", commands.current_mode(link),
                commands.mission_current_seq(link),
                "armed" if commands.is_armed(link) else "disarmed")
    return time.monotonic()


def wait_for_arm(link: Link) -> None:
    """!
    @brief Waits (sending nothing; heartbeats keep running) until the vehicle is armed.
    @param link  Connected link.
    """
    logger.info("Waiting for the vehicle to arm")
    last_report = time.monotonic()
    while not commands.is_armed(link):
        last_report = _log_progress(link, last_report)
        time.sleep(_STATE_POLL_S)
    logger.info("Vehicle armed")


def wait_for_disarm(link: Link) -> bool:
    """!
    @brief Stays connected and reports progress until the vehicle disarms.
    @param link  Connected link.
    @return True if it flew (was armed above FLOWN_ALT_M) before disarming, False for a
            disarm on the ground (e.g. ArduPilot's DISARM_DELAY before takeoff).
    """
    flew = False
    last_report = time.monotonic()
    while True:
        armed = commands.is_armed(link)
        pos = link.latest("GLOBAL_POSITION_INT")
        if armed and pos is not None and pos.relative_alt / 1000.0 > FLOWN_ALT_M:
            flew = True
        if armed is False:
            logger.info("Vehicle disarmed%s", "; flight over" if flew else " on the ground")
            return flew
        last_report = _log_progress(link, last_report)
        time.sleep(_STATE_POLL_S)


def check_camera(detector: TargetDetector, config: HandoverConfig) -> None:
    """!
    @brief Fails unless the camera delivers a frame; warns if its size doesn't match the FOV.
    @param detector  The opened camera.
    @param config    Requested size, FOV and startup timeout.
    @throws RuntimeError  No frame within `config.camera_startup_timeout_s`.
    """
    size = detector.wait_for_frame(config.camera_startup_timeout_s)
    if size is None:
        raise RuntimeError("camera %r gave no frame within %.0f s (plugged in? right index? "
                           "check `v4l2-ctl --list-devices`)"
                           % (config.camera_index, config.camera_startup_timeout_s))
    width, height = size
    logger.info("Camera OK: frames are %dx%d", width, height)
    if (width, height) != (config.camera_width_px, config.camera_height_px):
        logger.warning("Camera gives %dx%d, not the requested %dx%d", width, height,
                       config.camera_width_px, config.camera_height_px)
    if abs(width / float(height) - 16.0 / 9.0) > 0.02:
        logger.warning("Camera frames are %dx%d, not 16:9. The %.1f x %.1f deg FOV in the config "
                       "is for 1920x1080, so ground offsets will be wrong until the FOV is "
                       "measured at this size", width, height, config.camera_hfov_deg,
                       config.camera_vfov_deg)


def open_camera(config: HandoverConfig) -> TargetDetector:
    """!
    @brief Opens the camera and checks it delivers frames; closes it again if it doesn't.
    @param config  Camera index, size, pixel format, target type and startup timeout.
    @return The open, checked camera.
    @throws RuntimeError  No frame within `config.camera_startup_timeout_s`.
    """
    # Imported here so --check-only works without OpenCV.
    from mission_controller.vision.camera import VisionPipeline
    camera = VisionPipeline(camera_index=config.camera_index, target_type=config.target_type,
                            width=config.camera_width_px, height=config.camera_height_px,
                            fourcc=config.camera_fourcc)
    try:
        check_camera(camera, config)
    except RuntimeError:
        camera.close()
        raise
    return camera


def camera_detector(link: Link, config: HandoverConfig) -> TargetDetector:
    """!
    @brief DetectorFactory for hardware: the real camera finds the target.
    @param link    Connected link (unused: the camera needs no telemetry).
    @param config  Camera settings.
    @return The open, checked camera.
    @throws RuntimeError  The camera gave no frame.
    """
    return open_camera(config)


def run_bench(link: Link, detector: TargetDetector, plan: Optional[HandoverPlan],
              config: HandoverConfig, bench_alt_m: float, trace: TraceFn) -> None:
    """!
    @brief Runs guidance on the ground against the real Cube and camera, sending nothing.

    Repeats handovers until Ctrl-C (KeyboardInterrupt).

    @param link         Connected link.
    @param detector     The camera.
    @param plan         The mission's handover, or None (only logged).
    @param config       Guidance settings.
    @param bench_alt_m  Height to use instead of the FC's, metres.
    @param trace        Per-tick trace callback.
    """
    logger.warning("BENCH MODE at %.2f m: guidance runs on the real camera and the Cube's real "
                   "attitude, but NOTHING is sent (no setpoints, no hand-back). Ctrl-C to stop.",
                   bench_alt_m)
    logger.info("Sign check: move the target towards the nose -> fwd > 0; to the right -> "
                "right > 0. The commanded velocity should point the same way.")
    controller = HandoverController(link, detector, plan, config, trace=trace,
                                    bench_alt_m=bench_alt_m)
    while True:
        outcome = controller.run()
        logger.info("BENCH: handover would have ended with: %s; starting again", outcome)
        if outcome == LINK_LOST:
            time.sleep(1.0)


def _camera_arg(value: str) -> Union[int, str]:
    """!
    @brief argparse type for --camera.
    @param value  The argument.
    @return An int index for digits (`"0"` -> 0), else the device path.
    """
    return int(value) if value.isdigit() else value


def main(argv: Optional[List[str]] = None) -> int:
    """!
    @brief Command-line entry point for a hardware run.
    @param argv  Arguments (default: sys.argv[1:]).
    @return The process exit code: 0 OK, 1 failed, 2 not on the Jetson, 130 Ctrl-C.
    """
    defaults = HandoverConfig()
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device", default=defaults.device,
                        help="the Cube's serial port (default %(default)s)")
    parser.add_argument("--baud", type=int, default=defaults.baud)
    parser.add_argument("--camera", type=_camera_arg, default=defaults.camera_index,
                        help="camera index or device path (default %(default)s = /dev/video0)")
    parser.add_argument("--check-only", action="store_true",
                        help="connect, log the mission and Cube settings, and exit")
    parser.add_argument("--bench", action="store_true",
                        help="on the ground: run guidance on the real camera and Cube, send nothing")
    parser.add_argument("--bench-alt", type=float, default=None, metavar="M",
                        help="--bench only: camera height above the target, in m "
                             "(default: the drop altitude)")
    parser.add_argument("--name", default=None,
                        help="label for this run's log files (default: flight, check or bench)")
    parser.add_argument("--log-dir", default=flight_log.DEFAULT_LOG_DIR,
                        help="folder for the log files (default: mission_controller/logs)")
    args = parser.parse_args(argv)
    if args.bench and args.check_only:
        parser.error("--bench can't be combined with --check-only")
    if args.bench_alt is not None and (not args.bench or args.bench_alt <= 0):
        parser.error("--bench-alt needs --bench and must be > 0")
    name = "check" if args.check_only else "bench" if args.bench else "flight"
    return run_session(args, name, camera_detector, sitl=False)


def run_session(args: argparse.Namespace, default_name: str, make_detector: DetectorFactory,
                sitl: bool) -> int:
    """!
    @brief Runs one session (hardware or SITL) on the Jetson, with its own log files.
    @param args           Parsed arguments: device, baud, camera, check_only, bench,
                          bench_alt, name and log_dir.
    @param default_name   Label for the log files when `args.name` isn't set.
    @param make_detector  Builds the target detector (after the camera check).
    @param sitl           True for ArduPilot SITL (network link), False for the Cube (serial).
    @return The process exit code.
    """
    if not on_jetson():
        print("This runs on the Jetson only (no /etc/nv_tegra_release here). SSH into the "
              "Jetson and run it there.", file=sys.stderr)
        return 2
    run_log = flight_log.RunLog.start(args.log_dir, args.name or default_name)
    try:
        return _run(args, run_log, make_detector, sitl)
    finally:
        logger.info("Log files: %s", ", ".join(run_log.written()))
        run_log.close()


def _wrong_device(device: str, sitl: bool) -> Optional[str]:
    """!
    @brief Checks the device suits the entry point, before anything is opened.
    @param device  pymavlink device string.
    @param sitl    True for drone_controller (SITL), False for mission_controller (Cube).
    @return An error message if the device is the wrong kind, else None.
    """
    if is_network_device(device) == sitl:
        return None
    if sitl:
        return ("drone_controller is for SITL over the network; refusing serial device %s "
                "(use mission_controller for the Cube)" % device)
    return ("mission_controller is for the Cube over a serial port; refusing %s "
            "(use drone_controller for SITL)" % device)


def _summary(outcome: Optional[str], released: Optional[bool], ticks: int) -> str:
    """!
    @brief The RUN SUMMARY line of a flight with a handover in the mission.
    @param outcome   The handover outcome, or None if it never started.
    @param released  True/False if the release was watched for, None if not attempted.
    @param ticks     Handover trace rows written.
    @return The summary text.
    """
    return "RUN SUMMARY: handover %s, release %s, %d handover ticks recorded" % (
        outcome or "never started",
        "confirmed" if released else "not confirmed" if released is False else "not attempted",
        ticks)


def fly(link: Link, detector: TargetDetector, config: HandoverConfig,
        trace_csv: flight_log.CsvLog) -> str:
    """!
    @brief One flight: waits for arming, re-reads the mission, runs the handover, waits to land.

    The mission is downloaded again every time the vehicle arms, so a mission
    re-uploaded after the program started (or after a disarm on the ground) is
    the one used. A disarm on the ground goes back to waiting for the next arming.
    Don't re-upload the mission while armed.

    @param link       Connected link.
    @param detector   The checked target detector.
    @param config     Flight settings.
    @param trace_csv  The handover trace file.
    @return The RUN SUMMARY line.
    """
    while True:
        wait_for_arm(link)
        logger.info("Re-reading the mission the FC is about to fly")
        plan = load_handover(link, config)
        if plan is None:
            logger.warning("No handover in the loaded mission: recording only, the Jetson "
                           "sends nothing this flight")
            if wait_for_disarm(link):
                return "RUN SUMMARY: no handover in the mission, nothing sent"
            continue
        controller = HandoverController(link, detector, plan, config, trace=trace_csv.write)
        outcome, released = None, None
        if controller.wait_for_handover(stop_on_disarm=True):
            servo_before = servo_output_us(link, config.servo_channel)
            outcome = controller.run()
            logger.info("Handover outcome: %s", outcome)
            if outcome == LOCKED and plan.release_pwm_us is not None:
                released = confirm_fc_release(link, config.servo_channel, plan.release_pwm_us,
                                              servo_before)
            wait_for_disarm(link)
        elif not controller.flew:
            continue                       # disarmed on the ground: wait for the next arming
        return _summary(outcome, released, trace_csv.rows)


def _run(args: argparse.Namespace, run_log: flight_log.RunLog, make_detector: DetectorFactory,
         sitl: bool) -> int:
    """!
    @brief The body of run_session(), with logging already set up.
    @param args           Parsed arguments (see run_session()).
    @param run_log        This run's log files.
    @param make_detector  Builds the target detector.
    @param sitl           True for SITL, False for the Cube.
    @return The process exit code.
    """
    config = HandoverConfig(device=args.device, baud=args.baud, camera_index=args.camera)
    logger.info("Run log: %s", run_log.log_path)
    logger.info("%s run. Arguments: %s", "SITL" if sitl else "Hardware", vars(args))
    logger.info("Config: %s", config)
    logger.info("Host %s, Python %s", platform.node(), platform.python_version())
    logger.info("Drop alt %.2f m (FC releases servo %d) | max %.1f m/s | lost-lock %.0f s",
                config.drop_alt_m, config.servo_channel, config.max_horizontal_speed_m_s,
                config.lost_lock_timeout_s)
    wrong = _wrong_device(config.device, sitl)
    if wrong is not None:
        logger.error("%s", wrong)
        return 1
    try:
        link = Link.connect(LinkConfig(config.device, baud=config.baud))
    except (LinkTimeoutError, LinkStreamError, OSError) as e:  # OSError covers SerialException
        logger.error("Could not connect to the %s on %s: %s", "SITL" if sitl else "Cube",
                     config.device, e)
        return 1
    detector = None
    recorder = None
    trace_csv = None
    try:
        recorder = flight_log.TelemetryRecorder(link, run_log.telemetry_path,
                                                config.servo_channel)
        recorder.start()
        plan = load_handover(link, config)
        log_fc_setup(link, config)
        logger.info("Mode %s, %s", commands.current_mode(link),
                    "armed" if commands.is_armed(link) else "disarmed")

        if args.check_only:
            logger.info("CHECK DONE")
            return 0
        try:
            detector = make_detector(link, config)
        except RuntimeError as e:
            logger.error("CAMERA FAILED: %s", e)
            return 1
        logger.info("READY")

        trace_csv = flight_log.CsvLog(run_log.handover_path, TRACE_FIELDS)
        if args.bench:
            run_bench(link, detector, plan, config,
                      args.bench_alt if args.bench_alt is not None else config.drop_alt_m,
                      trace_csv.write)
            return 0  # not reached: bench runs until Ctrl-C

        logger.info("%s", fly(link, detector, config, trace_csv))
        return 0
    except KeyboardInterrupt:
        if args.bench:
            logger.info("Bench run stopped")
            return 0
        logger.warning("Interrupted; the FC keeps flying its mission")
        return 130
    except Exception:
        logger.exception("Unexpected error; the Jetson stops here and the FC keeps flying its "
                         "mission (it skips the release if this was mid-handover)")
        return 1
    finally:
        if detector is not None:
            detector.close()
        if recorder is not None:
            recorder.stop()
        if trace_csv is not None:
            trace_csv.close()
        link.close()


if __name__ == "__main__":
    sys.exit(main())
