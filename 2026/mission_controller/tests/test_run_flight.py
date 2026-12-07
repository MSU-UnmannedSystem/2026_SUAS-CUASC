"""!
@file
@brief Hardware entry point: setup report, release confirmation, config, structure and whole runs.
"""

import re
import time
from typing import Any, Dict
from pathlib import Path

import pytest

from mission_controller import run_flight
from mission_controller.config.flight_params import HandoverConfig
from mission_controller.vehicle.dialect import mavlink

from link_fakes import FakeLink, NavGuidedVehicle
from test_mission_check import good_mission

## The mission_controller folder.
PACKAGE = Path(__file__).resolve().parents[1]


def load(sim, items):
    """!
    @brief Stores a mission in the simulated vehicle.
    @param sim    The NavGuidedVehicle.
    @param items  MissionItem list.
    """
    sim.missions.stored[0] = [(it.frame, it.command, it.param1, it.param2, it.param3, it.param4,
                               int(it.lat_deg * 1e7), int(it.lon_deg * 1e7), it.alt_m, 1)
                              for it in items]


@pytest.fixture
def vehicle(background):
    """!
    @brief Fixture: a simulated Cube on the ground in STABILIZE, mission on item 1.
    """
    sim = NavGuidedVehicle(FakeLink(device="/dev/ttyTHS1"), guided_seq=5, start_seq=1)
    sim.mode = "STABILIZE"
    sim.armed = False
    background(sim.tick, period_s=0.02)
    time.sleep(0.05)
    return sim


def test_load_handover_sends_only_reads(vehicle):
    load(vehicle, good_mission())
    plan = run_flight.load_handover(vehicle.link, HandoverConfig())
    assert plan is not None
    assert (plan.guided_seq, plan.release_seq, plan.resume_seq) == (5, 7, 8)
    sent = {c.method for c in vehicle.link.calls}
    assert sent <= {"mission_request_list_send", "mission_request_int_send", "mission_ack_send"}


def test_load_handover_without_handover_is_none(vehicle):
    load(vehicle, [it for it in good_mission() if it.command != mavlink.MAV_CMD_NAV_GUIDED_ENABLE])
    assert run_flight.load_handover(vehicle.link, HandoverConfig()) is None


def test_load_handover_unreadable_mission_is_none(vehicle, monkeypatch):
    def fail(link):
        raise run_flight.MissionError("No MISSION_COUNT after 3 re-send(s)")
    monkeypatch.setattr(run_flight, "download_items", fail)
    assert run_flight.load_handover(vehicle.link, HandoverConfig()) is None


@pytest.mark.parametrize("function, ok", [(0, True), (1, True), (28, True), (51, True),
                                          (33, False), (70, False)])
def test_release_servo_function_only_warns(vehicle, function, ok):
    vehicle.params.update(GOOD_FC_PARAMS, SERVO7_FUNCTION=float(function))
    warnings = run_flight.log_fc_setup(vehicle.link, HandoverConfig())
    assert (warnings == []) == ok
    assert ok or "SERVO7_FUNCTION = %d" % function in warnings[0]


def test_confirm_fc_release(vehicle):
    before = run_flight.servo_output_us(vehicle.link, 7)
    assert before == 1100
    vehicle.fire_release()
    assert run_flight.confirm_fc_release(vehicle.link, 7, 1900, before, timeout_s=1.0)


def test_confirm_fc_release_not_seen(vehicle):
    assert not run_flight.confirm_fc_release(vehicle.link, 7, 1900, 1100, timeout_s=0.3)
    assert vehicle.link.calls == []   # only watches


@pytest.mark.parametrize("before", [1900, None])
def test_release_already_at_pwm_cannot_be_confirmed(vehicle, before, caplog):
    # Seen in SITL: servo 7 was still 1900 from an earlier flight.
    vehicle.fire_release()
    with caplog.at_level("WARNING"):
        assert not run_flight.confirm_fc_release(vehicle.link, 7, 1900, before, timeout_s=0.3)
    assert any("can't be confirmed" in r.getMessage() for r in caplog.records)


# --- config ------------------------------------------------------------------------


def test_decided_defaults():
    c = HandoverConfig()
    assert (c.servo_channel, c.servo_release_pwm_us, c.drop_alt_m) == (7, 1900, 7.62)
    assert (c.max_horizontal_speed_m_s, c.center_tolerance_m, c.center_hold_s) == (0.5, 0.5, 2.0)
    assert c.lost_lock_timeout_s == 10.0
    assert (c.camera_hfov_deg, c.camera_vfov_deg) == (65.0, 39.4)
    assert (c.device, c.baud) == ("/dev/ttyTHS1", 921600)


@pytest.mark.parametrize("bad", [dict(drop_alt_m=0), dict(drop_alt_tolerance_m=0),
                                 dict(max_horizontal_speed_m_s=-1),
                                 dict(command_rate_hz=1.0), dict(servo_channel=17),
                                 dict(camera_hfov_deg=0), dict(center_hold_s=-1)])
def test_config_validation(bad):
    with pytest.raises(ValueError):
        HandoverConfig(**bad)


# --- structure ---------------------------------------------------------------------


def test_only_link_touches_the_connection():
    forbidden = ("recv_match", ".mav.", "wait_heartbeat", "motors_armed_wait",
                 "mavlink_connection")
    offenders = []
    for path in sorted(PACKAGE.rglob("*.py")):
        rel = path.relative_to(PACKAGE).as_posix()
        if rel.startswith("tests/") or rel == "vehicle/link.py":
            continue
        text = path.read_text()
        offenders += ["%s: %s" % (rel, w) for w in forbidden if w in text]
    assert offenders == []


def test_independent_of_drone_controller():
    """mission_controller flies on its own; drone_controller builds on it, not the reverse."""
    imports = re.compile(r"^\s*(from|import)\s+\S*(drone_controller|drone_simulator|competition)",
                         re.M)
    offenders = [p.relative_to(PACKAGE).as_posix() for p in PACKAGE.rglob("*.py")
                 if imports.search(p.read_text())]
    assert offenders == []


def test_never_uploads_or_commands_flight():
    text = "\n".join(p.read_text() for p in PACKAGE.rglob("*.py")
                     if not p.relative_to(PACKAGE).as_posix().startswith("tests/"))
    for word in ("mission_count_send", "mission_item_int_send", "MAV_CMD_COMPONENT_ARM_DISARM",
                 "MAV_CMD_NAV_TAKEOFF", "MAV_CMD_DO_SET_MODE"):
        assert word not in text


# --- whole runs through main(): log files, FC setup report, camera, bench ----------

import csv  # noqa: E402
import glob  # noqa: E402
import os  # noqa: E402
import threading  # noqa: E402

from mission_controller.vision.detector import Detection, TargetDetector  # noqa: E402

## Cube parameters that pass every setup check.
GOOD_FC_PARAMS = {"SERIAL2_PROTOCOL": 2, "SERIAL2_BAUD": 921, "BRD_SER2_RTSCTS": 0,
                  "SERIAL2_OPTIONS": 0, "SYSID_MYGCS": 255, "GUID_TIMEOUT": 3,
                  "FS_GCS_ENABLE": 0, "FS_GCS_TIMEOUT": 5}
## Flight settings compressed in time.
FAST: Dict[str, Any] = dict(
    max_horizontal_speed_m_s=2.0, horizontal_gain_per_s=1.0, center_hold_s=0.2,
    lost_lock_timeout_s=0.6, command_rate_hz=50.0)


def hardware(vehicle, monkeypatch, **param_overrides):
    """Points main() at the simulated vehicle, with the mission and FC params loaded."""
    load(vehicle, good_mission())
    vehicle.params.update(GOOD_FC_PARAMS, **param_overrides)
    vehicle.link.close = lambda: None
    monkeypatch.setattr(run_flight.Link, "connect", staticmethod(lambda config: vehicle.link))


def run_files(log_dir, name):
    """!
    @brief Finds a run's files by name and reads its log.
    @param log_dir  The log folder.
    @param name     The run label.
    @return `(stem, log text)`.
    """
    logs = glob.glob(os.path.join(str(log_dir), "*_%s.log" % name))
    assert len(logs) == 1, logs
    stem = logs[0][:-4]
    assert re.match(r"\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d_%s$" % name, os.path.basename(stem))
    return stem, open(logs[0]).read()


def csv_rows(path):
    """!
    @brief Reads a CSV file.
    @param path  The file.
    @return One dict per row.
    """
    with open(path) as f:
        return list(csv.DictReader(f))


@pytest.mark.parametrize("baud", [921, 921600])
def test_fc_setup_report_ok(vehicle, baud):
    vehicle.params.update(GOOD_FC_PARAMS, SERIAL2_BAUD=baud)   # ArduPilot takes both forms
    assert run_flight.log_fc_setup(vehicle.link, HandoverConfig()) == []


def test_fc_setup_report_warns(vehicle):
    vehicle.params.update(GOOD_FC_PARAMS, SERIAL2_BAUD=57, BRD_SER2_RTSCTS=2, SYSID_MYGCS=254)
    del vehicle.params["SERIAL2_OPTIONS"]       # missing params are only reported
    warnings = run_flight.log_fc_setup(vehicle.link, HandoverConfig())
    assert len(warnings) == 3
    assert any("SERIAL2_BAUD = 57" in w for w in warnings)
    assert any("BRD_SER2_RTSCTS = 2" in w for w in warnings)
    assert any("SYSID_MYGCS = 254" in w for w in warnings)
    sent = {c.method for c in vehicle.link.calls}
    assert sent == {"param_request_read_send"}  # read-only


def test_check_only_writes_its_own_log(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    assert run_flight.main(["--check-only", "--log-dir", str(tmp_path)]) == 0
    stem, text = run_files(tmp_path, "check")
    assert "CHECK DONE" in text
    assert "NAV_GUIDED_ENABLE 5 -> guard DO_JUMP 6 -> release 7 (servo 7, PWM 1900) -> resume 8" \
        in text
    assert "FC param SYSID_MYGCS = 255" in text
    assert "item 7: MAV_CMD_DO_SET_SERVO p1=7 p2=1900" in text      # whole mission logged
    assert csv_rows(stem + "_telemetry.csv")
    assert not os.path.exists(stem + "_handover.csv")               # no handover in a check
    sent = {c.method for c in vehicle.link.calls}
    assert sent <= {"mission_request_list_send", "mission_request_int_send", "mission_ack_send",
                    "param_request_read_send"}


def test_bad_setup_only_warns(vehicle, monkeypatch, tmp_path):
    """Mission Planner does the pre-flight checks: the Jetson warns and carries on."""
    hardware(vehicle, monkeypatch, SERVO7_FUNCTION=33, SERIAL2_BAUD=57)
    load(vehicle, [it for it in good_mission() if it.command != mavlink.MAV_CMD_DO_JUMP])
    assert run_flight.main(["--check-only", "--name", "odd setup",
                            "--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "odd-setup")
    assert "no guard DO_JUMP" in text and "SERVO7_FUNCTION = 33" in text
    assert "SERIAL2_BAUD = 57" in text and "CHECK DONE" in text


def test_no_handover_records_only(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    load(vehicle, [it for it in good_mission() if it.command != mavlink.MAV_CMD_NAV_GUIDED_ENABLE])
    fake_camera(monkeypatch, FakeCamera())

    def pilot():
        time.sleep(0.3)
        vehicle.armed, vehicle.mode, vehicle.alt_m = True, "AUTO", 10.0
        time.sleep(0.5)
        vehicle.armed = False

    threading.Thread(target=pilot, daemon=True).start()
    assert run_flight.main(["--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "flight")
    assert "No NAV_GUIDED_ENABLE" in text and "recording only" in text
    assert "RUN SUMMARY: no handover in the mission, nothing sent" in text
    assert not any(c.method == "set_position_target_local_ned_send" for c in vehicle.link.calls)


def test_refuses_a_network_link_before_connecting(monkeypatch, tmp_path):
    """Hardware only: SITL goes through drone_controller, and nothing is opened."""
    connects = []
    monkeypatch.setattr(run_flight.Link, "connect", staticmethod(lambda config: connects.append(1)))
    assert run_flight.main(["--check-only", "--device", "tcp:127.0.0.1:5763",
                            "--log-dir", str(tmp_path)]) == 1
    _, text = run_files(tmp_path, "check")
    assert "mission_controller is for the Cube over a serial port" in text
    assert connects == []


def test_refuses_to_run_off_the_jetson(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(run_flight, "on_jetson", lambda: False)
    connects = []
    monkeypatch.setattr(run_flight.Link, "connect", staticmethod(lambda config: connects.append(1)))
    log_dir = tmp_path / "logs"
    assert run_flight.main(["--check-only", "--log-dir", str(log_dir)]) == 2
    assert "runs on the Jetson only" in capsys.readouterr().err
    assert connects == [] and not log_dir.exists()   # no connection, no log files


class FakeCamera(TargetDetector):
    """!
    @brief Stands in for VisionPipeline: a target 0.3 m ahead at 7.62 m.
    """

    def __init__(self, size=(1920, 1080), stop_after=None, **_kwargs):
        """!
        @param size        Frame size, or None for a camera that gives no frame.
        @param stop_after  Raise KeyboardInterrupt (Ctrl-C) after this many detect() calls.
        """
        ## Frame size, or None.
        self.size = size
        ## detect() calls before a simulated Ctrl-C, or None.
        self.stop_after = stop_after
        ## Number of detect() calls.
        self.calls = 0
        ## True once close() has been called.
        self.closed = False

    def wait_for_frame(self, timeout_s):
        """!
        @brief The frame size (or None), immediately.
        """
        return self.size

    def detect(self):
        """!
        @brief A target slightly ahead of the image centre.
        @return The detection.
        """
        self.calls += 1
        if self.stop_after is not None and self.calls > self.stop_after:
            raise KeyboardInterrupt  # the operator's Ctrl-C
        w, h = self.size
        return Detection(w / 2.0, h / 2.0 - 25, w, h, time.monotonic())

    def close(self):
        """!
        @brief Records that it was closed.
        """
        self.closed = True


def fake_camera(monkeypatch, camera):
    """!
    @brief Makes open_camera() use `camera` instead of a real VisionPipeline.
    @param monkeypatch  pytest's monkeypatch.
    @param camera       The fake.
    """
    from mission_controller.vision import camera as camera_module
    monkeypatch.setattr(camera_module, "VisionPipeline", lambda **kw: camera)


def test_bench_mode_through_main(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    camera = FakeCamera(stop_after=30)
    fake_camera(monkeypatch, camera)
    before = len(vehicle.link.calls)
    assert run_flight.main(["--device", "/dev/ttyTHS1", "--bench", "--bench-alt", "1.2",
                            "--log-dir", str(tmp_path)]) == 0
    stem, text = run_files(tmp_path, "bench")
    assert "BENCH MODE at 1.20 m" in text and "Bench run stopped" in text
    rows = csv_rows(stem + "_handover.csv")
    assert len(rows) >= 20 and {r["sent"] for r in rows} == {"0"}
    assert float(rows[0]["fwd_m"]) > 0 and float(rows[0]["alt_m"]) == 1.2   # target ahead
    after = {c.method for c in vehicle.link.calls[before:]}
    assert after <= {"mission_request_list_send", "mission_request_int_send", "mission_ack_send",
                     "param_request_read_send"}                     # nothing that moves it
    assert camera.closed


def test_no_camera_frame_stops_the_run(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    camera = FakeCamera(size=None)
    fake_camera(monkeypatch, camera)
    assert run_flight.main(["--log-dir", str(tmp_path)]) == 1
    _, text = run_files(tmp_path, "flight")
    assert "CAMERA FAILED: camera 0 gave no frame" in text
    assert camera.closed
    assert not any(c.method == "set_position_target_local_ned_send" for c in vehicle.link.calls)


def test_wrong_camera_size_warns(caplog):
    with caplog.at_level("WARNING"):
        run_flight.check_camera(FakeCamera(size=(640, 480)), HandoverConfig())
    text = " ".join(r.getMessage() for r in caplog.records)
    assert "not the requested 1920x1080" in text and "not 16:9" in text


@pytest.mark.parametrize("argv", [["--bench", "--check-only"], ["--bench-alt", "2"],
                                  ["--bench", "--bench-alt", "0"],
                                  ["--sim-target", "35,-118"]])   # SITL is drone_controller
def test_bench_argument_validation(argv):
    with pytest.raises(SystemExit):
        run_flight.main(argv)


# --- more run_flight checks ---------------------------------------------------------

from mission_controller.vision import camera as camera_module  # noqa: E402


def test_log_files_line_lists_the_runs_files(vehicle, monkeypatch, tmp_path):
    """The last line says where the logs went (they're on the Jetson, not the laptop)."""
    hardware(vehicle, monkeypatch)
    assert run_flight.main(["--check-only", "--log-dir", str(tmp_path)]) == 0
    stem, text = run_files(tmp_path, "check")
    assert "Log files: %s.log, %s_telemetry.csv" % (stem, stem) in text


def test_check_only_never_opens_the_camera(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    opened = []
    monkeypatch.setattr(camera_module, "VisionPipeline",
                        lambda **kw: opened.append(kw) or FakeCamera())
    assert run_flight.main(["--check-only", "--log-dir", str(tmp_path)]) == 0
    assert opened == []


def test_main_passes_device_baud_and_camera(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    configs = []
    monkeypatch.setattr(run_flight.Link, "connect",
                        staticmethod(lambda config: configs.append(config) or vehicle.link))
    assert run_flight.main(["--check-only", "--device", "/dev/ttyACM0", "--baud", "115200",
                            "--log-dir", str(tmp_path)]) == 0
    assert (configs[0].device, configs[0].baud) == ("/dev/ttyACM0", 115200)
    _, text = run_files(tmp_path, "check")
    assert "SERIAL2_BAUD = 921 should be 115" in text     # Jetson and Cube bauds disagree


def test_connection_failure_is_reported(monkeypatch, tmp_path):
    def fail(config):
        raise run_flight.LinkTimeoutError("No autopilot heartbeat on /dev/ttyTHS1")
    monkeypatch.setattr(run_flight.Link, "connect", staticmethod(fail))
    assert run_flight.main(["--check-only", "--log-dir", str(tmp_path)]) == 1
    _, text = run_files(tmp_path, "check")
    assert "Could not connect to the Cube on /dev/ttyTHS1" in text


def test_unexpected_error_stops_only_the_jetson(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    closes = []
    vehicle.link.close = lambda: closes.append(1)

    def boom(link, config):
        raise ValueError("boom")
    monkeypatch.setattr(run_flight, "load_handover", boom)
    assert run_flight.main(["--check-only", "--log-dir", str(tmp_path)]) == 1
    _, text = run_files(tmp_path, "check")
    assert "Unexpected error" in text and "the FC keeps flying its mission" in text
    assert closes == [1]                                   # the link is still closed cleanly


def test_ctrl_c_during_a_flight_returns_130(vehicle, monkeypatch, tmp_path):
    hardware(vehicle, monkeypatch)
    monkeypatch.setattr(run_flight, "HandoverConfig",
                        lambda **kw: HandoverConfig(**dict(FAST, **kw)))
    camera = FakeCamera(stop_after=3)
    fake_camera(monkeypatch, camera)

    def pilot():
        time.sleep(0.3)
        vehicle.armed, vehicle.mode, vehicle.seq = True, "AUTO", 5

    threading.Thread(target=pilot, daemon=True).start()
    assert run_flight.main(["--log-dir", str(tmp_path)]) == 130
    _, text = run_files(tmp_path, "flight")
    assert "Interrupted; the FC keeps flying its mission" in text
    assert camera.closed


def test_open_camera_uses_the_configured_settings(monkeypatch):
    captured = {}
    monkeypatch.setattr(camera_module, "VisionPipeline",
                        lambda **kw: captured.update(kw) or FakeCamera())
    run_flight.open_camera(HandoverConfig(camera_index="/dev/video2"))
    assert captured == dict(camera_index="/dev/video2", target_type="red_bullseye",
                            width=1920, height=1080, fourcc="MJPG")


@pytest.mark.parametrize("value, expected", [("0", 0), ("2", 2), ("/dev/video1", "/dev/video1")])
def test_camera_argument(value, expected):
    assert run_flight._camera_arg(value) == expected


def test_wait_for_disarm_tells_a_ground_disarm_from_a_flight(vehicle):
    vehicle.alt_m = 0.0
    vehicle.armed = True                         # armed on the ground...
    time.sleep(0.1)                              # (published by the next tick)
    later_disarm = threading.Timer(0.5, lambda: setattr(vehicle, "armed", False))
    later_disarm.start()
    assert run_flight.wait_for_disarm(vehicle.link) is False    # ...and disarmed there

    def flight():
        time.sleep(0.3)
        vehicle.armed, vehicle.alt_m = True, 10.0
        time.sleep(1.0)
        vehicle.alt_m, vehicle.armed = 0.0, False

    vehicle.armed = True
    time.sleep(0.1)
    threading.Thread(target=flight, daemon=True).start()
    assert run_flight.wait_for_disarm(vehicle.link) is True


def test_wait_for_arm_returns_once_armed(vehicle):
    threading.Timer(0.4, lambda: setattr(vehicle, "armed", True)).start()
    start = time.monotonic()
    run_flight.wait_for_arm(vehicle.link)
    assert 0.3 < time.monotonic() - start < 2.0
    assert vehicle.link.calls == []              # sends nothing while waiting


def log_text(log_dir):
    """!
    @brief The text of the (single) run log in a folder so far, or "" before it exists.
    @param log_dir  The log folder.
    @return The log text.
    """
    logs = glob.glob(os.path.join(str(log_dir), "*.log"))
    return open(logs[0]).read() if logs else ""


def test_mission_uploaded_after_start_is_used(vehicle, monkeypatch, tmp_path):
    """Started before the mission was uploaded: it re-reads the mission when the vehicle arms."""
    hardware(vehicle, monkeypatch)
    monkeypatch.setattr(run_flight, "HandoverConfig",
                        lambda **kw: HandoverConfig(**dict(FAST, **kw)))
    load(vehicle, [it for it in good_mission() if it.command != mavlink.MAV_CMD_NAV_GUIDED_ENABLE])
    fake_camera(monkeypatch, FakeCamera())

    def pilot():
        while "Waiting for the vehicle to arm" not in log_text(tmp_path):
            time.sleep(0.05)                       # the Jetson is READY
        load(vehicle, good_mission())              # re-uploaded in Mission Planner
        vehicle.armed, vehicle.mode, vehicle.alt_m, vehicle.seq = True, "AUTO", 7.62, 5
        while vehicle.seq != 8:                    # until the Jetson hands back
            time.sleep(0.05)
        time.sleep(1.0)
        vehicle.armed = False

    threading.Thread(target=pilot, daemon=True).start()
    assert run_flight.main(["--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "flight")
    assert "No NAV_GUIDED_ENABLE" in text                       # at start...
    assert "Re-reading the mission the FC is about to fly" in text
    assert "RUN SUMMARY: handover locked, release confirmed" in text   # ...found at arming


def test_ground_disarm_rereads_the_mission_at_the_next_arming(vehicle, monkeypatch, tmp_path):
    """Arm, disarm on the ground, fix the mission, arm again: the fixed mission is flown."""
    hardware(vehicle, monkeypatch)
    monkeypatch.setattr(run_flight, "HandoverConfig",
                        lambda **kw: HandoverConfig(**dict(FAST, **kw)))
    no_release = [it for it in good_mission() if it.command != mavlink.MAV_CMD_DO_SET_SERVO]
    load(vehicle, no_release)
    fake_camera(monkeypatch, FakeCamera())
    vehicle.alt_m = 0.0                            # on the ground

    def pilot():
        while "Waiting for the vehicle to arm" not in log_text(tmp_path):
            time.sleep(0.05)                       # the Jetson is READY
        vehicle.armed = True                       # first arming: mission without a release
        time.sleep(0.6)
        vehicle.armed = False                      # DISARM_DELAY on the ground
        load(vehicle, good_mission())              # fixed and re-uploaded
        time.sleep(0.6)
        vehicle.armed, vehicle.mode, vehicle.alt_m, vehicle.seq = True, "AUTO", 7.62, 5
        while vehicle.seq != 8:
            time.sleep(0.05)
        time.sleep(1.0)
        vehicle.armed = False

    threading.Thread(target=pilot, daemon=True).start()
    assert run_flight.main(["--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "flight")
    assert text.count("Re-reading the mission the FC is about to fly") == 2
    assert "disarmed on the ground before the handover" in text
    assert "RUN SUMMARY: handover locked, release confirmed" in text


@pytest.mark.parametrize("outcome, released, expected", [
    ("locked", True, "handover locked, release confirmed"),
    ("locked", False, "handover locked, release not confirmed"),
    ("locked", None, "handover locked, release not attempted"),
    ("gave_up", None, "handover gave_up, release not attempted"),
    (None, None, "handover never started, release not attempted"),
])
def test_run_summary(outcome, released, expected):
    assert run_flight._summary(outcome, released, 12) == (
        "RUN SUMMARY: %s, 12 handover ticks recorded" % expected)


@pytest.mark.parametrize("device, sitl, refused", [
    ("/dev/ttyTHS1", False, False), ("tcp:127.0.0.1:5763", False, True),
    ("tcp:127.0.0.1:5763", True, False), ("/dev/ttyACM0", True, True),
    ("udpin:0.0.0.0:14550", True, False)])
def test_wrong_device(device, sitl, refused):
    assert (run_flight._wrong_device(device, sitl) is not None) == refused


def test_target_detector_interface():
    """What a YOLO detector has to implement."""
    detector = TargetDetector()
    with pytest.raises(NotImplementedError):
        detector.detect()
    with pytest.raises(NotImplementedError):
        detector.wait_for_frame(0.1)
    detector.close()


# --- files for the real Cube and Jetson ------------------------------------------------

import shutil  # noqa: E402
import subprocess  # noqa: E402


def test_cube_param_file_passes_the_setup_check(vehicle):
    """Loading cube_jetson.param in Mission Planner gives a Cube --check-only is happy with."""
    values = {}
    for line in (PACKAGE / "cube_jetson.param").read_text().split("\n"):
        line = line.split("#")[0].strip()
        if line:
            name, value = line.split(",")
            values[name] = float(value)
    assert {"SERIAL2_BAUD", "BRD_SER2_RTSCTS", "SERVO7_FUNCTION", "SYSID_MYGCS"} <= set(values)
    vehicle.params = values
    assert run_flight.log_fc_setup(vehicle.link, HandoverConfig()) == []


@pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")
def test_fly_script_is_valid_bash_and_executable():
    script = PACKAGE / "fly.sh"
    assert subprocess.run(["bash", "-n", str(script)]).returncode == 0
    assert os.access(str(script), os.X_OK)
    assert "mission_controller/run_flight.py" in script.read_text()
