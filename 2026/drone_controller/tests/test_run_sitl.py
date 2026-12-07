"""Whole SITL sessions through drone_controller/run_sitl.py, against the simulated vehicle."""

import re
import threading
import time
from pathlib import Path

import pytest

from drone_controller import run_sitl, sitl_config
from drone_controller.sim_detector import SimTargetDetector
from mission_controller import run_flight
from mission_controller.config.flight_params import HandoverConfig

from link_fakes import FakeLink, NavGuidedVehicle
from test_mission_check import good_mission, release
from test_run_flight import FAST, FakeCamera, csv_rows, fake_camera, hardware, load, run_files

## The drone_controller folder.
PACKAGE = Path(__file__).resolve().parents[1]
## Simulated target 1.5 m north of where the vehicle starts.
TARGET = "%.7f,-118.15" % (35.05 + 1.5 / 111319.5)   # 1.5 m north of where the vehicle starts


@pytest.fixture
def vehicle(background):
    """!
    @brief Fixture: a simulated SITL vehicle on the ground, mission on item 1.
    """
    sim = NavGuidedVehicle(FakeLink(device=sitl_config.SITL_DEVICE), guided_seq=5, start_seq=1)
    sim.mode = "STABILIZE"
    sim.armed = False
    background(sim.tick, period_s=0.02)
    time.sleep(0.05)
    return sim


@pytest.fixture
def sitl(vehicle, monkeypatch):
    """The simulated SITL vehicle with a mission, a working camera and fast guidance settings."""
    hardware(vehicle, monkeypatch)
    monkeypatch.setattr(run_flight, "HandoverConfig",
                        lambda **kw: HandoverConfig(**dict(FAST, **kw)))
    camera = FakeCamera()
    fake_camera(monkeypatch, camera)
    vehicle.camera = camera
    return vehicle


def fly(vehicle, until_seq):
    """Mission Planner's part: AUTO to the handover, then the rest of the mission once handed back."""
    def pilot_and_fc():
        time.sleep(0.5)
        vehicle.armed, vehicle.mode, vehicle.alt_m = True, "AUTO", 7.62
        vehicle.seq = 5                           # AUTO reaches NAV_GUIDED_ENABLE
        while vehicle.seq != until_seq:           # until the Jetson hands back
            time.sleep(0.05)
        time.sleep(1.5)
        vehicle.armed = False                     # rest of the mission, landed

    threading.Thread(target=pilot_and_fc, daemon=True).start()


def test_lock_and_release(sitl, tmp_path):
    fly(sitl, until_seq=8)
    assert run_sitl.main(["--target", TARGET, "--log-dir", str(tmp_path)]) == 0

    stem, text = run_files(tmp_path, "sitl")
    for expected in ("SITL run", "Camera OK: frames are 1920x1080",
                     "Camera checked and closed: SITL uses the simulated target",
                     "SITL: simulated target at", "READY", "Handover started", "Locked: within",
                     "Handing back to the FC at item 7", "Handover outcome: locked",
                     "FC released the payload: servo7_raw 1100 -> 1900 us",
                     "Mode STABILIZE -> AUTO", "Mission item 5 -> 8", "ARMED", "DISARMED",
                     "RUN SUMMARY: handover locked, release confirmed"):
        assert expected in text, expected
    assert sitl.camera.closed                    # checked, then closed: never used for guidance
    assert sitl.camera.calls == 0
    ticks = csv_rows(stem + "_handover.csv")
    assert ticks[0]["phase"] == "ALIGN" and float(ticks[0]["fwd_m"]) > 1.0
    assert ticks[-1]["phase"] == "locked"
    telemetry = csv_rows(stem + "_telemetry.csv")
    assert {"STABILIZE", "AUTO"} <= {r["mode"] for r in telemetry}
    assert telemetry[-1]["release_servo_us"] == "1900"


def test_lost_lock_skips_the_release(sitl, tmp_path):
    fly(sitl, until_seq=8)
    assert run_sitl.main(["--target", TARGET, "--hide-after", "0.2", "--name", "lost",
                          "--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "lost")
    assert "Handing back to the FC at item 8 (release skipped)" in text
    assert "RUN SUMMARY: handover gave_up, release not attempted" in text
    assert sitl.servos == {}


def test_check_only_skips_the_camera(sitl, tmp_path):
    assert run_sitl.main(["--check-only", "--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "sitl-check")
    assert "CHECK DONE" in text and "FC param SERIAL2_BAUD = 921" in text
    assert not sitl.camera.closed and "Camera" not in text


def test_no_camera_stops_the_run(sitl, monkeypatch, tmp_path):
    camera = FakeCamera(size=None)
    fake_camera(monkeypatch, camera)
    assert run_sitl.main(["--log-dir", str(tmp_path)]) == 1
    _, text = run_files(tmp_path, "sitl")
    assert "CAMERA FAILED: camera 0 gave no frame" in text
    assert camera.closed
    assert not any(c.method == "set_position_target_local_ned_send" for c in sitl.link.calls)


def test_refuses_a_serial_link_before_connecting(monkeypatch, tmp_path):
    """SITL only: the Cube goes through mission_controller, and its port is never opened."""
    connects = []
    monkeypatch.setattr(run_flight.Link, "connect", staticmethod(lambda config: connects.append(1)))
    assert run_sitl.main(["--device", "/dev/ttyTHS1", "--log-dir", str(tmp_path)]) == 1
    _, text = run_files(tmp_path, "sitl")
    assert "drone_controller is for SITL over the network" in text
    assert connects == []


def test_refuses_to_run_off_the_jetson(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(run_flight, "on_jetson", lambda: False)
    assert run_sitl.main(["--log-dir", str(tmp_path / "logs")]) == 2
    assert "runs on the Jetson only" in capsys.readouterr().err


def test_defaults_to_sitl_serial2():
    assert sitl_config.SITL_DEVICE == "tcp:127.0.0.1:5763"   # SITL's SERIAL2, like TELEM2


@pytest.mark.parametrize("argv", [["--target", "35.0"], ["--target", "a,b"],
                                  ["--hide-after", "0"], ["--bench"]])
def test_argument_validation(argv):
    with pytest.raises(SystemExit):
        run_sitl.main(argv)


def test_reuses_mission_controller():
    """One copy of the flight code: drone_controller adds only SITL glue."""
    names = sorted(p.relative_to(PACKAGE).as_posix() for p in PACKAGE.rglob("*.py")
                   if not p.relative_to(PACKAGE).as_posix().startswith("tests/"))
    assert names == ["__init__.py", "run_sitl.py", "sim_detector.py", "sitl_config.py"]
    text = "\n".join((PACKAGE / n).read_text() for n in names)
    for word in ("mavlink_connection", "recv_match", "mission_count_send", "mission_item_int_send",
                 "MAV_CMD_COMPONENT_ARM_DISARM", "MAV_CMD_NAV_TAKEOFF", "MAV_CMD_DO_SET_MODE"):
        assert word not in text
    assert not re.search(r"^\s*(from|import)\s+\S*competition", text, re.M)


# --- more SITL sessions ---------------------------------------------------------------


def test_release_is_confirmed_at_the_missions_pwm(sitl, tmp_path):
    """The release is checked against the mission's DO_SET_SERVO, not a hard-coded PWM."""
    items = good_mission()
    items[7] = release(pwm=1800)
    load(sitl, items)
    sitl.release = (7, 1800)
    fly(sitl, until_seq=8)
    assert run_sitl.main(["--target", TARGET, "--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "sitl")
    assert "not the expected 1900 us" in text                 # warned about...
    assert "FC released the payload: servo7_raw 1100 -> 1800 us" in text   # ...and confirmed
    assert "RUN SUMMARY: handover locked, release confirmed" in text


def test_lock_without_a_release_item_does_not_wait_for_one(sitl, tmp_path):
    items = good_mission()
    del items[7]                                  # no DO_SET_SERVO: resume is now item 7
    load(sitl, items)
    sitl.release_seq, sitl.resume_seq = 99, 7
    fly(sitl, until_seq=7)
    assert run_sitl.main(["--target", TARGET, "--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "sitl")
    assert "Handing back to the FC at item 7 (no release item in the mission" in text
    assert "RUN SUMMARY: handover locked, release not attempted" in text
    assert "Release not seen" not in text and sitl.servos == {}


def test_pilot_takeover_mid_handover(sitl, tmp_path):
    far = "%.7f,-118.15" % (35.05 + 2.5 / 111319.5)   # takes > 1 s to centre

    def pilot():
        time.sleep(0.5)
        sitl.armed, sitl.mode, sitl.alt_m, sitl.seq = True, "AUTO", 7.62, 5
        time.sleep(0.6)
        sitl.mode = "LOITER"                      # the pilot takes over
        time.sleep(0.8)
        sitl.armed = False

    threading.Thread(target=pilot, daemon=True).start()
    assert run_sitl.main(["--target", far, "--log-dir", str(tmp_path)]) == 0
    _, text = run_files(tmp_path, "sitl")
    assert "Stopping guidance: pilot_takeover" in text
    assert "RUN SUMMARY: handover pilot_takeover, release not attempted" in text
    assert sitl.servos == {} and not sitl.link.calls_to("command_long_send")


def test_device_and_camera_options(sitl, monkeypatch, tmp_path):
    configs = []
    monkeypatch.setattr(run_flight.Link, "connect",
                        staticmethod(lambda config: configs.append(config) or sitl.link))
    assert run_sitl.main(["--check-only", "--device", "tcp:127.0.0.1:5762", "--camera", "2",
                          "--log-dir", str(tmp_path)]) == 0
    assert configs[0].device == "tcp:127.0.0.1:5762"
    _, text = run_files(tmp_path, "sitl-check")
    assert "camera_index=2" in text


def test_simulated_frames_match_the_real_camera(sitl, tmp_path):
    fly(sitl, until_seq=8)
    assert run_sitl.main(["--target", TARGET, "--log-dir", str(tmp_path)]) == 0
    stem, _ = run_files(tmp_path, "sitl")
    ticks = [t for t in csv_rows(stem + "_handover.csv") if t["frame_w_px"]]
    assert ticks and {(t["frame_w_px"], t["frame_h_px"]) for t in ticks} == {("1920", "1080")}


def test_sim_target_detector_checks_then_closes_the_camera(sitl):
    camera = sitl.camera
    make = run_sitl.sim_target_detector((35.05, -118.15), hide_after_s=2.0)
    detector = make(sitl.link, HandoverConfig())
    assert isinstance(detector, SimTargetDetector)
    assert camera.closed and camera.calls == 0
    assert (detector.width_px, detector.height_px, detector.hide_after_s) == (1920, 1080, 2.0)
    assert detector.wait_for_frame(0.1) == (1920, 1080)
