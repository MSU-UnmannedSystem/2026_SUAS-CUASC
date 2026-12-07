"""!
@file
@brief The SITL setup files agree: missions, SITL parameters, start script and sitl_config.
"""

import math
import os
import shutil
import subprocess
from pathlib import Path

import pytest

from drone_controller import sitl_config
from mission_controller import run_flight
from mission_controller.config.flight_params import HandoverConfig
from mission_controller.vehicle.dialect import mavlink
from mission_controller.vehicle.mission import MissionItem, find_handover

from link_fakes import FakeLink, NavGuidedVehicle

## The drone_controller folder.
PACKAGE = Path(__file__).resolve().parents[1]
## The missions with a Jetson handover, in drone_controller/missions/.
HANDOVER_MISSIONS = ["handover_test.waypoints", "handover_fallback_test.waypoints"]
## Metres per degree of latitude.
M_PER_DEG = 111319.5


def read_waypoints(name):
    """!
    @brief Reads a Mission Planner .waypoints file (QGC WPL 110).
    @param name  File name in drone_controller/missions/.
    @return The items in seq order (seq 0 = home).
    """
    lines = (PACKAGE / "missions" / name).read_text().split("\n")
    assert lines[0].startswith("QGC WPL 110")
    items = []
    for seq, line in enumerate(l for l in lines[1:] if l.strip()):
        f = line.split("\t")
        assert int(f[0]) == seq
        items.append(MissionItem(int(f[3]), int(f[2]), *(float(v) for v in f[4:11]),
                                 autocontinue=int(f[11])))
    return items


def distance_m(lat1, lon1, lat2, lon2):
    """!
    @brief Flat-earth distance between two nearby points.
    @return Metres.
    """
    north = (lat2 - lat1) * M_PER_DEG
    east = (lon2 - lon1) * M_PER_DEG * math.cos(math.radians(lat1))
    return math.hypot(north, east)


def read_parm(path):
    """!
    @brief Reads an ArduPilot .parm file ("NAME VALUE" or "NAME,VALUE" lines, # comments).
    @param path  The file.
    @return Name -> value.
    """
    values = {}
    for line in Path(path).read_text().split("\n"):
        line = line.split("#")[0].strip()
        if line:
            name, value = line.replace(",", " ").split()[:2]
            values[name] = float(value)
    return values


@pytest.mark.parametrize("name", HANDOVER_MISSIONS)
def test_mission_has_a_guarded_handover(name, caplog):
    config = HandoverConfig()
    with caplog.at_level("WARNING"):
        plan = find_handover(read_waypoints(name), config.servo_channel,
                             config.servo_release_pwm_us)
    assert plan is not None and plan.release_seq is not None
    assert plan.release_pwm_us == config.servo_release_pwm_us
    assert [r.getMessage() for r in caplog.records if r.levelname == "WARNING"] == []


@pytest.mark.parametrize("name", HANDOVER_MISSIONS)
def test_mission_brings_the_drone_down_over_the_target(name):
    items = read_waypoints(name)
    plan = find_handover(items, HandoverConfig().servo_channel)
    assert plan is not None
    last_nav = next(it for it in reversed(items[:plan.guided_seq])
                    if it.command == mavlink.MAV_CMD_NAV_WAYPOINT)
    config = HandoverConfig()
    assert abs(last_nav.alt_m - config.drop_alt_m) <= config.drop_alt_tolerance_m
    # The simulated target must be in the camera's view whatever the heading: within
    # the narrower half-extent (nose-to-tail, about 2.7 m at 7.62 m). It is a little
    # off the waypoint on purpose, so the Jetson has to centre.
    view_m = config.drop_alt_m * math.tan(math.radians(config.camera_vfov_deg) / 2.0)
    offset_m = distance_m(last_nav.lat_deg, last_nav.lon_deg,
                          sitl_config.TARGET_LAT, sitl_config.TARGET_LON)
    assert config.center_tolerance_m < offset_m < view_m


@pytest.mark.parametrize("name", HANDOVER_MISSIONS)
def test_mission_is_planned_from_the_sitl_home(name):
    home = read_waypoints(name)[0]
    lat, lon = (float(v) for v in sitl_config.SITL_HOME.split(",")[:2])
    assert distance_m(home.lat_deg, home.lon_deg, lat, lon) < 1.0


def test_fallback_mission_times_out_sooner():
    """The fallback test exercises the FC ending the handover itself (DO_GUIDED_LIMITS)."""
    def timeout(name):
        return next(it.param1 for it in read_waypoints(name)
                    if it.command == mavlink.MAV_CMD_DO_GUIDED_LIMITS)
    assert 0 < timeout("handover_fallback_test.waypoints") < timeout("handover_test.waypoints")


## The competition mission with the handover, and the course it was built from.
COMP_MISSION, COMP_SOURCE = "comp_handover.waypoints", "newcomp.waypoints"


def test_competition_mission_has_a_clean_guarded_handover(caplog):
    config = HandoverConfig()
    items = read_waypoints(COMP_MISSION)
    with caplog.at_level("WARNING"):
        plan = find_handover(items, config.servo_channel, config.servo_release_pwm_us)
    assert [r.getMessage() for r in caplog.records if r.levelname == "WARNING"] == []
    assert plan is not None and plan.release_pwm_us == config.servo_release_pwm_us
    limits = items[plan.guided_seq - 1]
    assert limits.command == mavlink.MAV_CMD_DO_GUIDED_LIMITS
    # A timeout, and min alt / max alt either side of the drop altitude.
    assert limits.param1 > 0 and limits.param2 < config.drop_alt_m < limits.param3


def test_competition_mission_drops_where_newcomp_landed_and_flies_its_course():
    items, source = read_waypoints(COMP_MISSION), read_waypoints(COMP_SOURCE)
    land = next(it for it in source if it.command == mavlink.MAV_CMD_NAV_LAND)
    plan = find_handover(items, HandoverConfig().servo_channel)
    assert plan is not None
    drop = items[plan.guided_seq - 2]
    assert drop.command == mavlink.MAV_CMD_NAV_WAYPOINT
    assert abs(drop.alt_m - HandoverConfig().drop_alt_m) < 0.01
    assert distance_m(drop.lat_deg, drop.lon_deg, land.lat_deg, land.lon_deg) < 0.01
    assert items[0] == source[0]
    # The course after newcomp's second takeoff is flown unchanged after the resume waypoint.
    takeoffs = [s for s, it in enumerate(source) if it.command == mavlink.MAV_CMD_NAV_TAKEOFF]
    course = source[takeoffs[1] + 1:]
    assert items[plan.resume_seq + 1:] == course


def test_sitl_parameters_pass_the_jetson_setup_check():
    """With jetson_sitl.parm loaded, SITL looks like a correctly set-up Cube."""
    vehicle = NavGuidedVehicle(FakeLink(device=sitl_config.SITL_DEVICE))
    vehicle.params = {"SERIAL2_OPTIONS": 0.0, "SYSID_MYGCS": 255.0}   # ArduPilot defaults
    vehicle.params.update(read_parm(PACKAGE / "sitl" / "jetson_sitl.parm"))
    assert run_flight.log_fc_setup(vehicle.link, HandoverConfig()) == []


def test_sitl_device_is_serial2():
    """SITL's SERIALn listens on TCP 5760 + n; the Jetson uses SERIAL2, like TELEM2."""
    script = (PACKAGE / "start_sitl.sh").read_text()
    assert "--serial2 tcp:3" in script                       # the Jetson's port
    assert "--serial0 tcp:0" in script                       # Mission Planner, no wait
    assert sitl_config.SITL_DEVICE == "tcp:127.0.0.1:%d" % (5760 + 3)
    assert HandoverConfig().fc_serial_port == 2


@pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")
def test_start_script_is_valid_bash():
    assert subprocess.run(["bash", "-n", str(PACKAGE / "start_sitl.sh")]).returncode == 0


@pytest.mark.skipif(os.path.exists("/etc/nv_tegra_release") or shutil.which("bash") is None,
                    reason="only off the Jetson")
def test_start_script_refuses_off_the_jetson():
    result = subprocess.run(["bash", str(PACKAGE / "start_sitl.sh")], capture_output=True,
                            text=True, timeout=30)
    assert result.returncode == 2
    assert "Jetson only" in result.stderr


@pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")
def test_one_command_launcher_is_valid_bash_and_executable():
    script = PACKAGE / "sitl_up.sh"
    assert subprocess.run(["bash", "-n", str(script)]).returncode == 0
    assert os.access(script, os.X_OK)


def test_one_command_launcher_waits_on_the_jetson_port():
    script = (PACKAGE / "sitl_up.sh").read_text()
    assert "PORT=%s" % sitl_config.SITL_DEVICE.rsplit(":", 1)[1] in script


@pytest.mark.skipif(os.path.exists("/etc/nv_tegra_release") or shutil.which("bash") is None,
                    reason="only off the Jetson")
def test_one_command_launcher_refuses_off_the_jetson():
    result = subprocess.run(["bash", str(PACKAGE / "sitl_up.sh"), "--wipe"],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 2
    assert "Jetson only" in result.stderr


@pytest.mark.skipif(shutil.which("bash") is None or shutil.which("ss") is None,
                    reason="needs bash and ss")
def test_one_command_launcher_gives_up_when_sitl_never_starts():
    if subprocess.run("ss -ltn | grep -q ':5763 '", shell=True).returncode == 0:
        pytest.skip("something is already listening on 5763")
    result = subprocess.run(["bash", str(PACKAGE / "sitl_up.sh"), "__runner"],
                            capture_output=True, text=True, timeout=30,
                            env=dict(os.environ, SITL_WAIT_S="1"))
    assert result.returncode == 1
    assert "didn't open port 5763" in result.stderr
