"""!
@file
@brief Mission download and finding the handover items (and warnings about their layout).
"""

import pytest

from mission_controller.vehicle.mission import (
    MissionItem, download_items, find_handover)
from mission_controller.vehicle.dialect import mavlink

from link_fakes import FakeLink, MissionSim

## Altitudes relative to home.
REL = mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
## The drop altitude, metres.
DROP_ALT = 7.62
## The release servo and PWM.
SERVO, PWM = 7, 1900


def wp(lat, lon, alt):
    """!
    @brief A NAV_WAYPOINT item.
    """
    return MissionItem(mavlink.MAV_CMD_NAV_WAYPOINT, REL, lat_deg=lat, lon_deg=lon, alt_m=alt)


def limits(timeout=120.0, alt_min=5.0, alt_max=12.0, horiz=25.0):
    """!
    @brief A DO_GUIDED_LIMITS item.
    """
    return MissionItem(mavlink.MAV_CMD_DO_GUIDED_LIMITS, 0, timeout, alt_min, alt_max, horiz)


def enable(on=1.0):
    """!
    @brief A NAV_GUIDED_ENABLE item (param1 = `on`).
    """
    return MissionItem(mavlink.MAV_CMD_NAV_GUIDED_ENABLE, 0, on)


def jump(target=8, repeat=-1.0):
    """!
    @brief A DO_JUMP item (the guard).
    """
    return MissionItem(mavlink.MAV_CMD_DO_JUMP, 0, float(target), repeat)


def release(channel=SERVO, pwm=PWM):
    """!
    @brief A DO_SET_SERVO item (the release).
    """
    return MissionItem(mavlink.MAV_CMD_DO_SET_SERVO, 0, float(channel), float(pwm))


def good_mission():
    """!
    @brief The team's mission layout: handover at 5, guard 6, release 7, resume 8.
    @return The items.
    """
    return [
        wp(35.0605, -118.156, 0.0),          # 0 home
        MissionItem(mavlink.MAV_CMD_NAV_TAKEOFF, REL, alt_m=15.0),
        wp(35.0610, -118.1570, 15.0),        # 2 transit, above the target
        wp(35.0610, -118.1570, DROP_ALT),    # 3 FC descends to the drop altitude
        limits(),                             # 4
        enable(),                             # 5 Jetson centres
        jump(),                               # 6 guard: FC fallback jumps to 8
        release(),                            # 7 FC releases (only via the Jetson's hand-back)
        wp(35.0620, -118.1555, 20.0),        # 8 resume
        MissionItem(mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, REL),
    ]


def find(items):
    """!
    @brief find_handover() on servo 7, which must find a plan.
    @param items  The mission.
    @return The plan.
    """
    plan = find_handover(items, SERVO)
    assert plan is not None
    return plan


def test_good_mission():
    plan = find(good_mission())
    assert (plan.guided_seq, plan.release_seq, plan.resume_seq) == (5, 7, 8)


def test_disable_items_are_not_handovers():
    items = good_mission()
    items.insert(5, enable(on=0.0))
    assert find(items).guided_seq == 6


@pytest.mark.parametrize("mutate", [
    lambda m: m.pop(4),                                   # no DO_GUIDED_LIMITS
    lambda m: m.__setitem__(4, limits(timeout=0, alt_min=0, alt_max=7.0, horiz=0)),
    lambda m: m.pop(6),                                   # no guard
    lambda m: m.__setitem__(6, jump(target=9, repeat=1.0)),
    lambda m: m.__setitem__(7, release(pwm=1100)),
    lambda m: m.__setitem__(3, wp(35.0610, -118.1570, 15.0)),
])
def test_layout_is_not_validated(mutate):
    """Mission Planner checks the mission; the Jetson only needs to find the handover."""
    items = good_mission()
    mutate(items)
    plan = find(items)
    enable_seq = next(i for i, it in enumerate(items)
                      if it.command == mavlink.MAV_CMD_NAV_GUIDED_ENABLE)
    assert plan is not None and plan.guided_seq == enable_seq and plan.release_seq is not None


def test_release_and_guard_in_either_order():
    items = good_mission()
    items[6], items[7] = items[7], items[6]
    assert (find(items).release_seq, find(items).resume_seq) == (6, 8)


@pytest.mark.parametrize("mutate", [lambda m: m.pop(7),
                                    lambda m: m.__setitem__(7, release(channel=6))])
def test_no_release_item(mutate):
    items = good_mission()
    mutate(items)
    plan = find(items)
    assert plan.release_seq is None and plan.resume_seq == (7 if len(items) == 9 else 8)


def test_first_handover_is_used():
    items = good_mission()
    items.insert(9, enable())
    assert find(items).guided_seq == 5


@pytest.mark.parametrize("mutate", [lambda m: m.pop(5),
                                    lambda m: m.__delitem__(slice(8, None))])
def test_no_handover(mutate):
    items = good_mission()
    mutate(items)
    assert find_handover(items, SERVO) is None


def stored(items):
    """!
    @brief Mission items as MissionSim stores them.
    @param items  MissionItem list.
    @return Item tuples.
    """
    return [(it.frame, it.command, it.param1, it.param2, it.param3, it.param4,
             int(it.lat_deg * 1e7), int(it.lon_deg * 1e7), it.alt_m, 1) for it in items]


def test_download_then_find():
    link = FakeLink()
    sim = MissionSim(link)
    sim.stored[0] = stored(good_mission())
    items = download_items(link)
    assert len(items) == 10
    assert find(items).release_seq == 7
    assert not link.calls_to("mission_count_send")       # read-only: nothing uploaded
    assert not link.calls_to("mission_item_int_send")


# --- release PWM and guard warnings ---------------------------------------------------

## Text of the warning about an FC fallback dropping without a lock.
NO_LOCK_WARNING = "RELEASE WITHOUT A LOCK"


def warnings_from(caplog, items, **kwargs):
    """!
    @brief Runs find_handover() and collects its warnings.
    @param caplog  pytest's caplog.
    @param items   The mission.
    @param kwargs  Extra find_handover() arguments.
    @return `(plan, warning texts)`.
    """
    caplog.clear()
    with caplog.at_level("WARNING", logger="mission_controller.vehicle.mission"):
        plan = find_handover(items, SERVO, **kwargs)
    return plan, [r.getMessage() for r in caplog.records if r.levelname == "WARNING"]


def test_plan_carries_the_missions_release_pwm():
    assert find(good_mission()).release_pwm_us == PWM
    items = good_mission()
    items[7] = release(pwm=1750)
    assert find(items).release_pwm_us == 1750


def test_plan_without_release_has_no_pwm():
    items = good_mission()
    items.pop(7)
    assert find(items).release_pwm_us is None


def test_good_mission_has_no_warnings(caplog):
    _, warnings = warnings_from(caplog, good_mission(), expected_pwm_us=PWM)
    assert warnings == []


def test_release_pwm_different_from_the_config_warns(caplog):
    items = good_mission()
    items[7] = release(pwm=1500)
    plan, warnings = warnings_from(caplog, items, expected_pwm_us=PWM)
    assert plan is not None and plan.release_pwm_us == 1500      # still used, never refused
    assert any("1500 us, not the expected 1900 us" in w for w in warnings)


@pytest.mark.parametrize("problem, mutate", [
    ("no guard DO_JUMP", lambda m: m.pop(6)),
    ("comes after the release", lambda m: m.__setitem__(slice(6, 8), [release(), jump()])),
    ("not past the release", lambda m: m.__setitem__(6, jump(target=7))),
    ("not past the release", lambda m: m.__setitem__(6, jump(target=5))),
    ("repeats 0 times", lambda m: m.__setitem__(6, jump(repeat=0.0))),
])
def test_guard_that_would_let_the_fc_release_warns(caplog, problem, mutate):
    """An FC fallback runs the items after NAV_GUIDED_ENABLE in order: the guard must skip the release."""
    items = good_mission()
    mutate(items)
    plan, warnings = warnings_from(caplog, items)
    assert plan is not None and plan.release_seq is not None     # warned, not refused
    assert any(NO_LOCK_WARNING in w for w in warnings), warnings
    assert any(problem in w for w in warnings), warnings


@pytest.mark.parametrize("target, repeat", [(8, -1.0), (8, 1.0), (9, -1.0)])
def test_guard_jumping_past_the_release_is_fine(caplog, target, repeat):
    items = good_mission()
    items[6] = jump(target=target, repeat=repeat)
    _, warnings = warnings_from(caplog, items)
    assert not any(NO_LOCK_WARNING in w for w in warnings)


def test_no_release_item_needs_no_guard(caplog):
    items = good_mission()
    del items[6:8]                                    # no guard, no release
    plan, warnings = warnings_from(caplog, items)
    assert plan is not None and plan.release_seq is None
    assert not any(NO_LOCK_WARNING in w for w in warnings)
