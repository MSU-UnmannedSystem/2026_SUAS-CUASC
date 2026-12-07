"""!
@file
@brief Read-only mission access: where the handover is in the loaded mission.

The mission is planned, checked and uploaded from Mission Planner, so the
Jetson never uploads it. It downloads the mission (MAVLink mission protocol)
only to find the items it hands back at: NAV_GUIDED_ENABLE, the release
DO_SET_SERVO, and the NAV item to resume at. Layout problems that would make
the FC drop the payload without a lock are warned about, never refused.
"""

import logging
import queue
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Sequence

from mission_controller.vehicle.commands import enum_name
from mission_controller.vehicle.dialect import mavlink
from mission_controller.vehicle.link import Link, Subscription

## Module logger.
logger = logging.getLogger(__name__)

## MAV_CMD ids below this are NAV commands (the mission's "path" items).
_NAV_CMD_LAST = mavlink.MAV_CMD_NAV_LAST


@dataclass
class MissionItem:
    """!
    @brief One mission/fence item, in degrees and metres.
    """

    ## MAV_CMD id, e.g. MAV_CMD_NAV_WAYPOINT.
    command: int
    ## MAV_FRAME id, e.g. MAV_FRAME_GLOBAL_RELATIVE_ALT_INT.
    frame: int
    ## Command-specific (NAV_WAYPOINT: hold time in s; DO_SET_SERVO: channel; DO_JUMP: target seq).
    param1: float = 0.0
    ## Command-specific (DO_SET_SERVO: PWM in us; DO_JUMP: repeat count, -1 = forever).
    param2: float = 0.0
    ## Command-specific.
    param3: float = 0.0
    ## Command-specific.
    param4: float = 0.0
    ## Latitude, degrees.
    lat_deg: float = 0.0
    ## Longitude, degrees.
    lon_deg: float = 0.0
    ## Altitude, metres, relative to `frame`.
    alt_m: float = 0.0
    ## 1 to continue to the next item automatically.
    autocontinue: int = 1


class MissionError(Exception):
    """!
    @brief The mission could not be downloaded.
    """


def _mission_type_kwargs(mission_type: int) -> Dict[str, int]:
    """!
    @brief Keyword arguments that select a mission type in the mission protocol.

    mission_type is a MAVLink2 extension field; it is omitted for plain
    missions so they also work on a MAVLink1 link.

    @param mission_type  MAV_MISSION_TYPE.
    @return `{}` for MAV_MISSION_TYPE_MISSION, else `{"mission_type": mission_type}`.
    """
    if mission_type == mavlink.MAV_MISSION_TYPE_MISSION:
        return {}
    return {"mission_type": mission_type}


def _for_us(link: Link, msg: Any, mission_type: int) -> bool:
    """!
    @brief Whether a mission-protocol message is a reply to this link.

    Mission Planner shares sysid 255; replies to it carry its compid (190), so
    the target component tells them apart.

    @param link          Connected link.
    @param msg           A MISSION_* message.
    @param mission_type  The mission type being transferred.
    @return True if `msg` is from our autopilot, for `mission_type`, addressed to us.
    """
    if msg.get_srcSystem() != link.target_system:
        return False
    if getattr(msg, "mission_type", 0) != mission_type:
        return False
    target = (getattr(msg, "target_system", 0), getattr(msg, "target_component", 0))
    return (target[0] in (0, link.source_system)
            and target[1] in (0, link.source_component))


def _request_until(link: Link, sub: Subscription, send: Callable[[], None],
                   accept: Callable[[Any], bool], mission_type: int, timeout_s: float,
                   retries: int, what: str) -> Any:
    """!
    @brief Sends a request and re-sends it until an accepted reply arrives.
    @param link          Connected link.
    @param sub           Open subscription to the mission replies.
    @param send          Sends (or re-sends) the request.
    @param accept        True for the reply being waited for.
    @param mission_type  The mission type being transferred.
    @param timeout_s     Wait per attempt, seconds.
    @param retries       Re-sends allowed.
    @param what          Name of the expected reply, for errors.
    @return The accepted message.
    @throws MissionError  No reply after `retries` re-sends, or the autopilot sent a MISSION_ACK.
    """
    send()
    resends_left = retries
    while True:
        try:
            msg = sub.get(timeout=timeout_s)
        except queue.Empty:
            if resends_left == 0:
                raise MissionError("No %s after %d re-send(s)" % (what, retries))
            resends_left -= 1
            send()
            continue
        if not _for_us(link, msg, mission_type):
            continue
        if msg.get_type() == "MISSION_ACK":
            raise MissionError("Autopilot aborted the download while waiting for %s: %s"
                               % (what, enum_name("MAV_MISSION_RESULT", msg.type)))
        if accept(msg):
            return msg


def download_items(
    link: Link,
    mission_type: int = mavlink.MAV_MISSION_TYPE_MISSION,
    timeout_s: float = 1.5,
    retries: int = 3,
) -> List[MissionItem]:
    """!
    @brief Reads back everything the autopilot stores for `mission_type`.
    @param link          Connected link.
    @param mission_type  MAV_MISSION_TYPE (MISSION, FENCE or RALLY).
    @param timeout_s     Seconds to wait for each reply before re-requesting.
    @param retries       Re-requests allowed per reply.
    @return Items in seq order (for a mission, seq 0 is the autopilot's home).
    @throws MissionError  No reply after `retries` re-requests, or an error MISSION_ACK.
    """
    mt = _mission_type_kwargs(mission_type)
    ts, tc = link.target_system, link.target_component
    with link.subscribe("MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ACK") as sub:
        count_msg = _request_until(
            link, sub, lambda: link.send("mission_request_list_send", ts, tc, **mt),
            lambda m: m.get_type() == "MISSION_COUNT", mission_type, timeout_s, retries,
            "MISSION_COUNT")
        items = []
        for seq in range(count_msg.count):
            msg = _request_until(
                link, sub, lambda s=seq: link.send("mission_request_int_send", ts, tc, s, **mt),
                lambda m, s=seq: m.get_type() == "MISSION_ITEM_INT" and m.seq == s,
                mission_type, timeout_s, retries, "MISSION_ITEM_INT %d" % seq)
            items.append(MissionItem(msg.command, msg.frame, msg.param1, msg.param2, msg.param3,
                                     msg.param4, msg.x / 1e7, msg.y / 1e7, msg.z,
                                     msg.autocontinue))
        link.send("mission_ack_send", ts, tc, mavlink.MAV_MISSION_ACCEPTED, **mt)
    logger.info("Downloaded %d %s item(s)", len(items),
                enum_name("MAV_MISSION_TYPE", mission_type))
    return items


@dataclass
class HandoverPlan:
    """!
    @brief Where the handover is in the loaded mission.
    """

    ## The NAV_GUIDED_ENABLE item; the Jetson may guide only while
    ## MISSION_CURRENT is this seq and the mode is AUTO.
    guided_seq: int
    ## The release DO_SET_SERVO after it. Handing back here makes the FC run it
    ## (release) and continue. None if the mission has none: a lock then hands
    ## back at resume_seq and nothing is released.
    release_seq: Optional[int]
    ## The first NAV item after the handover (and the release). Handing back
    ## here skips the release (lost lock).
    resume_seq: int
    ## The PWM the mission's release item sets, microseconds (None without one).
    ## The release is confirmed against this value.
    release_pwm_us: Optional[int] = None


def _is_nav(item: MissionItem) -> bool:
    """!
    @brief Whether an item is a NAV command (one the vehicle flies, vs a DO command).
    @param item  The mission item.
    @return True for NAV commands.
    """
    return item.command < _NAV_CMD_LAST


def _warn_about_guard(items: Sequence[MissionItem], guided_seq: int, jump_seq: Optional[int],
                      release_seq: int, resume_seq: int) -> None:
    """!
    @brief Warns when the guard DO_JUMP won't stop an FC fallback from releasing.

    If the FC ends the handover itself (DO_GUIDED_LIMITS timeout or limit, or
    the Jetson stops sending), it runs the items after NAV_GUIDED_ENABLE in
    order. The guard DO_JUMP must come first and jump past the release, or the
    payload is dropped without a lock.

    @param items        The mission.
    @param guided_seq   The NAV_GUIDED_ENABLE item.
    @param jump_seq     The first DO_JUMP between it and resume_seq (None if none).
    @param release_seq  The release DO_SET_SERVO.
    @param resume_seq   The NAV item after the handover.
    """
    problem = None
    if jump_seq is None:
        problem = "there is no guard DO_JUMP between NAV_GUIDED_ENABLE %d and the release %d" % (
            guided_seq, release_seq)
    elif jump_seq > release_seq:
        problem = "the guard DO_JUMP %d comes after the release %d" % (jump_seq, release_seq)
    else:
        target, repeat = int(items[jump_seq].param1), items[jump_seq].param2
        if target <= release_seq:
            problem = "the guard DO_JUMP %d jumps to item %d, not past the release %d" % (
                jump_seq, target, release_seq)
        elif repeat == 0:
            problem = "the guard DO_JUMP %d repeats 0 times (use -1)" % jump_seq
    if problem is not None:
        logger.warning("Mission: %s. If the FC ends the handover itself it will RELEASE "
                       "WITHOUT A LOCK. Fix it in Mission Planner: DO_JUMP to item %d, repeat "
                       "-1, right after NAV_GUIDED_ENABLE", problem, resume_seq)


def find_handover(items: Sequence[MissionItem], servo_channel: int,
                  expected_pwm_us: Optional[int] = None) -> Optional[HandoverPlan]:
    """!
    @brief Finds the handover items in a downloaded mission. Warns about, never refuses, its layout.

    Expected layout (built in Mission Planner):
    @verbatim
    ... NAV waypoint(s) taking the FC to the target and down to the drop altitude
    DO_GUIDED_LIMITS     timeout, min alt, max alt, max horizontal distance
    NAV_GUIDED_ENABLE    param1 = 1   (the Jetson centres here)
    DO_JUMP              to the resume waypoint, repeat -1   (guard)
    DO_SET_SERVO         servo_channel, release PWM   (the FC releases)
    NAV ...              rest of the mission (the resume waypoint)
    @endverbatim

    Only the first NAV_GUIDED_ENABLE (param1 = 1) is used. The release is the
    first DO_SET_SERVO on `servo_channel` between it and the next NAV item.

    @param items            The mission as downloaded (seq 0 = home).
    @param servo_channel    Release servo output.
    @param expected_pwm_us  Release PWM the team expects; a different one in the
                            mission is warned about (None = don't check).
    @return The handover plan, or None if the mission has no NAV_GUIDED_ENABLE or
            no NAV item after it to hand back at (the Jetson then never guides).
    """
    guided_seq = next((seq for seq, it in enumerate(items)
                       if it.command == mavlink.MAV_CMD_NAV_GUIDED_ENABLE and it.param1 > 0.5),
                      None)
    if guided_seq is None:
        logger.warning("No NAV_GUIDED_ENABLE (param1=1) in the mission: the Jetson won't guide "
                       "this flight")
        return None
    resume_seq = next((s for s in range(guided_seq + 1, len(items)) if _is_nav(items[s])), None)
    if resume_seq is None:
        logger.warning("No NAV item after NAV_GUIDED_ENABLE (seq %d) to hand back at: the Jetson "
                       "won't guide this flight", guided_seq)
        return None
    release_seq = next((s for s in range(guided_seq + 1, resume_seq)
                        if items[s].command == mavlink.MAV_CMD_DO_SET_SERVO
                        and int(items[s].param1) == servo_channel), None)
    jump_seq = next((s for s in range(guided_seq + 1, resume_seq)
                     if items[s].command == mavlink.MAV_CMD_DO_JUMP), None)
    release_pwm_us = None
    if release_seq is None:
        logger.warning("No DO_SET_SERVO on servo %d after NAV_GUIDED_ENABLE (seq %d): a lock "
                       "hands back at item %d and nothing is released", servo_channel,
                       guided_seq, resume_seq)
        release_text = "no release"
    else:
        release_pwm_us = int(items[release_seq].param2)
        release_text = "release %d (servo %d, PWM %d)" % (release_seq, servo_channel,
                                                          release_pwm_us)
        _warn_about_guard(items, guided_seq, jump_seq, release_seq, resume_seq)
        if expected_pwm_us is not None and release_pwm_us != expected_pwm_us:
            logger.warning("Mission release sets servo %d to %d us, not the expected %d us",
                           servo_channel, release_pwm_us, expected_pwm_us)
    logger.info("Handover: NAV_GUIDED_ENABLE %d -> %s -> %s -> resume %d", guided_seq,
                "no guard DO_JUMP" if jump_seq is None else "guard DO_JUMP %d" % jump_seq,
                release_text, resume_seq)
    return HandoverPlan(guided_seq, release_seq, resume_seq, release_pwm_us)
