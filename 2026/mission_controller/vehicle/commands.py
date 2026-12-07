"""!
@file
@brief Vehicle commands and state reads for the flight-time mission controller.

On a real flight the pilot / Mission Planner arms, takes off and runs AUTO,
and the FC fires the release from the mission, so the Jetson never arms,
takes off, changes mode or moves a servo. It only sends velocity setpoints
during a NAV_GUIDED_ENABLE handover and one DO_SET_MISSION_CURRENT to hand
back, and reads state. Nothing here touches the pymavlink connection.
"""

import logging
import math
import queue
import time
from typing import List, Optional, Sequence

from pymavlink import mavutil

from mission_controller.vehicle.dialect import mavlink
from mission_controller.vehicle.link import Link, Subscription

## Module logger.
logger = logging.getLogger(__name__)

## Polling period while waiting for a state change, seconds.
_POLL_INTERVAL_S = 0.05
## How long trailing STATUSTEXTs are collected after a rejection, seconds.
_STATUSTEXT_DRAIN_S = 0.1

## MAV_RESULTs that mean the autopilot refused the command (not retried).
_REJECTED_RESULTS = (
    mavlink.MAV_RESULT_DENIED,
    mavlink.MAV_RESULT_FAILED,
    mavlink.MAV_RESULT_UNSUPPORTED,
    mavlink.MAV_RESULT_TEMPORARILY_REJECTED,
)

## SET_POSITION_TARGET_LOCAL_NED type_mask: use vx/vy/vz and yaw rate; ignore
## position, acceleration and yaw.
VELOCITY_TYPE_MASK = 0b010111000111


def enum_name(enum: str, value: int) -> str:
    """!
    @brief Names a MAVLink enum value for logs.
    @param enum   Enum name, e.g. `"MAV_CMD"`.
    @param value  The value.
    @return e.g. `"MAV_CMD_DO_SET_SERVO"`, or `"MAV_CMD(12345)"` if unknown.
    """
    entry = mavlink.enums.get(enum, {}).get(value)
    return entry.name if entry is not None else "%s(%d)" % (enum, value)


class CommandError(Exception):
    """!
    @brief Base class for command failures.
    """


class CommandDenied(CommandError):
    """!
    @brief The autopilot rejected the command.
    """

    def __init__(self, command: int, result: int, statustexts: Sequence[str]) -> None:
        """!
        @param command      MAV_CMD id.
        @param result       MAV_RESULT from the COMMAND_ACK.
        @param statustexts  STATUSTEXT strings received while the command was pending.
        """
        ## MAV_CMD id.
        self.command = command
        ## MAV_RESULT from the COMMAND_ACK.
        self.result = result
        ## STATUSTEXT strings received while the command was pending,
        ## e.g. `["PreArm: GPS not healthy"]`.
        self.statustexts = list(statustexts)
        message = "%s rejected: %s" % (enum_name("MAV_CMD", command),
                                       enum_name("MAV_RESULT", result))
        if self.statustexts:
            message += "; autopilot said: " + " | ".join(self.statustexts)
        super().__init__(message)


class CommandTimeout(CommandError):
    """!
    @brief No matching COMMAND_ACK after every attempt.
    """

    def __init__(self, command: int, attempts: int) -> None:
        """!
        @param command   MAV_CMD id.
        @param attempts  Number of times the command was sent.
        """
        ## MAV_CMD id.
        self.command = command
        ## Number of times the command was sent.
        self.attempts = attempts
        super().__init__("No COMMAND_ACK for %s after %d attempt(s)"
                         % (enum_name("MAV_CMD", command), attempts))


class StateNotReached(CommandError):
    """!
    @brief The command was accepted but the vehicle did not reach the expected state.
    """

    def __init__(self, description: str, timeout_s: float) -> None:
        """!
        @param description  What was being waited for, and why it failed.
        @param timeout_s    The wait limit that applied, seconds.
        """
        ## What was being waited for, and why it failed.
        self.description = description
        ## The wait limit that applied, seconds.
        self.timeout_s = timeout_s
        super().__init__("%s (limit %.1f s)" % (description, timeout_s))


def command_long(
    link: Link,
    command: int,
    params: Sequence[float] = (),
    ack_timeout_s: float = 1.5,
    retries: int = 3,
) -> int:
    """!
    @brief Sends a COMMAND_LONG and waits for its COMMAND_ACK.

    Silence is retried (`confirmation` 0, 1, 2, ...). A rejection is raised
    immediately without retrying. MAV_RESULT_IN_PROGRESS restarts the wait
    for the current attempt instead of counting as a failure.

    @param link           Connected link.
    @param command        MAV_CMD id, e.g. `mavlink.MAV_CMD_DO_SET_MISSION_CURRENT`.
    @param params         Up to 7 params (param1..param7); missing ones are sent as 0.
    @param ack_timeout_s  Seconds to wait for an ACK per attempt (and after each IN_PROGRESS).
    @param retries        Total number of attempts, including the first.
    @return The MAV_RESULT of the final ACK (always MAV_RESULT_ACCEPTED).
    @throws ValueError     More than 7 params, or `retries` < 1.
    @throws CommandDenied  ACK with DENIED, FAILED, UNSUPPORTED or TEMPORARILY_REJECTED.
    @throws CommandTimeout No matching ACK after `retries` attempts.
    """
    if len(params) > 7:
        raise ValueError("COMMAND_LONG takes at most 7 params, got %d" % len(params))
    if retries < 1:
        raise ValueError("retries must be >= 1")
    padded = [float(p) for p in params] + [0.0] * (7 - len(params))
    name = enum_name("MAV_CMD", command)
    statustexts = []  # type: List[str]

    # Subscribe BEFORE sending so a fast ACK cannot be missed.
    with link.subscribe("COMMAND_ACK", "STATUSTEXT") as sub:
        for confirmation in range(retries):
            logger.info("Sending %s params=%s (attempt %d/%d)",
                        name, padded, confirmation + 1, retries)
            link.send("command_long_send", link.target_system, link.target_component,
                      command, confirmation, *padded)
            deadline = time.monotonic() + ack_timeout_s
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                try:
                    msg = sub.get(timeout=remaining)
                except queue.Empty:
                    break
                if msg.get_srcSystem() != link.target_system:
                    continue
                if msg.get_type() == "STATUSTEXT":
                    statustexts.append(msg.text)
                    logger.info("Autopilot: %s", msg.text)
                    continue
                if msg.command != command:
                    logger.debug("Ignoring COMMAND_ACK for %s", enum_name("MAV_CMD", msg.command))
                    continue
                if msg.result == mavlink.MAV_RESULT_ACCEPTED:
                    logger.info("%s accepted", name)
                    return msg.result
                if msg.result == mavlink.MAV_RESULT_IN_PROGRESS:
                    logger.info("%s in progress", name)
                    deadline = time.monotonic() + ack_timeout_s
                    continue
                if msg.result in _REJECTED_RESULTS:
                    statustexts.extend(_drain_statustexts(link, sub))
                    error = CommandDenied(command, msg.result, statustexts)
                    logger.error("%s", error)
                    raise error
                logger.warning("Unexpected %s result for %s; still waiting",
                               enum_name("MAV_RESULT", msg.result), name)
            logger.warning("No ACK for %s within %.1f s", name, ack_timeout_s)

    error = CommandTimeout(command, retries)
    logger.error("%s", error)
    raise error


def _drain_statustexts(link: Link, sub: Subscription) -> List[str]:
    """!
    @brief Collects STATUSTEXTs that arrive just after a rejection ACK.
    @param link  Connected link.
    @param sub   The command's open subscription (COMMAND_ACK and STATUSTEXT).
    @return The texts from the target autopilot, in arrival order.
    """
    texts = []
    deadline = time.monotonic() + _STATUSTEXT_DRAIN_S
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return texts
        try:
            msg = sub.get(timeout=remaining)
        except queue.Empty:
            return texts
        if msg.get_type() == "STATUSTEXT" and msg.get_srcSystem() == link.target_system:
            texts.append(msg.text)


def current_mode(link: Link) -> Optional[str]:
    """!
    @brief Returns the flight mode name from the latest autopilot HEARTBEAT, e.g. `"AUTO"`.
    @param link  Connected link.
    @return The mode name (`mavutil.mode_string_v10`), or None if no HEARTBEAT yet.
    """
    hb = link.latest("HEARTBEAT")
    return None if hb is None else mavutil.mode_string_v10(hb)


def is_armed(link: Link) -> Optional[bool]:
    """!
    @brief Whether the latest autopilot HEARTBEAT says the vehicle is armed.
    @param link  Connected link.
    @return True or False, or None if no HEARTBEAT has been received yet.
    """
    hb = link.latest("HEARTBEAT")
    if hb is None:
        return None
    return bool(hb.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def send_velocity_body(link: Link, forward_m_s: float, right_m_s: float, down_m_s: float,
                       yaw_rate_rad_s: float = 0.0) -> None:
    """!
    @brief Sends one body-frame velocity setpoint (SET_POSITION_TARGET_LOCAL_NED).

    Accepted by ArduCopter only in GUIDED or while AUTO is running a
    NAV_GUIDED_ENABLE item; otherwise it is silently ignored. ArduPilot rotates
    forward/right by the current yaw only (not roll/pitch). The yaw rate is
    commanded explicitly (default 0) so the heading holds while centering.
    Fire-and-forget: there is no ACK, and if setpoints stop arriving for
    GUID_TIMEOUT (default 3 s) the vehicle stops and holds.

    @param link            Connected link.
    @param forward_m_s     Velocity towards the nose, m/s.
    @param right_m_s       Velocity towards the right side, m/s.
    @param down_m_s        Velocity downwards, m/s (negative climbs).
    @param yaw_rate_rad_s  Yaw rate, rad/s.
    @throws ValueError  A value is not finite (nothing is sent).
    """
    values = (forward_m_s, right_m_s, down_m_s, yaw_rate_rad_s)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("velocity must be finite, got %r" % (values,))
    link.send("set_position_target_local_ned_send", 0,
              link.target_system, link.target_component,
              mavlink.MAV_FRAME_BODY_OFFSET_NED, VELOCITY_TYPE_MASK,
              0, 0, 0, forward_m_s, right_m_s, down_m_s, 0, 0, 0, 0, yaw_rate_rad_s)


def mission_current_seq(link: Link, max_age_s: float = 2.0) -> Optional[int]:
    """!
    @brief Returns the autopilot's current mission item.
    @param link       Connected link.
    @param max_age_s  Oldest acceptable MISSION_CURRENT, seconds.
    @return The seq, or None if MISSION_CURRENT is missing or stale.
    """
    msg = link.latest_fresh("MISSION_CURRENT", max_age_s)
    return None if msg is None else msg.seq


def set_mission_current(link: Link, seq: int, expect_seq: Optional[int] = None,
                        timeout_s: float = 3.0) -> None:
    """!
    @brief Makes `seq` the current mission item (MAV_CMD_DO_SET_MISSION_CURRENT) and waits for it.

    Used to end a NAV_GUIDED_ENABLE item early and continue the AUTO mission.
    The mode is not changed. If `seq` is a DO item, ArduPilot starts it
    immediately and continues at the next NAV item; MISSION_CURRENT reports
    NAV items only, so pass that NAV item as `expect_seq`.

    @param link        Connected link.
    @param seq         Mission item to continue from.
    @param expect_seq  seq MISSION_CURRENT should then show (default `seq`).
    @param timeout_s   Seconds to wait, after the ACK, for MISSION_CURRENT to show it.
    @throws CommandDenied    Rejected (e.g. seq out of range).
    @throws CommandTimeout   No ACK.
    @throws StateNotReached  MISSION_CURRENT never showed `expect_seq`.
    """
    expect_seq = seq if expect_seq is None else expect_seq
    logger.info("Setting current mission item to %d", seq)
    sent_at = time.monotonic()
    command_long(link, mavlink.MAV_CMD_DO_SET_MISSION_CURRENT, [seq])
    deadline = time.monotonic() + timeout_s
    while True:
        msg, rx = link.latest_with_time("MISSION_CURRENT")
        if msg is not None and rx is not None and rx > sent_at and msg.seq == expect_seq:
            logger.info("Mission continuing at item %d", expect_seq)
            return
        if time.monotonic() >= deadline:
            raise StateNotReached("MISSION_CURRENT never showed seq %d" % expect_seq, timeout_s)
        time.sleep(_POLL_INTERVAL_S)
