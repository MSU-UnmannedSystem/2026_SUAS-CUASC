# FakeLink stands in for Link (see below): its plain attributes replace Link's
# read-only properties, which type checkers would otherwise report.
# pyright: reportIncompatibleMethodOverride=false, reportAssignmentType=false

"""!
@file
@brief Test doubles for code that uses the Link API (commands, params, mission, guidance).

Messages are real pymavlink objects encoded with the MAVLink2 dialect (so
extension fields such as `mission_type` exist), with sysid/compid set in
the header like a real autopilot's.
"""

import collections
import contextlib
import math
import threading
import time
from typing import TYPE_CHECKING

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav2

from mission_controller.vehicle.dialect import mavlink
from mission_controller.vehicle.link import Link, Subscription, is_network_device
from mission_controller.vision.detector import Detection, TargetDetector

## ArduCopter flight-mode name -> custom_mode number.
MODES = mavutil.mode_mapping_byname(mavlink.MAV_TYPE_QUADROTOR) or {}

## One COMMAND_LONG sent through a FakeLink: (command, confirmation, params).
SentCommand = collections.namedtuple("SentCommand", "command confirmation params")
## One send through a FakeLink: (method, args, kwargs).
Call = collections.namedtuple("Call", "method args kwargs")


# --- real pymavlink messages ------------------------------------------------


def make_msg(sysid, compid, name, *fields, **kwargs):
    """!
    @brief Builds a real, parsed pymavlink message, as the reader thread would receive it.
    @param sysid   Sender system ID.
    @param compid  Sender component ID.
    @param name    Message name in lower case, e.g. `"heartbeat"`.
    @param fields  The message's fields, in order.
    @param kwargs  Fields by name.
    @return The parsed message.
    """
    encoder = mav2.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    msg = getattr(encoder, name + "_encode")(*fields, **kwargs)
    parsed = mav2.MAVLink(None).parse_buffer(bytes(msg.pack(encoder)))
    assert parsed
    return parsed[0]


def heartbeat(mode="GUIDED", armed=False, sysid=1, compid=1):
    """!
    @brief An ArduCopter HEARTBEAT.
    @param mode    Flight mode name.
    @param armed   Armed flag.
    @param sysid   Sender system ID.
    @param compid  Sender component ID.
    @return The message.
    """
    base_mode = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    if armed:
        base_mode |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    return make_msg(sysid, compid, "heartbeat", mavlink.MAV_TYPE_QUADROTOR,
                    mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, base_mode, MODES[mode],
                    mavlink.MAV_STATE_ACTIVE)


def ack(command, result, sysid=1):
    """!
    @brief A COMMAND_ACK.
    @param command  MAV_CMD id.
    @param result   MAV_RESULT.
    @param sysid    Sender system ID.
    @return The message.
    """
    return make_msg(sysid, 1, "command_ack", command, result)


def statustext(text, severity=mavlink.MAV_SEVERITY_CRITICAL, sysid=1):
    """!
    @brief A STATUSTEXT.
    @param text      The text.
    @param severity  MAV_SEVERITY.
    @param sysid     Sender system ID.
    @return The message.
    """
    return make_msg(sysid, 1, "statustext", severity, text.encode())


def position(rel_alt_m, lat_deg=35.05, lon_deg=-118.15, sysid=1):
    """!
    @brief A GLOBAL_POSITION_INT.
    @param rel_alt_m  Height above home, metres.
    @param lat_deg    Latitude, degrees.
    @param lon_deg    Longitude, degrees.
    @param sysid      Sender system ID.
    @return The message.
    """
    return make_msg(sysid, 1, "global_position_int", 1000, int(lat_deg * 1e7),
                    int(lon_deg * 1e7), int((700 + rel_alt_m) * 1000), int(rel_alt_m * 1000),
                    0, 0, 0, 0)


def attitude(roll=0.0, pitch=0.0, yaw=0.0):
    """!
    @brief An ATTITUDE.
    @param roll   Roll, radians.
    @param pitch  Pitch, radians.
    @param yaw    Yaw, radians.
    @return The message.
    """
    return make_msg(1, 1, "attitude", 1000, roll, pitch, yaw, 0, 0, 0)


def servo_output(**raw):
    """!
    @brief SERVO_OUTPUT_RAW with servoN_raw from kwargs (e.g. servo6_raw=1900), others 1100.
    @param raw  `servoN_raw=pwm` values.
    @return The message.
    """
    values = [raw.get("servo%d_raw" % n, 1100) for n in range(1, 17)]
    return make_msg(1, 1, "servo_output_raw", 0, 0, *values)


def param_value(name, value, sysid=1):
    """!
    @brief A PARAM_VALUE.
    @param name   Parameter name.
    @param value  Its value.
    @param sysid  Sender system ID.
    @return The message.
    """
    return make_msg(sysid, 1, "param_value", name.encode(), float(value),
                    mavlink.MAV_PARAM_TYPE_REAL32, 1000, 0)


def mission_ack(result, mission_type=0, sysid=1, target=(255, 191)):
    """!
    @brief A MISSION_ACK addressed to the Jetson.
    @param result        MAV_MISSION_RESULT.
    @param mission_type  MAV_MISSION_TYPE.
    @param sysid         Sender system ID.
    @param target        (system, component) it is addressed to.
    @return The message.
    """
    return make_msg(sysid, 1, "mission_ack", target[0], target[1], result, mission_type)


def mission_count(count, mission_type=0, sysid=1, target=(255, 191)):
    """!
    @brief A MISSION_COUNT addressed to the Jetson.
    @param count         Number of items.
    @param mission_type  MAV_MISSION_TYPE.
    @param sysid         Sender system ID.
    @param target        (system, component) it is addressed to.
    @return The message.
    """
    return make_msg(sysid, 1, "mission_count", target[0], target[1], count, mission_type)


def mission_item_int(seq, frame, command, p1, p2, p3, p4, x, y, z, mission_type=0,
                     autocontinue=1, target=(255, 191)):
    """!
    @brief A MISSION_ITEM_INT addressed to the Jetson.
    @param seq           Item number.
    @param frame         MAV_FRAME.
    @param command       MAV_CMD.
    @param p1            param1.
    @param p2            param2.
    @param p3            param3.
    @param p4            param4.
    @param x             Latitude * 1e7.
    @param y             Longitude * 1e7.
    @param z             Altitude, metres.
    @param mission_type  MAV_MISSION_TYPE.
    @param autocontinue  1 to continue automatically.
    @param target        (system, component) it is addressed to.
    @return The message.
    """
    return make_msg(1, 1, "mission_item_int", target[0], target[1], seq, frame, command, 0,
                    autocontinue, p1, p2, p3, p4, x, y, z, mission_type)


def mission_current(seq, sysid=1):
    """!
    @brief A MISSION_CURRENT.
    @param seq    Current mission item.
    @param sysid  Sender system ID.
    @return The message.
    """
    return make_msg(sysid, 1, "mission_current", seq)


# --- FakeLink ---------------------------------------------------------------

if TYPE_CHECKING:
    # Type checkers treat FakeLink as a Link, so it can be passed wherever the
    # code expects one. At runtime it's a plain class: nothing is inherited.
    _LinkBase = Link
else:
    _LinkBase = object


class FakeLink(_LinkBase):
    """!
    @brief Implements the Link API; tests script the vehicle's replies.

    Every send is recorded in `calls`; COMMAND_LONGs are also recorded in
    `sent` as SentCommand. `responder(link, sent)` is called for every
    COMMAND_LONG, and `handlers[method_name](link, call)` for any send. Both
    may deliver() messages, which go to open subscriptions and the cache
    exactly like the real reader thread does.
    """

    ## System ID of the simulated autopilot.
    target_system = 1
    ## Component ID of the simulated autopilot.
    target_component = 1
    ## The Jetson's system ID.
    source_system = 255
    ## The Jetson's component ID.
    source_component = 191
    ## Link state (set False to simulate a link loss).
    is_up = True

    def __init__(self, device="udp:127.0.0.1:14550", responder=None):
        """!
        @param device     The device string the link pretends to use.
        @param responder  Called as `responder(link, sent)` for each COMMAND_LONG, or None.
        """
        ## The device string the link pretends to use.
        self.device = device
        ## COMMAND_LONG callback, or None.
        self.responder = responder
        ## Send method name -> callback(link, call).
        self.handlers = {}
        ## Every COMMAND_LONG sent, as SentCommand.
        self.sent = []
        ## Every send, as Call.
        self.calls = []
        ## Message name -> (message, rx time).
        self._cache = {}
        ## Open subscriptions.
        self._subs = []
        ## Guards _cache and _subs.
        self._lock = threading.RLock()

    @property
    def is_serial(self):
        """!
        @brief False for network devices, like Link.is_serial.
        """
        return not is_network_device(self.device)

    def send(self, method_name, *args, **kwargs):
        """!
        @brief Records a send and runs the responder / handler.
        @param method_name  pymavlink `*_send` method name.
        @param args         Its positional arguments.
        @param kwargs       Its keyword arguments.
        @throws ValueError  Not a `*_send` method.
        """
        if not method_name.endswith("_send"):
            raise ValueError(method_name)
        call = Call(method_name, args, kwargs)
        self.calls.append(call)
        if method_name == "command_long_send":
            ts, tc, command, confirmation = args[:4]
            assert (ts, tc) == (1, 1)
            sent = SentCommand(command, confirmation, list(args[4:]))
            self.sent.append(sent)
            if self.responder is not None:
                self.responder(self, sent)
        handler = self.handlers.get(method_name)
        if handler is not None:
            handler(self, call)

    def calls_to(self, method_name):
        """!
        @brief The recorded sends of one method.
        @param method_name  pymavlink `*_send` method name.
        @return List of Call.
        """
        return [c for c in list(self.calls) if c.method == method_name]

    def deliver(self, *msgs):
        """!
        @brief "Receives" messages: caches those from the target system and queues them to
               matching subscriptions.
        @param msgs  pymavlink messages.
        """
        with self._lock:
            for msg in msgs:
                if msg.get_srcSystem() == self.target_system:
                    self._cache[msg.get_type()] = (msg, time.monotonic())
                for sub in self._subs:
                    if msg.get_type() in sub.msg_types:
                        sub._put(msg)

    def cache_stale(self, msg, age_s):
        """!
        @brief Puts `msg` in the cache as if it was received `age_s` seconds ago.
        @param msg    pymavlink message.
        @param age_s  Its age, seconds.
        """
        with self._lock:
            self._cache[msg.get_type()] = (msg, time.monotonic() - age_s)

    @contextlib.contextmanager
    def subscribe(self, *msg_types, maxsize=100):
        """!
        @brief Like Link.subscribe().
        @param msg_types  Message names.
        @param maxsize    Queue capacity.
        @return (yields) A Subscription.
        """
        sub = Subscription(frozenset(msg_types), maxsize)
        with self._lock:
            self._subs.append(sub)
        try:
            yield sub
        finally:
            with self._lock:
                self._subs.remove(sub)

    def latest(self, msg_type):
        """!
        @brief Like Link.latest().
        @param msg_type  Message name.
        @return The newest message, or None.
        """
        return self.latest_with_time(msg_type)[0]

    def latest_with_time(self, msg_type):
        """!
        @brief Like Link.latest_with_time().
        @param msg_type  Message name.
        @return `(msg, rx_time)` or `(None, None)`.
        """
        with self._lock:
            return self._cache.get(msg_type, (None, None))

    def latest_fresh(self, msg_type, max_age_s):
        """!
        @brief Like Link.latest_fresh().
        @param msg_type   Message name.
        @param max_age_s  Maximum age, seconds.
        @return The message, or None if missing or too old.
        """
        msg, rx = self.latest_with_time(msg_type)
        if msg is None or rx is None or time.monotonic() - rx > max_age_s:
            return None
        return msg

    def age(self, msg_type):
        """!
        @brief Like Link.age().
        @param msg_type  Message name.
        @return Seconds since it was received, or infinity.
        """
        _, rx = self.latest_with_time(msg_type)
        return float("inf") if rx is None else time.monotonic() - rx

    def close(self):
        """!
        @brief Like Link.close(); nothing to close.
        """


def later(delay_s, fn):
    """!
    @brief Runs `fn` once after `delay_s` seconds, in a daemon thread.
    @param delay_s  Delay, seconds.
    @param fn       Callable with no arguments.
    @return The started threading.Timer.
    """
    timer = threading.Timer(delay_s, fn)
    timer.daemon = True
    timer.start()
    return timer


# --- mission protocol -------------------------------------------------------


class MissionSim:
    """!
    @brief ArduPilot-like mission download on a FakeLink.

    Tests put items in `stored[mission_type]` as tuples
    `(frame, command, p1, p2, p3, p4, x, y, z, autocontinue)`; the Jetson then
    downloads them with MISSION_REQUEST_LIST / MISSION_REQUEST_INT.
    """

    def __init__(self, link, noise=(), corrupt=None):
        """!
        @param link     The FakeLink to attach to.
        @param noise    Messages delivered before each reply (e.g. from other systems).
        @param corrupt  `fn(mission_type, seq, item_msg) -> item_msg` applied to each item sent.
        """
        ## The FakeLink it is attached to.
        self.link = link
        ## Messages delivered before each reply.
        self.noise = list(noise)
        ## Item rewriter, or None.
        self.corrupt = corrupt
        ## mission_type -> list of item tuples.
        self.stored = {}
        ## (result, mission_type) of each MISSION_ACK the Jetson sent.
        self.acks_received = []
        link.handlers.update({
            "mission_request_list_send": self._on_request_list,
            "mission_request_int_send": self._on_request_int,
            "mission_ack_send": self._on_ack,
        })

    @staticmethod
    def _mission_type(call, positional_index):
        """!
        @brief The mission_type a request was sent with (0 if omitted).
        @param call              The recorded send.
        @param positional_index  Where mission_type is when passed positionally.
        @return The MAV_MISSION_TYPE.
        """
        if "mission_type" in call.kwargs:
            return call.kwargs["mission_type"]
        return call.args[positional_index] if len(call.args) > positional_index else 0

    def _reply(self, msg):
        """!
        @brief Delivers the noise, then `msg`.
        @param msg  The reply.
        """
        self.link.deliver(*self.noise)
        self.link.deliver(msg)

    def _on_request_list(self, link, call):
        """!
        @brief Answers MISSION_REQUEST_LIST with MISSION_COUNT.
        @param link  The FakeLink.
        @param call  The recorded send.
        """
        mt = self._mission_type(call, 2)
        self._reply(mission_count(len(self.stored.get(mt, [])), mt))

    def _on_request_int(self, link, call):
        """!
        @brief Answers MISSION_REQUEST_INT with the stored item.
        @param link  The FakeLink.
        @param call  The recorded send.
        """
        seq, mt = call.args[2], self._mission_type(call, 3)
        frame, command, p1, p2, p3, p4, x, y, z, autocontinue = self.stored[mt][seq]
        msg = mission_item_int(seq, frame, command, p1, p2, p3, p4, x, y, z, mt,
                               autocontinue=autocontinue)
        if self.corrupt is not None:
            msg = self.corrupt(mt, seq, msg)
        self._reply(msg)

    def _on_ack(self, link, call):
        """!
        @brief Records the Jetson's MISSION_ACK.
        @param link  The FakeLink.
        @param call  The recorded send.
        """
        self.acks_received.append((call.args[2], self._mission_type(call, 3)))


# --- NAV_GUIDED_ENABLE vehicle ------------------------------------------------


class NavGuidedVehicle:
    """!
    @brief ArduCopter-like vehicle during a mission's NAV_GUIDED_ENABLE item.

    Starts armed in AUTO at `start_alt_m` with the mission on `start_seq`.
    Velocity setpoints (SET_POSITION_TARGET_LOCAL_NED, body frame, yaw 0 so
    forward = north) are accepted only while the mode is AUTO and the mission
    is on `guided_seq`; after `guid_timeout_s` without one it stops. Handles
    DO_SET_MISSION_CURRENT like ArduPilot with the mission layout
    GUIDED_ENABLE, guard DO_JUMP(resume), DO_SET_SERVO, resume waypoint:
    setting the release item (`release_seq`) fires `release` and continues at
    `resume_seq`; setting the guard follows the jump (no release).
    MISSION_CURRENT shows NAV items only. Also answers parameter reads and
    mission downloads. Call tick() periodically.

    The target sits at `target_north_m` / `target_east_m` from the start.
    """

    def __init__(self, link, guided_seq=3, start_seq=None, start_alt_m=7.62,
                 target_north_m=3.0, target_east_m=-2.0, guid_timeout_s=3.0,
                 release=(7, 1900)):
        """!
        @param link            The FakeLink to attach to.
        @param guided_seq      The NAV_GUIDED_ENABLE item.
        @param start_seq       Mission item at the start (default guided_seq).
        @param start_alt_m     Height at the start, metres.
        @param target_north_m  Target position north of the start, metres.
        @param target_east_m   Target position east of the start, metres.
        @param guid_timeout_s  The vehicle stops after this long without a setpoint, seconds.
        @param release         (servo channel, PWM) the mission's DO_SET_SERVO sets.
        """
        ## The FakeLink it is attached to.
        self.link = link
        ## The NAV_GUIDED_ENABLE item.
        self.guided_seq = guided_seq
        ## The guard DO_JUMP item.
        self.jump_seq = guided_seq + 1
        ## The release DO_SET_SERVO item.
        self.release_seq = guided_seq + 2
        ## The NAV item after the handover.
        self.resume_seq = guided_seq + 3
        ## (servo channel, PWM) the release item sets.
        self.release = release
        ## Current mission item (as MISSION_CURRENT shows it).
        self.seq = guided_seq if start_seq is None else start_seq
        ## Flight mode name.
        self.mode = "AUTO"
        ## Armed flag.
        self.armed = True
        ## Position north of the start, metres.
        self.north_m = 0.0
        ## Position east of the start, metres.
        self.east_m = 0.0
        ## Height above home, metres.
        self.alt_m = start_alt_m
        ## Current velocity (forward, right, down), m/s.
        self.velocity = (0.0, 0.0, 0.0)
        ## Target position (north, east), metres.
        self.target = (target_north_m, target_east_m)
        ## The vehicle stops after this long without a setpoint, seconds.
        self.guid_timeout_s = guid_timeout_s
        ## `time.monotonic()` of the last accepted setpoint.
        self.last_setpoint = float("-inf")
        ## (time, forward, right, down) of every accepted setpoint.
        self.setpoints = []
        ## Setpoints ignored because the vehicle wasn't on the guided item in AUTO.
        self.ignored_setpoints = 0
        ## Servo channel -> PWM set by the release.
        self.servos = {}
        ## False = the link has gone silent (nothing is published).
        self.publishing = True
        ## Parameters the vehicle answers reads for.
        self.params = {"SERVO7_FUNCTION": 0.0}
        ## The mission download simulator.
        self.missions = MissionSim(link)
        ## `time.monotonic()` of the last tick().
        self._last_tick = time.monotonic()
        ## Guards position, velocity and setpoints.
        self._lock = threading.Lock()
        link.responder = self._on_command
        link.handlers["set_position_target_local_ned_send"] = self._on_setpoint
        link.handlers["param_request_read_send"] = self._on_param_read

    def offset_to_target(self):
        """!
        @brief Where the target is from the vehicle (yaw 0).
        @return `(forward_m, right_m)`.
        """
        with self._lock:
            return self.target[0] - self.north_m, self.target[1] - self.east_m

    def _on_setpoint(self, link, call):
        """!
        @brief Accepts a velocity setpoint if guided, like ArduCopter.
        @param link  The FakeLink.
        @param call  The recorded send.
        """
        a = call.args
        assert a[3] == mavlink.MAV_FRAME_BODY_OFFSET_NED
        if self.mode != "AUTO" or self.seq != self.guided_seq:
            self.ignored_setpoints += 1  # ArduPilot ignores these outside guided
            return
        with self._lock:
            self.velocity = (a[8], a[9], a[10])
            self.last_setpoint = time.monotonic()
            self.setpoints.append((self.last_setpoint,) + self.velocity)

    def _on_param_read(self, link, call):
        """!
        @brief Answers a PARAM_REQUEST_READ for a known parameter (unknown ones get no reply).
        @param link  The FakeLink.
        @param call  The recorded send.
        """
        name = call.args[2].decode()
        if name in self.params:
            link.deliver(param_value(name, self.params[name]))

    def _on_command(self, link, sent):
        """!
        @brief ACKs every COMMAND_LONG; DO_SET_MISSION_CURRENT moves the mission.
        @param link  The FakeLink.
        @param sent  The command.
        """
        if sent.command == mavlink.MAV_CMD_DO_SET_MISSION_CURRENT:
            if int(sent.params[0]) == self.release_seq:
                self.fire_release()
                self.seq = self.resume_seq
            else:
                self.seq = int(sent.params[0])
        link.deliver(ack(sent.command, mavlink.MAV_RESULT_ACCEPTED))
        self.publish()

    def fire_release(self):
        """!
        @brief The FC running the mission's DO_SET_SERVO item.
        """
        self.servos[self.release[0]] = self.release[1]

    def fc_ends_handover(self):
        """!
        @brief DO_GUIDED_LIMITS timeout/limit: the FC advances, reads the guard DO_JUMP
               first and jumps to the resume waypoint, skipping the release.
        """
        self.seq = self.resume_seq

    def publish(self):
        """!
        @brief Delivers the vehicle's telemetry (unless `publishing` is False).
        """
        if not self.publishing:
            return
        lat = 35.05 + self.north_m / 111319.0
        self.link.deliver(heartbeat(self.mode, self.armed),
                          position(self.alt_m, lat_deg=lat),
                          attitude(), mission_current(self.seq),
                          servo_output(**{"servo%d_raw" % ch: pwm
                                          for ch, pwm in self.servos.items()}))

    def tick(self):
        """!
        @brief Moves the vehicle by its velocity since the last tick, then publishes.
        """
        now = time.monotonic()
        dt, self._last_tick = now - self._last_tick, now
        with self._lock:
            guided = self.mode == "AUTO" and self.seq == self.guided_seq
            if not guided or now - self.last_setpoint > self.guid_timeout_s:
                self.velocity = (0.0, 0.0, 0.0)
            fwd, right, down = self.velocity
            self.north_m += fwd * dt
            self.east_m += right * dt
            self.alt_m -= down * dt
        self.publish()


class SimDetector(TargetDetector):
    """!
    @brief Projects the NavGuidedVehicle's target into a down-looking image.

    Uses the same pinhole model as guidance (level attitude). Returns None when
    `visible` is False or the target is outside the frame.
    """

    def __init__(self, vehicle, hfov_deg=65.0, vfov_deg=39.4, width=640, height=480):
        """!
        @param vehicle   The NavGuidedVehicle.
        @param hfov_deg  Horizontal field of view, degrees.
        @param vfov_deg  Vertical field of view, degrees.
        @param width     Frame width, pixels.
        @param height    Frame height, pixels.
        """
        ## The NavGuidedVehicle.
        self.vehicle = vehicle
        ## Horizontal field of view, radians.
        self.hfov = math.radians(hfov_deg)
        ## Vertical field of view, radians.
        self.vfov = math.radians(vfov_deg)
        ## Frame width, pixels.
        self.width = width
        ## Frame height, pixels.
        self.height = height
        ## False hides the target.
        self.visible = True
        ## Detections are timestamped this many seconds in the past.
        self.stale_by_s = 0.0
        ## True once close() has been called.
        self.closed = False

    def detect(self):
        """!
        @brief The target in the simulated frame.
        @return A Detection, or None if hidden or outside the frame.
        """
        if not self.visible:
            return None
        fwd, right = self.vehicle.offset_to_target()
        alt = self.vehicle.alt_m
        nx = (right / alt) / math.tan(self.hfov / 2)
        ny = -(fwd / alt) / math.tan(self.vfov / 2)
        if abs(nx) > 1 or abs(ny) > 1:
            return None
        x = self.width / 2 * (1 + nx)
        y = self.height / 2 * (1 + ny)
        return Detection(x, y, self.width, self.height, time.monotonic() - self.stale_by_s)

    def wait_for_frame(self, timeout_s):
        """!
        @brief The simulated camera always has a frame.
        @param timeout_s  Unused.
        @return `(width, height)`.
        """
        return self.width, self.height

    def close(self):
        """!
        @brief Records that it was closed.
        """
        self.closed = True
