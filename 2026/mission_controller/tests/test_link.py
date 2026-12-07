"""!
@file
@brief Link against a fake pymavlink connection: connect, reader, heartbeat, streams, reconnect.
"""

import collections
import errno
import logging
import queue
import threading
import time

import pytest
from pymavlink import mavutil

from mission_controller.vehicle.link import (
    Link, LinkConfig, LinkStreamError, LinkTimeoutError, is_network_device)
from mission_controller.vehicle.dialect import mavlink

## Logger name of the link module.
LINK_LOGGER = "mission_controller.vehicle.link"


def make_heartbeat(sysid, compid, mav_type, autopilot):
    """!
    @brief Encodes and re-parses a HEARTBEAT so its header carries sysid/compid.
    @param sysid      Sender system ID.
    @param compid     Sender component ID.
    @param mav_type   MAV_TYPE.
    @param autopilot  MAV_AUTOPILOT.
    @return The parsed message.
    """
    encoder = mavlink.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    msg = encoder.heartbeat_encode(mav_type, autopilot, 0, 0, mavlink.MAV_STATE_STANDBY)
    buf = msg.pack(encoder)
    parsed = mavlink.MAVLink(None).parse_buffer(bytes(buf))
    assert parsed is not None and len(parsed) == 1
    return parsed[0]


def gcs_heartbeat():
    """!
    @brief A heartbeat from Mission Planner (sysid 255, compid 190).
    @return The message.
    """
    return make_heartbeat(255, 190, mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID)


def copter_heartbeat(sysid=1):
    """!
    @brief A heartbeat from an ArduCopter autopilot.
    @param sysid  Sender system ID.
    @return The message.
    """
    return make_heartbeat(sysid, 1, mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)


class FakeMav:
    """!
    @brief Stands in for master.mav: records sends and detects overlapping calls.
    """

    def __init__(self, send_delay=0.0, on_send=None):
        """!
        @param send_delay  Seconds each send takes (to provoke overlaps).
        @param on_send     Called as `on_send(name, args, kwargs)` after each send, or None.
        """
        ## Seconds each send takes.
        self.send_delay = send_delay
        ## Callback after each send, or None.
        self.on_send = on_send
        ## (name, args, kwargs) of every send.
        self.sent = []
        ## True if two sends ever ran at the same time.
        self.overlap_detected = False
        ## Sends in progress.
        self._active = 0
        ## Guards _active.
        self._guard = threading.Lock()

    def _record(self, name, args, kwargs):
        """!
        @brief Records one send, noting any overlap with another.
        @param name    Send method name.
        @param args    Its positional arguments.
        @param kwargs  Its keyword arguments.
        """
        with self._guard:
            self._active += 1
            if self._active > 1:
                self.overlap_detected = True
        try:
            if self.send_delay:
                time.sleep(self.send_delay)
            self.sent.append((name, args, kwargs))
        finally:
            with self._guard:
                self._active -= 1
        if self.on_send is not None:
            self.on_send(name, args, kwargs)

    def heartbeat_send(self, *args, **kwargs):
        """!
        @brief Records a HEARTBEAT send.
        """
        self._record("heartbeat_send", args, kwargs)

    def command_long_send(self, *args, **kwargs):
        """!
        @brief Records a COMMAND_LONG send.
        """
        self._record("command_long_send", args, kwargs)

    def heartbeat_encode(self, *args, **kwargs):
        """!
        @brief Not a send method: Link must never call it.
        """
        raise AssertionError("not a send method; Link must not call it")

    def count(self, name):
        """!
        @brief Number of sends of one method.
        @param name  Send method name.
        @return The count.
        """
        return sum(1 for sent in list(self.sent) if sent[0] == name)


class FakeMaster:
    """!
    @brief Minimal mavfile: serves queued messages, then optionally repeats one forever.

    Tests push more messages with feed() and simulate a dead port with fail().
    """

    def __init__(self, messages=(), repeat=None, repeat_interval=0.02, send_delay=0.0,
                 on_send=None):
        """!
        @param messages         Messages to serve first, in order.
        @param repeat           Message served forever once the queue is empty, or None.
        @param repeat_interval  Seconds between repeats.
        @param send_delay       Passed to FakeMav.
        @param on_send          Passed to FakeMav.
        """
        ## Messages still to serve.
        self.queue = collections.deque(messages)
        ## Message served forever once the queue is empty, or None.
        self.repeat = repeat
        ## Seconds between repeats.
        self.repeat_interval = repeat_interval
        ## The fake `mav` that records sends.
        self.mav = FakeMav(send_delay=send_delay, on_send=on_send)
        ## Set by Link._set_target().
        self.target_system = 0
        ## Set by Link._set_target().
        self.target_component = 0
        ## Number of close() calls.
        self.close_calls = 0
        ## Arguments the factory opened it with.
        self.open_kwargs = None
        ## (type, blocking, timeout) of every recv_match() call.
        self.recv_calls = []
        ## Raised by recv_match() once set (a dead port).
        self.error = None
        ## Wakes recv_match() on feed() / fail().
        self._cv = threading.Condition()

    def feed(self, *msgs):
        """!
        @brief Queues messages to serve.
        @param msgs  pymavlink messages.
        """
        with self._cv:
            self.queue.extend(msgs)
            self._cv.notify_all()

    def fail(self, error):
        """!
        @brief Makes recv_match() raise from now on.
        @param error  The exception to raise.
        """
        with self._cv:
            self.error = error
            self._cv.notify_all()

    def recv_match(self, condition=None, type=None, blocking=False, timeout=None):
        """!
        @brief Like mavfile.recv_match(): the next queued message, the repeat, or None.
        @param condition  Ignored.
        @param type       Recorded only (no filtering).
        @param blocking   Recorded only.
        @param timeout    Longest wait for a message, seconds.
        @return A message or None.
        """
        self.recv_calls.append((type, blocking, timeout))
        with self._cv:
            if self.repeat is None:
                self._cv.wait_for(lambda: self.queue or self.error, timeout)
            if self.error is not None:
                raise self.error
            if self.queue:
                return self.queue.popleft()
        if self.repeat is not None:
            time.sleep(self.repeat_interval if timeout is None else min(self.repeat_interval, timeout))
            return self.repeat
        return None

    def close(self):
        """!
        @brief Counts the close.
        """
        self.close_calls += 1


def factory_for(master):
    """!
    @brief A connection factory that always returns `master` and records its arguments.
    @param master  The FakeMaster.
    @return The factory.
    """
    def factory(device, **kwargs):
        master.open_kwargs = dict(device=device, **kwargs)
        return master
    return factory


def connect(master, **config_kwargs):
    """Connects with stream requests and silence detection off unless a test asks for them."""
    config_kwargs.setdefault("connect_timeout_s", 2.0)
    config_kwargs.setdefault("stream_rates_hz", {})
    config_kwargs.setdefault("required_streams", ())
    config_kwargs.setdefault("silence_timeout_s", 10.0)
    config = LinkConfig(device="fake", **config_kwargs)
    return Link.connect(config, connection_factory=factory_for(master))


def test_ignores_gcs_heartbeat_and_targets_autopilot(caplog):
    master = FakeMaster([gcs_heartbeat(), copter_heartbeat(sysid=1)])
    with caplog.at_level(logging.INFO, logger=LINK_LOGGER):
        with connect(master) as link:
            assert link.target_system == 1
            assert link.target_component == 1
            assert master.target_system == 1
            assert master.target_component == 1

    ignored = [r.getMessage() for r in caplog.records if "Ignoring heartbeat" in r.getMessage()]
    assert len(ignored) == 1
    assert "sysid=255" in ignored[0]
    assert "compid=190" in ignored[0]
    assert "type=%d" % mavlink.MAV_TYPE_GCS in ignored[0]

    assert master.open_kwargs == dict(device="fake", baud=921600, source_system=255,
                                      source_component=191)
    connect_calls = master.recv_calls[:2]
    assert all(t == "HEARTBEAT" and blocking for t, blocking, _ in connect_calls)


def test_only_gcs_heartbeats_times_out_and_closes():
    master = FakeMaster(repeat=gcs_heartbeat())
    start = time.monotonic()
    with pytest.raises(LinkTimeoutError, match="SERIALx_PROTOCOL"):
        connect(master, connect_timeout_s=0.5)
    elapsed = time.monotonic() - start

    assert 0.5 <= elapsed < 0.8
    assert master.close_calls == 1
    assert all(0 < timeout <= 0.5 for _, _, timeout in master.recv_calls)
    assert master.mav.count("heartbeat_send") == 0


def test_silent_link_times_out():
    master = FakeMaster()
    with pytest.raises(LinkTimeoutError):
        connect(master, connect_timeout_s=0.3)
    assert master.close_calls == 1


def test_expected_sysid_mismatch_is_ignored(caplog):
    master = FakeMaster(repeat=copter_heartbeat(sysid=1))
    with caplog.at_level(logging.INFO, logger=LINK_LOGGER):
        with pytest.raises(LinkTimeoutError):
            connect(master, expected_sysid=2, connect_timeout_s=0.5)
    assert master.close_calls == 1
    assert any("sysid=1" in r.getMessage() and "expected 2" in r.getMessage()
               for r in caplog.records)


def test_expected_sysid_match_is_accepted():
    master = FakeMaster([copter_heartbeat(sysid=1), copter_heartbeat(sysid=2)])
    with connect(master, expected_sysid=2) as link:
        assert link.target_system == 2


@pytest.mark.parametrize("name", ["heartbeat", "heartbeat_encode", "nonexistent_send"])
def test_send_rejects_bad_method_names(name):
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        with pytest.raises(ValueError):
            link.send(name)


def test_send_forwards_args():
    master = FakeMaster([copter_heartbeat()])
    with connect(master, heartbeat_hz=0.1) as link:
        link.send("command_long_send", 1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
    assert ("command_long_send", (1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0), {}) in master.mav.sent


def _hammer(target, n_threads=8, calls_each=5):
    """!
    @brief Calls `target` from many threads at once.
    @param target      Callable with no arguments.
    @param n_threads   Number of threads.
    @param calls_each  Calls per thread.
    """
    barrier = threading.Barrier(n_threads)

    def worker():
        barrier.wait()
        for _ in range(calls_each):
            target()

    threads = [threading.Thread(target=worker) for _ in range(n_threads)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=10)


def test_fake_detects_overlap_without_lock():
    # Sanity check that the overlap detector works, so the next test means something.
    mav = FakeMav(send_delay=0.005)
    _hammer(lambda: mav.command_long_send())
    assert mav.overlap_detected


def test_send_serialises_concurrent_calls():
    master = FakeMaster([copter_heartbeat()], send_delay=0.005)
    with connect(master, heartbeat_hz=20) as link:
        _hammer(lambda: link.send("command_long_send"))
    assert master.mav.count("command_long_send") == 40
    assert not master.mav.overlap_detected


def test_heartbeat_thread_rate_and_close():
    master = FakeMaster([copter_heartbeat()])
    link = connect(master, heartbeat_hz=20)
    time.sleep(1.0)
    count = master.mav.count("heartbeat_send")
    assert 17 <= count <= 23

    _, _, kwargs = master.mav.sent[0]
    assert kwargs == dict(type=mavlink.MAV_TYPE_GCS, autopilot=mavlink.MAV_AUTOPILOT_INVALID,
                          base_mode=0, custom_mode=0, system_status=mavlink.MAV_STATE_ACTIVE)

    start = time.monotonic()
    link.close()
    assert time.monotonic() - start < 0.5

    after_close = master.mav.count("heartbeat_send")
    time.sleep(0.2)
    assert master.mav.count("heartbeat_send") == after_close

    link.close()
    assert master.close_calls == 1


def test_heartbeat_thread_survives_send_errors(caplog):
    master = FakeMaster([copter_heartbeat()])
    failures = {"left": 3}
    real_send = master.mav.heartbeat_send

    def flaky_send(*args, **kwargs):
        if failures["left"] > 0:
            failures["left"] -= 1
            raise OSError("port hiccup")
        real_send(*args, **kwargs)

    master.mav.heartbeat_send = flaky_send
    with caplog.at_level(logging.ERROR, logger=LINK_LOGGER):
        with connect(master, heartbeat_hz=50):
            time.sleep(0.3)
    assert master.mav.count("heartbeat_send") > 0
    # 3 failures 20 ms apart: logged once (rate-limited to 1/s), and the thread kept going.
    assert sum("heartbeat send failed" in r.getMessage() for r in caplog.records) == 1


# --- reader thread / cache / subscriptions ---------------------------------


def make_msg(sysid, compid, name, *fields):
    """Encodes and re-parses any message, e.g. make_msg(1, 1, "mission_request", 255, 191, 0)."""
    encoder = mavlink.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    msg = getattr(encoder, name + "_encode")(*fields)
    parsed = mavlink.MAVLink(None).parse_buffer(bytes(msg.pack(encoder)))
    assert parsed
    return parsed[0]


def position(lat_deg, sysid=1):
    """!
    @brief A GLOBAL_POSITION_INT at a latitude.
    @param lat_deg  Latitude, degrees.
    @param sysid    Sender system ID.
    @return The message.
    """
    return make_msg(sysid, 1, "global_position_int",
                    1000, int(lat_deg * 1e7), int(-118.15 * 1e7), 100000, 16000, 0, 0, 0, 9000)


def mission_request(seq):
    """!
    @brief A MISSION_REQUEST addressed to the Jetson.
    @param seq  Requested item.
    @return The message.
    """
    return make_msg(1, 1, "mission_request", 255, 191, seq)


def latest(link, msg_type):
    """link.latest(msg_type), which must have arrived."""
    msg = link.latest(msg_type)
    assert msg is not None, "no %s yet" % msg_type
    return msg


def alive(thread):
    """!
    @brief Whether a thread exists and is running.
    @param thread  A thread or None.
    @return True if alive.
    """
    return thread is not None and thread.is_alive()


def wait_until(predicate, timeout=2.0, interval=0.01):
    """!
    @brief Polls `predicate` until it is true or the timeout passes.
    @param predicate  Callable returning a bool.
    @param timeout    Longest wait, seconds.
    @param interval   Polling period, seconds.
    @return The last value of `predicate()`.
    """
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return predicate()


def test_connect_heartbeat_is_cached():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        assert link.is_up
        assert latest(link, "HEARTBEAT").get_srcSystem() == 1
    assert not link.is_up


def test_latest_returns_newest_and_age():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        master.feed(position(35.01), position(35.02), position(35.03))
        assert wait_until(lambda: link.latest("GLOBAL_POSITION_INT") is not None
                          and latest(link, "GLOBAL_POSITION_INT").lat == int(35.03 * 1e7))

        assert link.age("GLOBAL_POSITION_INT") < 0.5
        msg, rx_time = link.latest_with_time("GLOBAL_POSITION_INT")
        assert msg is not None and rx_time is not None
        assert msg.lat == int(35.03 * 1e7)
        assert 0 <= time.monotonic() - rx_time < 0.5

        assert link.age("ATTITUDE") == float("inf")
        assert link.latest("ATTITUDE") is None
        assert link.latest_with_time("ATTITUDE") == (None, None)

        reader_calls = master.recv_calls[1:]
        assert all(t is None and blocking and timeout == 0.2 for t, blocking, timeout in reader_calls)


def test_other_sysid_not_cached_but_delivered_to_subscribers():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        with link.subscribe("GLOBAL_POSITION_INT", "HEARTBEAT") as sub:
            master.feed(position(35.05, sysid=255), gcs_heartbeat())
            assert sub.get(timeout=1.0).get_srcSystem() == 255
            assert sub.get(timeout=1.0).get_srcSystem() == 255
        assert link.latest("GLOBAL_POSITION_INT") is None
        assert latest(link, "HEARTBEAT").get_srcSystem() == 1


def test_burst_delivered_in_order():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        with link.subscribe("MISSION_REQUEST", "MISSION_REQUEST_INT") as sub:
            master.feed(*[mission_request(seq) for seq in range(7)])
            assert [sub.get(timeout=1.0).seq for _ in range(7)] == list(range(7))
            assert sub.dropped == 0


def test_subscription_only_receives_while_open():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        with link.subscribe("MISSION_REQUEST") as sub:
            master.feed(mission_request(0))
            assert sub.get(timeout=1.0).seq == 0

        master.feed(mission_request(1))
        assert wait_until(lambda: latest(link, "MISSION_REQUEST").seq == 1)
        with pytest.raises(queue.Empty):
            sub.get(timeout=0.05)


def test_subscription_overflow_keeps_newest():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        with link.subscribe("MISSION_REQUEST", maxsize=3) as sub:
            master.feed(*[mission_request(seq) for seq in range(10)])
            assert wait_until(lambda: sub.dropped == 7)
            assert [sub.get(timeout=1.0).seq for _ in range(3)] == [7, 8, 9]
            with pytest.raises(queue.Empty):
                sub.get(timeout=0.05)


def test_subscribe_validates_arguments():
    master = FakeMaster([copter_heartbeat()])
    with connect(master) as link:
        with pytest.raises(ValueError):
            with link.subscribe():
                pass
        with pytest.raises(ValueError):
            with link.subscribe("HEARTBEAT", maxsize=0):
                pass


def test_handler_exception_does_not_stop_reader(caplog):
    master = FakeMaster([copter_heartbeat()])
    poisoned = position(35.01)

    def explode():
        raise RuntimeError("boom")

    poisoned.get_srcSystem = explode
    with caplog.at_level(logging.ERROR, logger=LINK_LOGGER):
        with connect(master) as link:
            master.feed(poisoned, mavlink.MAVLink_bad_data(b"\x01\x02", "junk"), position(35.02))
            assert wait_until(lambda: link.latest("GLOBAL_POSITION_INT") is not None)
            assert latest(link, "GLOBAL_POSITION_INT").lat == int(35.02 * 1e7)
            assert alive(link._reader_thread)

    errors = [r for r in caplog.records if "Error handling received message" in r.getMessage()]
    assert len(errors) == 1
    assert errors[0].exc_info is not None


def test_reconnects_with_backoff_after_link_error():
    first = FakeMaster([copter_heartbeat()])
    second = FakeMaster()
    state = {"opens": 0, "allow_reopen": False}
    attempts = []

    def factory(device, **kwargs):
        state["opens"] += 1
        if state["opens"] == 1:
            return first
        attempts.append(time.monotonic())
        if not state["allow_reopen"]:
            raise OSError("No such file or directory: 'fake'")
        return second

    config = LinkConfig(device="fake", connect_timeout_s=2.0, stream_rates_hz={},
                        required_streams=())
    with Link.connect(config, connection_factory=factory) as link:
        first.feed(position(35.01))
        assert wait_until(lambda: link.latest("GLOBAL_POSITION_INT") is not None)

        first.fail(OSError("device reports readiness to read but returned no data"))
        assert wait_until(lambda: not link.is_up, timeout=1.0)
        assert first.close_calls >= 1

        cpu_start = time.process_time()
        time.sleep(2.0)
        assert not link.is_up
        assert 1 <= len(attempts) < 10
        assert time.process_time() - cpu_start < 0.3
        assert link.age("GLOBAL_POSITION_INT") > 2.0  # no fake data while down

        state["allow_reopen"] = True
        assert wait_until(lambda: link.is_up, timeout=6.0)
        assert second.target_system == 1

        second.feed(position(35.09))
        assert wait_until(lambda: latest(link, "GLOBAL_POSITION_INT").lat == int(35.09 * 1e7))
        link.send("command_long_send", 1)
        assert second.mav.count("command_long_send") == 1


def test_close_stops_both_threads_quickly():
    master = FakeMaster([copter_heartbeat()])
    link = connect(master)
    reader, heartbeat = link._reader_thread, link._heartbeat_thread
    assert alive(reader) and alive(heartbeat)

    start = time.monotonic()
    link.close()
    assert time.monotonic() - start < 1.0
    assert not alive(reader)
    assert not alive(heartbeat)
    link.close()


@pytest.mark.parametrize("device, serial", [
    ("/dev/ttyTHS1", True),
    ("/dev/ttyACM0", True),
    ("COM3", True),
    ("udp:127.0.0.1:14550", False),
    ("udpin:0.0.0.0:14550", False),
    ("tcp:127.0.0.1:5760", False),
    ("TCP:127.0.0.1:5760", False),
    (" tcp:127.0.0.1:5763", False),
    ("mcast:", False),
])
def test_is_serial(device, serial):
    link = Link(FakeMaster(), LinkConfig(device=device))
    assert link.is_serial is serial
    assert is_network_device(device) is not serial


# --- stream requests ----------------------------------------------------------

## MAV_CMD_SET_MESSAGE_INTERVAL.
SET_INTERVAL = mavlink.MAV_CMD_SET_MESSAGE_INTERVAL


def interval_requests(master):
    """(msg_id, interval_us) of every SET_MESSAGE_INTERVAL sent, in order."""
    return [(int(args[4]), args[5]) for name, args, _ in list(master.mav.sent)
            if name == "command_long_send" and args[2] == SET_INTERVAL]


def autopilot(stream_types=("GLOBAL_POSITION_INT",), result=mavlink.MAV_RESULT_ACCEPTED,
              ack=True):
    """FakeMaster that ACKs SET_MESSAGE_INTERVAL and starts sending the named streams."""
    holder = {}
    samples = {
        mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: lambda: position(35.0),
        mavlink.MAVLINK_MSG_ID_ATTITUDE: lambda: make_msg(1, 1, "attitude", 0, 0, 0, 0, 0, 0, 0),
    }
    wanted = {getattr(mavlink, "MAVLINK_MSG_ID_" + t) for t in stream_types}

    def on_send(name, args, kwargs):
        if name != "command_long_send" or args[2] != SET_INTERVAL:
            return
        master = holder["master"]
        if ack:
            master.feed(make_msg(1, 1, "command_ack", SET_INTERVAL, result))
        msg_id = int(args[4])
        if msg_id in wanted and msg_id in samples:
            master.feed(samples[msg_id]())

    holder["master"] = FakeMaster([copter_heartbeat()], on_send=on_send)
    return holder["master"]


def test_connect_requests_default_streams():
    master = autopilot()
    config = LinkConfig(device="fake", connect_timeout_s=2.0)
    with Link.connect(config, connection_factory=factory_for(master)) as link:
        assert link.latest("GLOBAL_POSITION_INT") is not None
        assert alive(link._stream_thread)
    expected = [(getattr(mavlink, "MAVLINK_MSG_ID_" + name), 1e6 / rate)
                for name, rate in config.stream_rates_hz.items()]
    assert interval_requests(master) == expected
    assert (mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000.0) in expected
    assert (mavlink.MAVLINK_MSG_ID_VFR_HUD, 250000.0) in expected


def test_missing_required_stream_raises_and_closes():
    master = autopilot(stream_types=())
    start = time.monotonic()
    with pytest.raises(LinkStreamError, match="GLOBAL_POSITION_INT"):
        connect(master, stream_rates_hz={"GLOBAL_POSITION_INT": 10.0},
                required_streams=("GLOBAL_POSITION_INT",))
    assert time.monotonic() - start < 5.0
    assert master.close_calls == 1


def test_rejected_or_unacked_stream_request_is_logged(caplog, monkeypatch):
    monkeypatch.setattr(Link, "_STREAM_ACK_TIMEOUT_S", 0.1)
    for master, text in ((autopilot(result=mavlink.MAV_RESULT_FAILED), "rejected"),
                         (autopilot(ack=False), "No ACK")):
        caplog.clear()
        with caplog.at_level(logging.WARNING, logger=LINK_LOGGER):
            with connect(master, stream_rates_hz={"GLOBAL_POSITION_INT": 10.0},
                         required_streams=("GLOBAL_POSITION_INT",)):
                pass
        assert any(text in r.getMessage() and "GLOBAL_POSITION_INT" in r.getMessage()
                   for r in caplog.records)


def test_config_validates_streams():
    with pytest.raises(ValueError, match="NOT_A_MESSAGE"):
        LinkConfig(device="fake", stream_rates_hz={"NOT_A_MESSAGE": 1.0}, required_streams=())
    with pytest.raises(ValueError):
        LinkConfig(device="fake", stream_rates_hz={"ATTITUDE": 0.0}, required_streams=())
    with pytest.raises(ValueError, match="VFR_HUD"):
        LinkConfig(device="fake", stream_rates_hz={"ATTITUDE": 1.0}, required_streams=("VFR_HUD",))


def test_keeper_rerequests_stale_stream_rate_limited(monkeypatch):
    monkeypatch.setattr(Link, "_STREAM_CHECK_PERIOD_S", 0.05)
    monkeypatch.setattr(Link, "_STREAM_STALE_MIN_S", 0.3)
    monkeypatch.setattr(Link, "_STREAM_REREQUEST_MIN_S", 0.5)
    monkeypatch.setattr(Link, "_HEARTBEAT_FRESH_S", 0.3)
    master = autopilot(stream_types=("GLOBAL_POSITION_INT",))  # ATTITUDE never comes
    attitude_id = mavlink.MAVLINK_MSG_ID_ATTITUDE
    position_id = mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT
    stop = threading.Event()

    def vehicle():  # heartbeat + position keep flowing
        while not stop.wait(0.05):
            master.feed(copter_heartbeat(), position(35.0))

    feeder = threading.Thread(target=vehicle, daemon=True)
    feeder.start()
    try:
        with connect(master, stream_rates_hz={"GLOBAL_POSITION_INT": 10.0, "ATTITUDE": 10.0},
                     required_streams=("GLOBAL_POSITION_INT",)):
            time.sleep(2.0)
            ids = [i for i, _ in interval_requests(master)]
            attitude_rerequests = ids.count(attitude_id) - 1
            assert 2 <= attitude_rerequests <= 4       # every >= 0.5 s, not every 0.05 s
            assert ids.count(position_id) == 1          # fresh stream left alone

            stop.set()                                  # autopilot goes silent
            time.sleep(0.5)
            before = len(interval_requests(master))
            time.sleep(1.0)
            assert len(interval_requests(master)) == before
    finally:
        stop.set()
        feeder.join(1.0)


# --- silence detection, TCP EOF, log rate limits -------------------------------


def test_silence_marks_link_down_and_reopens(caplog):
    first = FakeMaster([copter_heartbeat()])
    second = FakeMaster()
    masters = [first, second]

    def factory(device, **kwargs):
        return masters.pop(0) if masters else FakeMaster()

    config = LinkConfig(device="fake", connect_timeout_s=2.0, stream_rates_hz={},
                        required_streams=(), silence_timeout_s=0.5)
    with caplog.at_level(logging.ERROR, logger=LINK_LOGGER):
        with Link.connect(config, connection_factory=factory) as link:
            assert link.is_up
            assert wait_until(lambda: not link.is_up, timeout=1.5)   # 0.5 s of silence
            assert any("silence" in r.getMessage() for r in caplog.records)
            assert first.close_calls == 1
            assert wait_until(lambda: link.is_up, timeout=2.0)       # reopened (second)
            second.feed(copter_heartbeat())
            assert wait_until(lambda: link.age("HEARTBEAT") < 0.2)


def test_traffic_keeps_silence_timer_reset():
    master = FakeMaster([copter_heartbeat()])
    stop = threading.Event()

    def vehicle():
        while not stop.wait(0.1):
            master.feed(copter_heartbeat())

    t = threading.Thread(target=vehicle, daemon=True)
    t.start()
    try:
        with connect(master, silence_timeout_s=0.5) as link:
            time.sleep(1.5)
            assert link.is_up
            assert master.close_calls == 0
    finally:
        stop.set()
        t.join(1.0)


def test_other_systems_do_not_count_as_autopilot_traffic():
    master = FakeMaster([copter_heartbeat()])
    stop = threading.Event()

    def gcs_only():
        while not stop.wait(0.1):
            master.feed(gcs_heartbeat())

    t = threading.Thread(target=gcs_only, daemon=True)
    t.start()
    try:
        with connect(master, silence_timeout_s=0.5) as link:
            assert wait_until(lambda: not link.is_up, timeout=1.5)
    finally:
        stop.set()
        t.join(1.0)


class _ClosedSocket:
    """!
    @brief A socket whose peer has closed (recv returns b"") or that fails.
    """

    def __init__(self, error=None):
        """!
        @param error  Raised by recv() if set; otherwise recv() returns b"".
        """
        ## Raised by recv() if set.
        self.error = error

    def recv(self, n):
        """!
        @brief Like socket.recv().
        @param n  Ignored.
        @return b"" (peer closed).
        """
        if self.error is not None:
            raise self.error
        return b""  # peer closed

    def close(self):
        """!
        @brief Nothing to close.
        """


def make_tcp_master(sock):
    """!
    @brief A pymavlink mavtcp connection on a fake socket.
    @param sock  The fake socket.
    @return The connection.
    """
    tcp = object.__new__(mavutil.mavtcp)  # no real socket
    tcp.port = sock
    tcp.address = ("127.0.0.1", 5760)
    tcp.autoreconnect = False
    return tcp


@pytest.mark.parametrize("sock", [
    _ClosedSocket(),                                                    # EOF -> handle_eof
    _ClosedSocket(ConnectionResetError(errno.ECONNRESET, "reset")),     # -> handle_disconnect
])
def test_tcp_peer_close_raises_instead_of_spinning(sock, capsys):
    tcp = make_tcp_master(sock)
    opened = Link._open(LinkConfig(device="tcp:127.0.0.1:5760"), lambda device, **kw: tcp)
    assert opened is tcp
    with pytest.raises(ConnectionResetError):
        tcp.recv(16)
    with pytest.raises(ConnectionResetError):
        tcp.handle_eof()
    with pytest.raises(ConnectionResetError):
        tcp.handle_disconnect()
    assert "EOF on TCP socket" not in capsys.readouterr().out


def test_non_tcp_connections_are_not_patched():
    master = FakeMaster()
    Link._open(LinkConfig(device="fake"), lambda device, **kw: master)
    assert "handle_eof" not in master.__dict__


def test_heartbeat_failure_log_is_rate_limited(caplog):
    master = FakeMaster([copter_heartbeat()])

    def broken(*args, **kwargs):
        raise OSError("port gone")

    master.mav.heartbeat_send = broken
    with caplog.at_level(logging.ERROR, logger=LINK_LOGGER):
        with connect(master, heartbeat_hz=100):
            time.sleep(1.5)  # ~150 failures
    logged = sum("heartbeat send failed" in r.getMessage() for r in caplog.records)
    assert 1 <= logged <= 2
