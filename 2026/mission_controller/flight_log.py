"""!
@file
@brief Per-run log files: every run gets its own files in `logs/`.

All files for one run share a stem, `<YYYY-MM-DD>_<HH-MM-SS>_<name>`, e.g.
`2026-11-05_14-32-10_flight`:

- `<stem>.log`: everything the Jetson logs (DEBUG and up), the FC's
  STATUSTEXT messages, and every mode / arm / mission-item / link change.
- `<stem>_telemetry.csv`: the FC's state, sampled for the whole run
  (position, attitude, mode, mission item, GPS, battery, release servo).
- `<stem>_handover.csv`: one row per guidance tick during the handover:
  what the camera saw, the ground offset it became, and the velocity sent.

Every line is flushed as it is written, so a crash or power cut loses at
most the line being written.

The date comes from the Jetson's clock. Without network time or a charged
RTC battery it can be wrong, but the files still sort and never collide.
"""

import csv
import datetime
import logging
import math
import os
import queue
import re
import threading
import time
from typing import Any, Dict, List, Optional, Sequence

from mission_controller.vehicle import commands
from mission_controller.vehicle.link import Link, Subscription

## Module logger.
logger = logging.getLogger(__name__)
## Logger for what the FC says and does (STATUSTEXT, mode / arm / item changes).
fc_logger = logging.getLogger("fc")

## mission_controller/logs: where hardware runs write their files.
DEFAULT_LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")

## Line format of the .log file.
_FILE_FORMAT = "%(asctime)s.%(msecs)03d %(levelname)-7s %(name)s: %(message)s"
## Date format of the .log file.
_FILE_DATE_FORMAT = "%Y-%m-%d %H:%M:%S"
## Line format on the console.
_CONSOLE_FORMAT = "%(asctime)s %(levelname)-7s %(name)s: %(message)s"
## Date format on the console.
_CONSOLE_DATE_FORMAT = "%H:%M:%S"


def safe_name(name: str) -> str:
    """!
    @brief Turns a run label into something safe for a file name.
    @param name  The label, e.g. `"Field test 1"`.
    @return e.g. `"Field-test-1"`; `"run"` if nothing usable is left.
    """
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "-", name).strip("-")
    return cleaned or "run"


def run_stem(log_dir: str, name: str, now: Optional[datetime.datetime] = None) -> str:
    """!
    @brief Chooses the path stem for a new run's files.
    @param log_dir  Folder for the files.
    @param name     Run label.
    @param now      Time for the name (default: now).
    @return `<log_dir>/<date>_<time>_<name>`, with `_2`, `_3`... if that's taken.
    """
    now = datetime.datetime.now() if now is None else now
    base = os.path.join(log_dir, "%s_%s" % (now.strftime("%Y-%m-%d_%H-%M-%S"), safe_name(name)))
    stem, n = base, 1
    while os.path.exists(stem + ".log"):
        n += 1
        stem = "%s_%d" % (base, n)
    return stem


class RunLog:
    """!
    @brief The log files of one run. Create with start(), finish with close().
    """

    def __init__(self, stem: str) -> None:
        """!
        @param stem  Path of the files without extension (see run_stem()).
        """
        ## Path of the files without extension.
        self.stem = stem
        ## The text log.
        self.log_path = stem + ".log"
        ## The whole-run telemetry CSV.
        self.telemetry_path = stem + "_telemetry.csv"
        ## The per-tick handover CSV.
        self.handover_path = stem + "_handover.csv"
        ## Handlers this run added to the root logger.
        self._handlers = []  # type: List[logging.Handler]

    @classmethod
    def start(cls, log_dir: str, name: str, console_level: int = logging.INFO,
              now: Optional[datetime.datetime] = None) -> "RunLog":
        """!
        @brief Creates `log_dir` if needed and sends all logging to the console and a new file.
        @param log_dir        Folder for the run's files.
        @param name           Label for the file names (e.g. "flight", "bench", "field-test-1").
        @param console_level  Lowest level shown on the console; the file gets DEBUG and up.
        @param now            Time for the file name (default: now).
        @return The new RunLog.
        """
        os.makedirs(log_dir, exist_ok=True)
        run = cls(run_stem(log_dir, name, now))
        file_handler = logging.FileHandler(run.log_path, encoding="utf-8")
        file_handler.setLevel(logging.DEBUG)
        file_handler.setFormatter(logging.Formatter(_FILE_FORMAT, _FILE_DATE_FORMAT))
        console = logging.StreamHandler()
        console.setLevel(console_level)
        console.setFormatter(logging.Formatter(_CONSOLE_FORMAT, _CONSOLE_DATE_FORMAT))
        root = logging.getLogger()
        root.setLevel(logging.DEBUG)
        for handler in (file_handler, console):
            root.addHandler(handler)
            run._handlers.append(handler)
        return run

    def written(self) -> List[str]:
        """!
        @brief The run's files that exist on disk.
        @return Paths, in the order log, telemetry, handover.
        """
        return [p for p in (self.log_path, self.telemetry_path, self.handover_path)
                if os.path.exists(p)]

    def close(self) -> None:
        """!
        @brief Detaches and closes this run's handlers. Safe to call more than once.
        """
        root = logging.getLogger()
        for handler in self._handlers:
            root.removeHandler(handler)
            handler.close()
        self._handlers = []


class CsvLog:
    """!
    @brief A CSV file written a row at a time, flushed after every row. Thread-safe.

    A `wall_time` column (local time, ms) is added in front of the fields.
    Values that are None are written as empty cells; unknown keys are ignored.
    """

    def __init__(self, path: str, fields: Sequence[str]) -> None:
        """!
        @brief Creates the file and writes the header.
        @param path    File to create (overwritten if it exists).
        @param fields  Column names, after `wall_time`.
        """
        ## The CSV file's path.
        self.path = path
        ## Column names, `wall_time` first.
        self.fields = ("wall_time",) + tuple(fields)
        ## Guards the file.
        self._lock = threading.Lock()
        ## The open file.
        self._file = open(path, "w", newline="", encoding="utf-8")
        ## Writes rows to _file.
        self._writer = csv.DictWriter(self._file, self.fields, extrasaction="ignore")
        self._writer.writeheader()
        self._file.flush()
        ## Number of rows written (not counting the header).
        self.rows = 0

    def write(self, row: Dict[str, Any]) -> None:
        """!
        @brief Appends one row and flushes it. Ignored after close().
        @param row  Column name -> value.
        """
        with self._lock:
            if self._file.closed:
                return
            out = {k: ("" if v is None else v) for k, v in row.items()}
            out["wall_time"] = datetime.datetime.now().isoformat(sep=" ", timespec="milliseconds")
            self._writer.writerow(out)
            self._file.flush()
            self.rows += 1

    def close(self) -> None:
        """!
        @brief Closes the file. Safe to call more than once.
        """
        with self._lock:
            if not self._file.closed:
                self._file.close()


## Columns of the telemetry CSV.
TELEMETRY_FIELDS = (
    "t_s", "link_up", "heartbeat_age_s", "mode", "armed", "mission_seq",
    "lat_deg", "lon_deg", "rel_alt_m", "roll_deg", "pitch_deg", "yaw_deg",
    "groundspeed_m_s", "climb_m_s", "gps_fix", "satellites", "battery_v", "release_servo_us",
)

## STATUSTEXT severities up to this one (MAV_SEVERITY_WARNING and more severe)
## are logged as warnings.
_STATUSTEXT_WARNING = 4


def _rounded(value: Optional[float], digits: int, scale: float = 1.0) -> Optional[float]:
    """!
    @brief Scales and rounds a value that may be missing.
    @param value   The value, or None.
    @param digits  Decimal places.
    @param scale   Multiplier applied before rounding.
    @return The rounded value, or None.
    """
    return None if value is None else round(value * scale, digits)


class TelemetryRecorder(threading.Thread):
    """!
    @brief Records the FC's state for the whole run.

    Every `1 / rate_hz` s it writes a telemetry CSV row, logs the FC's
    STATUSTEXT messages, and logs changes of link state, mode, arming and
    mission item. It only reads the Link's cache and a STATUSTEXT
    subscription, so it never sends anything and can't affect guidance.
    """

    def __init__(self, link: Link, csv_path: str, servo_channel: int,
                 rate_hz: float = 2.0) -> None:
        """!
        @param link           Connected link.
        @param csv_path       Telemetry CSV to create.
        @param servo_channel  Release servo output to record.
        @param rate_hz        Sample rate, Hz.
        """
        super().__init__(name="telemetry-recorder", daemon=True)
        ## Connected link.
        self.link = link
        ## The telemetry CSV.
        self.csv = CsvLog(csv_path, TELEMETRY_FIELDS)
        ## SERVO_OUTPUT_RAW field of the release servo, e.g. "servo7_raw".
        self.servo_field = "servo%d_raw" % servo_channel
        ## Time between samples, seconds.
        self.period_s = 1.0 / rate_hz
        ## Set by stop().
        self._stop_event = threading.Event()
        ## `time.monotonic()` when recording started; t_s is relative to it.
        self._start = time.monotonic()
        ## Last value of each watched state (for change logging).
        self._last = {}  # type: Dict[str, Any]
        ## `time.monotonic()` of the last logged recording error.
        self._last_error_log = float("-inf")

    def stop(self) -> None:
        """!
        @brief Stops the thread, records one last sample (e.g. the final disarm) and closes the CSV.
        """
        self._stop_event.set()
        was_running = self.is_alive()
        if was_running:
            self.join(timeout=2.0)
        if was_running and not self.is_alive():
            try:
                self.sample()
            except Exception:
                logger.exception("Final telemetry sample failed")
        self.csv.close()

    def run(self) -> None:
        """!
        @brief Thread body: sample every period until stop(); errors are logged, never raised.
        """
        with self.link.subscribe("STATUSTEXT") as sub:
            while True:
                try:
                    self._drain_statustext(sub)
                    self.sample()
                except Exception:  # recording must never take the run down
                    now = time.monotonic()
                    if now - self._last_error_log > 10.0:
                        logger.exception("Telemetry recording error")
                        self._last_error_log = now
                if self._stop_event.wait(self.period_s):
                    return

    def _drain_statustext(self, sub: Subscription) -> None:
        """!
        @brief Logs every queued STATUSTEXT from the FC.
        @param sub  The STATUSTEXT subscription.
        """
        while True:
            try:
                msg = sub.get(timeout=0)
            except queue.Empty:
                return
            if msg.get_srcSystem() != self.link.target_system:
                continue
            level = logging.WARNING if msg.severity <= _STATUSTEXT_WARNING else logging.INFO
            fc_logger.log(level, "FC says: %s", msg.text)

    def _changed(self, key: str, value: Any, message: str, *args: Any) -> None:
        """!
        @brief Logs `message` if a watched value changed since the last sample.

        The first value seen is only remembered, not logged.

        @param key      Name of the watched value.
        @param value    Its current value.
        @param message  Log format string.
        @param args     Log format arguments.
        """
        if key in self._last and self._last[key] != value:
            fc_logger.info(message, *args)
        self._last[key] = value

    def sample(self) -> Dict[str, Any]:
        """!
        @brief Writes one CSV row and logs any state change.
        @return The row written.
        """
        link = self.link
        mode = commands.current_mode(link)
        armed = commands.is_armed(link)
        seq = commands.mission_current_seq(link)
        pos = link.latest_fresh("GLOBAL_POSITION_INT", 2.0)
        att = link.latest_fresh("ATTITUDE", 2.0)
        hud = link.latest_fresh("VFR_HUD", 2.0)
        gps = link.latest_fresh("GPS_RAW_INT", 3.0)
        sys_status = link.latest_fresh("SYS_STATUS", 3.0)
        servo = link.latest_fresh("SERVO_OUTPUT_RAW", 3.0)
        up = link.is_up

        self._changed("link_up", up, "Link %s", "UP again" if up else "DOWN")
        self._changed("mode", mode, "Mode %s -> %s", self._last.get("mode"), mode)
        if armed is not None:
            self._changed("armed", armed, "%s", "ARMED" if armed else "DISARMED")
        if seq is not None:
            self._changed("seq", seq, "Mission item %s -> %s", self._last.get("seq"), seq)
        release_us = None if servo is None else getattr(servo, self.servo_field, None)
        if release_us is not None:
            self._changed("servo", release_us, "Release output %s: %s -> %s us", self.servo_field,
                          self._last.get("servo"), release_us)

        row = {
            "t_s": round(time.monotonic() - self._start, 2),
            "link_up": int(up),
            "heartbeat_age_s": round(min(link.age("HEARTBEAT"), 9999.0), 2),
            "mode": mode,
            "armed": None if armed is None else int(armed),
            "mission_seq": seq,
            "lat_deg": None if pos is None else _rounded(pos.lat, 7, 1e-7),
            "lon_deg": None if pos is None else _rounded(pos.lon, 7, 1e-7),
            "rel_alt_m": None if pos is None else _rounded(pos.relative_alt, 2, 1e-3),
            "roll_deg": None if att is None else round(math.degrees(att.roll), 1),
            "pitch_deg": None if att is None else round(math.degrees(att.pitch), 1),
            "yaw_deg": None if att is None else round(math.degrees(att.yaw), 1),
            "groundspeed_m_s": None if hud is None else round(hud.groundspeed, 2),
            "climb_m_s": None if hud is None else round(hud.climb, 2),
            "gps_fix": None if gps is None else gps.fix_type,
            "satellites": None if gps is None else gps.satellites_visible,
            "battery_v": None if sys_status is None
            else _rounded(sys_status.voltage_battery, 2, 1e-3),
            "release_servo_us": release_us,
        }
        self.csv.write(row)
        return row
