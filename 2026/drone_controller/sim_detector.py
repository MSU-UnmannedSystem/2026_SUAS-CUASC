"""!
@file
@brief SITL stand-in for the camera: projects a fixed target GPS point into the image.

SITL has no camera, so this detector computes where a target at a known
lat/lon would appear in a straight-down camera (image top = nose), from the
vehicle's own GLOBAL_POSITION_INT and ATTITUDE. It inverts
guidance.camera_geometry.pixel_to_ground_offset, so guidance sees the same
pixels a real camera would. Used by run_sitl.py (SITL only).
"""

import logging
import math
import time
from typing import Any, Optional, Tuple

from mission_controller.vehicle.link import Link
from mission_controller.vision.detector import Detection, TargetDetector

## Module logger.
logger = logging.getLogger(__name__)

## Metres per degree of latitude (and of longitude at the equator).
_M_PER_DEG_LAT = 111319.5
## Below this height (m) the simulated camera sees nothing (on the ground).
_MIN_ALT_M = 0.5


class SimTargetDetector(TargetDetector):
    """!
    @brief Reports a simulated target at a fixed GPS position.
    """

    def __init__(self, link: Link, target_lat_deg: float, target_lon_deg: float,
                 hfov_deg: float = 65.0, vfov_deg: float = 39.4, width_px: int = 1920,
                 height_px: int = 1080, hide_after_s: Optional[float] = None) -> None:
        """!
        @param link            Connected link (reads GLOBAL_POSITION_INT and ATTITUDE).
        @param target_lat_deg  Target latitude, degrees.
        @param target_lon_deg  Target longitude, degrees.
        @param hfov_deg        Camera horizontal field of view, degrees.
        @param vfov_deg        Camera vertical field of view, degrees.
        @param width_px        Simulated frame width, pixels.
        @param height_px       Simulated frame height, pixels.
        @param hide_after_s    If set, the target disappears for good this many seconds
                               after the first detection (to test lost-lock handling).
        """
        ## Connected link.
        self.link = link
        ## Target latitude, degrees.
        self.target_lat_deg = target_lat_deg
        ## Target longitude, degrees.
        self.target_lon_deg = target_lon_deg
        ## tan(hfov / 2).
        self.tan_half_h = math.tan(math.radians(hfov_deg) / 2.0)
        ## tan(vfov / 2).
        self.tan_half_v = math.tan(math.radians(vfov_deg) / 2.0)
        ## Simulated frame width, pixels.
        self.width_px = width_px
        ## Simulated frame height, pixels.
        self.height_px = height_px
        ## Seconds after the first detection when the target disappears, or None.
        self.hide_after_s = hide_after_s
        ## `time.monotonic()` of the first detection, or None.
        self._first_seen = None  # type: Optional[float]
        ## True once the "target hidden" warning has been logged.
        self._hidden_logged = False

    def _pixel(self, pos: Any, att: Any) -> Optional[Tuple[float, float]]:
        """!
        @brief Where the target appears in the simulated frame.
        @param pos  GLOBAL_POSITION_INT.
        @param att  ATTITUDE.
        @return `(x_px, y_px)`, or None if on the ground or the target is outside the frame.
        """
        alt_m = pos.relative_alt / 1000.0
        if alt_m <= _MIN_ALT_M:
            return None
        lat = pos.lat / 1e7
        north_m = (self.target_lat_deg - lat) * _M_PER_DEG_LAT
        east_m = ((self.target_lon_deg - pos.lon / 1e7)
                  * _M_PER_DEG_LAT * math.cos(math.radians(lat)))
        yaw = att.yaw
        forward_m = north_m * math.cos(yaw) + east_m * math.sin(yaw)
        right_m = -north_m * math.sin(yaw) + east_m * math.cos(yaw)
        # Inverse of camera_geometry: undo the roll / pitch tilt, then the pinhole.
        right_angle = math.atan2(right_m, alt_m) - att.roll
        forward_angle = math.atan2(forward_m, alt_m) + att.pitch
        nx = math.tan(right_angle) / self.tan_half_h
        ny = -math.tan(forward_angle) / self.tan_half_v
        if abs(nx) > 1.0 or abs(ny) > 1.0:
            return None
        return self.width_px / 2.0 * (1 + nx), self.height_px / 2.0 * (1 + ny)

    def detect(self) -> Optional[Detection]:
        """!
        @brief The simulated target in the "newest frame" (the latest telemetry).
        @return The detection, timestamped with the position's receive time (so stale
                telemetry reads as a stale detection), or None if not visible or hidden.
        """
        pos, pos_rx = self.link.latest_with_time("GLOBAL_POSITION_INT")
        att = self.link.latest("ATTITUDE")
        if pos is None or pos_rx is None or att is None:
            return None
        pixel = self._pixel(pos, att)
        if pixel is None:
            return None
        now = time.monotonic()
        if self._first_seen is None:
            self._first_seen = now
        if self.hide_after_s is not None and now - self._first_seen >= self.hide_after_s:
            if not self._hidden_logged:
                logger.warning("[SIM] Target hidden (simulated lost lock)")
                self._hidden_logged = True
            return None
        return Detection(pixel[0], pixel[1], self.width_px, self.height_px, pos_rx)

    def wait_for_frame(self, timeout_s: float) -> Optional[Tuple[int, int]]:
        """!
        @brief The simulated camera always has a frame.
        @param timeout_s  Unused.
        @return `(width_px, height_px)`.
        """
        return self.width_px, self.height_px

    def close(self) -> None:
        """!
        @brief Nothing to release.
        """
