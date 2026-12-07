"""!
@file
@brief Red-bullseye / square detector, copied from 2025/competition/jetson_rescue/camera.py.

Detection code (_find_red_bullseye, _find_bw_square) is unchanged. Changes for
flight use: it implements TargetDetector, records when each frame was captured
(so a frozen camera reads as "no target" instead of a stale target), reports
the real frame size, logs instead of printing, and close() is idempotent and
can't hang.

Capture settings: the 65 x 39.4 deg FOV used by guidance is the ELP
USB12MP02AF at 1920x1080 (16:9). Left to itself, OpenCV may open the camera
at a different size (often 640x480, 4:3), where that FOV is wrong. So the
pipeline asks for a size and pixel format (MJPG, so 1080p runs at full rate
over USB 2), logs what the camera actually gave, and wait_for_frame() lets
the run refuse to fly without a working camera.
"""

import logging
import math
import sys
import threading
import time
from typing import Any, Optional, Tuple, Union

import cv2
import numpy as np

from mission_controller.vision.detector import Detection, TargetDetector

## Module logger.
logger = logging.getLogger(__name__)

## At most one "camera read failing" warning per this many seconds.
_READ_FAIL_LOG_S = 5.0
## Longest close() waits for the capture thread, seconds. A USB camera that
## was unplugged can block cap.read() for a long time.
_CLOSE_TIMEOUT_S = 2.0

## Pixel position `(x, y)`, or `(None, None)` when nothing was found.
PixelOrNone = Tuple[Optional[int], Optional[int]]


class VisionPipeline(TargetDetector):
    """!
    @brief OpenCV camera with a capture thread and a red-bullseye / square detector.
    """

    def __init__(self, camera_index: Union[int, str] = 0, target_type: str = 'red_bullseye',
                 width: Optional[int] = None, height: Optional[int] = None,
                 fourcc: Optional[str] = None) -> None:
        """!
        @brief Opens the camera and starts the capture thread.

        A camera that can't be opened is logged, not raised: wait_for_frame()
        then returns None and the run refuses to start.

        @param camera_index  OpenCV index (0 = /dev/video0) or a device path.
        @param target_type   'red_bullseye' or 'bw_square'.
        @param width         Requested frame width (None = camera default).
        @param height        Requested frame height (None = camera default).
        @param fourcc        Requested pixel format, e.g. 'MJPG' (None = camera default).
        """
        ## The OpenCV capture device.
        if sys.platform.startswith("linux"):
            self.cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
        else:
            self.cap = cv2.VideoCapture(camera_index)
        ## Detector mode: 'red_bullseye' or 'bw_square'.
        self.target_type = target_type

        if not self.cap.isOpened():
            logger.error("[VISION] Error: Could not open camera %r.", camera_index)
        else:
            # V4L2 wants the pixel format before the size.
            if fourcc:
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter.fourcc(*fourcc))
            if width:
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            if height:
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            logger.info("[VISION] Camera %r: asked for %sx%s %s, driver reports %dx%d @ %.0f fps",
                        camera_index, width or "default", height or "default", fourcc or "",
                        int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                        int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                        self.cap.get(cv2.CAP_PROP_FPS))

        ## Number of failed cap.read() calls.
        self.read_failures = 0
        ## `time.monotonic()` of the last read-failure warning.
        self._last_fail_log = float("-inf")
        ## Whether the newest read succeeded.
        self.ret = False
        ## The newest frame (BGR image), or None.
        self.frame = None  # type: Any
        ## `time.monotonic()` when `frame` was captured, or None.
        self.frame_time = None  # type: Optional[float]
        ## False once close() has been called; stops the capture thread.
        self.running = True
        ## Guards ret, frame and frame_time.
        self.lock = threading.Lock()

        ## The capture thread (keeps only the freshest frame).
        self.thread = threading.Thread(target=self._update_frame, name="camera-capture",
                                       daemon=True)
        self.thread.start()
        logger.info("[VISION] Daemon thread active. Mode: %s", self.target_type.upper())

    def _update_frame(self) -> None:
        """!
        @brief Capture thread body: keeps reading so `frame` is always the freshest one.
        """
        while self.running:
            if self.cap.isOpened():
                ret, frame = self.cap.read()
                with self.lock:
                    self.ret = ret
                    self.frame = frame
                    if ret:
                        self.frame_time = time.monotonic()
                if not ret:
                    self.read_failures += 1
                    now = time.monotonic()
                    if now - self._last_fail_log > _READ_FAIL_LOG_S:
                        logger.warning("[VISION] Camera read failing (%d failed reads so far); "
                                       "guidance sees no target", self.read_failures)
                        self._last_fail_log = now
            # Prevent thread starvation / CPU pegging on the Jetson.
            time.sleep(0.01)

    def wait_for_frame(self, timeout_s: float) -> Optional[Tuple[int, int]]:
        """!
        @brief Waits for the first captured frame.
        @param timeout_s  Longest wait, seconds.
        @return The frame size `(width, height)`, or None if none arrived in time.
        """
        deadline = time.monotonic() + timeout_s
        while True:
            with self.lock:
                if self.ret and self.frame is not None:
                    height, width = self.frame.shape[:2]
                    return width, height
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.05)

    def detect(self) -> Optional[Detection]:
        """!
        @brief Finds the target in the newest frame.
        @return The detection in full-resolution pixels with the frame size and capture
                time, or None if there is no frame or the target isn't seen.
        """
        with self.lock:
            if not self.ret or self.frame is None or self.frame_time is None:
                return None
            frame = self.frame.copy()
            frame_time = self.frame_time
        if self.target_type == 'red_bullseye':
            x, y = self._find_red_bullseye(frame)
        elif self.target_type == 'bw_square':
            x, y = self._find_bw_square(frame)
        else:
            return None
        if x is None or y is None:
            return None
        height, width = frame.shape[:2]
        return Detection(x, y, width, height, frame_time)

    def _find_red_bullseye(self, frame: Any) -> PixelOrNone:
        """!
        @brief Finds a round red target (Package Drop & Package Delivery).

        Works on a 640x480 copy (with CLAHE against sun glare) and scales the
        centre back to the frame's resolution.

        @param frame  BGR image.
        @return The target centre in `frame` pixels, or `(None, None)`.
        """
        orig_h, orig_w = frame.shape[:2]
        proc_w, proc_h = 640, 480
        resized = cv2.resize(frame, (proc_w, proc_h))

        # CLAHE to neutralise Mojave specular sun glare.
        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        v_clahe = clahe.apply(v)
        hsv_clahe = cv2.merge((h, s, v_clahe))

        # Red hue wraps around the HSV spectrum.
        mask1 = cv2.inRange(hsv_clahe, np.array([0, 120, 70]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv_clahe, np.array([170, 120, 70]), np.array([180, 255, 255]))
        red_mask = mask1 + mask2

        # Clean up noise.
        kernel = np.ones((5, 5), np.uint8)
        cleaned = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(cleaned, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 100:
                continue  # low threshold because of the 640x480 scaling

            perimeter = cv2.arcLength(contour, True)
            if perimeter == 0:
                continue

            circularity = 4 * math.pi * (area / (perimeter * perimeter))
            if 0.7 < circularity < 1.2:
                M = cv2.moments(contour)
                if M["m00"] != 0:
                    px_x = int(M["m10"] / M["m00"])
                    px_y = int(M["m01"] / M["m00"])
                    # Scale back to the native resolution for geolocation.
                    return int(px_x * (orig_w / proc_w)), int(px_y * (orig_h / proc_h))
        return None, None

    def _find_bw_square(self, frame: Any) -> PixelOrNone:
        """!
        @brief Finds a black/white square (Target Localization, GCPs).
        @param frame  BGR image.
        @return The square's centre in `frame` pixels, or `(None, None)`.
        """
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, thresh = cv2.threshold(blur, 100, 255, cv2.THRESH_BINARY)

        kernel = np.ones((5, 5), np.uint8)
        cleaned = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(cleaned, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 1000:
                peri = cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, 0.04 * peri, True)

                if len(approx) == 4:
                    M = cv2.moments(contour)
                    if M["m00"] != 0:
                        return int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
        return None, None

    def close(self) -> None:
        """!
        @brief Stops the capture thread and releases the camera. Safe to call more than once.

        Waits at most _CLOSE_TIMEOUT_S for the thread, so a hung camera can't
        stop the run from exiting.
        """
        if not self.running:
            return
        self.running = False
        self.thread.join(timeout=_CLOSE_TIMEOUT_S)
        if self.thread.is_alive():
            logger.warning("[VISION] Capture thread still blocked after %.0f s; releasing anyway",
                           _CLOSE_TIMEOUT_S)
        self.cap.release()
        logger.info("[VISION] Hardware released cleanly.")
