"""!
@file
@brief The interface guidance uses to ask "where is the target in the image?".

Today's implementation is the copied red-bullseye VisionPipeline
(vision/camera.py). A YOLO detector can replace it by implementing the same
three methods; nothing in guidance needs to change.
"""

from typing import NamedTuple, Optional, Tuple


class Detection(NamedTuple):
    """!
    @brief One target detection in one camera frame.
    """

    ## Target column in the full-resolution frame, pixels (0 = left edge).
    x_px: float
    ## Target row in the full-resolution frame, pixels (0 = top edge, towards the nose).
    y_px: float
    ## Width of the frame the detection came from, pixels.
    width_px: int
    ## Height of the frame the detection came from, pixels.
    height_px: int
    ## `time.monotonic()` when the frame was captured, seconds.
    captured_at: float


class TargetDetector:
    """!
    @brief Base class for target detectors (real camera, YOLO, or simulated).

    Subclasses implement detect(), wait_for_frame() and close().
    """

    def detect(self) -> Optional[Detection]:
        """!
        @brief Finds the target in the newest frame.
        @return The detection, or None if the target is not seen (or there is no frame).
        """
        raise NotImplementedError

    def wait_for_frame(self, timeout_s: float) -> Optional[Tuple[int, int]]:
        """!
        @brief Waits for the first frame, so a run can refuse to start without a camera.
        @param timeout_s  Longest wait, in seconds.
        @return The frame size `(width_px, height_px)`, or None if no frame arrived in time.
        """
        raise NotImplementedError

    def close(self) -> None:
        """!
        @brief Releases the camera / model. Safe to call more than once.
        """
