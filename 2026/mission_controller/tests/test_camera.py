"""The copied VisionPipeline, without a real camera (skipped if OpenCV isn't installed)."""

import threading
import time

import pytest

## OpenCV (the tests are skipped without it).
cv2 = pytest.importorskip("cv2")
## NumPy.
np = pytest.importorskip("numpy")

from mission_controller.vision.camera import VisionPipeline  # noqa: E402
from mission_controller.vision.detector import TargetDetector  # noqa: E402


def pipeline_with_frame(frame):
    """A VisionPipeline that never opened a camera, holding one captured frame."""
    vp = object.__new__(VisionPipeline)
    vp.target_type = "red_bullseye"
    vp.lock = threading.Lock()
    vp.ret = True
    vp.frame = frame
    vp.frame_time = time.monotonic()
    vp.running = False
    return vp


def test_detects_red_disc_in_full_resolution_coordinates():
    frame = np.zeros((1080, 1920, 3), np.uint8)
    cv2.circle(frame, (1400, 300), 80, (0, 0, 255), -1)       # BGR red
    det = pipeline_with_frame(frame).detect()
    assert isinstance(pipeline_with_frame(frame), TargetDetector)
    assert det is not None
    assert (det.width_px, det.height_px) == (1920, 1080)
    assert abs(det.x_px - 1400) < 10 and abs(det.y_px - 300) < 10


def test_no_target_and_no_frame():
    assert pipeline_with_frame(np.zeros((480, 640, 3), np.uint8)).detect() is None
    vp = pipeline_with_frame(None)
    vp.ret = False
    assert vp.detect() is None


def test_wait_for_frame_reports_the_real_size():
    vp = pipeline_with_frame(np.zeros((1080, 1920, 3), np.uint8))
    assert vp.wait_for_frame(0.1) == (1920, 1080)
    vp.frame, vp.ret = None, False
    start = time.monotonic()
    assert vp.wait_for_frame(0.2) is None
    assert time.monotonic() - start >= 0.2


def test_missing_camera_gives_no_frame_and_closes_cleanly():
    vp = VisionPipeline(camera_index="/dev/video-does-not-exist", width=1920, height=1080,
                        fourcc="MJPG")
    try:
        assert vp.wait_for_frame(0.3) is None
        assert vp.detect() is None
    finally:
        vp.close()
    vp.close()  # idempotent


def test_close_never_hangs_on_a_blocked_camera(monkeypatch):
    """An unplugged USB camera can block cap.read(); close() must still return."""
    from mission_controller.vision import camera as camera_module
    monkeypatch.setattr(camera_module, "_CLOSE_TIMEOUT_S", 0.2)
    unblock = threading.Event()

    class StuckCap:
        """!
        @brief A capture device whose release is recorded.
        """
        ## True once release() was called.
        released = False

        def release(self):
            """!
            @brief Records the release.
            """
            self.released = True

    vp = pipeline_with_frame(None)
    cap = StuckCap()
    monkeypatch.setattr(vp, "cap", cap, raising=False)
    vp.running = True
    vp.thread = threading.Thread(target=unblock.wait, daemon=True)   # a read that never returns
    vp.thread.start()
    start = time.monotonic()
    vp.close()
    assert time.monotonic() - start < 1.0
    assert cap.released and not vp.running
    unblock.set()


def test_detects_black_white_square():
    frame = np.full((480, 640, 3), 0, np.uint8)
    cv2.rectangle(frame, (200, 150), (320, 270), (255, 255, 255), -1)
    vp = pipeline_with_frame(frame)
    vp.target_type = "bw_square"
    det = vp.detect()
    assert det is not None and abs(det.x_px - 260) < 5 and abs(det.y_px - 210) < 5


def test_unknown_target_type_detects_nothing():
    frame = np.zeros((1080, 1920, 3), np.uint8)
    cv2.circle(frame, (900, 500), 80, (0, 0, 255), -1)
    vp = pipeline_with_frame(frame)
    vp.target_type = "yolo"
    assert vp.detect() is None


def test_detection_carries_the_capture_time():
    frame = np.zeros((1080, 1920, 3), np.uint8)
    cv2.circle(frame, (900, 500), 80, (0, 0, 255), -1)
    vp = pipeline_with_frame(frame)
    vp.frame_time = 123.0
    det = vp.detect()
    assert det is not None and det.captured_at == 123.0     # so guidance can tell it's stale
