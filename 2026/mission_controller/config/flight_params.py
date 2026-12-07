"""!
@file
@brief Flight-time settings for the Jetson handover (one target / one payload per flight).
"""

from dataclasses import dataclass
from typing import Union


@dataclass
class HandoverConfig:
    """!
    @brief Everything the handover controller needs, in SI units.

    Values marked DECIDED were chosen by the team; values marked TUNE are
    starting points that have not been flight-tested.

    @throws ValueError  A value is out of range (checked on construction).
    """

    ## Serial device to the Cube (the Jetson's UART, wired to TELEM2).
    device: str = "/dev/ttyTHS1"
    ## Serial baud rate, bits/s. Must match the Cube's SERIALn_BAUD.
    baud: int = 921600

    ## Altitude above home the FC descends to before the handover, metres. The
    ## Jetson only centres if it is within drop_alt_tolerance_m of this when the
    ## handover starts. DECIDED: 7.62 (25 ft).
    drop_alt_m: float = 7.62
    ## Allowed difference from drop_alt_m at the start of the handover, metres. TUNE.
    drop_alt_tolerance_m: float = 1.0
    ## Release servo output. The FC fires it from the mission's DO_SET_SERVO item,
    ## which must use this channel to be found. DECIDED: 7 (ball).
    servo_channel: int = 7
    ## Release PWM expected in the mission's DO_SET_SERVO, microseconds. Only used
    ## to warn when the mission sets something else. DECIDED: 1900.
    servo_release_pwm_us: int = 1900

    ## Clamp on the centring velocity, m/s. DECIDED: 0.5.
    max_horizontal_speed_m_s: float = 0.5
    ## Centring velocity per metre of ground offset, (m/s) per m. TUNE.
    horizontal_gain_per_s: float = 0.5
    ## Ground offset that counts as centred, metres. DECIDED: 0.5.
    center_tolerance_m: float = 0.5
    ## How long it must stay centred before handing back to the FC (which then
    ## releases), seconds. DECIDED: 2.0.
    center_hold_s: float = 2.0
    ## Hold and search this long after losing the target, then hand back skipping
    ## the release, seconds. DECIDED: 10.0.
    lost_lock_timeout_s: float = 10.0

    ## Velocity setpoint rate, Hz. Must be well above 1 / GUID_TIMEOUT (3 s). TUNE.
    command_rate_hz: float = 10.0
    ## A detection older than this counts as no detection, seconds. TUNE.
    detection_max_age_s: float = 0.5
    ## Position/attitude older than this stops guidance (zero velocity), seconds. TUNE.
    telemetry_max_age_s: float = 1.0

    ## Camera horizontal field of view, degrees (ELP camera at 1920x1080).
    camera_hfov_deg: float = 65.0
    ## Camera vertical field of view, degrees (ELP camera at 1920x1080).
    camera_vfov_deg: float = 39.4
    ## OpenCV camera index (0 = /dev/video0) or a device path.
    camera_index: Union[int, str] = 0
    ## Capture width to request, pixels. The FOV above is for 1920x1080.
    camera_width_px: int = 1920
    ## Capture height to request, pixels.
    camera_height_px: int = 1080
    ## Capture pixel format to request; MJPG lets 1080p run at full rate over USB 2.
    camera_fourcc: str = "MJPG"
    ## The run refuses to start if the camera gives no frame within this, seconds.
    camera_startup_timeout_s: float = 5.0
    ## Detector mode of VisionPipeline: 'red_bullseye' or 'bw_square'.
    target_type: str = "red_bullseye"

    ## The Cube SERIALn port the Jetson is wired to (TELEM2 = 2). Only used to read
    ## and report that port's settings.
    fc_serial_port: int = 2

    def __post_init__(self) -> None:
        """!
        @brief Validates the values.
        @throws ValueError  A value is out of range.
        """
        positive = ("drop_alt_m", "drop_alt_tolerance_m", "max_horizontal_speed_m_s",
                    "horizontal_gain_per_s", "center_tolerance_m", "lost_lock_timeout_s",
                    "command_rate_hz", "detection_max_age_s", "telemetry_max_age_s",
                    "camera_width_px", "camera_height_px", "camera_startup_timeout_s")
        for name in positive:
            if getattr(self, name) <= 0:
                raise ValueError("%s must be > 0" % name)
        if self.center_hold_s < 0:
            raise ValueError("center_hold_s must be >= 0")
        if self.command_rate_hz < 2.0:
            raise ValueError("command_rate_hz must be >= 2 Hz (GUID_TIMEOUT stops the vehicle)")
        if not 0 < self.camera_hfov_deg < 180 or not 0 < self.camera_vfov_deg < 180:
            raise ValueError("camera FOV must be between 0 and 180 degrees")
        if not 1 <= self.servo_channel <= 16:
            raise ValueError("servo_channel must be 1-16")
