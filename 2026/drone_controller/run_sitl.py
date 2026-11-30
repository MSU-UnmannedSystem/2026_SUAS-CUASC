"""Jetson entry point for ArduPilot SITL (local testing only).

Runs mission_controller's flight code, unchanged, against ArduPilot SITL on the
Jetson instead of the Cube. Mission Planner on the laptop connects to the same
SITL, uploads the mission, arms and starts AUTO, exactly as for a real flight.

The only differences from a real flight:

* it connects to SITL over TCP (``sitl_config.SITL_DEVICE``), never a serial port;
* the camera is opened and checked as usual, then closed: SITL can't see the
  real target, so a simulated target at a GPS point (``--target``) stands in
  for it, drawn into the image from the SITL drone's position and attitude;
* its logs go to ``drone_controller/logs/``.

From the ``2026`` folder, on the Jetson, with ``./drone_controller/start_sitl.sh``
running in another terminal::

    python3 drone_controller/run_sitl.py                          # target from sitl_config.py
    python3 drone_controller/run_sitl.py --target 35.0610,-118.1570
    python3 drone_controller/run_sitl.py --hide-after 3           # lost-lock test
    python3 drone_controller/run_sitl.py --check-only             # log the SITL setup, then exit
"""

import argparse
import logging
import os
import sys
from typing import List, Optional, Tuple

# Run as a plain script: put the "2026" folder on sys.path for the package imports.
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from drone_controller import sitl_config  # noqa: E402
from drone_controller.sim_detector import SimTargetDetector  # noqa: E402
from mission_controller import run_flight  # noqa: E402
from mission_controller.config.flight_params import HandoverConfig  # noqa: E402
from mission_controller.vehicle.link import Link  # noqa: E402
from mission_controller.vision.detector import TargetDetector  # noqa: E402

logger = logging.getLogger("run_sitl")

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


def _lat_lon(value: str) -> Tuple[float, float]:
    try:
        lat, lon = (float(v) for v in value.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("must be LAT,LON in degrees, e.g. 35.0610,-118.1570")
    return lat, lon


def sim_target_detector(target: Tuple[float, float], hide_after_s: Optional[float]
                        ) -> run_flight.DetectorFactory:
    """Checks the camera like a flight does, then stands in a simulated target for it."""

    def make(link: Link, config: HandoverConfig) -> TargetDetector:
        camera = run_flight.open_camera(config)   # raises RuntimeError if it gives no frame
        camera.close()
        logger.info("Camera checked and closed: SITL uses the simulated target")
        logger.warning("SITL: simulated target at %.7f, %.7f%s", target[0], target[1],
                       "" if hide_after_s is None else " (hidden after %.0f s)" % hide_after_s)
        return SimTargetDetector(link, target[0], target[1], config.camera_hfov_deg,
                                 config.camera_vfov_deg, hide_after_s=hide_after_s)

    return make


def main(argv: Optional[List[str]] = None) -> int:
    defaults = HandoverConfig()
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device", default=sitl_config.SITL_DEVICE,
                        help="SITL's TCP port for the Jetson (default %(default)s = SERIAL2)")
    parser.add_argument("--camera", type=run_flight._camera_arg, default=defaults.camera_index,
                        help="camera to check (default %(default)s = /dev/video0)")
    parser.add_argument("--target", type=_lat_lon, metavar="LAT,LON",
                        default=(sitl_config.TARGET_LAT, sitl_config.TARGET_LON),
                        help="simulated target position (default %s,%s, from sitl_config.py)"
                        % (sitl_config.TARGET_LAT, sitl_config.TARGET_LON))
    parser.add_argument("--hide-after", type=float, default=None, metavar="S",
                        help="hide the target S s after first seeing it (lost-lock test)")
    parser.add_argument("--check-only", action="store_true",
                        help="connect, log the mission and SITL settings, and exit")
    parser.add_argument("--name", default=None,
                        help="label for this run's log files (default: sitl or sitl-check)")
    parser.add_argument("--log-dir", default=LOG_DIR,
                        help="folder for the log files (default: drone_controller/logs)")
    parser.set_defaults(baud=defaults.baud, bench=False, bench_alt=None)
    args = parser.parse_args(argv)
    if args.hide_after is not None and args.hide_after <= 0:
        parser.error("--hide-after must be > 0")
    return run_flight.run_session(args, "sitl-check" if args.check_only else "sitl",
                                  sim_target_detector(args.target, args.hide_after), sitl=True)


if __name__ == "__main__":
    sys.exit(main())
