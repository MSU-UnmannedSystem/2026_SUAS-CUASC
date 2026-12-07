"""!
@file
@brief Read-only autopilot parameter access over a Link.

ArduPilot 4.7 renamed many parameters (e.g. `SYSID_MYGCS` -> `MAV_GCS_SYSID`),
so reads take several candidate names and return the first one in order that
the autopilot has. The Jetson never changes parameters: the Cube is set up
from Mission Planner, and run_flight only reads and reports its settings.
"""

import logging
import queue
import time
from typing import Dict, NamedTuple, Optional

from mission_controller.vehicle.link import Link

## Module logger.
logger = logging.getLogger(__name__)

## After the first PARAM_VALUE answer, how long to keep waiting for a
## higher-priority name, seconds (ArduPilot answers reads within a few ms).
_PRIORITY_GRACE_S = 0.5


class ParamValue(NamedTuple):
    """!
    @brief A parameter read from the autopilot.
    """

    ## The parameter name that answered.
    name: str
    ## Its value (PARAM_VALUE is always float on the wire).
    value: float


def read_param(link: Link, *names: str, timeout_s: float = 2.0,
               retries: int = 3) -> Optional[ParamValue]:
    """!
    @brief Reads the first of `names` (in order) that the autopilot has.

    All names are requested at once; the result is the earliest name in
    `names` that answered. The autopilot does not reply for unknown names, so
    a missing name only costs time.

    @param link       Connected link.
    @param names      Candidate parameter names, most preferred first.
    @param timeout_s  Seconds to wait for answers per attempt.
    @param retries    Total attempts.
    @return The name and value that answered, or None if none of `names` did.
    @throws ValueError  No names given.
    """
    if not names:
        raise ValueError("read_param needs at least one name")
    found = {}  # type: Dict[str, float]
    # Subscribe BEFORE sending so a fast PARAM_VALUE cannot be missed.
    with link.subscribe("PARAM_VALUE") as sub:
        for _ in range(retries):
            for name in names:
                link.send("param_request_read_send", link.target_system, link.target_component,
                          name.encode("ascii"), -1)
            deadline = time.monotonic() + timeout_s
            while True:
                if names[0] in found:
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                try:
                    msg = sub.get(timeout=remaining)
                except queue.Empty:
                    break
                if msg.get_srcSystem() != link.target_system or msg.param_id not in names:
                    continue
                if not found:
                    deadline = min(deadline, time.monotonic() + _PRIORITY_GRACE_S)
                found[msg.param_id] = msg.param_value
            if found:
                best = next(n for n in names if n in found)
                logger.debug("Param %s = %g", best, found[best])
                return ParamValue(best, found[best])
    logger.info("None of %s answered", ", ".join(names))
    return None
