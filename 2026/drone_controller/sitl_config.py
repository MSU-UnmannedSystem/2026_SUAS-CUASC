"""!
@file
@brief SITL settings for drone_controller. Everything runs on the Jetson.

@verbatim
Mission Planner (laptop) --TCP 10.42.0.1:5760--> SITL SERIAL0   (the GCS link)
run_sitl.py (Jetson)     --TCP 127.0.0.1:5763--> SITL SERIAL2   (like TELEM2 on the Cube)
@endverbatim

The flight settings (drop altitude, speeds, camera FOV...) are mission_controller's
config/flight_params.py: SITL runs the same code with the same values.
"""

## SITL's SERIAL2, so the Jetson uses the same port number (and the same SERIAL2_*
## parameter checks) as on the Cube, where it is wired to TELEM2.
SITL_DEVICE = "tcp:127.0.0.1:5763"

## Latitude of the simulated target (the bullseye), degrees. It matches the
## missions in missions/; move it with run_sitl.py --target LAT,LON.
TARGET_LAT = 35.0610
## Longitude of the simulated target, degrees.
TARGET_LON = -118.1570

## Where start_sitl.sh starts the simulated copter: "lat,lon,alt (m AMSL),heading".
## The missions in missions/ are planned from here. Override with SITL_HOME=...
SITL_HOME = "35.0605,-118.156,850,0"
