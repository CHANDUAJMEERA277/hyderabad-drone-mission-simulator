HYDERABAD (HITEC City) DRONE SIMULATOR

Needs: Python 3.8+ and Chrome/Edge. No pip install.
Internet is needed once per page load, for the map data.

RUN
  1. Unzip, open a terminal in the hyd_sim folder.
  2. python sim.py
  3. Open http://127.0.0.1:8000
  4. Second terminal: python demo.py      (sample flight)
     or: python console.py                (type commands; run only one of the two)

CONNECT YOUR OWN CODE
  Telemetry is sent to udp 127.0.0.1:14550; commands go to udp 14555 or back to
  the sender address. pymavlink: mavutil.mavlink_connection('udpin:127.0.0.1:14550')
  QGroundControl / Mission Planner: listen on UDP 14550 (not tested).
  Other PC: python sim.py --listen 0.0.0.0 --gcs <that-pc-ip>:14550

SUPPORTED
  Modes: STABILIZE, GUIDED, AUTO, LOITER, RTL, LAND, BRAKE
  Commands: arm/disarm, takeoff, land, RTL, set mode, mission start, condition yaw,
            change speed, reposition, request home
  SET_POSITION_TARGET_LOCAL_NED / GLOBAL_INT (position, velocity, yaw)
  Mission upload/download (waypoint, takeoff, land, RTL, speed)
  Anything else is answered UNSUPPORTED or ignored.

LIMITS
  This mimics ArduCopter GUIDED behaviour with a simplified flight model. It is not
  ArduPilot itself: no wind, no motor or PID physics, only a few parameters.
  Verify in ArduPilot SITL before flying real hardware.
  Building heights from OpenStreetMap are often estimated.

FLAG-BASED FLIGHT (needs: python -m pip install pymavlink)
  python flag_flight.py, then edit drone_data_flag.txt:
  0 -> 1 (upload) -> 2 (take off and fly) -> 3 (rotate at end)
