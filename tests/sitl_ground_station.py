#!/usr/bin/env python3
"""Minimal headless SITL ground-station heartbeat, not a hardware operator station.

Use QGroundControl instead when watching flight interactively. Run this fixture
inside the VM using the existing PX4 Python venv (which provides pymavlink).
It only receives localhost MAVLink and sends a GCS heartbeat; it never arms or
changes parameters. Stop this process to exercise GCS-link-loss behavior.
"""
import time
from pymavlink import mavutil


# listen only on the VM loopback interface for simulator MAVLink traffic
connection = mavutil.mavlink_connection('udpin:127.0.0.1:14550', source_system=254)
print('Waiting for localhost SITL heartbeat...', flush=True)

# learn the simulator address from an incoming heartbeat before replying
connection.wait_heartbeat(timeout=30)

# reject an unexpected vehicle ID rather than silently using it
if connection.target_system != 1:
    raise SystemExit('Expected the isolated SITL system ID 1')
print('Headless SITL GCS heartbeat active', flush=True)

# use monotonic elapsed time for the one-second heartbeat interval
last = 0.0
try:
    while True:

        # drain incoming traffic but send only the GCS heartbeat, never flight commands
        connection.recv_match(blocking=True, timeout=0.1)
        if time.monotonic() - last >= 1.0:
            connection.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                         mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                         0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)
            last = time.monotonic()

# release the UDP socket when the fixture stops
finally:
    connection.close()
