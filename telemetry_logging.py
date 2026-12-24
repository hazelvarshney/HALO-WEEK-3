import csv
import math
import time
from datetime import datetime
from pymavlink import mavutil

master = mavutil.mavlink_connection("tcp:127.0.0.1:5762")

hb = master.wait_heartbeat(timeout=10)
if hb is None:
    raise SystemExit("No heartbeat. Is SITL running?")

system = hb.get_srcSystem()
component = hb.get_srcComponent()

master.mav.request_data_stream_send(
    system, component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
)

needed = ["HEARTBEAT", "GLOBAL_POSITION_INT", "VFR_HUD", "ATTITUDE", "SYS_STATUS"]
latest = {"HEARTBEAT": hb}
start = None
next_row = 0

with open("telemetry.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow([
        "timestamp", "elapsed_s", "lat", "lon", "rel_alt_m", "groundspeed_ms",
        "heading_deg", "roll_deg", "pitch_deg", "yaw_deg", "battery_v",
        "armed", "mode"
    ])

    while start is None or time.time() - start <= 61:
        msg = master.recv_match(blocking=True, timeout=5)
        if msg is None:
            raise SystemExit("Telemetry stopped.")
        if msg.get_srcSystem() != system or msg.get_srcComponent() != component:
            continue
