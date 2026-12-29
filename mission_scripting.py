from pymavlink import mavutil
import time
import csv
from datetime import datetime
import math

master = mavutil.mavlink_connection('tcp:127.0.0.1:5762')

while True:
    hb = master.wait_heartbeat(timeout=15)
    if hb is None:
        raise RuntimeError("Heartbeat not received")
    if hb.get_srcComponent() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
        break

master.target_system = hb.get_srcSystem()
master.target_component = hb.get_srcComponent()

print("Connected to QuadPlane")


def from_vehicle(msg):
    return (
        msg.get_srcSystem() == master.target_system
        and msg.get_srcComponent() == master.target_component
    )


def distance_m(lat1, lon1, lat2, lon2):
    north = (lat2 - lat1) * 111320
    east = (lon2 - lon1) * 111320 * math.cos(math.radians(lat1))
    return math.hypot(north, east)


master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    4,
    1
)

pos = None
deadline = time.time() + 60

while time.time() < deadline:
    msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=5)
    if msg is not None and from_vehicle(msg) and msg.lat != 0:
        pos = msg
        break

if pos is None:
    raise RuntimeError("Position not received")

lat = pos.lat / 1e7
lon = pos.lon / 1e7

print("Position:", lat, lon)

mission = [
    (16, lat, lon, 0),
    (84, lat, lon, 20),
    (16, lat + 0.002, lon, 20),
    (16, lat + 0.002, lon + 0.002, 20),
    (85, lat + 0.004, lon + 0.004, 0)
]

last_item = len(mission) - 1
land_lat, land_lon = mission[last_item][1], mission[last_item][2]

master.mav.mission_clear_all_send(
    master.target_system,
    master.target_component
)

ack = master.recv_match(type='MISSION_ACK', blocking=True, timeout=10)

if ack is None or ack.type != 0:
    raise RuntimeError("Could not clear previous mission")

print("Previous mission cleared")

master.mav.mission_count_send(
    master.target_system,
    master.target_component,
    len(mission)
)

uploaded = set()
deadline = time.time() + 60

while time.time() < deadline:

    msg = master.recv_match(
        type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
        blocking=True,
        timeout=5
    )

    if msg is None or not from_vehicle(msg):
        continue

    if msg.get_type() == 'MISSION_ACK':

        if msg.type != 0:
            raise RuntimeError(f"Mission rejected: {msg.type}")

        if len(uploaded) == len(mission):
            break

    else:
        seq = msg.seq

        if seq >= len(mission):
            raise RuntimeError("Invalid mission sequence")

        command, wp_lat, wp_lon, alt = mission[seq]

        print(f"Uploading item {seq}: Command {command}")

        master.mav.mission_item_int_send(
            master.target_system,
            master.target_component,
            seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command,
            0,
            1,
            0, 0, 0, 0,
            int(round(wp_lat * 1e7)),
            int(round(wp_lon * 1e7)),
            alt
        )

        uploaded.add(seq)

else:
    raise TimeoutError("Mission upload timed out")

print("\nMission upload acknowledged!")
print("Total items uploaded:", len(uploaded))

print("\nArm the QuadPlane and select AUTO in Mission Planner.")
print("Waiting for mission execution...")

current_wp = 0
started = False
completed = False
warning = False
landing_started = False

last_heartbeat = time.time()
last_log = 0

latitude = lat
longitude = lon
altitude = 0
ground_speed = 0
heading = 0
battery = 0
mode = "UNKNOWN"
armed = False

with open("quadplane_telemetry.csv", "w", newline="") as file:

    writer = csv.writer(file)

    writer.writerow([
        "timestamp",
        "latitude",
        "longitude",
        "altitude",
        "ground_speed",
        "heading",
        "battery_voltage",
        "current_waypoint",
        "flight_mode",
        "armed"
    ])

    while True:

        msg = master.recv_match(blocking=True, timeout=1)

        if msg is not None and from_vehicle(msg):

            msg_type = msg.get_type()

            if msg_type == 'HEARTBEAT':

                last_heartbeat = time.time()
                mode = mavutil.mode_string_v10(msg)

                armed = bool(
                    msg.base_mode &
                    mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )

                if mode == "AUTO" and armed and not started:
                    started = True
                    print("\nMISSION STARTED!")

                if started and armed and mode != "AUTO" and not warning:
                    print("WARNING: Vehicle left AUTO mode!")
                    warning = True

            elif msg_type == 'GLOBAL_POSITION_INT':

                latitude = msg.lat / 1e7
                longitude = msg.lon / 1e7
                altitude = msg.relative_alt / 1000
                ground_speed = math.hypot(msg.vx, msg.vy) / 100
                heading = msg.hdg / 100 if msg.hdg != 65535 else None

            elif msg_type == 'SYS_STATUS':

                battery = (
                    msg.voltage_battery / 1000
                    if msg.voltage_battery != 65535
                    else None
                )

            elif msg_type == 'MISSION_CURRENT':

                if msg.seq != current_wp:
                    current_wp = msg.seq
                    print(f"Mission progress: {current_wp}/{last_item}")

                if started and armed and msg.seq == last_item:
                    landing_started = True

            elif msg_type == 'MISSION_ITEM_REACHED':

                print(f"Reached mission item: {msg.seq}")

            elif msg_type == 'STATUSTEXT':

                print("Vehicle:", msg.text)

        if time.time() - last_heartbeat > 10:
            print("WARNING: Heartbeat lost!")
            break

        if time.time() - last_log >= 1:

            writer.writerow([
                datetime.now().isoformat(),
                latitude,
                longitude,
                altitude,
                ground_speed,
                heading,
                battery,
                current_wp,
                mode,
                armed
            ])

            file.flush()
            last_log = time.time()

        if started and not armed:

            error = distance_m(latitude, longitude, land_lat, land_lon)

            if landing_started and error < 10 and altitude < 3:
                print(f"\nMISSION COMPLETED SUCCESSFULLY! Landing error: {error:.1f} m")
                completed = True

            else:
                print(
                    f"\nWARNING: Vehicle disarmed early. "
                    f"{error:.1f} m from landing point, altitude {altitude:.1f} m"
                )

            break

print("\nTelemetry saved to quadplane_telemetry.csv")

if not completed:
    print("Mission did not complete successfully.")
