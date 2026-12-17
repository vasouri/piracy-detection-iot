import json
import math
import os
import time

import paho.mqtt.client as mqtt
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from detector import compute_features, rule_based_alarm

# --- Simulation constants (real-world units unless stated otherwise) ---
SCALE = 0.1                     # scene is a 1:10 miniature
KNOT = 0.514444                 # 1 knot in m/s
BOAT_SPEED = 25 * KNOT          # skiff speed, up to ~25 kn per BMP5
SHIP_SPEED = 14 * KNOT          # merchant ship speed (assumption, unverified)
SHIP_HEADING = (1.0, 0.0)       # ship moves along +x (unit vector)
BOAT_START = (2000.0, 500.0)    # boat start, relative to the ship, in m
BOAT_Z = 0.2                    # boat height in the scene (scene units)
STOP_DISTANCE = 100.0           # stop when the boat is this close to the ship, in m
MAX_SIM_TIME = 400.0            # safety limit, in s

# --- Platform (ThingsBoard over MQTT) ---
TB_HOST = "localhost"
TB_PORT = 1883
TELEMETRY_TOPIC = "v1/devices/me/telemetry"
TB_TOKEN = os.environ["TB_TOKEN"]   # device access token, never hard-coded
PUBLISH_PERIOD = 1.0            # send telemetry every 1 s of simulation time
CONTACT_ID = 1                  # id of the tracked boat


def publish(mqtt_client, values):
    """Send one telemetry message, stamped with the current wall-clock time in ms."""
    payload = {"ts": int(time.time() * 1000), "values": values}
    return mqtt_client.publish(TELEMETRY_TOPIC, json.dumps(payload), qos=1)


# Connect to ThingsBoard
mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
mqtt_client.username_pw_set(TB_TOKEN)
mqtt_client.connect(TB_HOST, TB_PORT)
mqtt_client.loop_start()

# Clear any alarm left over from a previous run
publish(mqtt_client, {"alarm": False}).wait_for_publish()

# Connect to CoppeliaSim
client = RemoteAPIClient()
sim = client.require('sim')

vessel = sim.getObject('/Vessel')
boat = sim.getObject('/Boat1')
uav_target = sim.getObject('/UAV/target')   # dummy the quadcopter follows

client.setStepping(True)
sim.startSimulation()
try:
    dt = sim.getSimulationTimeStep()

    sx, sy, sz = sim.getObjectPosition(vessel, sim.handle_world)
    ship = [sx / SCALE, sy / SCALE]
    boat_pos = [ship[0] + BOAT_START[0], ship[1] + BOAT_START[1]]
    ship_vel = (SHIP_SPEED * SHIP_HEADING[0], SHIP_SPEED * SHIP_HEADING[1])

    alarm_time = None
    alarm_dist = None
    last_print = -1
    next_publish = 0.0
    last_info = None

    while True:
        t = sim.getSimulationTime()

        rx = boat_pos[0] - ship[0]
        ry = boat_pos[1] - ship[1]
        dist = math.hypot(rx, ry)

        if dist <= STOP_DISTANCE or t > MAX_SIM_TIME:
            break

        boat_vel = (-rx / dist * BOAT_SPEED, -ry / dist * BOAT_SPEED)
        rel_vel = (boat_vel[0] - ship_vel[0], boat_vel[1] - ship_vel[1])

        features = compute_features((rx, ry), rel_vel)
        alarm_now = rule_based_alarm(features)

        # Message for the platform (real-world units)
        values = {
            "contact_id": CONTACT_ID,
            "sim_time_s": round(t, 2),
            "range_m": round(dist, 1),
            "closing_speed_mps": round(features["closing_speed"], 2),
            "cpa_m": round(features["cpa"], 1),
            "alarm": alarm_now,
            "method": "rules",
        }
        if features["tcpa"] is not None:
            values["tcpa_s"] = round(features["tcpa"], 1)

        if alarm_time is None and alarm_now:
            # First detection: send at once, do not wait for the next periodic message
            alarm_time = t
            alarm_dist = dist
            last_info = publish(mqtt_client, values)
            next_publish = t + PUBLISH_PERIOD
            print(f"ALARM at t={t:.1f} s, distance={dist:.0f} m (sent to platform)")
        elif t >= next_publish:
            last_info = publish(mqtt_client, values)
            next_publish = t + PUBLISH_PERIOD

        if int(t) != last_print:
            last_print = int(t)
            print(f"t={t:6.1f} s  distance={dist:7.1f} m  "
                  f"closing={features['closing_speed']:5.1f} m/s  cpa={features['cpa']:7.1f} m")

        ship[0] += ship_vel[0] * dt
        ship[1] += ship_vel[1] * dt
        boat_pos[0] += boat_vel[0] * dt
        boat_pos[1] += boat_vel[1] * dt

        sim.setObjectPosition(vessel, [ship[0] * SCALE, ship[1] * SCALE, sz], sim.handle_world)
        sim.setObjectPosition(boat, [boat_pos[0] * SCALE, boat_pos[1] * SCALE, BOAT_Z], sim.handle_world)

        tx, ty, tz = sim.getObjectPosition(uav_target, sim.handle_world)
        sim.setObjectPosition(uav_target,
                              [tx + ship_vel[0] * dt * SCALE, ty + ship_vel[1] * dt * SCALE, tz],
                              sim.handle_world)

        client.step()

    print(f"Stopped at t={t:.1f} s, distance={dist:.0f} m")
    if alarm_time is not None:
        print(f"Alarm at t={alarm_time:.1f} s ({alarm_dist:.0f} m), "
              f"warning time = {t - alarm_time:.1f} s")
    else:
        print("No alarm raised")

finally:
    sim.stopSimulation()
    if last_info is not None:
        last_info.wait_for_publish(timeout=5)   # make sure the last message left
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
