import math
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

SCALE = 0.1  # κλιμακα 1:10
KNOT = 0.514444 # m/s value
SPEED= 25 * KNOT * SCALE
STOP_DISTANCE = 100.0 * SCALE
START = [2000.0 * SCALE, 500.0 * SCALE, 0.2]
MAX_SIM_TIME = 300.0

client = RemoteAPIClient()
sim = client.require('sim')

vessel = sim.getObject('/Vessel')
boat = sim.getObject('/Boat1')

client.setStepping(True)
sim.startSimulation()
try:
    dt = sim.getSimulationTimeStep()

    pos = START[:]
    sim.setObjectPosition(boat, pos, sim.handle_world)
    vx, vy, _ = sim.getObjectPosition(vessel, sim.handle_world)

    last_print = -1
    while True:
        t = sim.getSimulationTime()
        dx, dy = vx - pos[0], vy - pos[1]
        dist = math.hypot(dx, dy)

        if int(t) != last_print:
            last_print = int(t)
            print(f"t={t:6.1f} s distance={dist:7.1f} m")

        if dist <= STOP_DISTANCE:
            break

        step = min(SPEED * dt, dist - STOP_DISTANCE)
        pos[0] += dx / dist * step
        pos[1] += dy / dist * step
        sim.setObjectPosition(boat, pos, sim.handle_world)
        client.step()

finally:
    sim.stopSimulation()
