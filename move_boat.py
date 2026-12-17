import math
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from detector import compute_features, rule_based_alarm

SCALE = 0.1  # scale 1:10
KNOT = 0.514444 # m/s value
BOAT_SPEED= 25 * KNOT  # skiff speed
SHIP_SPEED = 14 * KNOT # merchant ship speed
SHIP_HEADING = (1.0, 0.0)
BOAT_START = (2000.0, 500.0)
BOAT_Z = 0.2
STOP_DISTANCE = 100.0  # stops when the boat is close to the ship
#START = [2000.0 * SCALE, 500.0 * SCALE, 0.2]
MAX_SIM_TIME = 300.0

client = RemoteAPIClient()
sim = client.require('sim')

vessel = sim.getObject('/Vessel')
boat = sim.getObject('/Boat1')
uav_target = sim.getObject('/UAV/target')

client.setStepping(True)
sim.startSimulation()
try:
    dt = sim.getSimulationTimeStep() # time in each step
    sx, sy, sz = sim.getObjectPosition(vessel, sim.handle_world) # get vessel position relative to the world
    ship = [sx / SCALE, sy / SCALE] # convert real world values
    boat_pos = [ship[0] + BOAT_START[0], ship[1] +  BOAT_START[1]] #
    ship_vel = (SHIP_SPEED * SHIP_HEADING[0], SHIP_SPEED * SHIP_HEADING[1]) # ship velocity
    
    alarm_time = None
    alarm_dist = None
    last_print = -1
    
    while True:
        t = sim.getSimulationTime()
        rx = boat_pos[0] - ship[0] # boat's position relative to the ship's
        ry = boat_pos[1] - ship[1]
        dist = math.hypot(rx,ry)
        
        if dist <= STOP_DISTANCE or t > MAX_SIM_TIME:
            break
        
        boat_vel = (-rx / dist * BOAT_SPEED, -ry / dist * BOAT_SPEED) #by diving the rx and ry with distance, I am getting the direction. By reverting the direction, it is showing that the board is approaching the vessel(ship). By multiplying with BOAT_SPEED we get the velocity and the direction!
        rel_vel = (boat_vel[0] - ship_vel[0], boat_vel[1] - ship_vel[1]) # calculating the speed relative to someone on the vessel. It is the subtraction of both elements' speed.
        
        features = compute_features((rx,ry), rel_vel)
        if alarm_time is None and rule_based_alarm(features):
            alarm_time = t
            alarm_dist = dist
            print(f"ALARM at t={t:.1f} s, distance={dist:.0f} m")
        
        if int(t) != last_print:
            last_print = int(t)
            print(f"t={t:6.1f} s distance={dist:7.1f} m " f"closing= {features['closing_speed']:5.1f} m/s cpa= {features['cpa']:7.1f} m")
            
        ship[0] += ship_vel[0] * dt
        ship[1] += ship_vel[1] * dt
        boat_pos[0] += boat_vel[0] * dt
        boat_pos[1] += boat_vel[1] * dt
        
        sim.setObjectPosition(vessel,[ship[0] * SCALE, ship[1] * SCALE, sz], sim.handle_world)
        sim.setObjectPosition(boat, [boat_pos[0] * SCALE, boat_pos[1] * SCALE, BOAT_Z], sim.handle_world)
        
        tx, ty, tz = sim.getObjectPosition(uav_target, sim.handle_world)
        sim.setObjectPosition(uav_target, [tx + ship_vel[0] * dt * SCALE, ty + ship_vel[1] * dt * SCALE, tz], sim.handle_world)
        
        client.step()
        
    print(f"Stopped at t={t:.1f} s, distance={dist:.0f} m")
    if alarm_time is not None:
        print(f"Alarm at t={alarm_time:.1f} s ({alarm_dist:.0f} m), "f"warning time = {t - alarm_time:.1f} s")
    else:
        print("No alarm raised")

finally:
    sim.stopSimulation()
