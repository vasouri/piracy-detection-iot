from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

for name in ['/Vessel', '/UAV', '/Boat1', '/Boat2']:
    handle = sim.getObject(name)
    pos = sim.getObjectPosition(handle, sim.handle_world)
    print(name, pos)
