import pychrono as chrono
import pychrono.vehicle as veh

# The vehicle classes take the collision system type of the core module.

BULLET = chrono.ChCollisionSystem.Type_BULLET


def test_vehicle_model_collision_system_type():
    m113 = veh.M113()
    m113.SetContactMethod(chrono.ChContactMethod_SMC)
    m113.SetCollisionSystemType(BULLET)
    m113.Initialize()
    assert m113.GetSystem().GetCollisionSystem().GetType() == BULLET


def test_vehicle_collision_system_type():
    m113 = veh.M113()
    m113.SetContactMethod(chrono.ChContactMethod_SMC)
    m113.Initialize()
    m113.GetVehicle().SetCollisionSystemType(BULLET)
    assert m113.GetSystem().GetCollisionSystem().GetType() == BULLET
