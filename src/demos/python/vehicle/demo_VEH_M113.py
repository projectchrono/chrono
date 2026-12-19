# =============================================================================
# PROJECT CHRONO - http://projectchrono.org
#
# Copyright (c) 2014 projectchrono.org
# All rights reserved.
#
# Use of this source code is governed by a BSD-style license that can be found
# in the LICENSE file at the top level of the distribution and at
# http://projectchrono.org/license-chrono.txt.
#
# =============================================================================
# Authors: Radu Serban
# =============================================================================
#
# Demonstration program for M113 vehicle on rigid terrain (Python version of demo_VEH_M113).
#
# The vehicle reference frame has Z up, X towards the front of the vehicle, and
# Y pointing to the left.
#
# =============================================================================

import math

import pychrono as chrono
import pychrono.vehicle as veh

# =============================================================================
# USER SETTINGS
# =============================================================================

shoe_type = veh.TrackShoeType_SINGLE_PIN
shoe_topology = veh.DoublePinTrackShoeType_ONE_CONNECTOR
brake_type = veh.BrakeType_SHAFTS
driveline_type = veh.DrivelineTypeTV_BDS

use_track_bushings = False
use_suspension_bushings = False
use_track_RSDA = False

fix_chassis = False
create_track = True

# Initial vehicle position and orientation
initLoc = chrono.ChVector3d(-40, 0, 0.8)
initRot = chrono.ChQuaterniond(1, 0, 0, 0)

# Rigid terrain dimensions
terrainHeight = 0
terrainLength = 100.0  # size in X direction
terrainWidth = 100.0   # size in Y direction

# Specification of vehicle inputs:
#   'KEYBOARD': interactive driver
#   'DATAFILE': inputs from data file
#   'PATH':     drives in a straight line
driver_mode = 'PATH'
driver_file = 'M113/driver/Acceleration2.txt'  # used for mode DATAFILE
target_speed = 5                               # used for mode PATH

# Contact formulation (NSC or SMC)
contact_method = chrono.ChContactMethod_SMC

# Simulation step sizes
step_size_NSC = 1e-3
step_size_SMC = 2.5e-4

# Run-time visualization type (VSG or Irrlicht; None to simulate without visualization until t_end)
vis_type = chrono.ChVisualSystem.Type_VSG

# Time interval between two render frames
render_step_size = 1.0 / 120  # FPS = 120

# Point on chassis tracked by the camera
trackPoint = chrono.ChVector3d(0.0, 0.0, 0.0)

# End time (used only if no run-time visualization)
t_end = 20

# =============================================================================


def main():
    # Construct the M113 vehicle
    # --------------------------

    m113 = veh.M113()
    m113.SetContactMethod(contact_method)
    m113.SetTrackShoeType(shoe_type)
    m113.SetDoublePinTrackShoeType(shoe_topology)
    m113.SetTrackBushings(use_track_bushings)
    m113.SetSuspensionBushings(use_suspension_bushings)
    m113.SetTrackStiffness(use_track_RSDA)
    m113.SetDrivelineType(driveline_type)
    m113.SetBrakeType(brake_type)
    m113.SetEngineType(veh.EngineModelType_SIMPLE_MAP)
    m113.SetTransmissionType(veh.TransmissionModelType_AUTOMATIC_SIMPLE_MAP)
    m113.SetChassisCollisionType(veh.CollisionType_NONE)

    m113.SetChassisFixed(fix_chassis)
    m113.CreateTrack(create_track)

    # Initialize the vehicle at the specified position
    # ------------------------------------------------

    m113.SetInitPosition(chrono.ChCoordsysd(initLoc, initRot))
    m113.Initialize()
    m113.GetSystem().SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)

    vehicle = m113.GetVehicle()

    # Set visualization type for vehicle components
    if shoe_type == veh.TrackShoeType_SINGLE_PIN:
        track_vis = chrono.VisualizationType_MESH
    else:
        track_vis = chrono.VisualizationType_PRIMITIVES
    m113.SetChassisVisualizationType(chrono.VisualizationType_NONE)
    m113.SetSprocketVisualizationType(chrono.VisualizationType_MESH)
    m113.SetIdlerVisualizationType(track_vis)
    m113.SetSuspensionVisualizationType(track_vis)
    m113.SetIdlerWheelVisualizationType(track_vis)
    m113.SetRoadWheelVisualizationType(track_vis)
    m113.SetTrackShoeVisualizationType(track_vis)

    # Create the terrain
    # ------------------

    terrain = veh.RigidTerrain(m113.GetSystem())
    minfo = chrono.ChContactMaterialData()
    minfo.mu = 0.9
    minfo.cr = 0.2
    minfo.Y = 2e7
    patch_mat = minfo.CreateMaterial(contact_method)
    patch = terrain.AddPatch(patch_mat, chrono.CSYSNORM, terrainLength, terrainWidth)
    patch.SetColor(chrono.ChColor(0.5, 0.8, 0.5))
    patch.SetTexture(veh.GetVehicleDataFile('terrain/textures/grass.jpg'), 20, 20)
    terrain.Initialize()

    # Create the driver system
    # ------------------------

    if driver_mode == 'KEYBOARD':
        driver = veh.ChInteractiveDriver(vehicle)
        steering_time = 0.5  # time to go from 0 to +1 (or from 0 to -1)
        throttle_time = 1.0  # time to go from 0 to +1
        braking_time = 0.3   # time to go from 0 to +1
        driver.SetSteeringDelta(render_step_size / steering_time)
        driver.SetThrottleDelta(render_step_size / throttle_time)
        driver.SetBrakingDelta(render_step_size / braking_time)
        driver.SetGains(2, 5, 5)
    elif driver_mode == 'DATAFILE':
        driver = veh.ChDataDriver(vehicle, veh.GetVehicleDataFile(driver_file))
    elif driver_mode == 'PATH':
        endLoc = initLoc + initRot.Rotate(chrono.ChVector3d(terrainLength, 0, 0))
        path = veh.StraightLinePath(initLoc, endLoc, 50)
        driver = veh.ChPathFollowerDriver(vehicle, path, 'my_path', target_speed)
        driver.GetSteeringController().SetLookAheadDistance(5.0)
        driver.GetSteeringController().SetGains(0.5, 0, 0)
        driver.GetSpeedController().SetGains(0.6, 0.3, 0)
    driver.Initialize()

    # Create the vehicle run-time visualization
    # -----------------------------------------

    vis = None
    if vis_type == chrono.ChVisualSystem.Type_VSG:
        vis = veh.ChTrackedVehicleVisualSystemVSG()
        vis.SetWindowTitle('M113 Vehicle Demo')
        vis.SetWindowSize(1280, 800)
        vis.AttachVehicle(vehicle)
        vis.AttachDriver(driver)
        vis.SetChaseCamera(trackPoint, 7.0, 0.5)
        vis.EnableSkyTexture()
        vis.Initialize()
    elif vis_type == chrono.ChVisualSystem.Type_IRRLICHT:
        import pychrono.irrlicht
        vis = veh.ChTrackedVehicleVisualSystemIrrlicht()
        vis.SetWindowTitle('M113 Vehicle Demo')
        vis.SetWindowSize(1280, 800)
        vis.SetChaseCamera(trackPoint, 7.0, 0.5)
        vis.Initialize()
        vis.AddLogo(chrono.GetChronoDataFile('logo_chrono_alpha.png'))
        vis.AddLightDirectional()
        vis.AddSkyBox()
        vis.AttachVehicle(vehicle)
        vis.AttachDriver(driver)

    if vehicle.GetNumTrackShoes(veh.LEFT) > 0:
        print('Track shoe type: ' + vehicle.GetTrackShoe(veh.LEFT, 0).GetTemplateName())
    print('Driveline type:  ' + vehicle.GetDriveline().GetTemplateName())
    print('Engine type: ' + vehicle.GetEngine().GetTemplateName())
    print('Transmission type: ' + vehicle.GetTransmission().GetTemplateName())
    print('Vehicle mass: ' + str(vehicle.GetMass()))

    # Solver and integrator settings
    # ------------------------------

    if contact_method == chrono.ChContactMethod_NSC:
        print('Use NSC')
        step_size = step_size_NSC
    else:
        print('Use SMC')
        step_size = step_size_SMC

    solver = chrono.ChSolverBB()
    solver.SetMaxIterations(100)
    solver.SetOmega(0.8)
    solver.SetSharpnessLambda(1.0)
    m113.GetSystem().SetSolver(solver)
    m113.GetSystem().SetTimestepperType(chrono.ChTimestepper.Type_EULER_IMPLICIT_LINEARIZED)

    # Simulation loop
    # ---------------

    # Number of simulation steps between two 3D view render frames
    render_steps = math.ceil(render_step_size / step_size)

    # Initialize simulation frame counter
    step_number = 0

    while True:
        time = vehicle.GetChTime()

        if vis:
            if not vis.Run():
                break

            # Render scene
            if step_number % render_steps == 0:
                vis.BeginScene()
                vis.Render()
                vis.EndScene()
        elif time > t_end:
            break

        # Current driver inputs
        driver_inputs = driver.GetInputs()

        # Update modules (process inputs from other modules)
        driver.Synchronize(time)
        terrain.Synchronize(time)
        m113.Synchronize(time, driver_inputs)
        if vis:
            vis.Synchronize(time, driver_inputs)

        # Advance simulation for one timestep for all modules
        driver.Advance(step_size)
        terrain.Advance(step_size)
        m113.Advance(step_size)
        if vis:
            vis.Advance(step_size)

        # Increment frame number
        step_number += 1

    return 0


main()
