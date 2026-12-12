# =============================================================================
# PROJECT CHRONO - http://projectchrono.org
#
# Copyright (c) 2026 projectchrono.org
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
# Chrono::Multicore demo using the NSC method for frictional contact.
#
# The model simulated here consists of a number of spherical objects falling
# in a fixed container.
#
# The global reference frame has Z up.
# =============================================================================

import os
import math

import pychrono.core as chrono
import pychrono.multicore as mcore

# Tilt angle (about global Y axis) of the container
tilt_angle = math.pi / 20

# Number of balls: (2 * count_X + 1) * (2 * count_Y + 1)
count_X = 2
count_Y = 2

# Run-time visualization (requires the pychrono.vsg3d module)
render = True

# -----------------------------------------------------------------------------
# Create a bin consisting of five boxes attached to the ground.
# -----------------------------------------------------------------------------
def AddContainer(sys):
    # Create a common material
    mat = chrono.ChContactMaterialNSC()
    mat.SetFriction(0.4)

    # Create the containing bin (4 x 4 x 1)
    bin = chrono.ChBody()
    bin.SetMass(1)
    bin.SetPos(chrono.ChVector3d(0, 0, 0))
    bin.SetRot(chrono.QuatFromAngleY(tilt_angle))
    bin.EnableCollision(True)
    bin.SetFixed(True)

    chrono.AddBoxContainer(bin, mat,
                           chrono.ChFramed(chrono.ChVector3d(0, 0, 0.5), chrono.QUNIT),
                           chrono.ChVector3d(4, 4, 1), 0.2,
                           chrono.ChVector3i(2, 2, -1))

    sys.AddBody(bin)
    return bin

# -----------------------------------------------------------------------------
# Create the falling spherical objects in a uniform rectangular grid.
# -----------------------------------------------------------------------------
def AddFallingBalls(sys):
    # Common material
    ball_mat = chrono.ChContactMaterialNSC()
    ball_mat.SetFriction(0.4)

    # Create the falling balls
    mass = 1.0
    radius = 0.15
    inertia = chrono.ChVector3d(1, 1, 1) * (2.0 / 5.0 * mass * radius * radius)

    for ix in range(-count_X, count_X + 1):
        for iy in range(-count_Y, count_Y + 1):
            ball = chrono.ChBody()
            ball.SetMass(mass)
            ball.SetInertiaXX(inertia)
            ball.SetPos(chrono.ChVector3d(0.4 * ix, 0.4 * iy, 1))
            ball.SetFixed(False)
            ball.EnableCollision(True)

            chrono.AddSphereGeometry(ball, ball_mat, radius)

            sys.AddBody(ball)

# -----------------------------------------------------------------------------
# Create the system, specify simulation parameters, and run simulation loop.
# -----------------------------------------------------------------------------

print("Copyright (c) 2026 projectchrono.org")

# Simulation parameters
gravity = 9.81
time_step = 1e-3
time_end = 10
max_iteration = 300
tolerance = 1e-3

# Create system
sys = mcore.ChSystemMulticoreNSC()
sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_MULTICORE)

# Set number of threads
sys.SetNumThreads(8)

# Set gravitational acceleration
sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -gravity))

# Set solver parameters
settings = sys.GetSettings()
settings.solver.solver_mode = mcore.SolverMode_SLIDING
settings.solver.max_iteration_normal = max_iteration // 3
settings.solver.max_iteration_sliding = max_iteration // 3
settings.solver.max_iteration_spinning = 0
settings.solver.max_iteration_bilateral = max_iteration // 3
settings.solver.tolerance = tolerance
settings.solver.alpha = 0
settings.solver.contact_recovery_speed = 10000
sys.ChangeSolverType(mcore.SolverType_APGDREF)

# Set collision detection parameters
settings.collision.narrowphase_algorithm = chrono.ChNarrowphase.Algorithm_HYBRID
settings.collision.collision_envelope = 0.01
settings.collision.bins_per_axis = mcore.vec3(10, 10, 10)

# Create the fixed and moving bodies
container = AddContainer(sys)
AddFallingBalls(sys)

# Create run-time visualization
if render:
    import pychrono.vsg3d as vsg3d

    vis = vsg3d.ChVisualSystemVSG()
    vis.AttachSystem(sys)
    vis.SetWindowTitle("Balls NSC")
    vis.SetCameraVertical(chrono.CameraVerticalDir_Z)
    vis.AddCamera(chrono.ChVector3d(2, -4, 4), chrono.ChVector3d(0, 0, 0))
    vis.SetWindowSize(1280, 720)
    vis.SetBackgroundColor(chrono.ChColor(0.8, 0.85, 0.9))
    vis.EnableSkyTexture(chrono.BOX)
    vis.SetCameraAngleDeg(40.0)
    vis.SetLightIntensity(1.0)
    vis.SetLightDirection(1.5 * chrono.CH_PI_2, chrono.CH_PI_4)
    vis.EnableShadows()
    vis.Initialize()

# Set output
out_dir = chrono.GetChronoOutputPath() + "MCORE_BALLS_NSC"
os.makedirs(out_dir, exist_ok=True)
out_file = open(out_dir + "/force.txt", "w")

# Perform the simulation
time = 0.0
time_report = 2.5

while True:
    if render:
        if not vis.Run():
            break
        vis.Render()
    elif time > time_end:
        break

    sys.DoStepDynamics(time_step)
    time += time_step

    # Contact force on the container
    sys.CalculateContactForces()
    frc = sys.GetBodyContactForce(container)
    out_file.write(f"{time} {frc.x} {frc.y} {frc.z}\n")

    if time >= time_report and time < time_report + time_step:
        print(f"Time = {time:.3f}  Vertical reaction force = {frc.z:.3f}")

out_file.close()
