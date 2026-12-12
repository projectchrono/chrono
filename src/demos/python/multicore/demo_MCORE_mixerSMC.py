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
# Chrono::Multicore demo using the SMC method for frictional contact.
#
# The model simulated here consists of a number of spherical objects falling
# into a fixed bin, onto a mixer blade that a motor turns at constant speed.
#
# The global reference frame has Z up.
# =============================================================================

import os

import pychrono.core as chrono
import pychrono.multicore as mcore

# Run-time visualization (requires the pychrono.vsg3d module)
render = True

# -----------------------------------------------------------------------------
# Create a fixed bin consisting of five boxes and a mixer blade connected to
# the bin through a rotational motor, which turns the mixer at constant
# angular velocity.
# -----------------------------------------------------------------------------
def AddContainer(sys):
    # Create a common material
    mat = chrono.ChContactMaterialSMC()
    mat.SetYoungModulus(2e5)
    mat.SetFriction(0.4)
    mat.SetRestitution(0.1)

    # Create the containing bin (2 x 2 x 1)
    bin = chrono.ChBody()
    bin.SetMass(1)
    bin.SetPos(chrono.ChVector3d(0, 0, 0))
    bin.SetRot(chrono.QUNIT)
    bin.EnableCollision(True)
    bin.SetFixed(True)

    chrono.AddBoxContainer(bin, mat,
                           chrono.ChFramed(chrono.ChVector3d(0, 0, 0.5), chrono.QUNIT),
                           chrono.ChVector3d(2, 2, 1), 0.2,
                           chrono.ChVector3i(2, 2, -1))
    bin.GetCollisionModel().SetFamily(1)
    bin.GetCollisionModel().DisallowCollisionsWith(2)

    sys.AddBody(bin)

    # The rotating mixer body (0.8 x 0.1 x 0.2)
    mixer = chrono.ChBody()
    mixer.SetMass(10.0)
    mixer.SetInertiaXX(chrono.ChVector3d(50, 50, 50))
    mixer.SetPos(chrono.ChVector3d(0, 0, 0.205))
    mixer.SetFixed(False)
    mixer.EnableCollision(True)

    chrono.AddBoxGeometry(mixer, mat, chrono.ChVector3d(0.8, 0.1, 0.2))
    mixer.GetCollisionModel().SetFamily(2)

    sys.AddBody(mixer)

    # Create a motor between the two bodies, constrained to rotate at 90 deg/s
    motor = chrono.ChLinkMotorRotationAngle()
    motor.Initialize(mixer, bin, chrono.ChFramed(chrono.ChVector3d(0, 0, 0), chrono.QUNIT))
    motor.SetAngleFunction(chrono.ChFunctionRamp(0, chrono.CH_PI / 2))
    sys.AddLink(motor)

    return mixer

# -----------------------------------------------------------------------------
# Create the falling spherical objects in a uniform rectangular grid.
# -----------------------------------------------------------------------------
def AddFallingBalls(sys):
    # Shared contact material
    ball_mat = chrono.ChContactMaterialSMC()
    ball_mat.SetYoungModulus(2e5)
    ball_mat.SetFriction(0.4)
    ball_mat.SetRestitution(0.1)

    # Create the falling balls
    for ix in range(-3, 4):
        for iy in range(-3, 4):
            ball1 = chrono.ChBodyEasySphere(0.1, 2000, ball_mat)
            ball1.SetPos(chrono.ChVector3d(-0.1 + 0.2 * ix, -0.1 + 0.2 * iy, 1))
            sys.AddBody(ball1)

            ball2 = chrono.ChBodyEasySphere(0.1, 2000, ball_mat)
            ball2.SetPos(chrono.ChVector3d(0.1 + 0.2 * ix, 0.1 + 0.2 * iy, 1.4))
            sys.AddBody(ball2)

# -----------------------------------------------------------------------------
# Create the system, specify simulation parameters, and run simulation loop.
# -----------------------------------------------------------------------------

print("Copyright (c) 2026 projectchrono.org")

# Simulation parameters
gravity = 9.81
time_step = 1e-3
time_end = 1
max_iteration = 50
tolerance = 1e-3

# Create system
sys = mcore.ChSystemMulticoreSMC()

# Set associated collision detection system
sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_MULTICORE)

# Set number of threads
sys.SetNumThreads(8)

# Set gravitational acceleration
sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -gravity))

settings = sys.GetSettings()

# Settings for the broad-phase collision detection
settings.collision.bins_per_axis = mcore.vec3(10, 10, 10)

# Select the narrow phase collision algorithm
settings.collision.narrowphase_algorithm = chrono.ChNarrowphase.Algorithm_HYBRID

# Set tolerance and maximum number of iterations for bilateral constraint solver
settings.solver.max_iteration_bilateral = max_iteration
settings.solver.tolerance = tolerance

# Create the fixed and moving bodies
mixer = AddContainer(sys)
AddFallingBalls(sys)

# Create run-time visualization
if render:
    import pychrono.vsg3d as vsg3d

    vis = vsg3d.ChVisualSystemVSG()
    vis.AttachSystem(sys)
    vis.SetWindowTitle("Mixer SMC")
    vis.SetCameraVertical(chrono.CameraVerticalDir_Z)
    vis.AddCamera(chrono.ChVector3d(0.6, -2, 3), chrono.ChVector3d(0, 0, 0))
    vis.SetWindowSize(1280, 720)
    vis.SetBackgroundColor(chrono.ChColor(0.8, 0.85, 0.9))
    vis.EnableSkyTexture(chrono.BOX)
    vis.SetCameraAngleDeg(40.0)
    vis.SetLightIntensity(0.75)
    vis.SetLightDirection(1.5 * chrono.CH_PI_2, chrono.CH_PI / 6)
    vis.EnableShadows()
    vis.Initialize()

# Set output
out_dir = chrono.GetChronoOutputPath() + "MCORE_MIXER_SMC"
os.makedirs(out_dir, exist_ok=True)
out_file = open(out_dir + "/force.txt", "w")

# Perform the simulation
time = 0.0

while True:
    if render:
        if not vis.Run():
            break
        vis.Render()
    elif time > time_end:
        break

    sys.DoStepDynamics(time_step)
    time += time_step

    # Reaction force and torque on the mixer
    frc = mixer.GetAppliedForce()
    trq = mixer.GetAppliedTorque()
    out_file.write(f"{time} {frc.x} {frc.y} {frc.z} {trq.x} {trq.y} {trq.z}\n")

out_file.close()
