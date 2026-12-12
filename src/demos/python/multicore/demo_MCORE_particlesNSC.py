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
# Chrono::Multicore demo using a container of uniform particles (3DOF).
# Uses NSC (complementarity-based) method for frictional contact.
#
# A ball of particles falls in a closed box.
#
# The global reference frame has Z up.
# =============================================================================

import pychrono.core as chrono
import pychrono.multicore as mcore

time_step = 1e-3
diameter = 0.016

# Run-time visualization (requires the pychrono.vsg3d module)
render = True

# -----------------------------------------------------------------------------
# Create a closed box, fixed to the ground.
# -----------------------------------------------------------------------------
def AddContainer(sys):
    # Create a common material
    mat = chrono.ChContactMaterialNSC()
    mat.SetFriction(0.4)

    chrono.CreateBoxContainer(sys, mat,
                              chrono.ChVector3d(1.1, 1.2, 1.1), 0.05,
                              chrono.VNULL, chrono.QuatFromAngleY(-10),
                              True, True, True, True)

# -----------------------------------------------------------------------------
# Create the 3DOF particles with spherical contact.
# -----------------------------------------------------------------------------
def AddParticles(sys):
    # The container must be added to the system before its particles
    particle_container = mcore.ChParticleContainer()
    sys.Add3DOFContainer(particle_container)

    particle_container.contact_cohesion = 0
    particle_container.kernel_radius = diameter
    particle_container.mass = 0.1
    particle_container.contact_mu = 0
    particle_container.mu = 0
    particle_container.alpha = 0.1
    particle_container.compliance = 1e-6
    particle_container.cohesion = 0
    particle_container.contact_recovery_speed = 0.3
    particle_container.collision_envelope = diameter * 0.01

    # Particles on a grid filling a ball
    radius = 0.1
    origin = chrono.ChVector3d(0, 0, -0.2)

    sampler = chrono.ChGridSamplerd(diameter)
    points = sampler.SampleSphere(chrono.ChVector3d(0, 0, 0), radius)

    pos_particles = [mcore.real3(p + origin) for p in points]
    vel_particles = [mcore.real3(0, 0, 0) for p in points]

    particle_container.AddBodies(pos_particles, vel_particles)
    print("Number of particles:", len(pos_particles))

# -----------------------------------------------------------------------------
# Create the system, specify simulation parameters, and run simulation loop.
# -----------------------------------------------------------------------------

print("Copyright (c) 2026 projectchrono.org")

# Simulation parameters
gravity = 9.81
tolerance = 1e-3
time_end = 1

# Create system
sys = mcore.ChSystemMulticoreNSC()

# Set associated collision detection system
sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_MULTICORE)

# Set number of threads
sys.SetNumThreads(8)

# Set gravitational acceleration
sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -gravity))

# Set solver parameters
settings = sys.GetSettings()
settings.solver.solver_mode = mcore.SolverMode_SLIDING
settings.solver.max_iteration_normal = 0
settings.solver.max_iteration_sliding = 40
settings.solver.max_iteration_spinning = 0
settings.solver.max_iteration_bilateral = 0
settings.solver.tolerance = tolerance
settings.solver.alpha = 0
settings.solver.use_full_inertia_tensor = False
settings.solver.contact_recovery_speed = 100000
settings.solver.cache_step_length = True
sys.ChangeSolverType(mcore.SolverType_BB)

settings.collision.narrowphase_algorithm = chrono.ChNarrowphase.Algorithm_HYBRID

AddParticles(sys)

settings.collision.collision_envelope = diameter * 0.05
settings.collision.bins_per_axis = mcore.vec3(2, 2, 2)

AddContainer(sys)

# Create run-time visualization
if render:
    import pychrono.vsg3d as vsg3d

    vis = vsg3d.ChVisualSystemVSG()
    vis.AttachSystem(sys)
    vis.SetWindowTitle("Particles NSC")
    vis.SetCameraVertical(chrono.CameraVerticalDir_Z)
    vis.AddCamera(chrono.ChVector3d(0, -3, 0), chrono.ChVector3d(0, 0, -1))
    vis.SetWindowSize(1280, 720)
    vis.SetBackgroundColor(chrono.ChColor(0.8, 0.85, 0.9))
    vis.EnableSkyTexture(chrono.BOX)
    vis.SetCameraAngleDeg(40.0)
    vis.SetLightIntensity(1.0)
    vis.SetLightDirection(-chrono.CH_PI_2, chrono.CH_PI_4)
    vis.Initialize()

# Perform the simulation
while True:
    if render:
        if not vis.Run():
            break
    elif sys.GetChTime() > time_end:
        break

    sys.DoStepDynamics(time_step)

    if render:
        vis.Render()
