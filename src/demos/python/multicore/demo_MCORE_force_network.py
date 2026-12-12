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
# Chrono::Multicore demo of the Chrono::VSG plugin for Multicore systems.
#
# Spheres fall into a box and are compressed by a heavy lid, which can move only
# vertically. The plugin draws the contact force network (contacts with the walls
# and the lid included) and the spheres, as GPU instances, and shows a panel with
# timers, contact counts, and solver statistics. The spheres are hidden at start,
# since the network runs inside them; the panel has checkboxes for both. A color
# callback written in Python colors the spheres by height.
#
# The SMC contact model uses the MultiStep tangential displacement model, so the
# network can also be colored by the stored tangential displacement.
#
# The global reference frame has Z up.
# =============================================================================

import math
import random

import pychrono.core as chrono
import pychrono.multicore as mcore
import pychrono.vsg3d as vsg3d

# -----------------------------------------------------------------------------

# Quantity used to color the force network
coloring = mcore.ChMulticoreVisualizationVSG.NetworkColoring_NORMAL_FORCE

# Draw only a slab through the middle of the box (section cut), for both the network and the spheres
section_cut = False

# Save images of the rendered frames
save_images = False

# -----------------------------------------------------------------------------

# Color of the spheres, from blue at the bottom of the box to red at the top of the initial pile
class HeightColorCallback(vsg3d.ChInstancedShapesVSG_ColorCallback):
    def __init__(self, zmax):
        super().__init__()
        self.zmax = zmax

    def GetColor(self, body):
        s = min(max(body.GetPos().z / self.zmax, 0.0), 1.0)
        return chrono.ChColor(s, 0.2, 1.0 - s)

# -----------------------------------------------------------------------------

print("Copyright (c) 2026 projectchrono.org")

# Problem parameters
radius = 0.005        # mean sphere radius (radii uniform in [0.8, 1.2] times the mean)
density = 2500        # sphere density
width = 0.2           # inner width of the box (in x and y)
height = 0.2          # inner height of the box
thickness = 0.01      # wall thickness
num_layers = 10       # number of layers of spheres
lid_pressure = 2000   # pressure applied by the lid
gravity = 9.81        # gravitational acceleration
time_step = 1e-4      # integration step size
time_end = 2          # simulation length
render_fps = 50       # rendering frequency (in simulation time)

# Create the system
sys = mcore.ChSystemMulticoreSMC()
sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_MULTICORE)
sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -gravity))
sys.SetNumThreads(8)

settings = sys.GetSettings()
settings.solver.contact_force_model = chrono.ChSystemSMC.Hertz
settings.solver.tangential_displ_mode = chrono.ChSystemSMC.MultiStep
settings.collision.narrowphase_algorithm = chrono.ChNarrowphase.Algorithm_HYBRID
settings.collision.bins_per_axis = mcore.vec3(20, 20, 20)

material = chrono.ChContactMaterialSMC()
material.SetYoungModulus(1e7)
material.SetPoissonRatio(0.3)
material.SetFriction(0.5)
material.SetRestitution(0.3)

# Box (fixed, open at the top, with translucent walls), in collision family 1
box_material = chrono.ChVisualMaterial()
box_material.SetDiffuseColor(chrono.ChColor(0.5, 0.6, 0.7))
box_material.SetOpacity(0.25)

box = chrono.ChBody()
box.SetFixed(True)
box.EnableCollision(True)
chrono.AddBoxContainer(box, material,
                       chrono.ChFramed(chrono.ChVector3d(0, 0, height / 2), chrono.QUNIT),
                       chrono.ChVector3d(width, width, height), thickness,
                       chrono.ChVector3i(2, 2, -1), True, box_material)
box.GetCollisionModel().SetFamily(1)
sys.AddBody(box)

# Grid of initial sphere positions
pitch = 2.5 * radius
n = int(math.floor(width / pitch))

# Lid, above the spheres, sliding along a vertical prismatic joint; it does not collide with the box.
# The lid is added before the spheres: the MultiStep model stores the contact history on the body with the
# larger index, which then has to be the sphere (a body has room for the histories of 20 contacts).
lid_mass = lid_pressure * width * width / gravity
lid_size = chrono.ChVector3d(width - 2 * radius, width - 2 * radius, thickness)
lid_pos = chrono.ChVector3d(0, 0, pitch * (num_layers + 1) + thickness / 2)
lx = lid_size.x
ly = lid_size.y
lz = lid_size.z

lid = chrono.ChBody()
lid.SetMass(lid_mass)
lid.SetInertiaXX(chrono.ChVector3d(ly * ly + lz * lz, lx * lx + lz * lz, lx * lx + ly * ly) * (lid_mass / 12))
lid.SetPos(lid_pos)
lid.EnableCollision(True)
chrono.AddBoxGeometry(lid, material, lid_size)
lid.GetVisualShape(0).SetColor(chrono.ChColor(0.6, 0.3, 0.2))
lid.GetCollisionModel().SetFamily(2)
lid.GetCollisionModel().DisallowCollisionsWith(1)
sys.AddBody(lid)

prismatic = chrono.ChLinkLockPrismatic()
prismatic.Initialize(box, lid, chrono.ChFramed(lid_pos, chrono.QUNIT))
sys.AddLink(prismatic)

# Spheres, on the grid with a random horizontal offset
random.seed(1)
for k in range(num_layers):
    for i in range(n):
        for j in range(n):
            r = radius * (1 + 0.2 * random.uniform(-1, 1))
            mass = density * 4.0 / 3.0 * math.pi * r * r * r
            pos = chrono.ChVector3d(pitch * (i - 0.5 * (n - 1)) + 0.1 * radius * random.uniform(-1, 1),
                                    pitch * (j - 0.5 * (n - 1)) + 0.1 * radius * random.uniform(-1, 1),
                                    pitch * (k + 0.5))

            sphere = chrono.ChBody()
            sphere.SetMass(mass)
            sphere.SetInertiaXX(chrono.ChVector3d(1, 1, 1) * (0.4 * mass * r * r))
            sphere.SetPos(pos)
            sphere.EnableCollision(True)
            chrono.AddSphereGeometry(sphere, material, r)
            sphere.GetVisualShape(0).SetColor(chrono.ChColor(0.7, 0.7, 0.7))
            sys.AddBody(sphere)

num_spheres = num_layers * n * n
print("Number of spheres:", num_spheres)

# Multicore plugin for the VSG visual system
mcore_vis = mcore.ChMulticoreVisualizationVSG(sys)
mcore_vis.SetNetworkVisibility(True)
# The half-segments of a contact run inside the two spheres, so the spheres are hidden (the plugin panel has a
# checkbox to show them)
mcore_vis.SetBodyVisibility(False)
mcore_vis.SetBodyColorCallback(HeightColorCallback(pitch * num_layers))
mcore_vis.SetNetworkMode(vsg3d.ChForceNetworkVSG.Mode_CYLINDERS)
if coloring == mcore.ChMulticoreVisualizationVSG.NetworkColoring_NORMAL_FORCE:
    # Range from the force of the lid on one sphere of the top layer
    force = lid_mass * gravity / (n * n)
    mcore_vis.SetNetworkColoring(coloring, 0, 3 * force)
elif coloring == mcore.ChMulticoreVisualizationVSG.NetworkColoring_COULOMB_RATIO:
    mcore_vis.SetNetworkColoring(coloring, 0, 1)
else:
    # Range from 0 to the largest stored displacement at each frame
    mcore_vis.SetNetworkColoring(coloring)
mcore_vis.SetNetworkColormap(chrono.ChColormap.Type_JET)
mcore_vis.SetNetworkRadius(0.15 * radius)
if section_cut:
    mcore_vis.SetRegionSlab(chrono.ChVector3d(0, 0, 0), chrono.ChVector3d(0, 1, 0), 2 * radius)
    mcore_vis.SetRegionBodyFiltering(True)
if save_images:
    mcore_vis.SetImageOutputDirectory(chrono.GetChronoOutputPath() + "MCORE_FORCE_NETWORK")
    mcore_vis.SetImageOutput(True)

# VSG visual system
vis = vsg3d.ChVisualSystemVSG()
vis.AttachSystem(sys)
vis.AttachPlugin(mcore_vis)
vis.SetWindowTitle("Multicore force network")
vis.SetWindowSize(1280, 800)
vis.SetCameraVertical(chrono.CameraVerticalDir_Z)
vis.AddCamera(chrono.ChVector3d(0.12, -0.42, 0.14), chrono.ChVector3d(0, 0, 0.05))
vis.SetLightIntensity(1.0)
vis.SetLightDirection(5 * chrono.CH_PI / 3, chrono.CH_PI_4)  # from the camera side
vis.Initialize()

print("Instanced bodies:", mcore_vis.GetNumInstancedBodies(), "of", len(sys.GetBodies()))

# Simulation loop (rendering continues after the end of the simulation, until the window is closed, but no more
# images are saved)
render_steps = int(math.ceil(1 / (render_fps * time_step)))
step = 0
while vis.Run():
    if sys.GetChTime() >= time_end:
        vis.Render()  # the first of these renders saves the image of the last simulated frame
        mcore_vis.SetImageOutput(False)
        continue
    if step % render_steps == 0:
        vis.Render()
    sys.DoStepDynamics(time_step)
    step += 1
