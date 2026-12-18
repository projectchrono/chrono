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
# Run-time display of floating frame of reference bodies with the VSG plugin ChFfrfVisualizationVSG.
# Two reduced bodies slew a quarter turn about the vertical axis, then vibrate: a steel arm of tetrahedra, clamped at
# its root face to a driven hub, and the 8 m boom of Euler beams of demo_FEA_ffrf_boom, driven at its root node.
# The "Flexible bodies" panel selects the quantity shown in colors and sets the deformation scale. At the start, the
# colors show the von Mises stress, which only the tetrahedra have; "Beam bending moment z" colors the boom.
# All quantities are in SI units, angles in radians.
#
# =============================================================================

import pychrono.core as chrono
import pychrono.fea as fea
import pychrono.vsg3d as vsg3d


def reduce_arm():
    """Steel arm along x from the origin, 2 m long, 0.12 m wide and 0.08 m high: 20 x 3 x 2 boxes, each split into six
    tetrahedra around its diagonal. The nodes of the root face are the boundary nodes."""
    nx, ny, nz = 20, 3, 2
    length, width, height = 2.0, 0.12, 0.08

    source = chrono.ChSystemNSC()
    mesh = fea.ChMesh()
    mesh.SetAutomaticGravity(False)
    material = fea.ChContinuumElastic()
    material.SetYoungModulus(2e11)
    material.SetPoissonRatio(0.3)
    material.SetDensity(7800)

    nodes = []
    root = []
    for i in range(nx + 1):
        for j in range(ny + 1):
            for k in range(nz + 1):
                node = fea.ChNodeFEAxyz(chrono.ChVector3d(length * i / nx, width * (j / ny - 0.5), height * (k / nz - 0.5)))
                nodes.append(node)
                mesh.AddNode(node)
                if i == 0:
                    root.append(node)

    # The six tetrahedra of a box join its corners 0 and 7 along the six paths over its edges
    # (bit 0 of a corner index is the x direction, bits 1 and 2 are y and z)
    paths = ((1, 3), (1, 5), (2, 3), (2, 6), (4, 5), (4, 6))
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                corner = [nodes[((i + (c & 1)) * (ny + 1) + j + ((c >> 1) & 1)) * (nz + 1) + k + ((c >> 2) & 1)] for c in range(8)]
                for p in paths:
                    n0, n1, n2, n3 = corner[0], corner[p[0]], corner[p[1]], corner[7]
                    # Positive volume
                    if chrono.Vdot(chrono.Vcross(n1.GetPos() - n0.GetPos(), n2.GetPos() - n0.GetPos()), n3.GetPos() - n0.GetPos()) < 0:
                        n1, n2 = n2, n1
                    element = fea.ChElementTetraCorot_4()
                    element.SetNodes(n0, n1, n2, n3)
                    element.SetMaterial(material)
                    mesh.AddElement(element)

    source.Add(mesh)
    source.Update(chrono.UpdateFlags_UPDATE_ALL_NO_VISUAL)
    source.Setup()
    return fea.ChFfrfReduction.Build(mesh, root, 12, False)


def reduce_boom():
    """The boom of demo_FEA_ffrf_boom (Wu and Haug slewing-beam properties): 8 m long along x, 24 Euler elements, drawn
    as a tube of radius 0.04 m. Its two end nodes are the boundary nodes, with their rotations."""
    source = chrono.ChSystemNSC()
    mesh = fea.ChMesh()
    mesh.SetAutomaticGravity(False)
    section = fea.ChBeamSectionRayleighAdvancedGeneric()
    section.SetAxialRigidity(5.03e6)
    section.SetBendingRigidityY(566)
    section.SetBendingRigidityZ(566)
    section.SetTorsionRigidityX(435.38461538461536)
    section.SetMassPerUnitLength(0.201)
    section.SetInertiasPerUnitLength(2.27e-5, 2.27e-5, 0)
    section.SetArtificialJyyJzzFactor(0)
    section.SetRayleighDamping(0)
    section.SetDrawCircularRadius(0.04)

    nodes = []
    for i in range(25):
        node = fea.ChNodeFEAxyzrot(chrono.ChFramed(chrono.ChVector3d(i / 3.0, 0, 0)))  # zero mass and inertia
        nodes.append(node)
        mesh.AddNode(node)
        if i > 0:
            element = fea.ChElementBeamEuler()
            element.SetNodes(nodes[i - 1], node)
            element.SetSection(section)
            mesh.AddElement(element)

    source.Add(mesh)
    source.Update(chrono.UpdateFlags_UPDATE_ALL_NO_VISUAL)
    source.Setup()
    return fea.ChFfrfReduction.BuildWithRotations(mesh, [nodes[0], nodes[-1]], 8, False)


print("Copyright (c) 2026 projectchrono.org")

# Reduce the two components, with 2% damping of their elastic modes
arm = reduce_arm()
boom = reduce_boom()
fea.ChFfrfReduction.SetModalDamping(arm.model, 0.02)
fea.ChFfrfReduction.SetModalDamping(boom.model, 0.02)

# The system, without gravity
sys = chrono.ChSystemNSC()
sys.SetGravitationalAcceleration(chrono.VNULL)
sys.SetSolver(chrono.ChSolverSparseLU())
sys.SetTimestepperType(chrono.ChTimestepper.Type_HHT)
hht = chrono.CastToChTimestepperHHT(sys.GetTimestepper())
hht.SetAlpha(-0.1)
hht.SetStepControl(False)

ground = chrono.ChBody()
ground.SetFixed(True)
sys.AddBody(ground)

# The arm, clamped at its root face to a hub that slews a quarter turn about the vertical axis in 0.6 s (a cycloidal
# step: no rate or acceleration at its ends)
hub = chrono.ChBody()
hub.SetMass(10)
hub.SetInertiaXX(chrono.ChVector3d(1, 1, 1))
sys.AddBody(hub)
hub_motor = chrono.ChLinkMotorRotationAngle()
hub_motor.Initialize(hub, ground, chrono.ChFramed())
hub_motor.SetAngleFunction(chrono.ChFunctionCycloidal(chrono.CH_PI_2, 0.6))
sys.AddLink(hub_motor)

arm_body = fea.ChFfrfBody(arm.model)
sys.Add(arm_body)
arm_body.Initialize(chrono.ChFramed(arm.reference_center, chrono.QUNIT))
for node in arm_body.GetBoundaryNodesXYZ():
    link = fea.ChLinkNodeFrame()
    link.Initialize(node, hub)
    sys.Add(link)

# The boom, its root node 2 m from the hub axis and 0.5 m higher, slewing a quarter turn the other way in 3 s
boom_body = fea.ChFfrfBody(boom.model)
sys.Add(boom_body)
boom_body.Initialize(chrono.ChFramed(boom.reference_center + chrono.ChVector3d(0, -2, 0.5), chrono.QUNIT))
root = boom_body.GetBoundaryNodesXYZrot()[0]
boom_motor = chrono.ChLinkMotorRotationAngle()
boom_motor.Initialize(root, ground, chrono.ChFramed(root.GetPos()))
boom_motor.SetAngleFunction(chrono.ChFunctionCycloidal(-chrono.CH_PI_2, 3.0))
sys.AddLink(boom_motor)

# Consistent initial accelerations and reactions
sys.ComputeCollisions()
if sys.DoAssembly(chrono.ACCELERATION) != chrono.ExitFlag_SUCCESS:
    raise RuntimeError("Initial assembly failed")

# The plugin draws the reduced bodies from the data of their reductions
ffrf_vis = vsg3d.ChFfrfVisualizationVSG()
ffrf_vis.AddBody(arm_body, arm)
ffrf_vis.AddBody(boom_body, boom)
ffrf_vis.SetDataType(vsg3d.ChFfrfVisualizationVSG.DataType_ELEM_STRESS_VONMISES)

vis = vsg3d.ChVisualSystemVSG()
vis.AttachSystem(sys)
vis.AttachPlugin(ffrf_vis)
vis.SetWindowTitle("Floating frame of reference bodies")
vis.SetWindowSize(1280, 800)
vis.SetCameraVertical(chrono.CameraVerticalDir_Z)
vis.AddCamera(chrono.ChVector3d(-7, 5, 7), chrono.ChVector3d(2, -4, 0))
vis.SetLightDirection(1.5 * chrono.CH_PI_2, chrono.CH_PI_4)
vis.Initialize()

# Ten steps of 1 ms for each rendered frame
while vis.Run():
    vis.Render()
    for _ in range(10):
        sys.DoStepDynamics(1e-3)
