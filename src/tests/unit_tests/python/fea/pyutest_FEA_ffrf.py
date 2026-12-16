"""Python wrappers of the floating frame of reference classes (SI units, angles in radians)."""

import gc

import pytest
import pychrono as chrono
import pychrono.fea as fea

LENGTH = 1.0
GRAVITY = 9.81
STEP = 1e-3


def reduce_beam(num_modes=2):
    """Reduce a straight beam of two Euler elements, keeping both end nodes with rotations; the mesh is not kept."""
    source = chrono.ChSystemNSC()
    mesh = fea.ChMesh()
    section = fea.ChBeamSectionEulerEasyRectangular(0.02, 0.01, 2e11, 0.8e11, 7800)
    builder = fea.ChBuilderBeamEuler()
    builder.BuildBeam(mesh, section, 2, chrono.ChVector3d(0, 0, 0), chrono.ChVector3d(LENGTH, 0, 0), chrono.VECT_Y)
    source.Add(mesh)
    source.Setup()
    source.Update(chrono.UpdateFlags_UPDATE_ALL_NO_VISUAL)
    nodes = builder.GetLastBeamNodes()
    data = fea.ChFfrfReduction.BuildWithRotations(mesh, [nodes[0], nodes[2]], num_modes, False)
    fea.ChFfrfReduction.SetModalDamping(data.model, 0.01)
    return data


def make_system():
    sys = chrono.ChSystemNSC()
    sys.SetNumThreads(1)
    sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -GRAVITY))
    sys.SetSolver(chrono.ChSolverSparseQR())
    return sys


def place(sys, data):
    body = fea.ChFfrfBody(data.model)
    sys.Add(body)
    body.Initialize(chrono.ChFramed(data.reference_center, chrono.QUNIT))
    return body


def to_list(vector):
    return [vector[i] for i in range(vector.Size())]


def test_reduced_data_outlives_the_source_mesh():
    data = reduce_beam()
    gc.collect()
    num_elastic = 12 + data.num_dynamic_modes
    assert data.num_dynamic_modes >= 2
    assert (data.model.Kbar.GetRows(), data.model.Kbar.GetColumns()) == (num_elastic, num_elastic)
    assert data.reference_center.x == pytest.approx(LENGTH / 2)
    center = reduce_beam().reference_center  # a field of a temporary
    gc.collect()
    assert center.x == pytest.approx(LENGTH / 2)

    body = fea.ChFfrfBody(data.model)
    assert body.GetNumCoordinatesModal() == data.num_dynamic_modes
    assert len(body.GetBoundaryNodesXYZrot()) == 2
    assert len(body.GetBoundaryNodesXYZ()) == 0


def test_free_fall():
    sys = make_system()
    data = reduce_beam()
    body = place(sys, data)
    sys.SetTimestepperType(chrono.ChTimestepper.Type_HHT)
    sys.ComputeCollisions()
    assert sys.DoAssembly(chrono.ACCELERATION) == chrono.ExitFlag_SUCCESS
    start = body.GetFrame().GetPos()
    q_start = body.Evaluate().q
    for _ in range(20):
        assert sys.DoStepDynamics(STEP)
    t = sys.GetChTime()
    fall = 0.5 * GRAVITY * t**2
    assert (body.GetFrame().GetPos() - start).z == pytest.approx(-fall, rel=1e-6)
    assert body.GetBoundaryNodesXYZrot()[0].GetPosDt().z == pytest.approx(-GRAVITY * t, rel=1e-6)
    # The bounding box follows the boundary nodes.
    box = body.GetTotalAABB()
    assert box.Size().x == pytest.approx(LENGTH, rel=1e-9)
    assert box.min.z == pytest.approx(-fall, rel=1e-6)
    # Results of Evaluate and Recover are owned copies: the one taken before the run is unchanged.
    assert max(abs(v) for v in to_list(q_start)) < 1e-12
    recovered = data.Recover(body.GetFrame(), body.Evaluate().q)
    assert recovered.GetNumNodes() == 3 and recovered.GetNumBeams() == 2
    assert (recovered.nodes[2].GetPos() - body.GetBoundaryNodesXYZrot()[1].GetPos()).Length() < 1e-12


class TipSpring(chrono.ChLoadCustom):
    """Vertical spring between a node with rotations and its starting height, with an analytical tangent."""

    def __init__(self, node, rate):
        super().__init__(node)
        self.node = node
        self.rate = rate
        self.height = node.GetPos().z
        self.num_jacobians = 0

    def IsStiff(self):
        return True

    def ComputeQ(self, state_x, state_w):
        z = self.node.GetPos().z if state_x is None else state_x[2]
        self.load_Q.SetZero()
        self.load_Q[2] = self.rate * (self.height - z)

    def ComputeJacobian(self, state_x, state_w):
        self.num_jacobians += 1
        jacobians = self.GetJacobians()
        jacobians.K.SetZero()
        jacobians.R.SetZero()
        jacobians.M.SetZero()
        jacobians.K[2, 2] = self.rate


def test_statics_with_an_analytical_load_tangent():
    # A beam clamped at one end and held by a vertical spring at the other, under its own weight w per length. The
    # spring force F follows from equal tip deflections: c w L^4 / EI - F L^3 / (3 EI) = F / k. The beam element lumps its
    # mass at the nodes, so the sag coefficient for n elements is c = 1/8 + 1/(24 n^2) instead of 1/8.
    sys = make_system()
    data = reduce_beam(4)
    body = place(sys, data)
    ground = chrono.ChBody()
    ground.SetFixed(True)
    sys.AddBody(ground)
    nodes = body.GetBoundaryNodesXYZrot()
    clamp = chrono.ChLinkMateFix()
    clamp.Initialize(nodes[0], ground)
    sys.AddLink(clamp)
    rate = 500.0
    spring = TipSpring(nodes[1], rate)
    loads = chrono.ChLoadContainer()
    loads.Add(spring)
    sys.Add(loads)

    analysis = chrono.ChStaticNonLinearAnalysis()
    analysis.SetMaxIterations(40)
    analysis.SetCorrectionTolerance(1e-10, 1e-12)
    sys.DoStaticAnalysis(analysis)

    # The section is 0.02 m along y and 0.01 m along z: bending in the vertical plane is about y.
    bending = 2e11 * 0.02 * 0.01**3 / 12
    weight = 7800 * 0.02 * 0.01 * GRAVITY
    num_elements = 2
    sag = (1 / 8 + 1 / (24 * num_elements**2)) * weight * LENGTH**4 / bending
    force = sag / (LENGTH**3 / (3 * bending) + 1 / rate)
    assert spring.num_jacobians > 0
    assert rate * (spring.height - nodes[1].GetPos().z) == pytest.approx(force, rel=1e-4)


def test_component_file_and_history(tmp_path):
    data = reduce_beam()
    path = str(tmp_path / "beam.json")
    data.WriteFile(path)
    copy = fea.ChFfrfReductionResult.ReadFile(path)
    n = data.model.Kbar.GetRows()
    assert all(copy.model.Kbar[i, j] == data.model.Kbar[i, j] for i in range(n) for j in range(n))

    sys = make_system()
    body = place(sys, copy)
    history = str(tmp_path / "beam.csv")
    writer = fea.ChFfrfHistoryWriter(body, history)
    writer.Write(0.0)
    writer.Close()
    with open(history) as file:
        header, row = file.read().splitlines()
    assert header.startswith("t,x,y,z,")
    assert len(header.split(",")) == len(row.split(","))
    assert float(row.split(",")[1]) == pytest.approx(LENGTH / 2)


def test_contact_with_the_mass_independent_law():
    # A beam dropped on two contact spheres at its end nodes settles where each contact carries half of its weight.
    stiffness, radius = 1e4, 0.02
    sys = chrono.ChSystemSMC()
    sys.SetNumThreads(1)
    sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, -GRAVITY))
    sys.SetSolver(chrono.ChSolverSparseQR())
    sys.SetTimestepperType(chrono.ChTimestepper.Type_HHT)
    sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    law = chrono.ChContactForcePhysicalSMC(chrono.ChContactForcePhysicalSMC.Law_Hooke)
    sys.SetContactForceTorqueAlgorithm(law)
    chrono.ChSystemSMC().SetContactForceTorqueAlgorithm(law)  # systems copy the law, so it can be used again
    del law
    gc.collect()

    material = chrono.ChContactMaterialSMC()
    material.SetKn(stiffness)
    material.SetGn(200)
    material.SetKt(0)
    material.SetGt(0)
    floor = chrono.ChBodyEasyBox(10, 10, 0.2, 1000, False, True, material)
    floor.SetFixed(True)
    floor.SetPos(chrono.ChVector3d(0, 0, -0.1))
    sys.Add(floor)
    body = fea.ChFfrfBody(reduce_beam().model)
    body.AddContactNodeCloud(material, radius)
    sys.Add(body)
    body.Initialize(chrono.ChFramed(chrono.ChVector3d(0, 0, radius), chrono.QUNIT))
    for _ in range(400):
        assert sys.DoStepDynamics(STEP)
    assert sys.GetNumContacts() == 2
    penetration = 7800 * 0.02 * 0.01 * LENGTH * GRAVITY / (2 * stiffness)
    for node in body.GetBoundaryNodesXYZrot():
        assert radius - node.GetPos().z == pytest.approx(penetration, rel=1e-3)


if __name__ == "__main__":
    pytest.main([__file__])
