"""Python wrappers of the floating frame of reference classes (SI units, angles in radians)."""

import gc
import struct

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


def reduce_tetrahedra(boxes=2):
    """Reduce a bar of boxes along x, each of six tetrahedra, keeping the corners of its end faces; also return the
    node indices of the tetrahedra."""
    source = chrono.ChSystemNSC()
    mesh = fea.ChMesh()
    material = fea.ChContinuumElastic()
    material.SetYoungModulus(70e9)
    material.SetPoissonRatio(0.3)
    material.SetDensity(2700)
    nodes = []
    for i in range(boxes + 1):
        for c in range(4):
            node = fea.ChNodeFEAxyz(chrono.ChVector3d(0.25 * i, 0.1 * (c & 1), 0.15 * (c >> 1)))
            node.SetMass(0)
            nodes.append(node)
            mesh.AddNode(node)
    tetrahedra = []
    for i in range(boxes):
        corner = [4 * (i + (c & 1)) + (c >> 1) for c in range(8)]  # bit 0 of c is x, bits 1 and 2 are y and z
        for p in ((1, 2), (1, 4), (2, 1), (2, 4), (4, 1), (4, 2)):
            tetrahedron = (corner[0], corner[p[0]], corner[p[0] | p[1]], corner[7])
            element = fea.ChElementTetraCorot_4()
            element.SetNodes(*(nodes[k] for k in tetrahedron))
            element.SetMaterial(material)
            mesh.AddElement(element)
            tetrahedra.append(tetrahedron)
    source.Add(mesh)
    source.Setup()
    source.Update(chrono.UpdateFlags_UPDATE_ALL_NO_VISUAL)
    return fea.ChFfrfReduction.Build(mesh, nodes[:4] + nodes[-4:], 2, False), tetrahedra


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


def test_matrix_input():
    # The matrices of a mesh reduction, passed through Python, give the same reduction; the tetrahedra add stresses
    data, tetrahedra = reduce_tetrahedra()
    n = data.reference_positions.GetRows()
    assert (data.M.GetRows(), data.M.GetColumns(), data.K.GetRows(), data.K.GetColumns()) == (3 * n, 3 * n, 3 * n, 3 * n)
    M = chrono.ChSparseMatrix(3 * n, 3 * n)
    M.SetFromTriplets(*data.M.GetTriplets())
    K = chrono.ChSparseMatrix(3 * n, 3 * n)
    K.SetFromTriplets(*data.K.GetTriplets())
    center = data.reference_center
    positions = chrono.ChMatrixDynamicd(n, 3)
    for i in range(n):
        for k, offset in enumerate((center.x, center.y, center.z)):
            positions[i, k] = data.reference_positions[i, k] + offset
    elements = [fea.ChFfrfTetrahedron(*nodes, 70e9, 0.3) for nodes in tetrahedra]
    matrix = fea.ChFfrfReduction.BuildFromMatrices(positions, M, K, data.boundary_indices, 2, False, elements)
    assert matrix.num_dynamic_modes == data.num_dynamic_modes
    rows, cols = data.Psi.GetRows(), data.Psi.GetColumns()
    assert (matrix.Psi.GetRows(), matrix.Psi.GetColumns()) == (rows, cols)
    assert max(abs(matrix.Psi[i, j] - data.Psi[i, j]) for i in range(rows) for j in range(cols)) < 1e-10
    q = chrono.ChVectorDynamicd(cols)
    for j in range(cols):
        q[j] = 1e-4 * (j + 1)
    frame = chrono.ChFramed(matrix.reference_center, chrono.QUNIT)
    assert matrix.Recover(frame, q).GetNumSolids() == len(tetrahedra) == data.Recover(frame, q).GetNumSolids()

    # Index vectors made in any module go into functions of any module
    fea.ChFfrfBody(data.model).AddContactNodeCloud(chrono.ChContactMaterialSMC(), 0.01, chrono.vector_uint([0, 1]))

    # Tetrahedra built in Python: node indices, Young's modulus and Poisson's ratio
    tetrahedron = fea.ChFfrfTetrahedron(0, 1, 2, 3, 70e9, 0.3)
    tetrahedron.nodes = [4, 5, 6, 7]
    assert tuple(tetrahedron.nodes) == (4, 5, 6, 7)
    assert (tetrahedron.young_modulus, tetrahedron.poisson_ratio) == (70e9, 0.3)
    with pytest.raises(RuntimeError, match="tetrahedron 0"):
        fea.ChFfrfReduction.BuildFromMatrices(positions, M, K, data.boundary_indices, 2, False, [fea.ChFfrfTetrahedron(0, 1, 2, n, 70e9, 0.3)])


def write_nastran_export(folder):
    """Write a three-grid export: GRID cards out of order, a G-set numbering that differs from both the card and the ID
    order, and partial OUTPUT4 column strings (as in the C++ test). Return the file names, the grid IDs and the
    translational stiffness and mass matrices in node order."""
    bdf, op4, f06 = (str(folder / name) for name in ("block.bdf", "block.op4", "block.f06"))
    ids = [10, 20, 30]
    first_row = [12, 0, 6]  # zero-based G-set row of component 1 of grids 10, 20, 30
    with open(bdf, "w") as file:
        file.write("SOL 103\nCEND\nBEGIN BULK\n"
                   "GRID    30              1.-1    0.      0.\n"
                   "GRID,10,,0.,2.5+1,-3.D0\n"
                   "GRID    20              1.0     0.      .5\n"
                   "ENDDATA\n")
    with open(f06, "w") as file:
        file.write("header\n DEGREE OF FREEDOM TABLE SORTED ON GRID POINT (TDOF)\n\n EXTERNAL  INTERNAL\n GRD-COMP  GRD-COMP\n NUMBER    NUMBER  G\n\n")
        for i in range(3):
            file.write(f"    {ids[i]}-1      {i + 1}-1     {first_row[i] + 1}\n")
            for c in range(2, 7):
                file.write(f"        -{c}        -{c}     {first_row[i] + c}\n")
            file.write("\n")
        file.write(" DEGREE OF FREEDOM TABLE SORTED ON INTERNAL SEQUENCE\n")
    k_nodes = [[(a + 1) * (b + 1) + (100 if a == b else 0) for b in range(9)] for a in range(9)]
    m_nodes = [[1 + a if a == b else 0 for b in range(9)] for a in range(9)]

    def scatter(nodes):
        g = [[0.0] * 18 for _ in range(18)]
        for a in range(9):
            for b in range(9):
                g[first_row[a // 3] + a % 3][first_row[b // 3] + b % 3] = nodes[a][b]
        return g

    def record(file, ints, name, values):
        size = 4 * len(ints) + len(name) + 8 * len(values)
        file.write(struct.pack("<i", size) + struct.pack(f"<{len(ints)}i", *ints) + name.encode() + struct.pack(f"<{len(values)}d", *values) +
                   struct.pack("<i", size))

    with open(op4, "wb") as file:
        for name, matrix in (("KGG     ", scatter(k_nodes)), ("MGG     ", scatter(m_nodes))):
            record(file, [18, 18, 1, 2], name, [])
            for j in range(18):
                top, bottom = 0, 17  # each column from its first to its last nonzero
                while top < 17 and matrix[top][j] == 0:
                    top += 1
                while bottom > top and matrix[bottom][j] == 0:
                    bottom -= 1
                values = [matrix[i][j] for i in range(top, bottom + 1)]
                record(file, [j + 1, top + 1, 2 * len(values)], "", values)
            record(file, [19, 1, 2], "", [0.0])
    return (bdf, op4, f06), ids, k_nodes, m_nodes


def test_nastran_loader(tmp_path):
    files, ids, k_nodes, m_nodes = write_nastran_export(tmp_path)
    model = fea.ChFfrfNastranLoader.Load(*files)
    assert list(model.grid_ids) == ids
    expected = [[0, 25, -3], [1, 0, 0.5], [0.1, 0, 0]]
    assert all(model.positions[i, k] == pytest.approx(expected[i][k]) for i in range(3) for k in range(3))
    assert [model.GetNodeIndex(grid) for grid in (20, 30, 10)] == [1, 2, 0]

    def dense(matrix):
        result = [[0] * matrix.GetColumns() for _ in range(matrix.GetRows())]
        for i, j, value in zip(*matrix.GetTriplets()):
            result[i][j] += value
        return result

    assert dense(model.K) == k_nodes
    assert dense(model.M) == m_nodes
    assert len(model.tetrahedra) == 0 and len(model.element_ids) == 0
    stiffness = fea.ChFfrfNastranLoader.Load(*files).K  # a field of a temporary
    gc.collect()
    assert dense(stiffness) == k_nodes
    # The model goes straight to the reduction, which rejects these test matrices: they do not annihilate rigid motions
    with pytest.raises(RuntimeError, match="rigid motions"):
        fea.ChFfrfReduction.BuildFromMatrices(model.positions, model.M, model.K, [0, 1, 2], 0, False, model.tetrahedra)


def test_visualization_plugin():
    # The plugin takes the body and the data of its reduction; drawing it needs a window (see the Python demo)
    vsg = pytest.importorskip("pychrono.vsg3d")
    data, _ = reduce_tetrahedra()
    sys = make_system()
    body = place(sys, data)
    plugin = vsg.ChFfrfVisualizationVSG()
    plugin.AddBody(body, data)
    plugin.SetDataType(vsg.ChFfrfVisualizationVSG.DataType_ELEM_STRESS_VONMISES)
    plugin.SetDeformationScale(10)
    plugin.SetColormap(chrono.ChColormap.Type_VIRIDIS)
    plugin.SetColormapRange(0, 1e6)
    assert plugin.GetDataType() == vsg.ChFfrfVisualizationVSG.DataType_ELEM_STRESS_VONMISES
    assert plugin.GetDeformationScale() == 10
    assert (plugin.GetColormapRange().x, plugin.GetColormapRange().y) == (0, 1e6)
    with pytest.raises(RuntimeError, match="do not match"):
        plugin.AddBody(body, reduce_beam())


if __name__ == "__main__":
    pytest.main([__file__])
