"""Reduce a steel ladder frame, lift one of its four spring mounts, and recover rail loads.

The static continuation shows twist and load transfer through a 0.03 m lift.
The source mesh leaves scope after reduction. Lengths are in m and angles in rad.
"""

import math

import pychrono as ch
import pychrono.fea as fea


class VerticalSpring(ch.ChLoadCustom):
    """A point mount transmits a vertical force with an analytical tangent."""

    def __init__(self, node, rate):
        super().__init__(node)
        self.node = node
        self.rate = rate
        self.anchor = 0.0

    def IsStiff(self):
        return True

    def ComputeQ(self, state_x, state_w):
        z = self.node.GetPos().z if state_x is None else state_x[2]
        force = self.load_Q
        force.SetZero()
        force[2] = self.rate * (self.anchor - z)

    def ComputeJacobian(self, state_x, state_w):
        jac = self.GetJacobians()
        jac.K.SetZero()
        jac.R.SetZero()
        jac.M.SetZero()
        jac.K[2, 2] = self.rate


def make_ladder():
    source = ch.ChSystemNSC()
    mesh = fea.ChMesh()
    nodes = []
    section = fea.ChBeamSectionRayleighAdvancedGeneric()
    section.SetAxialRigidity(563640000)
    section.SetTorsionRigidityX(3566.338461538462)
    section.SetBendingRigidityY(336738.5694783905)
    section.SetBendingRigidityZ(5282289.32)
    section.SetMassPerUnitLength(21.0694)
    section.SetInertiasPerUnitLength(0.01258760843050174, 0.1974570055333333, 0)
    section.SetArtificialJyyJzzFactor(0)

    def add_node(x, y):
        # xyzrot nodes start with zero mass and inertia. The beams carry both.
        frame = ch.ChFramed(ch.ChVector3d(x, y, 0), ch.QuatFromAngleX(math.pi / 2))
        node = fea.ChNodeFEAxyzrot(frame)
        nodes.append(node)
        mesh.AddNode(node)

    def add_beam(a, b):
        beam = fea.ChElementBeamEuler()
        beam.SetNodes(nodes[a], nodes[b])
        axes = ch.ChMatrix33d()
        axes.SetFromAxisX(nodes[b].GetPos() - nodes[a].GetPos(), ch.VECT_Z)
        to_section = axes.GetQuaternion().GetConjugate()
        beam.SetNodeAreferenceRot(to_section * nodes[a].GetRot())
        beam.SetNodeBreferenceRot(to_section * nodes[b].GetRot())
        beam.SetSection(section)
        mesh.AddElement(beam)

    for y in (-0.45, 0.45):
        for i in range(13):
            add_node(0.5 * i, y)
    for rail in (0, 13):
        for i in range(12):
            add_beam(rail + i, rail + i + 1)
    for i in (2, 4, 8, 10):
        center = len(nodes)
        add_node(0.5 * i, 0)
        add_beam(i, center)
        add_beam(center, i + 13)
    source.Add(mesh)
    source.Update(ch.UpdateFlags_UPDATE_ALL_NO_VISUAL)
    source.Setup()
    return fea.ChFfrfReduction.Build(mesh, [nodes[i] for i in (2, 10, 15, 23)], 8)


def in_equilibrium(system):
    residual = ch.ChVectorDynamicd(system.GetNumCoordsVelLevel())
    residual.SetZero()
    reactions = ch.ChVectorDynamicd(system.GetNumConstraints())
    violation = ch.ChVectorDynamicd(system.GetNumConstraints())
    violation.SetZero()
    system.LoadResidual_F(residual, 1.0)
    scale = max(1.0, max(abs(residual[i]) for i in range(residual.Size())))
    system.StateGatherReactions(reactions)
    system.LoadResidual_CqL(residual, reactions, 1.0)
    system.LoadConstraint_C(violation, 1.0, 0.0)
    return (all(abs(residual[i]) <= 1e-6 * scale and math.isfinite(residual[i]) for i in range(residual.Size()))
            and all(abs(violation[i]) <= 1e-9 for i in range(violation.Size())))


def main():
    print("Copyright (c) 2026 projectchrono.org")
    data = make_ladder()
    system = ch.ChSystemNSC()
    system.SetNumThreads(1)
    system.SetGravitationalAcceleration(ch.ChVector3d(0, 0, -9.81))
    system.SetSolver(ch.ChSolverSparseQR())
    # The body creates and owns its zero-mass boundary nodes. Place it before the mounts read the node positions.
    body = fea.ChFfrfBody(data.model)
    system.Add(body)
    body.Initialize(ch.ChFramed(data.reference_center, ch.QUNIT))
    nodes = body.GetBoundaryNodesXYZ()
    ground = ch.ChBody()
    ground.SetFixed(True)
    system.AddBody(ground)
    loads = ch.ChLoadContainer()
    springs = []
    for i, node in enumerate(nodes):
        spring = VerticalSpring(node, 367000 if i % 2 else 429000)
        springs.append(spring)
        loads.Add(spring)
        if i < 2:
            link = fea.ChLinkNodeFrameGeneric(i == 0, True, False)
            link.Initialize(node, ground, ch.ChCoordsysd(node.GetPos(), ch.QUNIT))
            system.Add(link)
    system.Add(loads)
    print("FFRF ladder: 6 m x 0.9 m, gravity, four point mounts")
    print(f"Fixed-interface modes: {data.num_dynamic_modes}, gravity shapes: {data.num_gravity_shapes}")
    print("Quasi-static continuation models a slow lift without transient excitation.")
    print("lift_mm twist_rad support_LF_N support_LR_N support_RF_N support_RR_N")
    for step in range(13):
        springs[2].anchor = 0.03 * step / 12
        analysis = ch.ChStaticNonLinearAnalysis()
        analysis.SetMaxIterations(40)
        analysis.SetCorrectionTolerance(1e-10, 1e-12)
        system.DoStaticAnalysis(analysis)
        if not in_equilibrium(system):
            raise RuntimeError(f"Static equilibrium failed at lift step {step}")
        state = data.Recover(body.GetFrame(), body.Evaluate().q)

        def roll(left):
            span = state.GetNode(left + 13).GetPos() - state.GetNode(left).GetPos()
            return math.atan2(span.z, span.y)

        supports = [s.rate * (s.anchor - n.GetPos().z) for s, n in zip(springs, nodes)]
        print(" ".join(f"{value:.8g}" for value in (1000 * springs[2].anchor, roll(2) - roll(10), *supports)))
        if step in (0, 12):
            for rail, name in enumerate(("Left", "Right")):
                wrench = state.GetBeam(5 + 12 * rail).Section(1)
                force = "  ".join(f"{v:.8g}" for v in (wrench.force.x, wrench.force.y, wrench.force.z))
                moment = "  ".join(f"{v:.8g}" for v in (wrench.torque.x, wrench.torque.y, wrench.torque.z))
                print(f"  {name} rail at x=3 m, current section axes: force_N[x,y,z] {force}, moment_Nm[x,y,z] {moment}")


if __name__ == "__main__":
    main()
