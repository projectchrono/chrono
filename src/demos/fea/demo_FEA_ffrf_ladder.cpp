// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Contributors: Dan Negrut
// =============================================================================
//
// Reduce a C-channel ladder, support it on four vertical springs, and lift one
// spring anchor quasi-statically. Observe the twist and support-load transfer,
// then compare the recovered rail section forces before and after the lift.
// No visualization module or input file is needed.
// All quantities are in SI units, angles in radians.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/ChVersion.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChStaticAnalysis.h"
#include "chrono/fea/ChFfrfBody.h"

using namespace chrono;
using namespace chrono::fea;

// A vertical spring uses position only: point mounts transmit no moment, and
// horizontal motion must be restrained independently rather than by spring tilt.
class VerticalSpring : public ChLoadNodeXYZForce {
  public:
    double anchor = 0;
    const double rate;
    VerticalSpring(std::shared_ptr<ChNodeFEAxyz> node, double k) : ChLoadNodeXYZForce(node), rate(k) {}
    VerticalSpring* Clone() const override { return new VerticalSpring(*this); }
    bool IsStiff() override { return true; }
    void ComputeForce(const ChVector3d& pos, const ChVector3d&, ChVector3d& force) override { force = ChVector3d(0, 0, rate * (anchor - pos.z())); }
    void ComputeJacobian(ChState*, ChStateDelta*) override {
        m_jacobians->K.setZero();
        m_jacobians->R.setZero();
        m_jacobians->M.setZero();
        m_jacobians->K(2, 2) = rate;
    }
};

// ChSystem::DoStaticAnalysis reports success whether or not the Newton iteration converged, so check the equilibrium
// directly: generalized forces balanced by the constraint reactions, and the constraints satisfied.
bool InEquilibrium(ChSystem& sys) {
    ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(sys.GetNumCoordsVelLevel());
    ChVectorDynamic<> reactions(sys.GetNumConstraints());
    ChVectorDynamic<> violation = ChVectorDynamic<>::Zero(sys.GetNumConstraints());
    sys.LoadResidual_F(residual, 1.0);
    const double scale = std::max(1.0, residual.lpNorm<Eigen::Infinity>());
    sys.StateGatherReactions(reactions);
    sys.LoadResidual_CqL(residual, reactions, 1.0);
    sys.LoadConstraint_C(violation, 1.0, 0.0);
    return residual.allFinite() && violation.allFinite() && residual.lpNorm<Eigen::Infinity>() <= 1e-6 * scale && violation.lpNorm<Eigen::Infinity>() <= 1e-9;
}

ChFfrfReductionResult MakeLadder() {
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    // Steel 250 x 80 mm C-channel, 6 mm web and 8 mm flanges. Section Y is
    // vertical. Centered mass and principal bending keep the section model simple;
    // shear-center offsets and warping are not represented by this Euler section.
    auto section = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
    section->SetAxialRigidity(563640000);
    section->SetTorsionRigidityX(3566.338461538462);
    section->SetBendingRigidityY(336738.5694783905);
    section->SetBendingRigidityZ(5282289.32);
    section->SetMassPerUnitLength(21.0694);
    section->SetInertiasPerUnitLength(0.01258760843050174, 0.1974570055333333, 0);
    section->SetArtificialJyyJzzFactor(0);
    auto add_node = [&](const ChVector3d& pos) {
        auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(pos, QuatFromAngleX(CH_PI_2)));
        node->SetMass(0);
        node->GetInertia().setZero();
        nodes.push_back(node);
        mesh->AddNode(node);
    };
    auto add_beam = [&](int a, int b) {
        auto beam = chrono_types::make_shared<ChElementBeamEuler>();
        beam->SetNodes(nodes[a], nodes[b]);
        ChMatrix33<> r;
        r.SetFromAxisX(nodes[b]->GetPos() - nodes[a]->GetPos(), VECT_Z);
        beam->SetNodeAreferenceRot(r.GetQuaternion().GetConjugate() * nodes[a]->GetRot());
        beam->SetNodeBreferenceRot(r.GetQuaternion().GetConjugate() * nodes[b]->GetRot());
        beam->SetSection(section);
        mesh->AddElement(beam);
    };
    for (double y : {-0.45, 0.45})
        for (int i = 0; i <= 12; ++i)
            add_node(ChVector3d(0.5 * i, y, 0));
    for (int rail = 0; rail < 2; ++rail)
        for (int i = 0; i < 12; ++i)
            add_beam(13 * rail + i, 13 * rail + i + 1);
    for (int i : {2, 4, 8, 10}) {
        int center = int(nodes.size());
        add_node(ChVector3d(0.5 * i, 0, 0));
        add_beam(i, center);
        add_beam(center, i + 13);
    }
    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> mounts{nodes[2], nodes[10], nodes[15], nodes[23]};
    // Boundary nodes expose mount translations to the springs while leaving beam rotations internal.
    // Gravity shapes preserve static uniform-load response beyond the eight modes.
    return ChFfrfReduction::Build(*mesh, mounts, 8);
}

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;
    try {
        auto data = MakeLadder();
        ChSystemNSC sys;
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        // The source mesh has left scope. The body creates and owns its boundary nodes, which carry zero mass, since
        // the coupled reduced mass already includes their share of the source FE mass.
        auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
        sys.Add(body);
        const auto& nodes = body->GetBoundaryNodesXYZ();
        // Mean axes prevent elastic coordinates from duplicating the frame's rigid translation and rotation.
        // Place the body before the mounts read the node positions.
        body->Initialize(ChFrame<>(data.reference_center, QUNIT));
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        auto loads = chrono_types::make_shared<ChLoadContainer>();
        std::vector<std::shared_ptr<VerticalSpring>> springs;
        for (int i = 0; i < 4; ++i) {
            auto spring = chrono_types::make_shared<VerticalSpring>(nodes[i], i % 2 ? 367000 : 429000);
            springs.push_back(spring);
            loads->Add(spring);
            if (i < 2) {
                // Three independent rows remove x, y, yaw drift without clamping
                // a mount rotation or bypassing the vertical spring load path.
                auto link = chrono_types::make_shared<ChLinkNodeFrameGeneric>(i == 0, true, false);
                link->Initialize(nodes[i], ground, ChCoordsys<>(nodes[i]->GetPos(), QUNIT));
                sys.Add(link);
            }
        }
        sys.Add(loads);
        std::cout << std::setprecision(8) << "FFRF ladder: 6 m x 0.9 m, gravity, four point mounts\n"
                  << "Fixed-interface modes: " << data.num_dynamic_modes << ", gravity shapes: " << data.num_gravity_shapes
                  << "\nQuasi-static continuation models a slow lift without transient excitation.\n"
                  << "lift_mm twist_rad support_LF_N support_LR_N support_RF_N support_RR_N\n";
        for (int step = 0; step <= 12; ++step) {
            springs[2]->anchor = 0.03 * step / 12;
            ChStaticNonLinearAnalysis analysis;
            analysis.SetMaxIterations(40);
            analysis.SetCorrectionTolerance(1e-10, 1e-12);
            sys.DoStaticAnalysis(analysis);
            if (!InEquilibrium(sys)) {
                std::cerr << "Static equilibrium failed at lift step " << step << '\n';
                return 1;
            }
            // Recover internal nodes and section loads only for output, keeping full-mesh work out of the solve.
            auto recovered = data.Recover(body->GetFrame(), body->Evaluate().q);
            auto roll = [&](int left) {
                auto span = recovered.nodes[left + 13].GetPos() - recovered.nodes[left].GetPos();
                return std::atan2(span.z(), span.y());
            };
            std::cout << 1000 * springs[2]->anchor << ' ' << (roll(2) - roll(10));
            for (int i = 0; i < 4; ++i)
                std::cout << ' ' << springs[i]->rate * (springs[i]->anchor - nodes[i]->GetPos().z());
            std::cout << '\n';
            if (step == 0 || step == 12) {
                for (int rail = 0; rail < 2; ++rail) {
                    auto section = recovered.beams[5 + 12 * rail].Section(1);
                    std::cout << "  " << (rail ? "Right" : "Left") << " rail at x=3 m, current section axes: force_N[x,y,z] " << section.force << ", moment_Nm[x,y,z] "
                              << section.torque << '\n';
                }
            }
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
