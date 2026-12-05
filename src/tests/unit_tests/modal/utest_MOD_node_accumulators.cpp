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
// Authors: Radu Serban
// =============================================================================
//
// Check that loads applied on internal items of a modal assembly are accounted
// for in the reduced model:
// - loads applied through FEA node accumulators on internal nodes act exactly
//   like the force and torque set directly on the nodes;
// - a fixed internal node (which has no coordinates) does not shift the loads
//   applied on the other internal nodes;
// - loads applied on an internal body through ChForce objects act exactly like
//   the same loads applied through a body accumulator.
// Also check that a modal assembly can be populated before it is added to the
// system: its items can be added, listed and removed, and the reduced model
// gives the same results as one populated after the assembly was added.
// Finally, check that a reduced modal assembly can be cleared and then
// destroyed, and that a copy of a modal assembly can be destroyed. Clearing
// a reduced modal assembly also removes its modal coordinates and reduced
// model, so the system can step without them, and the assembly can be
// populated and reduced again as if it were new. Last, check that a
// Craig-Bampton part with fewer internal coordinates than twice the number
// of modes is reduced to its lowest modes with the Krylov-Schur eigensolver.
//
// =============================================================================

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChForce.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/solver/ChDirectSolverLS.h"

#include "chrono_modal/ChCmsAssembly.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"

#include <cstdlib>

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::modal;
using namespace chrono::fea;

// How the loads are applied.
enum class LoadMode {
    NODE,              // node force and torque (SetForce, SetTorque) on the last internal node
    ACCUMULATOR,       // two node accumulators on the last internal node
    MIXED,             // half through the node force and torque, half through an accumulator
    FIXED_NODE,        // as NODE, with an additional fixed node first in the internal mesh
    BODY_ACCUMULATOR,  // accumulator on an internal body attached to the last internal node
    BODY_FORCE         // ChForce objects on an internal body attached to the last internal node
};

// Simulate a modal-reduced cantilever beam with loads applied at (or at a body attached to) its last internal node.
// Return the final position of the free end (a boundary node). With populate_first, the modal assembly is added to the
// system only after it is populated. With clear, the modal assembly is cleared at the end, before it is destroyed with
// the system.
ChVector3d RunModel(LoadMode mode, bool populate_first = false, bool clear = false) {
    double beam_L = 6;
    int n_elements = 8;
    double step_size = 0.005;
    int num_steps = 100;
    unsigned int num_modes = 12;

    ChVector3d force(0, -1, 0.5);
    ChVector3d torque(0, 2, 0);  // in node frame

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());

    auto modal_assembly = chrono_types::make_shared<ChCmsAssembly>();
    modal_assembly->SetReductionType(ChCmsAssembly::ReductionType::HERTING);
    modal_assembly->SetInternalNodesUpdate(true);
    modal_assembly->SetUseStaticCorrection(false);
    if (!populate_first)
        sys.Add(modal_assembly);

    auto mesh_internal = chrono_types::make_shared<ChMesh>();
    modal_assembly->AddInternal(mesh_internal);
    auto mesh_boundary = chrono_types::make_shared<ChMesh>();
    modal_assembly->Add(mesh_boundary);
    mesh_internal->SetAutomaticGravity(false);
    mesh_boundary->SetAutomaticGravity(false);

    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
    section->SetDensity(1000);
    section->SetYoungModulus(100e6);
    section->SetShearModulusFromPoisson(0.31);
    section->SetRayleighDampingBeta(0.1);
    section->SetRayleighDampingAlpha(0.001);
    section->SetAsRectangularSection(0.05, 0.3);

    // A fixed node, not connected to any element, has no coordinates
    if (mode == LoadMode::FIXED_NODE) {
        auto node_fixed = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(0, 1, 0)));
        node_fixed->SetFixed(true);
        mesh_internal->AddNode(node_fixed);
    }

    auto node_A = chrono_types::make_shared<ChNodeFEAxyzrot>();
    mesh_boundary->AddNode(node_A);
    auto node_B = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(beam_L, 0, 0)));
    mesh_boundary->AddNode(node_B);

    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh_internal, section, n_elements, node_A, node_B, ChVector3d(0, 1, 0));

    auto base = chrono_types::make_shared<ChBodyEasyBox>(1, 2, 2, 200);
    base->SetFixed(true);
    base->SetPos(ChVector3d(-0.5, 0, 0));
    modal_assembly->Add(base);

    auto root = chrono_types::make_shared<ChLinkMateGeneric>();
    root->Initialize(node_A, base, ChFrame<>(ChVector3d(0, 0, 1), QUNIT));
    modal_assembly->Add(root);

    // Load the last internal node
    auto node = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(mesh_internal->GetNodes().back());
    std::shared_ptr<ChBody> body;
    if (mode == LoadMode::BODY_ACCUMULATOR || mode == LoadMode::BODY_FORCE) {
        body = chrono_types::make_shared<ChBody>();
        body->SetMass(10);
        body->SetInertiaXX(ChVector3d(1, 1, 1));
        body->SetPos(node->GetPos());
        body->SetRot(node->GetRot());
        modal_assembly->AddInternal(body);

        auto weld = chrono_types::make_shared<ChLinkMateFix>();
        weld->Initialize(node, body, ChFrame<>(node->GetPos(), node->GetRot()));
        modal_assembly->AddInternal(weld);
    }

    switch (mode) {
        case LoadMode::NODE:
        case LoadMode::FIXED_NODE:
            node->SetForce(force);
            node->SetTorque(torque);
            break;
        case LoadMode::ACCUMULATOR: {
            auto idx1 = node->AddAccumulator();
            auto idx2 = node->AddAccumulator();
            node->AccumulateForce(idx1, force, node->GetPos(), false);
            node->AccumulateTorque(idx2, torque, true);
            break;
        }
        case LoadMode::MIXED: {
            node->SetForce(0.5 * force);
            node->SetTorque(0.5 * torque);
            auto idx = node->AddAccumulator();
            node->AccumulateForce(idx, 0.5 * force, node->GetPos(), false);
            node->AccumulateTorque(idx, 0.5 * torque, true);
            break;
        }
        case LoadMode::BODY_ACCUMULATOR: {
            auto idx = body->AddAccumulator();
            body->AccumulateForce(idx, force, body->GetPos(), false);
            body->AccumulateTorque(idx, torque, true);
            break;
        }
        case LoadMode::BODY_FORCE: {
            auto body_force = chrono_types::make_shared<ChForce>();
            body->AddForce(body_force);
            body_force->SetMode(ChForce::ForceType::FORCE);
            body_force->SetFrame(ChForce::ReferenceFrame::BODY);
            body_force->SetAlignment(ChForce::AlignmentFrame::WORLD_DIR);
            body_force->SetApplicationPointRel(VNULL);
            body_force->SetDirAbs(force.GetNormalized());
            body_force->SetForceMagnitude(force.Length());

            auto body_torque = chrono_types::make_shared<ChForce>();
            body->AddForce(body_torque);
            body_torque->SetMode(ChForce::ForceType::TORQUE);
            body_torque->SetAlignment(ChForce::AlignmentFrame::BODY_DIR);
            body_torque->SetDirRel(torque.GetNormalized());
            body_torque->SetForceMagnitude(torque.Length());
            break;
        }
    }

    if (populate_first)
        sys.Add(modal_assembly);

    auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(num_modes, 1e-5, true, false, eigen_solver);
    ChCmsDampingRayleigh modal_damping(0.001, 0.1);
    modal_assembly->DoModalReduction(modal_solver, modal_damping);

    // Accumulated loads are kept constant (the accumulators are not emptied during the simulation)
    for (int i = 0; i < num_steps; i++)
        sys.DoStepDynamics(step_size);

    auto pos = node_B->GetPos();
    if (clear)
        modal_assembly->Clear();
    return pos;
}

TEST(ChCmsAssembly, node_accumulators) {
    auto pos_node = RunModel(LoadMode::NODE);
    auto pos_acc = RunModel(LoadMode::ACCUMULATOR);
    auto pos_mixed = RunModel(LoadMode::MIXED);

    std::cout << "Free end position (node loads):  " << pos_node << std::endl;
    std::cout << "Free end position (accumulators): " << pos_acc << std::endl;
    std::cout << "Free end position (mixed):        " << pos_mixed << std::endl;

    // The applied loads must have an effect
    ASSERT_GT((pos_node - ChVector3d(6, 0, 0)).Length(), 1e-6);
     
    // Loads applied through accumulators must give the same results as node loads
    ASSERT_NEAR((pos_acc - pos_node).Length(), 0.0, 1e-10);
    ASSERT_NEAR((pos_mixed - pos_node).Length(), 0.0, 1e-10);
}

TEST(ChCmsAssembly, fixed_internal_node) {
    auto pos_node = RunModel(LoadMode::NODE);
    auto pos_fixed = RunModel(LoadMode::FIXED_NODE);

    std::cout << "Free end position (node loads):            " << pos_node << std::endl;
    std::cout << "Free end position (with fixed extra node): " << pos_fixed << std::endl;

    // A fixed internal node must not change the loads applied on the other internal nodes
    ASSERT_NEAR((pos_fixed - pos_node).Length(), 0.0, 1e-10);
}

TEST(ChCmsAssembly, body_forces) {
    auto pos_acc = RunModel(LoadMode::BODY_ACCUMULATOR);
    auto pos_force = RunModel(LoadMode::BODY_FORCE);

    std::cout << "Free end position (body accumulator): " << pos_acc << std::endl;
    std::cout << "Free end position (body ChForce):     " << pos_force << std::endl;

    // The applied loads must have an effect
    ASSERT_GT((pos_acc - ChVector3d(6, 0, 0)).Length(), 1e-6);

    // Loads applied through ChForce objects must give the same results as through an accumulator
    ASSERT_NEAR((pos_force - pos_acc).Length(), 0.0, 1e-10);
}

TEST(ChCmsAssembly, populate_before_adding) {
    // Boundary and internal items can be added, listed and removed before the assembly is added to a system
    auto assembly = chrono_types::make_shared<ChCmsAssembly>();
    auto body_boundary = chrono_types::make_shared<ChBody>();
    auto body_internal = chrono_types::make_shared<ChBody>();
    assembly->Add(body_boundary);
    assembly->AddInternal(body_internal);
    ASSERT_EQ(assembly->GetBodies().size(), 2u);
    assembly->Remove(body_boundary);
    assembly->RemoveInternal(body_internal);
    ASSERT_EQ(assembly->GetBodies().size(), 0u);

    auto pos_added_first = RunModel(LoadMode::BODY_FORCE);
    auto pos_populated_first = RunModel(LoadMode::BODY_FORCE, true);

    std::cout << "Free end position (assembly added first):     " << pos_added_first << std::endl;
    std::cout << "Free end position (assembly populated first): " << pos_populated_first << std::endl;

    // The order of populating the modal assembly and adding it to the system must not matter
    ASSERT_NEAR((pos_populated_first - pos_added_first).Length(), 0.0, 1e-10);
}

TEST(ChCmsAssembly, clear_and_copy) {
    // A reduced modal assembly can be cleared, and then destroyed with its system at the end of RunModel
    auto pos = RunModel(LoadMode::NODE, false, true);
    ASSERT_GT((pos - ChVector3d(6, 0, 0)).Length(), 1e-6);

    // A copy of a modal assembly can be destroyed
    auto assembly = chrono_types::make_shared<ChCmsAssembly>();
    std::unique_ptr<ChCmsAssembly> copy(assembly->Clone());
    copy.reset();
}

// Populate a modal assembly with a cantilever beam of length L, as in RunModel: two boundary nodes, an internal mesh of
// beam elements between them, and a fixed base body to which the first node is attached. A force on the free end (the
// second boundary node) bends the beam. Return the free end.
std::shared_ptr<ChNodeFEAxyzrot> PopulateCantilever(ChCmsAssembly& assembly, double L, int num_elements = 8) {
    auto mesh_internal = chrono_types::make_shared<ChMesh>();
    assembly.AddInternal(mesh_internal);
    auto mesh_boundary = chrono_types::make_shared<ChMesh>();
    assembly.Add(mesh_boundary);
    mesh_internal->SetAutomaticGravity(false);
    mesh_boundary->SetAutomaticGravity(false);

    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
    section->SetDensity(1000);
    section->SetYoungModulus(100e6);
    section->SetShearModulusFromPoisson(0.31);
    section->SetAsRectangularSection(0.05, 0.3);

    auto node_A = chrono_types::make_shared<ChNodeFEAxyzrot>();
    mesh_boundary->AddNode(node_A);
    auto node_B = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(L, 0, 0)));
    mesh_boundary->AddNode(node_B);
    node_B->SetForce(ChVector3d(0, -1, 0.5));

    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh_internal, section, num_elements, node_A, node_B, ChVector3d(0, 1, 0));

    auto base = chrono_types::make_shared<ChBodyEasyBox>(1, 2, 2, 200);
    base->SetFixed(true);
    base->SetPos(ChVector3d(-0.5, 0, 0));
    assembly.Add(base);

    auto root = chrono_types::make_shared<ChLinkMateGeneric>();
    root->Initialize(node_A, base, ChFrame<>(ChVector3d(0, 0, 1), QUNIT));
    assembly.Add(root);

    return node_B;
}

TEST(ChCmsAssembly, clear_returns_to_unreduced_state) {
    // A reduced modal assembly is cleared twice; the system then counts no coordinates for it and takes a step. The
    // cleared assembly is populated with a shorter beam and reduced again: it must give the same motion as a new assembly
    // with that beam, so nothing of the first reduction (initial state, floating frame, projections) may be reused.
    const unsigned int num_modes = 6;
    const double step_size = 0.005;
    const int num_steps = 20;
    auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(num_modes, 1e-5, true, false, eigen_solver);

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    auto assembly = chrono_types::make_shared<ChCmsAssembly>();
    sys.Add(assembly);
    PopulateCantilever(*assembly, 6);
    assembly->DoModalReduction(modal_solver);
    ASSERT_EQ(assembly->GetNumCoordinatesModal(), static_cast<int>(num_modes));
    for (int i = 0; i < num_steps; i++)
        sys.DoStepDynamics(step_size);

    for (int k = 0; k < 2; k++) {
        assembly->Clear();
        EXPECT_EQ(assembly->GetNumCoordinatesModal(), 0) << "Clear() number " << k + 1;
        EXPECT_EQ(assembly->GetModalMassMatrix().size(), 0) << "Clear() number " << k + 1;
    }
    sys.Setup();
    EXPECT_EQ(sys.GetNumCoordsVelLevel(), 0u);
    sys.DoStepDynamics(step_size);

    auto tip = PopulateCantilever(*assembly, 4);
    assembly->DoModalReduction(modal_solver);
    EXPECT_EQ(assembly->GetNumCoordinatesModal(), static_cast<int>(num_modes));
    for (int i = 0; i < num_steps; i++)
        sys.DoStepDynamics(step_size);

    ChSystemNSC sys_new;
    sys_new.SetGravitationalAcceleration(VNULL);
    sys_new.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    auto assembly_new = chrono_types::make_shared<ChCmsAssembly>();
    sys_new.Add(assembly_new);
    auto tip_new = PopulateCantilever(*assembly_new, 4);
    assembly_new->DoModalReduction(modal_solver);
    for (int i = 0; i < num_steps; i++)
        sys_new.DoStepDynamics(step_size);

    std::cout << "Free end after clearing and reducing again: " << tip->GetPos() << "  new assembly: " << tip_new->GetPos() << std::endl;
    ASSERT_GT((tip_new->GetPos() - ChVector3d(4, 0, 0)).Length(), 1e-6);
    EXPECT_NEAR((tip->GetPos() - tip_new->GetPos()).Length(), 0.0, 1e-10);
}

TEST(ChCmsAssembly, craig_bampton_small_part) {
    // A cantilever of 5 elements has 24 internal coordinates. Reduced by Craig-Bampton with 12 modes, its fixed-interface
    // problem is solved by Krylov-Schur, asked for twice as many eigenvalues, more than it can compute for a problem of
    // that size. The part must still be reduced to its 12 lowest modes: reductions from two random start vectors of the
    // eigensolver must move the free end alike.
    const unsigned int num_modes = 12;
    const double step_size = 0.005;
    const int num_steps = 20;

    ChVector3d tip_pos[2];
    for (int k = 0; k < 2; k++) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        auto assembly = chrono_types::make_shared<ChCmsAssembly>();
        sys.Add(assembly);
        auto tip = PopulateCantilever(*assembly, 6, 5);
        auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
        ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(num_modes, 1e-5, true, false, eigen_solver);
        std::srand(k + 1);  // the eigensolver draws its start vector with std::rand
        assembly->DoModalReduction(modal_solver);
        EXPECT_EQ(assembly->GetNumCoordinatesModal(), static_cast<int>(num_modes));
        for (int i = 0; i < num_steps; i++)
            sys.DoStepDynamics(step_size);
        tip_pos[k] = tip->GetPos();
    }

    std::cout << "Free end of the 5-element part, start vectors 1 and 2: " << tip_pos[0] << "  " << tip_pos[1] << std::endl;
    double deflection = (tip_pos[0] - ChVector3d(6, 0, 0)).Length();
    ASSERT_GT(deflection, 1e-6);
    EXPECT_NEAR((tip_pos[1] - tip_pos[0]).Length(), 0.0, 1e-9 * deflection);
}
