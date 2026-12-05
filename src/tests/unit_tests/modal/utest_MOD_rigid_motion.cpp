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
// Check the inertial forces of a reduced modal assembly on a free beam in rigid
// motion. Translating along its axis at constant speed while it spins about its
// center, the beam must follow the rigid path, as the full finite element model
// does, with either reduction method and for a spin axis in each bending plane
// and an oblique one, also after the reduced model is saved and loaded again.
// The internal nodes rebuilt from the reduced coordinates must keep their
// distances: inertial forces that do not match those of the full model bend the
// reduced beam, most in its soft bending plane.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono_modal/ChCmsAssembly.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

// Spin axes: in the stiff bending plane of the beam (x-y), in its soft bending plane (x-z), and oblique
const std::vector<std::pair<std::string, ChVector3d>> spins = {{"spin about z", ChVector3d(0, 0, 0.1)},
                                                               {"spin about y", ChVector3d(0, 0.1, 0)},
                                                               {"oblique spin", ChVector3d(0.03, 0.02, 0.1)}};

struct BeamModel {
    std::shared_ptr<ChCmsAssembly> assembly;
    std::shared_ptr<ChNodeFEAxyzrot> node_A;  // boundary node at one end
    std::shared_ptr<ChNodeFEAxyzrot> node_B;  // boundary node at the other end
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
};

// A free beam along x (length 8, 20 Euler elements), with its two end nodes as boundary nodes.
BeamModel BuildBeam(ChSystem& sys, ChCmsAssembly::ReductionType type) {
    BeamModel model;
    model.assembly = chrono_types::make_shared<ChCmsAssembly>();
    sys.Add(model.assembly);
    auto mesh_boundary = chrono_types::make_shared<ChMesh>();
    auto mesh_internal = chrono_types::make_shared<ChMesh>();
    mesh_boundary->SetAutomaticGravity(false);
    mesh_internal->SetAutomaticGravity(false);
    model.assembly->AddInternalMesh(mesh_internal);
    model.assembly->AddMesh(mesh_boundary);
    model.assembly->SetReductionType(type);
    model.assembly->SetInternalNodesUpdate(true);

    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>();
    section->SetAxialRigidity(5.03e6);
    section->SetTorsionRigidityX(6.047e5);
    section->SetBendingRigidityY(1.654);
    section->SetBendingRigidityZ(566.6);
    section->SetMassPerUnitLength(0.2019);
    section->SetInertiaJxxPerUnitLength(2.28e-5);
    section->SetArtificialJyyJzzFactor(1.0 / 500.0);
    section->SetRayleighDampingAlpha(0);
    section->SetRayleighDampingBeta(0);

    model.node_A = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(VNULL));
    model.node_B = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(8, 0, 0)));
    for (const auto& node : {model.node_A, model.node_B}) {
        node->SetMass(0);
        node->GetInertia().setZero();
        mesh_boundary->AddNode(node);
    }
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh_internal, section, 20, model.node_A, model.node_B, ChVector3d(0, 1, 0));
    model.nodes = builder.GetLastBeamNodes();
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    return model;
}

struct RigidMotionErrors {
    double drift;         // distance of the midpoint of the two end nodes from the path of the center
    double chord_change;  // largest change of the distance between consecutive beam nodes
};

// The beam is given a rigid motion: a velocity of 0.3 along x and the given angular velocity about its center. It is
// simulated with HHT for 2 s, reduced to 12 modes with the given method (and optionally saved and loaded into a new copy
// of the model) or left unreduced.
RigidMotionErrors RigidMotion(bool reduce, ChCmsAssembly::ReductionType type, const ChVector3d& omega, bool reload = false) {
    const double step_size = 1e-3;
    const int num_steps = 2000;
    const ChVector3d center(4, 0, 0);
    const ChVector3d v0(0.3, 0, 0);

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    BeamModel model = BuildBeam(sys, type);

    if (reduce) {
        // The fixed-interface problem of Craig-Bampton is constrained; the free-free one of Herting needs a base
        // frequency of at least about a hundredth of the first elastic frequency (about 0.16).
        double base_freq = type == ChCmsAssembly::ReductionType::HERTING ? 0.01 : 1e-4;
        auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
        ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(12, base_freq, true, false, eigen_solver);
        model.assembly->DoModalReduction(modal_solver);
    }

    ChSystemNSC sys_reloaded;
    sys_reloaded.SetGravitationalAcceleration(VNULL);
    if (reload) {
        std::stringstream stream;
        {
            ChArchiveOutJSON archive_out(stream);
            model.assembly->SaveReducedModel(archive_out);
        }
        model = BuildBeam(sys_reloaded, type);
        ChArchiveInJSON archive_in(stream);
        model.assembly->LoadReducedModel(archive_in);
        sys_reloaded.Setup();
        sys_reloaded.Update(UpdateFlags::UPDATE_ALL);
    }
    ChSystem& system = reload ? static_cast<ChSystem&>(sys_reloaded) : static_cast<ChSystem&>(sys);

    system.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    system.SetTimestepperType(ChTimestepper::Type::HHT);
    auto hht = std::static_pointer_cast<ChTimestepperHHT>(system.GetTimestepper());
    hht->SetAlpha(-0.2);
    hht->SetStepControl(false);

    std::vector<double> distances;
    for (size_t j = 0; j + 1 < model.nodes.size(); j++)
        distances.push_back((model.nodes[j + 1]->GetPos() - model.nodes[j]->GetPos()).Length());

    // Rigid motion of the beam: the end nodes in the reduced model, all nodes in the full one
    for (const auto& node : model.nodes) {
        if (reduce && node != model.node_A && node != model.node_B)
            continue;
        node->SetPosDt(v0 + omega.Cross(node->GetPos() - center));
        node->SetAngVelParent(omega);
    }

    for (int i = 0; i < num_steps; i++)
        system.DoStepDynamics(step_size);

    RigidMotionErrors errors;
    ChVector3d midpoint = 0.5 * (model.node_A->GetPos() + model.node_B->GetPos());
    errors.drift = (midpoint - (center + v0 * system.GetChTime())).Length();
    errors.chord_change = 0;
    for (size_t j = 0; j + 1 < model.nodes.size(); j++) {
        double distance = (model.nodes[j + 1]->GetPos() - model.nodes[j]->GetPos()).Length();
        errors.chord_change = std::max(errors.chord_change, std::abs(distance - distances[j]));
    }
    return errors;
}

void CheckRigidMotion(const std::string& name, const std::string& spin_name, const RigidMotionErrors& errors) {
    std::cout << name << ", " << spin_name << ": midpoint drift after 2 s " << errors.drift << ", largest change of a node distance " << errors.chord_change << std::endl;
    EXPECT_LT(errors.drift, 1e-10) << spin_name;
    EXPECT_LT(errors.chord_change, 1e-6) << spin_name;
}

TEST(ChCmsAssembly, rigid_motion_full) {
    for (const auto& spin : spins)
        CheckRigidMotion("Full beam", spin.first, RigidMotion(false, ChCmsAssembly::ReductionType::CRAIG_BAMPTON, spin.second));
}

TEST(ChCmsAssembly, rigid_motion_craig_bampton) {
    for (const auto& spin : spins)
        CheckRigidMotion("Craig-Bampton", spin.first, RigidMotion(true, ChCmsAssembly::ReductionType::CRAIG_BAMPTON, spin.second));
}

TEST(ChCmsAssembly, rigid_motion_herting) {
    for (const auto& spin : spins)
        CheckRigidMotion("Herting", spin.first, RigidMotion(true, ChCmsAssembly::ReductionType::HERTING, spin.second));
}

TEST(ChCmsAssembly, rigid_motion_reloaded) {
    const auto& spin = spins.back();
    CheckRigidMotion("Craig-Bampton, saved and loaded", spin.first, RigidMotion(true, ChCmsAssembly::ReductionType::CRAIG_BAMPTON, spin.second, true));
}
