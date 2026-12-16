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
// Check that a modal assembly that is not reduced is restored from a Chrono
// archive. The assembly holds bodies, joints and another assembly, as boundary
// and as internal items. After loading, it must have the same items and settings
// and move as the original one. Loading a reduced assembly, whose reduced model
// is not in the archive, must fail.
//
// =============================================================================

#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/serialization/ChArchiveXML.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono_modal/ChCmsAssembly.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

// A chain of four bodies hanging from the ground by revolute joints. The ground, the first and the last body, and the joint
// between the ground and the first body are boundary items; the others are internal, as is an assembly with a free body.
std::shared_ptr<ChCmsAssembly> BuildChain(ChSystem& sys) {
    auto assembly = chrono_types::make_shared<ChCmsAssembly>();
    assembly->SetName("chain");
    assembly->SetReductionType(ChCmsAssembly::ReductionType::HERTING);
    assembly->SetInternalNodesUpdate(true);
    assembly->SetUseStaticCorrection(true);
    assembly->SetModalAutomaticGravity(false);
    sys.Add(assembly);

    std::vector<std::shared_ptr<ChBody>> bodies;
    for (int i = 0; i < 5; i++) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetName("body " + std::to_string(i));
        body->SetMass(1 + i);
        body->SetInertiaXX(ChVector3d(0.1, 0.2, 0.3));
        body->SetPos(ChVector3d(i, 0, 0));
        body->SetFixed(i == 0);
        if (i == 2 || i == 3)
            assembly->AddInternalBody(body);
        else
            assembly->AddBody(body);
        bodies.push_back(body);
    }
    for (int i = 0; i < 4; i++) {
        auto joint = chrono_types::make_shared<ChLinkMateRevolute>();
        joint->SetName("joint " + std::to_string(i));
        joint->Initialize(bodies[i], bodies[i + 1], ChFrame<>(ChVector3d(i + 0.5, 0, 0)));
        if (i == 0)
            assembly->AddLink(joint);
        else
            assembly->AddInternalLink(joint);
    }

    auto inner = chrono_types::make_shared<ChAssembly>();
    inner->SetName("inner assembly");
    auto free_body = chrono_types::make_shared<ChBody>();
    free_body->SetName("free body");
    free_body->SetPos(ChVector3d(0, 5, 0));
    inner->AddBody(free_body);
    assembly->AddInternalOtherPhysicsItem(inner);

    return assembly;
}

// Names of the items in a list.
template <typename T>
std::vector<std::string> Names(const std::vector<std::shared_ptr<T>>& items) {
    std::vector<std::string> names;
    for (const auto& item : items)
        names.push_back(item->GetName());
    return names;
}

// Positions of the bodies of the assembly and of the assembly that it contains, after a simulation.
std::vector<ChVector3d> Simulate(ChSystem& sys, const ChCmsAssembly& assembly) {
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    for (int i = 0; i < 200; i++)
        sys.DoStepDynamics(1e-3);
    std::vector<ChVector3d> positions;
    for (const auto& body : assembly.GetBodies())
        positions.push_back(body->GetPos());
    auto inner = std::dynamic_pointer_cast<ChAssembly>(assembly.GetOtherPhysicsItemsInternal().front());
    positions.push_back(inner->GetBodies().front()->GetPos());
    return positions;
}

template <typename OutputArchive, typename InputArchive>
void CheckArchive() {
    ChSystemNSC sys;
    auto assembly = BuildChain(sys);

    std::stringstream stream(std::ios::in | std::ios::out | std::ios::binary);
    {
        OutputArchive archive_out(stream);
        archive_out << CHNVP(sys, "system");
    }
    ChSystemNSC sys_loaded;
    InputArchive archive_in(stream);
    archive_in >> CHNVP(sys_loaded, "system");
    ASSERT_EQ(sys_loaded.GetOtherPhysicsItems().size(), 1u);
    auto loaded = std::dynamic_pointer_cast<ChCmsAssembly>(sys_loaded.GetOtherPhysicsItems().front());
    ASSERT_TRUE(loaded);

    // Items; GetBodies and the similar functions return the boundary items followed by the internal ones
    EXPECT_EQ(loaded->GetName(), assembly->GetName());
    EXPECT_EQ(Names(loaded->GetBodies()), Names(assembly->GetBodies()));
    EXPECT_EQ(Names(loaded->GetLinks()), Names(assembly->GetLinks()));
    EXPECT_EQ(Names(loaded->GetOtherPhysicsItems()), Names(assembly->GetOtherPhysicsItems()));
    EXPECT_EQ(Names(loaded->GetBodiesInternal()), Names(assembly->GetBodiesInternal()));
    EXPECT_EQ(Names(loaded->GetLinksInternal()), Names(assembly->GetLinksInternal()));
    EXPECT_EQ(Names(loaded->GetOtherPhysicsItemsInternal()), Names(assembly->GetOtherPhysicsItemsInternal()));

    // Settings
    EXPECT_EQ(loaded->GetReductionType(), assembly->GetReductionType());
    EXPECT_EQ(loaded->IsUsingStaticCorrection(), assembly->IsUsingStaticCorrection());
    EXPECT_EQ(loaded->GetModalAutomaticGravity(), assembly->GetModalAutomaticGravity());

    // Motion
    const auto reference = Simulate(sys, *assembly);
    const auto positions = Simulate(sys_loaded, *loaded);
    ASSERT_EQ(positions.size(), reference.size());
    for (size_t i = 0; i < positions.size(); i++)
        EXPECT_LT((positions[i] - reference[i]).Length(), 1e-9) << "body " << i;
    EXPECT_GT((reference[4] - ChVector3d(4, 0, 0)).Length(), 0.01);
}

TEST(ChCmsAssembly, archive_json) {
    CheckArchive<ChArchiveOutJSON, ChArchiveInJSON>();
}

TEST(ChCmsAssembly, archive_xml) {
    CheckArchive<ChArchiveOutXML, ChArchiveInXML>();
}

TEST(ChCmsAssembly, archive_binary) {
    CheckArchive<ChArchiveOutBinary, ChArchiveInBinary>();
}

TEST(ChCmsAssembly, archive_of_reduced_assembly) {
    ChSystemNSC sys;
    auto assembly = chrono_types::make_shared<ChCmsAssembly>();
    sys.Add(assembly);
    auto mesh_boundary = chrono_types::make_shared<ChMesh>();
    auto mesh_internal = chrono_types::make_shared<ChMesh>();
    assembly->AddMesh(mesh_boundary);
    assembly->AddInternalMesh(mesh_internal);
    auto node_A = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(VNULL));
    auto node_B = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(1, 0, 0)));
    mesh_boundary->AddNode(node_A);
    mesh_boundary->AddNode(node_B);
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
    section->SetAsRectangularSection(0.02, 0.02);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh_internal, section, 10, node_A, node_B, ChVector3d(0, 1, 0));
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_analysis(6, 1e-3, true, false, eigen_solver);
    assembly->DoModalReduction(modal_analysis);

    std::stringstream stream;
    {
        ChArchiveOutJSON archive_out(stream);
        archive_out << CHNVP(sys, "system");
    }
    ChSystemNSC sys_loaded;
    ChArchiveInJSON archive_in(stream);
    try {
        archive_in >> CHNVP(sys_loaded, "system");
        FAIL() << "No exception";
    } catch (const std::runtime_error& error) {
        EXPECT_NE(std::string(error.what()).find("LoadReducedModel"), std::string::npos) << error.what();
    }
}
