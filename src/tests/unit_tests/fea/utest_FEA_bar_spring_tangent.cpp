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
//
// Tests for the tangent stiffness of ChElementBar and ChElementSpring.
//
// Both elements apply the axial force N = k * (L - L0) along d = (x2 - x1) / L. The exact tangent is
//   K = k * d * d' + (N / L) * (I - d * d')
// with the current length L in the geometric term. At a stretch L / L0 = 1.30 of a rotated element, the stiffness
// matrix must agree with central differences of the internal forces.
//
// =============================================================================

#include <cmath>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChElementSpring.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// Compare K (Kfactor = 1) with central differences of the internal forces at the current node positions
static void CheckTangent(ChElementBase& element, std::shared_ptr<ChNodeFEAxyz> nodeA, std::shared_ptr<ChNodeFEAxyz> nodeB) {
    ChMatrixDynamic<> K(6, 6);
    element.ComputeKRMmatricesGlobal(K, 1.0, 0, 0);

    ChMatrixDynamic<> K_fd(6, 6);
    const double h = 1e-7;
    for (int j = 0; j < 6; j++) {
        auto node = j < 3 ? nodeA : nodeB;
        ChVector3d pos = node->GetPos();
        ChVector3d dp(0, 0, 0);
        dp[j % 3] = h;
        ChVectorDynamic<> Fp(6), Fm(6);
        node->SetPos(pos + dp);
        element.ComputeInternalForces(Fp);
        node->SetPos(pos - dp);
        element.ComputeInternalForces(Fm);
        node->SetPos(pos);
        K_fd.col(j) = -(Fp - Fm) / (2 * h);
    }

    double scale = K.cwiseAbs().maxCoeff();
    EXPECT_LT((K - K_fd).cwiseAbs().maxCoeff(), 1e-6 * scale);
}

TEST(FEA_bar_spring_tangent, bar) {
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    auto nodeA = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 0, 0));
    auto nodeB = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(1, 0, 0));
    mesh->AddNode(nodeA);
    mesh->AddNode(nodeB);
    auto bar = chrono_types::make_shared<ChElementBar>();
    bar->SetNodes(nodeA, nodeB);
    bar->SetArea(1e-4);
    bar->SetYoungModulus(1e9);
    bar->SetRayleighDamping(0);
    mesh->AddElement(bar);
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STATE);  // rest length L0 = 1

    // Stretched to L = sqrt(1.2^2 + 0.5^2 + 0.1^2) = 1.304 and rotated
    nodeB->SetPos(ChVector3d(1.2, 0.5, 0.1));
    CheckTangent(*bar, nodeA, nodeB);
}

TEST(FEA_bar_spring_tangent, spring) {
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    auto nodeA = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 0, 0));
    auto nodeB = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(1, 0, 0));
    mesh->AddNode(nodeA);
    mesh->AddNode(nodeB);
    auto spring = chrono_types::make_shared<ChElementSpring>();
    spring->SetNodes(nodeA, nodeB);
    spring->SetSpringCoefficient(1e5);
    spring->SetDampingCoefficient(0);
    mesh->AddElement(spring);
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STATE);

    nodeB->SetPos(ChVector3d(1.2, 0.5, 0.1));
    CheckTangent(*spring, nodeA, nodeB);
}
