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
// Patch test for ChElementHexaCorot_20.
//
// One 20-node hexahedron is the image of the reference cube [-1,1]^3 under the affine map X = X0 + A*xi, with the
// nodes in the order of ChElementHexaCorot_20::ShapeFunctions(): corners 0-7, then the mid-edge nodes of the edges
// 0-1, 1-2, 2-3, 3-0, 4-5, 5-6, 6-7, 7-4, 0-4, 1-5, 2-6, 3-7. For an isoparametric element:
//  - the volume is V = 8*|det(A)|;
//  - a linear displacement field u = G*X (G symmetric, i.e. a constant strain eps = G) is represented exactly, so the
//    strain energy (1/2) u^T K u equals V * (lambda/2 * tr(eps)^2 + mu * eps:eps).
//
// =============================================================================

#include <cmath>

#include "chrono/fea/ChContinuumMaterial.h"
#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/physics/ChSystemSMC.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

TEST(ChElementHexaCorot_20, patch_test) {
    // Affine map of the reference cube (sheared, scaled and translated)
    ChMatrix33<> A;
    A << 0.6, 0.1, 0.05,  //
        0.0, 0.3, 0.08,   //
        0.02, -0.04, 0.25;
    ChVector3d X0(1, 2, 3);

    const double corners[8][3] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}};
    const int edges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

    ChVector3d xi[20];
    for (int i = 0; i < 8; i++)
        xi[i] = ChVector3d(corners[i][0], corners[i][1], corners[i][2]);
    for (int i = 0; i < 12; i++)
        xi[8 + i] = (xi[edges[i][0]] + xi[edges[i][1]]) * 0.5;

    ChSystemSMC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);

    double E = 2e11;
    double nu = 0.3;
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(E);
    material->SetPoissonRatio(nu);

    std::shared_ptr<ChNodeFEAxyz> n[20];
    for (int i = 0; i < 20; i++) {
        n[i] = chrono_types::make_shared<ChNodeFEAxyz>(X0 + A * xi[i]);
        mesh->AddNode(n[i]);
    }

    auto element = chrono_types::make_shared<ChElementHexaCorot_20>();
    element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9], n[10], n[11], n[12], n[13], n[14], n[15], n[16], n[17], n[18], n[19]);
    element->SetMaterial(material);
    mesh->AddElement(element);
    element->ComputeStiffnessMatrix();

    // Volume
    double V = 8 * std::abs(A.determinant());
    EXPECT_NEAR(element->GetVolume(), V, 1e-12 * V);

    // Strain energy of a constant strain field
    ChMatrix33<> G;
    G << 1e-3, 2e-4, -1e-4,  //
        2e-4, -5e-4, 3e-4,   //
        -1e-4, 3e-4, 4e-4;
    ChVectorDynamic<> u(60);
    for (int i = 0; i < 20; i++)
        u.segment(3 * i, 3) = (G * n[i]->GetX0()).eigen();

    const ChMatrixDynamic<>& K = element->GetStiffnessMatrix();
    double W = 0.5 * u.dot(K * u);

    double lambda = E * nu / ((1 + nu) * (1 - 2 * nu));
    double mu = E / (2 * (1 + nu));
    double tr = G.trace();
    double W_exact = V * (0.5 * lambda * tr * tr + mu * G.cwiseProduct(G).sum());

    EXPECT_NEAR(W, W_exact, 1e-9 * W_exact);
}
