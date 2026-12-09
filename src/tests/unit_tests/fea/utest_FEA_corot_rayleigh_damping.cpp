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
// Rayleigh damping of the corotational solid elements ChElementTetraCorot_4,
// ChElementTetraCorot_10, ChElementHexaCorot_8 and ChElementHexaCorot_20.
//
// With Rayleigh damping R = alpha*M + beta*K, each element must give:
//  - ComputeKRMmatricesGlobal(H, 0, 1, 0), i.e. the damping matrix alone, equal to alpha*M + beta*K, with M and K
//    obtained from the same function with (0, 0, 1) and (1, 0, 0);
//  - for an undeformed element whose nodes all move with the same velocity v (a rigid translation, K*v = 0), the
//    internal forces Fi = -R*v = -alpha*m_node*v at every node, with the lumped nodal mass m_node = rho*V/n.
//
// =============================================================================

#include <functional>
#include <memory>
#include <vector>

#include "chrono/fea/ChContinuumMaterial.h"
#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/physics/ChSystemSMC.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

const double rho = 7800;
const double alpha = 0.3;
const double beta = 0.002;

using NodeList = std::vector<std::shared_ptr<ChNodeFEAxyz>>;

// Build a system with one element on nodes at the given positions, then check its damping matrix and damping forces.
template <class Element>
void CheckRayleighDamping(const std::vector<ChVector3d>& positions, std::function<std::shared_ptr<Element>(const NodeList&)> make_element) {
    ChSystemSMC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);

    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(2e7);
    material->SetPoissonRatio(0.3);
    material->SetDensity(rho);
    material->SetRayleighDampingAlpha(alpha);
    material->SetRayleighDampingBeta(beta);

    NodeList nodes;
    for (const auto& p : positions) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        mesh->AddNode(nodes.back());
    }
    auto element = make_element(nodes);
    element->SetMaterial(material);
    mesh->AddElement(element);

    sys.Setup();  // runs SetupInitial on the element (volume, stiffness matrix)
    element->Update();

    const int n = (int)element->GetNumNodes();
    const int ndof = 3 * n;
    ASSERT_EQ(ndof, (int)element->GetNumCoordsPosLevel());

    ChMatrixDynamic<> K(ndof, ndof);
    ChMatrixDynamic<> M(ndof, ndof);
    ChMatrixDynamic<> R(ndof, ndof);
    K.setZero();
    M.setZero();
    R.setZero();
    element->ComputeKRMmatricesGlobal(K, 1, 0, 0);
    element->ComputeKRMmatricesGlobal(M, 0, 0, 1);
    element->ComputeKRMmatricesGlobal(R, 0, 1, 0);

    // Lumped mass matrix
    double V = element->GetVolume();
    ASSERT_GT(V, 0);
    double m_node = rho * V / n;
    for (int i = 0; i < ndof; i++)
        ASSERT_NEAR(M(i, i), m_node, 1e-12 * m_node);

    // Damping matrix R = alpha*M + beta*K, also when the mass factor is zero
    ChMatrixDynamic<> R_exact = alpha * M + beta * K;
    double scale = R_exact.cwiseAbs().maxCoeff();
    EXPECT_NEAR((R - R_exact).cwiseAbs().maxCoeff(), 0.0, 1e-12 * scale);
    for (int i = 0; i < ndof; i++)
        EXPECT_NEAR(R(i, i) - beta * K(i, i), alpha * m_node, 1e-9 * alpha * m_node) << "dof " << i;

    // Damping forces of a rigid translation with velocity v: Fi = -alpha*m_node*v at each node
    ChVector3d v(0.4, -1.2, 0.7);
    for (auto& node : nodes)
        node->SetPosDt(v);
    ChVectorDynamic<> Fi(ndof);
    Fi.setZero();
    element->ComputeInternalForces(Fi);
    double f_ref = alpha * m_node * v.Length();
    for (int i = 0; i < n; i++)
        for (int k = 0; k < 3; k++)
            EXPECT_NEAR(Fi(3 * i + k), -alpha * m_node * v[k], 1e-8 * f_ref) << "node " << i << " component " << k;
}

TEST(CorotationalSolidRayleigh, tetra4) {
    std::vector<ChVector3d> p = {{0, 0, 0}, {0.4, 0, 0}, {0, 0.3, 0}, {0, 0, 0.5}};
    CheckRayleighDamping<ChElementTetraCorot_4>(p, [](const NodeList& n) {
        auto element = chrono_types::make_shared<ChElementTetraCorot_4>();
        element->SetNodes(n[0], n[1], n[2], n[3]);
        return element;
    });
}

TEST(CorotationalSolidRayleigh, tetra10) {
    std::vector<ChVector3d> p = {{0, 0, 0}, {0.4, 0, 0}, {0, 0.3, 0}, {0, 0, 0.5}};
    // Mid-edge nodes in the order of ChElementTetraCorot_10::ShapeFunctions(): edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
    const int edges[6][2] = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}};
    for (auto& e : edges)
        p.push_back((p[e[0]] + p[e[1]]) * 0.5);
    CheckRayleighDamping<ChElementTetraCorot_10>(p, [](const NodeList& n) {
        auto element = chrono_types::make_shared<ChElementTetraCorot_10>();
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9]);
        return element;
    });
}

TEST(CorotationalSolidRayleigh, hexa8) {
    std::vector<ChVector3d> p = {{0, 0, 0}, {0.4, 0, 0}, {0.4, 0.3, 0}, {0, 0.3, 0}, {0, 0, 0.5}, {0.4, 0, 0.5}, {0.4, 0.3, 0.5}, {0, 0.3, 0.5}};
    CheckRayleighDamping<ChElementHexaCorot_8>(p, [](const NodeList& n) {
        auto element = chrono_types::make_shared<ChElementHexaCorot_8>();
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
        return element;
    });
}

TEST(CorotationalSolidRayleigh, hexa20) {
    std::vector<ChVector3d> p = {{0, 0, 0}, {0.4, 0, 0}, {0.4, 0.3, 0}, {0, 0.3, 0}, {0, 0, 0.5}, {0.4, 0, 0.5}, {0.4, 0.3, 0.5}, {0, 0.3, 0.5}};
    // Mid-edge nodes: bottom face edges, top face edges, vertical edges
    const int edges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (auto& e : edges)
        p.push_back((p[e[0]] + p[e[1]]) * 0.5);
    CheckRayleighDamping<ChElementHexaCorot_20>(p, [](const NodeList& n) {
        auto element = chrono_types::make_shared<ChElementHexaCorot_20>();
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9], n[10], n[11], n[12], n[13], n[14], n[15], n[16], n[17], n[18], n[19]);
        return element;
    });
}
