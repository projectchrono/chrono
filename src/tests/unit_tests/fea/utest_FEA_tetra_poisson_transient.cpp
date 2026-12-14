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
// Transient test for ChElementTetraCorot_4_P (scalar Poisson field, e.g. heat conduction).
//
// The element discretizes  c dP/dt + div [k] grad P = f, with the field P as the position-level state of the nodes
// and a lumped capacitance c_i = V*rho*c/4 per node. One tetrahedron with nodes (0,0,0), (1,0,0), (0,1,0), (0,0,1)
// has three nodes held at P = 0 and the first node free with P(0) = 1. Its field obeys the scalar equation
//    C0 dP/dt + K00 P = 0,   C0 = V*rho*c/4,   K00 = V*k*|grad N0|^2 = V*k*3,   V = 1/6
// so that P(t) = exp(-t/tau), tau = C0/K00 = rho*c/(12*k). With k = 1, rho = 1, c = 12: tau = 1 s.
//
// Backward Euler (EULER_IMPLICIT) gives exactly P_n = (1 + h/tau)^-n, and HHT
// approximates exp(-t/tau) to O(h). Without the c dP/dt term in the internal forces, the Newton-based integrators
// solve K00 P = 0 in the first step.
//
// =============================================================================

#include <cmath>

#include "chrono/fea/ChContinuumThermal.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// Integrate the single free node over t_end with step h and return P(t_end).
static double CoolDown(ChTimestepper::Type type, double h, double t_end) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());

    sys.SetTimestepperType(type);
    if (auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper())) {
        integrator->SetMaxIters(20);
        integrator->SetAbsTolerances(1e-12);
        integrator->SetStepControl(false);
    }
    if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper()))
        hht->SetAlpha(-0.2);

    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);

    auto material = chrono_types::make_shared<ChContinuumThermal>();
    material->SetThermalConductivity(1.0);
    material->SetSpecificHeatCapacity(12.0);
    material->SetDensity(1.0);

    auto node0 = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(0, 0, 0));
    auto node1 = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(1, 0, 0));
    auto node2 = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(0, 1, 0));
    auto node3 = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(0, 0, 1));
    node0->SetFieldVal(1.0);
    node1->SetFixed(true);
    node2->SetFixed(true);
    node3->SetFixed(true);
    mesh->AddNode(node0);
    mesh->AddNode(node1);
    mesh->AddNode(node2);
    mesh->AddNode(node3);

    auto element = chrono_types::make_shared<ChElementTetraCorot_4_P>();
    element->SetNodes(node0, node1, node2, node3);
    element->SetMaterial(material);
    mesh->AddElement(element);

    int num_steps = (int)std::round(t_end / h);
    for (int i = 0; i < num_steps; i++)
        sys.DoStepDynamics(h);

    return node0->GetFieldVal();
}

TEST(ChElementTetraCorot_4_P, transient_euler_implicit) {
    double h = 1e-3;
    double P = CoolDown(ChTimestepper::Type::EULER_IMPLICIT, h, 1.0);
    double P_be = std::pow(1.0 + h, -1000);  // backward Euler, tau = 1
    EXPECT_NEAR(P, P_be, 1e-8);
    EXPECT_NEAR(P, std::exp(-1.0), 1e-3 * std::exp(-1.0));
}

TEST(ChElementTetraCorot_4_P, transient_hht) {
    double h = 1e-3;
    double P = CoolDown(ChTimestepper::Type::HHT, h, 1.0);
    EXPECT_NEAR(P, std::exp(-1.0), 2e-3 * std::exp(-1.0));
}
