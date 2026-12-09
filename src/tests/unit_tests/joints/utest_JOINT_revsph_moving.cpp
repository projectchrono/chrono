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
// Tests for ChLinkRevoluteSpherical when the revolute side (body 1) is not fixed.
//
// 1. Constraint Jacobian: for two free bodies, the Jacobian rows times the generalized velocity must equal the time
//    derivative of the two constraint functions
//       C1 = |p2 - p1| - d,   C2 = dot(z1, p2 - p1)
//    computed by central finite differences along the same motion. The rotation of body 1 moves both p1 and the
//    revolute axis z1, so dC2/dw1 (local) = z1 x (p1 + p2 - p1) = z1 x p2, with all vectors in body 1 frame.
//
// 2. Passive crank-pendulum: a crank hinged to ground carries the revolute end of the link, a pendulum hangs from its
//    spherical end. Under gravity only, the constraint violation must remain at the level of the integration error and
//    the mechanical energy must not grow (both integrators below are dissipative or energy conserving).
//
// =============================================================================

#include <algorithm>
#include <cmath>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

#include "gtest/gtest.h"

using namespace chrono;

TEST(ChLinkRevoluteSpherical, jacobian) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);

    auto body1 = chrono_types::make_shared<ChBody>();
    body1->SetPos(ChVector3d(0.1, -0.2, 0.3));
    body1->SetRot(QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()));
    sys.AddBody(body1);

    auto body2 = chrono_types::make_shared<ChBody>();
    body2->SetPos(ChVector3d(0.5, 0.4, -0.6));
    body2->SetRot(QuatFromAngleAxis(-0.4, ChVector3d(-1, 0.5, 2).GetNormalized()));
    sys.AddBody(body2);

    auto link = chrono_types::make_shared<ChLinkRevoluteSpherical>();
    link->Initialize(body1, body2, false, ChVector3d(0.3, -0.1, 0.2), ChVector3d(0.2, 1, 0.1), ChVector3d(0.6, 0.3, -0.5));
    sys.AddLink(link);

    // Move body 1 so that both constraints are violated (the Jacobian must be exact for any configuration)
    body1->SetRot(body1->GetRot() * QuatFromAngleAxis(0.3, ChVector3d(0, 0, 1)));

    // Generalized velocity: linear velocities in absolute frame, angular velocities in body frames
    ChVector3d v1(0.3, -0.5, 0.2);
    ChVector3d w1(1.1, -0.7, 0.4);
    ChVector3d v2(-0.2, 0.6, 0.9);
    ChVector3d w2(0.5, 0.8, -1.3);
    ChVectorDynamic<> v(12);
    v << v1.eigen(), w1.eigen(), v2.eigen(), w2.eigen();

    sys.Setup();
    sys.Update();
    sys.DescriptorPrepareInject();
    ChSparseMatrix Cq;
    sys.GetConstraintJacobianMatrix(Cq);
    ASSERT_EQ(Cq.rows(), 2);
    ASSERT_EQ(Cq.cols(), 12);
    ChVectorDynamic<> Cq_v = Cq * v;

    // Finite differences of the constraint functions along the motion with constant velocities
    ChVector3d pos1 = body1->GetPos();
    ChVector3d pos2 = body2->GetPos();
    ChQuaterniond rot1 = body1->GetRot();
    ChQuaterniond rot2 = body2->GetRot();
    auto C_at = [&](double t) {
        body1->SetPos(pos1 + v1 * t);
        body1->SetRot(rot1 * QuatFromRotVec(w1 * t));
        body2->SetPos(pos2 + v2 * t);
        body2->SetRot(rot2 * QuatFromRotVec(w2 * t));
        link->Update(0, UpdateFlags::UPDATE_ALL);
        return link->GetConstraintViolation();
    };
    double dt = 1e-6;
    ChVectorDynamic<> C_dt = (C_at(dt) - C_at(-dt)) / (2 * dt);

    EXPECT_NEAR(Cq_v(0), C_dt(0), 1e-7);  // distance constraint
    EXPECT_NEAR(Cq_v(1), C_dt(1), 1e-7);  // revolute plane constraint
}

class RevSphCrankTest : public ::testing::TestWithParam<ChTimestepper::Type> {};

TEST_P(RevSphCrankTest, passive) {
    ChTimestepper::Type type = GetParam();

    double g = 9.81;
    double h = 1e-3;
    double t_end = 2;

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -g));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(type);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    // Crank: slender bar of length 0.4 along X, hinged to ground at the origin about Y
    double mc = 0.64;
    auto crank = chrono_types::make_shared<ChBody>();
    crank->SetMass(mc);
    crank->SetInertiaXX(ChVector3d(mc * 0.08 * 0.04 / 12, mc * 0.1616 / 12, mc * 0.1616 / 12));
    crank->SetPos(ChVector3d(0.2, 0, 0));
    sys.AddBody(crank);

    // Pendulum: sphere hanging 0.6 below the crank tip
    double mp = 2;
    double Ip = 0.4 * mp * 0.08 * 0.08;
    auto pend = chrono_types::make_shared<ChBody>();
    pend->SetMass(mp);
    pend->SetInertiaXX(ChVector3d(Ip, Ip, Ip));
    pend->SetPos(ChVector3d(0.4, 0, -0.6));
    sys.AddBody(pend);

    auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
    hinge->Initialize(crank, ground, ChFramed(VNULL, QuatFromAngleX(CH_PI_2)));
    sys.AddLink(hinge);

    // Revolute end on the crank tip (axis Y), spherical end at the pendulum center
    double d = 0.6;
    auto link = chrono_types::make_shared<ChLinkRevoluteSpherical>();
    link->Initialize(crank, pend, false, ChVector3d(0.4, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0.4, 0, -d));
    sys.AddLink(link);

    auto energy = [&]() {
        double E = 0;
        for (auto& b : {crank, pend}) {
            ChVector3d w = b->GetAngVelLocal();
            E += 0.5 * b->GetMass() * b->GetPosDt().Length2() + 0.5 * Vdot(w, b->GetInertia() * w);
            E += b->GetMass() * g * b->GetPos().z();
        }
        return E;
    };

    double E0 = energy();
    double max_C = 0;
    double max_dE = 0;
    while (sys.GetChTime() < t_end - h / 2) {
        sys.DoStepDynamics(h);
        auto C = link->GetConstraintViolation();
        max_C = std::max(max_C, C.lpNorm<Eigen::Infinity>());
        max_dE = std::max(max_dE, energy() - E0);
    }
    double dE_end = energy() - E0;

    std::cout << "max |C| = " << max_C << "  max E-E0 = " << max_dE << "  final E-E0 = " << dE_end << std::endl;

    if (type == ChTimestepper::Type::HHT) {
        // Newton iterations converge the position-level constraints
        EXPECT_LT(max_C, 1e-6);
        // HHT (default alpha) dissipates only high-frequency content
        EXPECT_LT(max_dE, 1e-3);
        EXPECT_GT(dE_end, -0.1);
    } else {
        // The linearized step leaves a second-order position error per step of order (v*h)^2/d, about 1e-4 m for the
        // link speeds reached here (v ~ 10 m/s), corrected by the stabilization term at the next step
        EXPECT_LT(max_C, 1e-3);
        // Energy (scale m*g*d = 11.8 J) may vary only by the integrator's first-order error and numerical damping
        EXPECT_LT(max_dE, 5e-2);
        EXPECT_GT(dE_end, -0.5);
    }
}

INSTANTIATE_TEST_SUITE_P(ChLinkRevoluteSpherical, RevSphCrankTest, ::testing::Values(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, ChTimestepper::Type::HHT));
