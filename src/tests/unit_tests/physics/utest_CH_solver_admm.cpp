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
// Tests for the ADMM solver on degenerate problems.
//
// - Zero Schur complement: joints between a fixed body and ground and between two fixed bodies give constraint rows
//   that act on no active variable (g_i = Cq_i M^-1 Cq_i' = 0). With the diagonal preconditioner, the scaling
//   S_i = sqrt(g_i) of such a row must not be zero. A pendulum hanging at rest from the fixed body must keep the
//   reaction m*g and stay at rest, the reactions of the degenerate joints must be zero, and all results finite
//   (basic and Nesterov-accelerated iteration).
// - Zero dual residual: a sphere touching a floor while moving away from it. In the first ADMM iteration the
//   unconstrained contact impulse is a pull, its projection onto the friction cone is zero, so z does not change and
//   the dual residual is exactly zero while the primal residual is not. The BALANCED_UNSCALED step adjustment must
//   still give a finite step; the contact must carry no force and the sphere must leave the floor in free flight,
//   v_z = v_0 - g*t.
//
// =============================================================================

#include <cmath>
#include <string>

#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverADMM.h"

#include "gtest/gtest.h"

using namespace chrono;

static const double g = 9.81;

static bool IsFinite(const ChVector3d& v) {
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

TEST(ChSolverADMM, zero_schur_complement) {
    for (auto acceleration : {ChSolverADMM::AdmmAcceleration::BASIC, ChSolverADMM::AdmmAcceleration::NESTEROV}) {
        std::string name = (acceleration == ChSolverADMM::AdmmAcceleration::BASIC) ? "BASIC" : "NESTEROV";

        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -g));

        auto solver = chrono_types::make_shared<ChSolverADMM>();
        solver->SetDiagonalPreconditioner(true);
        solver->SetAcceleration(acceleration);
        solver->SetMaxIterations(200);
        solver->SetTolerancePrimal(1e-10);
        solver->SetToleranceDual(1e-10);
        sys.SetSolver(solver);

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);

        auto support = chrono_types::make_shared<ChBody>();
        support->SetFixed(true);
        sys.Add(support);

        auto wall = chrono_types::make_shared<ChBody>();
        wall->SetPos(ChVector3d(1, 0, 0));
        wall->SetFixed(true);
        sys.Add(wall);

        // joints between a fixed body and ground and between two fixed bodies (no constraint violation)
        auto fix1 = chrono_types::make_shared<ChLinkMateFix>();
        fix1->Initialize(support, ground, ChFramed(ChVector3d(0, 0, 0)));
        sys.Add(fix1);
        auto fix2 = chrono_types::make_shared<ChLinkMateFix>();
        fix2->Initialize(wall, support, ChFramed(ChVector3d(1, 0, 0)));
        sys.Add(fix2);

        // pendulum hanging at rest from the fixed support
        double m = 2;
        auto bob = chrono_types::make_shared<ChBody>();
        bob->SetMass(m);
        bob->SetInertiaXX(ChVector3d(0.1, 0.1, 0.1));
        bob->SetPos(ChVector3d(0, 0, -1));
        sys.Add(bob);
        auto joint = chrono_types::make_shared<ChLinkLockSpherical>();
        joint->Initialize(bob, support, ChFramed(ChVector3d(0, 0, 0)));
        sys.AddLink(joint);

        for (int k = 0; k < 10; k++)
            sys.DoStepDynamics(1e-3);

        EXPECT_TRUE(std::isfinite(solver->GetError())) << name;
        EXPECT_TRUE(IsFinite(bob->GetPos())) << name;
        EXPECT_TRUE(IsFinite(bob->GetPosDt())) << name;
        EXPECT_TRUE(IsFinite(fix1->GetReaction2().force)) << name;
        EXPECT_TRUE(IsFinite(fix2->GetReaction2().force)) << name;

        EXPECT_NEAR(joint->GetReaction2().force.Length(), m * g, 1e-4 * m * g) << name;
        EXPECT_NEAR(bob->GetPosDt().Length(), 0, 1e-6) << name;
        EXPECT_NEAR(fix1->GetReaction2().force.Length(), 0, 1e-9) << name;
        EXPECT_NEAR(fix2->GetReaction2().force.Length(), 0, 1e-9) << name;
    }
}

TEST(ChSolverADMM, balanced_unscaled_zero_dual_residual) {
    for (auto acceleration : {ChSolverADMM::AdmmAcceleration::BASIC, ChSolverADMM::AdmmAcceleration::NESTEROV}) {
        std::string name = (acceleration == ChSolverADMM::AdmmAcceleration::BASIC) ? "BASIC" : "NESTEROV";

        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -g));

        auto solver = chrono_types::make_shared<ChSolverADMM>();
        solver->SetAcceleration(acceleration);
        solver->SetStepAdjustPolicy(ChSolverADMM::AdmmStepType::BALANCED_UNSCALED);
        solver->SetStepAdjustEach(1);
        solver->SetMaxIterations(200);
        solver->SetTolerancePrimal(1e-10);
        solver->SetToleranceDual(1e-10);
        sys.SetSolver(solver);

        auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(0.4f);

        auto floor = chrono_types::make_shared<ChBodyEasyBox>(4, 4, 0.2, 1000, false, true, mat);
        floor->SetPos(ChVector3d(0, 0, -0.1));
        floor->SetFixed(true);
        sys.Add(floor);

        // sphere touching the floor, moving away from it (separates within the collision envelope)
        double R = 0.1;
        double v0 = 1;
        auto ball = chrono_types::make_shared<ChBodyEasySphere>(R, 1000, false, true, mat);
        ball->SetPos(ChVector3d(0, 0, R));
        ball->SetPosDt(ChVector3d(0, 0, v0));
        sys.Add(ball);

        double h = 1e-3;
        double W = ball->GetMass() * g;
        for (int k = 1; k <= 5; k++) {
            sys.DoStepDynamics(h);
            EXPECT_TRUE(std::isfinite(solver->GetError())) << name << ", step " << k;
            EXPECT_TRUE(IsFinite(ball->GetPosDt())) << name << ", step " << k;
            EXPECT_NEAR(ball->GetContactForce().Length(), 0, 1e-6 * W) << name << ", step " << k;
            EXPECT_NEAR(ball->GetPosDt().z(), v0 - g * k * h, 1e-8) << name << ", step " << k;
        }
        EXPECT_GT(sys.GetNumContacts(), 0) << name;
    }
}
