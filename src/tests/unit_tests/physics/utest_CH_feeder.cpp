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
// Test for ChFeeder with NSC contacts.
//
// A fixed plate is declared as feeder object, with a vibration of velocity (vx, vy, 0) in absolute coordinates (vy > 0
// normal to the plate). The feeder imposes the tangential part of this velocity, (vx, 0, 0), as relative velocity at
// the contacts with the plate (Ct term of the tangential contact constraints). A box (sliding contacts, 3 constraints
// each) and a sphere with a large rolling friction (rolling contacts, 6 constraints each), released at rest just above
// the plate, are accelerated by friction, mu * g, until they move with the plate surface at the speed vx:
//    v = (vx, 0, 0),  reached after vx / (mu * g) = 0.2 s,
// without rotation of the sphere (the rolling friction torque mu_r * N exceeds the friction torque mu * N * R).
// The feeder does not change the normal contact constraints, so both objects come to rest on the plate surface. A
// pendulum hanging at rest on a revolute joint, whose constraints precede the contacts in the system vectors, stays at
// rest.
//
// =============================================================================

#include <algorithm>
#include <cmath>

#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChFeeder.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolverVI.h"

#include "gtest/gtest.h"

using namespace chrono;

TEST(ChFeeder, conveyor_sliding_and_rolling_contacts) {
    const double g = 9.81;
    const double vx = 1;       // tangential feeder velocity
    const double vy = 0.5;     // normal feeder velocity (ignored by the contact constraints)
    const double half = 0.1;   // half size of the box, radius of the sphere
    const double gap = 0.005;  // initial gap between the objects and the plate (within the collision envelope)
    const double mu = 0.5;     // sliding friction
    const double mu_r = 0.2;   // rolling friction (length), larger than mu * R = 0.05
    const double step = 1e-3;

    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(ChVector3d(0, -g, 0));
    sys.GetSolver()->AsIterative()->SetMaxIterations(200);

    auto mat_plate = chrono_types::make_shared<ChContactMaterialNSC>();
    mat_plate->SetFriction((float)mu);
    mat_plate->SetRollingFriction((float)mu_r);
    auto mat_box = chrono_types::make_shared<ChContactMaterialNSC>();
    mat_box->SetFriction((float)mu);
    auto mat_ball = chrono_types::make_shared<ChContactMaterialNSC>();
    mat_ball->SetFriction((float)mu);
    mat_ball->SetRollingFriction((float)mu_r);

    // Pendulum hanging at rest, added first so that its joint constraints precede the contacts
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    auto pendulum = chrono_types::make_shared<ChBody>();
    pendulum->SetMass(1);
    pendulum->SetInertiaXX(ChVector3d(0.1, 0.1, 0.1));
    pendulum->SetPos(ChVector3d(0, 2.5, 0));
    sys.AddBody(pendulum);

    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
    joint->Initialize(pendulum, ground, ChFramed(ChVector3d(0, 3, 0)));
    sys.AddLink(joint);

    // Feeder plate, top surface at y = 0
    auto plate = chrono_types::make_shared<ChBodyEasyBox>(4, 0.2, 2, 1000, false, true, mat_plate);
    plate->SetPos(ChVector3d(0, -0.1, 0));
    plate->SetFixed(true);
    sys.AddBody(plate);

    auto feeder = chrono_types::make_shared<ChFeeder>();
    feeder->SetFeederObject(plate);
    feeder->SetFeederVibration(ChFramed(), vx, vy, 0, 0, 0, 0);
    sys.Add(feeder);

    // Conveyed objects
    auto box = chrono_types::make_shared<ChBodyEasyBox>(2 * half, 2 * half, 2 * half, 1000, false, true, mat_box);
    box->SetPos(ChVector3d(-1, half + gap, -0.5));
    sys.AddBody(box);

    auto ball = chrono_types::make_shared<ChBodyEasySphere>(half, 1000, false, true, mat_ball);
    ball->SetPos(ChVector3d(-1, half + gap, 0.5));
    sys.AddBody(ball);

    double max_pendulum_speed = 0;
    while (sys.GetChTime() < 0.6 - step / 2) {
        sys.DoStepDynamics(step);
        max_pendulum_speed = std::max(max_pendulum_speed, pendulum->GetPosDt().Length());
    }

    // both kinds of contacts are present
    auto container = std::dynamic_pointer_cast<ChContactContainerNSC>(sys.GetContactContainer());
    ASSERT_TRUE(container);
    ASSERT_GT(container->GetNumContactsSliding(), 0u);
    ASSERT_GT(container->GetNumContacts(), container->GetNumContactsSliding());

    std::cout << "box: pos " << box->GetPos() << "  vel " << box->GetPosDt() << std::endl;
    std::cout << "ball: pos " << ball->GetPos() << "  vel " << ball->GetPosDt() << "  ang vel " << ball->GetAngVelParent() << std::endl;
    std::cout << "pendulum: max speed " << max_pendulum_speed << std::endl;

    // conveyed at the feeder speed
    EXPECT_NEAR(box->GetPosDt().x(), vx, 1e-2 * vx);
    EXPECT_NEAR(box->GetPosDt().z(), 0, 1e-2 * vx);
    EXPECT_NEAR(ball->GetPosDt().x(), vx, 2e-2 * vx);
    EXPECT_NEAR(ball->GetPosDt().z(), 0, 2e-2 * vx);
    EXPECT_LT(ball->GetAngVelParent().Length() * half, 2e-2 * vx);

    // resting on the plate surface
    EXPECT_NEAR(box->GetPos().y(), half, 1e-3);
    EXPECT_NEAR(ball->GetPos().y(), half, 1e-3);
    EXPECT_NEAR(box->GetPosDt().y(), 0, 1e-3);
    EXPECT_NEAR(ball->GetPosDt().y(), 0, 1e-3);

    // the joint constraints are not affected by the feeder
    EXPECT_LT(max_pendulum_speed, 1e-4);
}
