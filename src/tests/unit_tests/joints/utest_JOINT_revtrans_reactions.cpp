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
// Reaction force and torque of ChLinkRevoluteTranslational in static equilibrium.
//
// Body 1 (revolute side, mass m) hangs from the joint point p1 under gravity g along -X of the joint frame, with its
// center of mass at (-l, 0, c) in the joint frame (X along the connector, Z along the revolute axis). A force Fz along
// the revolute axis is applied at the center of mass. Body 2 (translational side) is the fixed ground, with the
// translational point p2 at distance d from p1 along X. Neither the gravity nor the applied force has a component along
// the free motions (rotation about Z, translation along Y), so the body is in equilibrium at rest and the reactions on
// body 1 balance the loads:
//    force on body 1 at p1 (link frame 1):          ( m*g, 0, -Fz )
//    torque on body 1 about p1 (link frame 1):      ( 0, c*m*g - l*Fz, 0 )
//    force on body 2 at p2 (link frame 2):          ( -m*g, 0, Fz )
//    torque on body 2 about p2 (link frame 2):      ( 0, (l+d)*Fz - c*m*g, 0 )
// The whole configuration is rotated by an arbitrary rotation, which leaves these values unchanged in the link frames.
//
// =============================================================================

#include <cmath>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

#include "gtest/gtest.h"

using namespace chrono;

TEST(ChLinkRevoluteTranslational, static_reactions) {
    double m = 2;
    double g = 9.81;
    double l = 0.4;   // distance of the center of mass from p1, along -X
    double c = 0.2;   // offset of the center of mass from p1, along the revolute axis
    double Fz = 3;    // force along the revolute axis, applied at the center of mass
    double d = 0.25;  // distance between p1 and p2

    // Joint frame (X along the connector, Y along the translation, Z along the revolute axis)
    ChVector3d p1(0.2, -0.1, 0.3);
    ChQuaterniond q = QuatFromAngleAxis(0.6, ChVector3d(1, -2, 0.5).GetNormalized());
    ChFramed joint_frame(p1, q);
    ChVector3d x = joint_frame.GetRotMat().GetAxisX();
    ChVector3d y = joint_frame.GetRotMat().GetAxisY();
    ChVector3d z = joint_frame.GetRotMat().GetAxisZ();

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(-g * x);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(m);
    body->SetInertiaXX(ChVector3d(0.1, 0.2, 0.3));
    body->SetPos(joint_frame.TransformPointLocalToParent(ChVector3d(-l, 0, c)));
    body->SetRot(QuatFromAngleAxis(-0.3, ChVector3d(0.2, 1, 0.4).GetNormalized()));
    sys.AddBody(body);

    unsigned int acc = body->AddAccumulator();
    body->AccumulateForce(acc, Fz * z, body->GetPos(), false);  // constant force, never cleared

    auto joint = chrono_types::make_shared<ChLinkRevoluteTranslational>();
    joint->Initialize(body, ground, false, p1, z, p1 + d * x, x, y, true);
    sys.AddLink(joint);
    ASSERT_NEAR(joint->GetImposedDistance(), d, 1e-12);

    double time_step = 1e-3;
    while (sys.GetChTime() < 0.01)
        sys.DoStepDynamics(time_step);

    // The body stays at rest
    ASSERT_LT(body->GetPosDt().Length(), 1e-9);
    ASSERT_LT(body->GetAngVelParent().Length(), 1e-9);

    double tol = 1e-8 * m * g;

    // Reaction on body 1, at p1, in link frame 1
    ChWrenchd r1 = joint->GetReaction1();
    std::cout << "reaction 1: force " << r1.force << "  torque " << r1.torque << std::endl;
    EXPECT_NEAR(r1.force.x(), m * g, tol);
    EXPECT_NEAR(r1.force.y(), 0, tol);
    EXPECT_NEAR(r1.force.z(), -Fz, tol);
    EXPECT_NEAR(r1.torque.x(), 0, tol);
    EXPECT_NEAR(r1.torque.y(), c * m * g - l * Fz, tol);
    EXPECT_NEAR(r1.torque.z(), 0, tol);

    // Reaction on body 2, at p2, in link frame 2
    ChWrenchd r2 = joint->GetReaction2();
    std::cout << "reaction 2: force " << r2.force << "  torque " << r2.torque << std::endl;
    EXPECT_NEAR(r2.force.x(), -m * g, tol);
    EXPECT_NEAR(r2.force.y(), 0, tol);
    EXPECT_NEAR(r2.force.z(), Fz, tol);
    EXPECT_NEAR(r2.torque.x(), 0, tol);
    EXPECT_NEAR(r2.torque.y(), (l + d) * Fz - c * m * g, tol);
    EXPECT_NEAR(r2.torque.z(), 0, tol);
}
