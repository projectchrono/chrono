// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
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
// Tests for the assembly analysis and for populating a sub-assembly before it is
// added to a system.
//
// =============================================================================

////#include <cfloat>
////unsigned int fp_control_state = _controlfp(_EM_INEXACT, _MCW_EM);

#include <cmath>
#include <iostream>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChAssembly.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"

using namespace chrono;

static void TestVector(const ChVector3d& v1, const ChVector3d& v2, double tol) {
    ASSERT_NEAR(v1.x(), v2.x(), tol);
    ASSERT_NEAR(v1.y(), v2.y(), tol);
    ASSERT_NEAR(v1.z(), v2.z(), tol);
}

static void TestQuaternion(const ChQuaternion<double>& q1, const ChQuaternion<double>& q2, double tol) {
    ASSERT_NEAR(q1.e0(), q2.e0(), tol);
    ASSERT_NEAR(q1.e1(), q2.e1(), tol);
    ASSERT_NEAR(q1.e2(), q2.e2(), tol);
    ASSERT_NEAR(q1.e3(), q2.e3(), tol);
}

TEST(FullAssembly, Assemble) {
    double mass = 1.0;                     // mass of pendulum
    double length = 4.0;                   // length of pendulum
    ChVector3d inertiaXX(0.04, 0.1, 0.1);  // mass moments of inertia of pendulum (centroidal frame)
    double g = 9.80665;                    // gravitational acceleration

    ChVector3d jointLoc(1, 2, 3);                          // absolute location of revolute joint
    double jointAngle = -CH_PI_4;                          // joint rotation angle (about global X axis)
    ChQuaternion<> jointRot = QuatFromAngleX(jointAngle);  // orientation of revolute joint

    // Create the mechanical system
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -g));

    // Integrator settings
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);

    // Create the ground body
    auto ground = chrono_types::make_shared<ChBody>();
    sys.AddBody(ground);
    ground->SetFixed(true);

    // Create the pendulum body in an initial configuration at rest, with an
    // orientation that matches the specified joint orientation and a position
    // consistent with the specified joint location.
    // The pendulum CG is assumed to be at half its length.
    auto pendulum = chrono_types::make_shared<ChBody>();
    sys.AddBody(pendulum);
    pendulum->SetPos(jointLoc + jointRot.Rotate(ChVector3d(length / 2, 0, 0)));
    pendulum->SetRot(jointRot);
    pendulum->SetMass(mass);
    pendulum->SetInertiaXX(inertiaXX);

    // Create revolute joint between pendulum and ground at "loc" in the global
    // reference frame. The revolute joint's axis of rotation will be the Z axis
    // of the specified rotation matrix.
    auto revoluteJoint = chrono_types::make_shared<ChLinkLockRevolute>();
    revoluteJoint->Initialize(pendulum, ground, ChFrame<>(jointLoc, jointRot));
    ////auto revoluteJoint = chrono_types::make_shared<ChLinkRevolute>();
    ////revoluteJoint->Initialize(pendulum, ground, ChFrame<>(jointLoc, jointRot));
    sys.AddLink(revoluteJoint);

    // Perform a full system assembly
    auto flag = sys.DoAssembly(AssemblyAnalysis::Level::FULL);
    ASSERT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
    ASSERT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);

    // Extract position, velocity, and acceleration of pendulum body.
    ChVector3d pos = pendulum->GetPos();
    ChQuaternion<> rot = pendulum->GetRot();
    ChVector3d lin_vel = pendulum->GetPosDt();
    ChVector3d ang_vel = pendulum->GetAngVelParent();
    ChVector3d lin_acc = pendulum->GetPosDt2();
    ChVector3d ang_acc = pendulum->GetAngAccParent();

    // Joint frame on 2nd body (ground), expressed in the body frame
    ChFrame<> linkCoordsys = revoluteJoint->GetFrame2Rel();

    // Reaction force and torque on ground, expressed in joint frame
    const auto& reaction = revoluteJoint->GetReaction2();
    ChVector3d rfrc = reaction.force;
    ChVector3d rtrq = reaction.torque;

    // Reaction force and torque on ground, expressed in ground frame
    rfrc = linkCoordsys.TransformDirectionLocalToParent(rfrc);
    rtrq = linkCoordsys.TransformDirectionLocalToParent(rtrq);

    // Analytical solution

    // Position and orientation
    ChVector3d pos_ref = jointLoc + ChVector3d(0.5 * length, 0, 0);
    ChQuaternion<> rot_ref(std::cos(jointAngle / 2), std::sin(jointAngle / 2), 0, 0);

    // Linear and angular velocities (expressed in absolute frame)
    ChVector3d lin_vel_ref(0, 0, 0);
    ChVector3d ang_vel_ref(0, 0, 0);

    // Angular acceleration (expressed in local frame)
    double omg_z = -0.5 * mass * g * length * std::sin(jointAngle) / (inertiaXX.z() + 0.25 * mass * length * length);

    // Angular acceleration (expressed in absolute frame)
    ChVector3d ang_acc_ref(0, -std::sin(jointAngle) * omg_z, std::cos(jointAngle) * omg_z);

    // Linear acceleration (expressed in absolute frame)
    ChVector3d lin_acc_ref(0, 0.5 * length * std::cos(jointAngle) * omg_z, 0.5 * length * std::sin(jointAngle) * omg_z);

    // Lagrange multipliers
    double lambda_1 = 0;
    double lambda_2 = -0.5 * mass * length * std::cos(jointAngle) * omg_z;
    double lambda_3 = -mass * g - 0.5 * mass * length * std::sin(jointAngle) * omg_z;
    double lambda_4 = -0.5 * length * std::sin(jointAngle) * lambda_2 + 0.5 * length * std::cos(jointAngle) * lambda_3;
    double lambda_5 = 0;

    // Reaction force and torque on first body (ground), at joint location, expressed in absolute frame
    ChVector3d rfrc_ref(lambda_1, lambda_2, lambda_3);
    ChVector3d rtrq_ref(lambda_5, -std::cos(jointAngle) * lambda_4, -std::sin(jointAngle) * lambda_4);

    // Compare simulation and analytical solution
    TestVector(pos, pos_ref, 1e-3);
    TestQuaternion(rot, rot_ref, 1e-4);
    TestVector(lin_vel, lin_vel_ref, 1e-4);
    TestVector(ang_vel, ang_vel_ref, 1e-4);
    TestVector(lin_acc, lin_acc_ref, 1e-2);
    TestVector(ang_acc, ang_acc_ref, 1e-2);
    TestVector(rfrc, rfrc_ref, 1e-2);
    TestVector(rtrq, rtrq_ref, 1e-2);
}

// Simulate a pendulum held in a sub-assembly and return its final position. With populate_first, the sub-assembly is
// populated (including a body that is added and removed again) before it is added to the system; otherwise after.
static ChVector3d RunSubassemblyPendulum(bool populate_first) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));

    auto assembly = chrono_types::make_shared<ChAssembly>();
    if (!populate_first)
        sys.Add(assembly);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    assembly->Add(ground);

    auto pendulum = chrono_types::make_shared<ChBody>();
    pendulum->SetPos(ChVector3d(1, 0, 0));
    assembly->Add(pendulum);

    // Revolute joint with a horizontal axis (the global Y axis)
    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
    joint->Initialize(pendulum, ground, ChFrame<>(VNULL, QuatFromAngleX(CH_PI_2)));
    assembly->Add(joint);

    auto extra = chrono_types::make_shared<ChBody>();
    assembly->Add(extra);
    assembly->Remove(extra);

    if (populate_first)
        sys.Add(assembly);

    EXPECT_EQ(pendulum->GetSystem(), &sys);
    EXPECT_EQ(joint->GetSystem(), &sys);
    EXPECT_EQ(extra->GetSystem(), nullptr);

    for (int i = 0; i < 100; i++)
        sys.DoStepDynamics(1e-3);

    return pendulum->GetPos();
}

TEST(SubAssembly, PopulateBeforeAdding) {
    auto pos_added_first = RunSubassemblyPendulum(false);
    auto pos_populated_first = RunSubassemblyPendulum(true);

    std::cout << "Pendulum position (sub-assembly added first):     " << pos_added_first << std::endl;
    std::cout << "Pendulum position (sub-assembly populated first): " << pos_populated_first << std::endl;

    // The pendulum must have moved
    ASSERT_GT((pos_added_first - ChVector3d(1, 0, 0)).Length(), 1e-3);

    // The order of populating the sub-assembly and adding it to the system must not matter
    ASSERT_NEAR((pos_populated_first - pos_added_first).Length(), 0.0, 1e-12);
}
