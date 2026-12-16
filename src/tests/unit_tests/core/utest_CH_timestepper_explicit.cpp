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
// Unit test for the explicit integrators on systems with constraints
//
// The explicit integrators solve for the accelerations with the constraints at
// acceleration level, whose quadratic-velocity and time terms come from finite
// differences over a small fraction of the time step. Their accuracy must not
// depend on the time unit of the model.
//
// =============================================================================

#include <cmath>
#include <iostream>
#include <string>

#include "gtest/gtest.h"

#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

// Error of the angle of a body after one second, integrated with steps of 1 ms. An angle motor turns the body about z with
// the angle sin(W t), given by a function without derivatives. The center of mass is at a distance 1 from the axis. The
// time unit of the model is 'unit' seconds.
static double MotorAngleError(ChTimestepper::Type type, double unit) {
    const double w = 5 * unit;  // rad per time unit
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(type);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(ChVector3d(1, 0, 0));
    body->SetPosDt(ChVector3d(0, w, 0));
    body->SetAngVelParent(ChVector3d(0, 0, w));
    sys.AddBody(body);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    motor->Initialize(body, ground, ChFrame<>());
    motor->SetAngleFunction(chrono_types::make_shared<ChFunctionLambda>([w](double t) { return std::sin(w * t); }));
    sys.AddLink(motor);

    const double step = 1e-3 / unit;
    for (int i = 0; i < 1000; i++)
        sys.DoStepDynamics(step);
    const ChVector3d axis = body->GetRot().GetAxisX();
    return std::abs(std::atan2(axis.y(), axis.x()) - std::sin(5.0));
}

TEST(ChTimestepperExplicit, constraints_do_not_depend_on_the_time_unit) {
    struct Case {
        ChTimestepper::Type type;
        std::string name;
        double tol;  // tolerance with time in seconds
    };
    for (const auto& c : {Case{ChTimestepper::Type::RUNGE_KUTTA, "Runge-Kutta", 1e-6}, Case{ChTimestepper::Type::HEUN, "Heun", 2e-5},
                          Case{ChTimestepper::Type::LEAPFROG, "leapfrog", 1e-2}, Case{ChTimestepper::Type::EULER_EXPLICIT_II, "explicit Euler", 1e-2}}) {
        const double seconds = MotorAngleError(c.type, 1);
        const double milliseconds = MotorAngleError(c.type, 1e-3);
        std::cout << c.name << ": error of the angle after 1 s: " << seconds << " rad with time in seconds, " << milliseconds << " rad in milliseconds" << std::endl;
        EXPECT_LT(seconds, c.tol) << c.name;
        EXPECT_LT(milliseconds, c.tol + 1e-3) << c.name;  // the derivatives of the function are less accurate
    }
}
