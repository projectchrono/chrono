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
// Alternatively, they treat the constraints as penalty forces. The settings of the
// last call apply, also after this option was turned on before, or turned off, or
// the integrator was copied.
//
// =============================================================================

#include <cmath>
#include <functional>
#include <iostream>
#include <string>

#include "gtest/gtest.h"

#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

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

// Position of a pendulum of length 1, released from the horizontal, after 0.1 s of integration with the Heun method.
// The function 'configure' sets up the integrator first.
static ChVector3d PendulumPosition(std::shared_ptr<ChSolver> solver, std::function<void(ChTimestepperHeun&)> configure) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetSolver(solver);
    auto stepper = chrono_types::make_shared<ChTimestepperHeun>(&sys);
    configure(*stepper);
    sys.SetTimestepper(stepper);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto bob = chrono_types::make_shared<ChBody>();
    bob->SetPos(ChVector3d(1, 0, 0));
    sys.AddBody(bob);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(ground, bob, false, VNULL, bob->GetPos());
    sys.AddLink(rod);
    for (int i = 0; i < 1000; i++)
        sys.DoStepDynamics(1e-4);
    return bob->GetPos();
}

TEST(ChTimestepperExplicit, constraints_as_penalty_can_be_changed) {
    auto direct = chrono_types::make_shared<ChSolverSparseQR>();
    auto lumped = chrono_types::make_shared<ChSolverLumped>();
    const ChVector3d constrained = PendulumPosition(direct, [](ChTimestepperHeun& s) {});
    const ChVector3d soft = PendulumPosition(lumped, [](ChTimestepperHeun& s) { s.SetConstraintsAsPenaltyON(1e3); });
    const ChVector3d stiff = PendulumPosition(lumped, [](ChTimestepperHeun& s) { s.SetConstraintsAsPenaltyON(1e5); });
    std::cout << "change of the length of the pendulum: " << constrained.Length() - 1 << " (constraint), " << soft.Length() - 1 << " (penalty 1e3), " << stiff.Length() - 1
              << " (penalty 1e5)" << std::endl;
    EXPECT_NEAR(constrained.Length(), 1, 1e-6);
    EXPECT_NEAR(stiff.Length(), 1, 1e-4);
    EXPECT_GT((soft - stiff).Length(), 1e-4);

    const ChVector3d turned_off = PendulumPosition(direct, [](ChTimestepperHeun& s) {
        s.SetConstraintsAsPenaltyON(1e3);
        s.SetConstraintsAsPenaltyOFF();
    });
    EXPECT_EQ((turned_off - constrained).Length(), 0);

    const ChVector3d changed = PendulumPosition(lumped, [](ChTimestepperHeun& s) {
        s.SetConstraintsAsPenaltyON(1e3);
        s.SetConstraintsAsPenaltyON(1e5);
    });
    EXPECT_EQ((changed - stiff).Length(), 0);

    const ChVector3d copied = PendulumPosition(lumped, [](ChTimestepperHeun& s) {
        s.SetConstraintsAsPenaltyON(1e5);
        ChTimestepperHeun copy(s);
        copy.SetConstraintsAsPenaltyON(1e3);
    });
    EXPECT_EQ((copied - stiff).Length(), 0);
}
