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
// Unit tests for the RSDA and TSDA actuators:
// - tracking of the actuator angle over several revolutions, in both directions
// - the torque and force laws, including their constant terms
//
// =============================================================================

#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChActuatorRSDA.h"
#include "chrono/physics/ChActuatorTSDA.h"
#include "chrono/functions/ChFunctionConst.h"

using namespace chrono;

// -----------------------------------------------------------------------------

// Turn a body about the actuator axis in small steps through several revolutions, forward and back, and check the
// actuator angle (including full revolutions) and the RSDA torque at every step.
TEST(ChActuatorRSDA, multi_turn) {
    const double k = 10;      // spring coefficient
    const double c = 2;       // damping coefficient
    const double t0 = 3;      // constant torque
    const double t = 4;       // base actuation torque
    const double u = 0.5;     // actuator input
    const double rest = 0.2;  // rest angle

    ChSystemNSC sys;

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    auto rotor = chrono_types::make_shared<ChBody>();
    sys.AddBody(rotor);

    // Actuator with its axis along the absolute Z axis
    auto actuator = chrono_types::make_shared<ChActuatorRSDA>();
    actuator->SetSpringCoefficient(k);
    actuator->SetDampingCoefficient(c);
    actuator->SetConstantTorque(t0);
    actuator->SetBaseTorque(t);
    actuator->SetRestAngle(rest);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(u));
    actuator->Connect(ground, rotor, ChFrame<>());
    sys.Add(actuator);

    // Step directions: from 0 to +2.5 turns, then to -2.5 turns, then back to 0
    const double step = 0.05;  // rotation per step
    const int n = 315;         // number of steps in about 2.5 turns
    std::vector<int> dirs;
    dirs.insert(dirs.end(), n, +1);
    dirs.insert(dirs.end(), 2 * n, -1);
    dirs.insert(dirs.end(), n, +1);

    int i = 0;  // rotor angle, in steps
    for (int dir : dirs) {
        i += dir;
        double angle = i * step;
        double omega = dir;  // unit angular speed in the direction of motion
        rotor->SetRot(QuatFromAngleZ(angle));
        rotor->SetAngVelParent(ChVector3d(0, 0, omega));
        sys.Update(0.0);

        double torque = t0 + t * u - k * (angle - rest) - c * omega;
        ASSERT_NEAR(actuator->GetActuatorAngle(), angle, 1e-8) << "at rotor angle " << angle;
        ASSERT_NEAR(actuator->GetActuatorTorque(0.0), torque, 1e-6) << "at rotor angle " << angle;
    }
}

// For an actuator not attached to bodies, the angle and angular speed are provided from outside.
TEST(ChActuatorRSDA, standalone) {
    auto actuator = chrono_types::make_shared<ChActuatorRSDA>();
    actuator->SetSpringCoefficient(10);
    actuator->SetDampingCoefficient(2);
    actuator->SetRestAngle(0.2);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0));

    actuator->SetActuatorAngle(7.5, 0.5);
    ASSERT_DOUBLE_EQ(actuator->GetActuatorAngle(), 7.5);

    // No constant torque by default
    ASSERT_NEAR(actuator->GetActuatorTorque(0.0), -10 * (7.5 - 0.2) - 2 * 0.5, 1e-12);

    actuator->SetConstantTorque(3);
    ASSERT_NEAR(actuator->GetActuatorTorque(0.0), 3 - 10 * (7.5 - 0.2) - 2 * 0.5, 1e-12);
}

// TSDA force, without a constant force (zero by default) and with one.
TEST(ChActuatorTSDA, force) {
    ChSystemNSC sys;

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    // Slider at distance 2 below the ground, moving away from it at speed 0.5
    auto slider = chrono_types::make_shared<ChBody>();
    slider->SetPos(ChVector3d(0, 0, -2));
    slider->SetPosDt(ChVector3d(0, 0, -0.5));
    sys.AddBody(slider);

    auto actuator = chrono_types::make_shared<ChActuatorTSDA>();
    actuator->SetSpringCoefficient(10);
    actuator->SetDampingCoefficient(2);
    actuator->SetBaseForce(4);
    actuator->SetRestLength(1.5);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0.5));
    actuator->Connect(ground, slider, true, VNULL, VNULL);
    sys.Add(actuator);
    sys.Update(0.0);

    // Actuator length 2, length rate 0.5
    double force = 4 * 0.5 - 10 * (2 - 1.5) - 2 * 0.5;
    ASSERT_NEAR(actuator->GetActuatorForce(0.0), force, 1e-12);

    actuator->SetConstantForce(3);
    ASSERT_NEAR(actuator->GetActuatorForce(0.0), 3 + force, 1e-12);
}
