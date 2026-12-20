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
// Unit test for the rate limit of the steering input.
//
// The driver steering input of an HMMWV with a fixed chassis and no tires jumps from 0 to 0.4. The motor of its Pitman
// arm steering must turn to the new angle along a ramp at the maximum input rate, without failed Newton steps, with all
// integrators. A jump of the motor angle within one step made the Newton iterations of HHT and Newmark diverge.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>

#include "gtest/gtest.h"

#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

// Steering motor angle after the steering input jumps to 0.4, for the maximum angle of 30 degrees of the HMMWV
const double final_angle = 0.4 * 30 * CH_DEG_TO_RAD;

// Results of a step of the steering input
struct StepResult {
    int num_motors;           // number of angle motors in the system
    bool finite;              // the motor angle stayed finite
    unsigned int num_failed;  // number of steps that ended at the Newton iteration limit
    double angle_first;       // motor angle one step after the jump
    double angle_mid;         // motor angle 0.02 after the jump, halfway through the ramp at the default rate
    double angle_end;         // motor angle 0.1 after the jump
    double max_speed;         // largest motor speed after the jump
};

// Step the driver steering input of an HMMWV with a fixed chassis and no tires from 0 to 0.4 at time 0.2, with the
// SparseLU solver and the given integrator, set up as in the Chrono::Vehicle demos, and with the given maximum rate of
// the steering input.
StepResult SteeringStep(ChTimestepper::Type integrator_type, double max_input_rate) {
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle.json"), ChContactMethod::NSC, false, false);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
    vehicle.GetChassis()->SetFixed(true);
    vehicle.GetSteering(0)->SetMaxInputRate(max_input_rate);

    auto sys = vehicle.GetSystem();
    sys->SetSolverType(ChSolver::Type::SPARSE_LU);
    sys->SetTimestepperType(integrator_type);
    auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys->GetTimestepper());
    if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys->GetTimestepper())) {
        hht->SetAlpha(-0.2);
        hht->SetStepControl(false);
    }
    if (integrator) {
        integrator->SetMaxIters(50);
        integrator->SetAbsTolerances(1e-4, 1e2);
        integrator->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
    }

    // Motor of the Pitman arm, the only angle motor of the vehicle
    StepResult result{0, true, 0, 0, 0, 0, 0};
    std::shared_ptr<ChLinkMotorRotationAngle> motor;
    for (auto& link : sys->GetLinks()) {
        if (auto m = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(link)) {
            motor = m;
            result.num_motors++;
        }
    }
    if (result.num_motors != 1)
        return result;

    DriverInputs inputs;
    const double step = 5e-4;
    const int jump = 400;
    for (int i = 0; i < 600 && result.finite; i++) {
        inputs.m_steering = i < jump ? 0.0 : 0.4;
        vehicle.Synchronize(sys->GetChTime(), inputs);
        vehicle.Advance(step);

        double angle = motor->GetMotorAngle();
        result.finite = std::isfinite(angle);
        if (i == jump)
            result.angle_first = angle;
        if (i == jump + 39)
            result.angle_mid = angle;
        if (i >= jump)
            result.max_speed = std::max(result.max_speed, std::abs(motor->GetMotorAngleDt()));
        result.angle_end = angle;
    }
    if (integrator)
        result.num_failed = integrator->GetNumTerminated();

    std::cout << "  motor angle: " << result.angle_first << " (first step)  " << result.angle_mid << " (0.02)  " << result.angle_end << " (0.1)  max speed: " << result.max_speed
              << "  failed steps: " << result.num_failed << std::endl;
    return result;
}

class SteeringInputTest : public ::testing::TestWithParam<ChTimestepper::Type> {};

TEST_P(SteeringInputTest, step) {
    StepResult res = SteeringStep(GetParam(), 10);
    ASSERT_EQ(res.num_motors, 1);
    ASSERT_TRUE(res.finite);
    EXPECT_EQ(res.num_failed, 0u);

    // The motor follows the ramp of the steering input, 0.4 in 0.04 at the rate 10, at the ramp speed 10 times the
    // maximum angle (HHT and Newmark double it in the first step of the ramp)
    EXPECT_NEAR(res.angle_first, final_angle / 80, final_angle / 80);
    EXPECT_NEAR(res.angle_mid, final_angle / 2, 0.02 * final_angle);
    EXPECT_NEAR(res.angle_end, final_angle, 1e-3 * final_angle);
    EXPECT_LT(res.max_speed, 3 * 25 * final_angle);
}

INSTANTIATE_TEST_SUITE_P(
    ChronoVehicle,
    SteeringInputTest,
    ::testing::Values(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, ChTimestepper::Type::EULER_IMPLICIT, ChTimestepper::Type::HHT, ChTimestepper::Type::NEWMARK),
    [](const ::testing::TestParamInfo<ChTimestepper::Type>& info) { return ChTimestepper::GetTypeAsString(info.param); });

TEST(SteeringInput, no_rate_limit) {
    // Without a limit, the motor turns to the new angle within one step
    StepResult res = SteeringStep(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, std::numeric_limits<double>::infinity());
    ASSERT_EQ(res.num_motors, 1);
    ASSERT_TRUE(res.finite);
    EXPECT_NEAR(res.angle_first, final_angle, 1e-3 * final_angle);
    EXPECT_NEAR(res.angle_end, final_angle, 1e-3 * final_angle);
}
