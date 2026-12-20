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
// Tests for the speed motors between bodies that do not avoid drift, and so impose their speed at velocity level only.
// A step of any integrator removes an error of the motor speed: those that solve for the new velocities impose the
// speed function on them, and those that iterate on increments drive the residual of the speed relation to zero.
//
// =============================================================================

#include <string>
#include <vector>

#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

#include "gtest/gtest.h"

using namespace chrono;

struct SolverCase {
    const char* name;
    ChSolver::Type solver;
    ChTimestepper::Type integrator;
};

std::string SolverCaseName(const ::testing::TestParamInfo<SolverCase>& info) {
    return info.param.name;
}

const SolverCase speed_cases[] = {{"SparseQR_EulerLinearized", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED},
                                  {"SparseQR_EulerProjected", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT_PROJECTED},
                                  {"SparseQR_Euler", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT},
                                  {"SparseQR_Trapezoidal", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::TRAPEZOIDAL},
                                  {"SparseQR_TrapezoidalLinearized", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::TRAPEZOIDAL_LINEARIZED},
                                  {"SparseQR_Newmark", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::NEWMARK},
                                  {"SparseQR_HHT", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::HHT}};

// A wheel that spins about the z axis of a fixed ground body and a slider that moves along it, each driven by a speed
// motor that does not avoid drift; both start at rest
struct SpeedMotorModel {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> wheel;
    std::shared_ptr<ChBody> slider;
    std::shared_ptr<ChFunction> wheel_speed;
    std::shared_ptr<ChFunction> slider_speed;

    SpeedMotorModel(const SolverCase& c, std::shared_ptr<ChFunction> wheel_fun, std::shared_ptr<ChFunction> slider_fun) : wheel_speed(wheel_fun), slider_speed(slider_fun) {
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolverType(c.solver);
        sys.SetTimestepperType(c.integrator);
        if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper()))
            hht->SetStepControl(false);

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);

        wheel = chrono_types::make_shared<ChBody>();
        wheel->SetMass(2);
        wheel->SetInertiaXX(ChVector3d(1, 2, 3));
        sys.AddBody(wheel);
        auto rotation_motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
        rotation_motor->Initialize(wheel, ground, ChFrame<>(VNULL, QUNIT));
        rotation_motor->SetSpeedFunction(wheel_speed);
        rotation_motor->AvoidAngleDrift(false);
        sys.AddLink(rotation_motor);

        slider = chrono_types::make_shared<ChBody>();
        slider->SetMass(3);
        slider->SetPos(ChVector3d(1, 0, 0));
        sys.AddBody(slider);
        auto linear_motor = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
        linear_motor->Initialize(slider, ground, ChFrame<>(ChVector3d(1, 0, 0), QUNIT));
        linear_motor->SetSpeedFunction(slider_speed);
        linear_motor->SetAvoidPositionDrift(false);
        sys.AddLink(linear_motor);
    }

    // Residuals of the speed relations: angular speed of the wheel and speed of the slider along z, minus the motor
    // speeds
    std::vector<double> SpeedResiduals() const {
        double t = sys.GetChTime();
        return {wheel->GetAngVelParent().z() - wheel_speed->GetVal(t), slider->GetPosDt().z() - slider_speed->GetVal(t)};
    }
};

class ChLinkSpeedMotorTest : public ::testing::TestWithParam<SolverCase> {};

TEST_P(ChLinkSpeedMotorTest, speed_errors) {
    // Constant motor speeds, with the wheel and the slider at rest
    SpeedMotorModel m(GetParam(), chrono_types::make_shared<ChFunctionConst>(3), chrono_types::make_shared<ChFunctionConst>(2));
    for (double res : m.SpeedResiduals())
        ASSERT_GT(std::abs(res), 1);

    // One step removes the errors, and the motor speeds hold
    ASSERT_TRUE(m.sys.DoStepDynamics(1e-3));
    auto res1 = m.SpeedResiduals();
    for (size_t i = 0; i < res1.size(); i++)
        EXPECT_NEAR(res1[i], 0, 1e-6) << "after one step, motor " << i;

    while (m.sys.GetChTime() < 0.2 - 1e-9)
        ASSERT_TRUE(m.sys.DoStepDynamics(1e-3));
    auto res2 = m.SpeedResiduals();
    for (size_t i = 0; i < res2.size(); i++)
        EXPECT_NEAR(res2[i], 0, 1e-6) << "at 0.2 s, motor " << i;
}

TEST_P(ChLinkSpeedMotorTest, speed_function) {
    // Motor speeds that grow linearly in time, from initial speeds that satisfy them
    SpeedMotorModel m(GetParam(), chrono_types::make_shared<ChFunctionRamp>(3, 10), chrono_types::make_shared<ChFunctionRamp>(2, 5));
    m.wheel->SetAngVelParent(ChVector3d(0, 0, 3));
    m.slider->SetPosDt(ChVector3d(0, 0, 2));

    // The linearized Euler integrators impose the speed function at the start of the step, so that the motor speeds lag
    // by one step of the ramps
    auto type = GetParam().integrator;
    bool linearized = type == ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED || type == ChTimestepper::Type::EULER_IMPLICIT_PROJECTED;
    const double step = 1e-3;
    const double slopes[] = {10, 5};

    while (m.sys.GetChTime() < 0.2 - 1e-9)
        ASSERT_TRUE(m.sys.DoStepDynamics(step));
    auto res = m.SpeedResiduals();
    for (size_t i = 0; i < res.size(); i++)
        EXPECT_NEAR(res[i], 0, linearized ? slopes[i] * step + 1e-6 : 1e-6) << "at 0.2 s, motor " << i;
}

INSTANTIATE_TEST_SUITE_P(Physics, ChLinkSpeedMotorTest, ::testing::ValuesIn(speed_cases), SolverCaseName);
