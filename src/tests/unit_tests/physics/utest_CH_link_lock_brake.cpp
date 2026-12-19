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
// Unit test for ChLinkLockBrake with the implicit integrators
//
// A body of unit inertia (or mass), joined to the ground by a revolute joint (or a prismatic joint), is braked against
// the ground with the brake torque (or force) 10. The brake stops the body, holds it under a smaller load, and lets it
// slip under a larger one. The brake torque opposes the relative velocity at the start of each step and keeps its
// direction for the whole step, so the Newton iterations converge also when the body stops or rests.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>

#include "gtest/gtest.h"

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;

// Brake torque, inertia (or mass) of the braked body, and step size
const double brake_torque = 10;
const double inertia = 1;
const double step = 1e-3;

// Change of speed that the brake torque makes in one step
const double brake_speed = step * brake_torque / inertia;

// A body joined to the ground and braked against it, in rotation about the Z axis or in translation along the X axis
class BrakeModel {
  public:
    BrakeModel(ChTimestepper::Type type, ChLinkLockBrake::Mode mode) : m_mode(mode) {
        m_sys.SetGravitationalAcceleration(VNULL);
        m_sys.SetSolverType(ChSolver::Type::SPARSE_LU);
        m_sys.SetTimestepperType(type);
        m_integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(m_sys.GetTimestepper());
        m_integrator->SetStepControl(false);

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        m_sys.AddBody(ground);

        m_body = chrono_types::make_shared<ChBody>();
        m_body->SetMass(inertia);
        m_body->SetInertiaXX(ChVector3d(inertia, inertia, inertia));
        m_sys.AddBody(m_body);

        // The relative motion that a ChLinkLock joint leaves free is about or along the Z axis of the joint frame
        std::shared_ptr<ChLinkLock> joint;
        if (mode == ChLinkLockBrake::Mode::ROTATION) {
            joint = chrono_types::make_shared<ChLinkLockRevolute>();
            joint->Initialize(m_body, ground, ChFrame<>());
        } else {
            joint = chrono_types::make_shared<ChLinkLockPrismatic>();
            joint->Initialize(m_body, ground, ChFrame<>(VNULL, QuatFromAngleY(CH_PI_2)));
        }
        m_sys.AddLink(joint);

        auto brake = chrono_types::make_shared<ChLinkLockBrake>();
        brake->Initialize(m_body, ground, ChFrame<>());
        brake->SetBrakeMode(mode);
        brake->SetBrakeTorque(brake_torque);
        m_sys.AddLink(brake);

        m_load = m_body->AddAccumulator();
    }

    void SetSpeed(double speed) {
        if (m_mode == ChLinkLockBrake::Mode::ROTATION)
            m_body->SetAngVelParent(ChVector3d(0, 0, speed));
        else
            m_body->SetPosDt(ChVector3d(speed, 0, 0));
    }

    // Apply a constant load (a torque, or a force) to the body
    void SetLoad(double load) {
        m_body->EmptyAccumulator(m_load);
        if (m_mode == ChLinkLockBrake::Mode::ROTATION)
            m_body->AccumulateTorque(m_load, ChVector3d(0, 0, load), false);
        else
            m_body->AccumulateForce(m_load, ChVector3d(load, 0, 0), m_body->GetPos(), false);
    }

    double GetSpeed() const { return m_mode == ChLinkLockBrake::Mode::ROTATION ? m_body->GetAngVelParent().z() : m_body->GetPosDt().x(); }

    double GetPosition() const { return m_mode == ChLinkLockBrake::Mode::ROTATION ? m_body->GetRot().GetRotVec().z() : m_body->GetPos().x(); }

    // Advance to the given time and return the largest magnitude of the speed at the end of these steps
    double Advance(double time_end) {
        double max_speed = 0;
        while (m_sys.GetChTime() < time_end - step / 2) {
            m_sys.DoStepDynamics(step);
            max_speed = std::max(max_speed, std::abs(GetSpeed()));
        }
        return max_speed;
    }

    // Number of steps whose Newton iteration reached the iteration limit without converging
    unsigned int GetNumTerminated() const { return m_integrator->GetNumTerminated(); }

  private:
    ChLinkLockBrake::Mode m_mode;
    ChSystemNSC m_sys;
    std::shared_ptr<ChTimestepperImplicit> m_integrator;
    std::shared_ptr<ChBody> m_body;
    unsigned int m_load;
};

class ChLinkLockBrakeTest : public ::testing::TestWithParam<std::tuple<ChTimestepper::Type, ChLinkLockBrake::Mode>> {
  protected:
    ChLinkLockBrakeTest() : m(std::get<0>(GetParam()), std::get<1>(GetParam())) {}

    BrakeModel m;
};

TEST_P(ChLinkLockBrakeTest, stop) {
    // From the speed 5, the brake stops the body at 0.5, after a travel of 5^2 / (2 * 10) = 1.25. The speed then changes
    // direction from step to step, within the change that the brake makes in one step.
    m.SetSpeed(5);
    m.Advance(0.25);
    EXPECT_NEAR(m.GetSpeed(), 2.5, brake_speed);
    m.Advance(0.55);
    EXPECT_LE(m.Advance(1), brake_speed * (1 + 1e-9));
    EXPECT_NEAR(m.GetPosition(), 1.25, 2 * step * 5);
    EXPECT_EQ(m.GetNumTerminated(), 0u);
}

TEST_P(ChLinkLockBrakeTest, hold) {
    // Under the load 5, below the brake torque, the body starting at rest moves only within the change of speed that the
    // load and the brake make in one step
    m.SetLoad(5);
    EXPECT_LE(m.Advance(1), step * (brake_torque + 5) / inertia * (1 + 1e-9));
    EXPECT_EQ(m.GetNumTerminated(), 0u);
}

TEST_P(ChLinkLockBrakeTest, slip) {
    // Under the load 15, above the brake torque, the body starting at rest accelerates at (15 - 10) / 1 = 5. In the first
    // step, at rest, the brake applies no torque.
    m.SetLoad(15);
    m.Advance(1);
    EXPECT_NEAR(m.GetSpeed(), 5, 1.5 * brake_speed);
    EXPECT_EQ(m.GetNumTerminated(), 0u);
}

static std::string CaseName(const ::testing::TestParamInfo<ChLinkLockBrakeTest::ParamType>& info) {
    const auto mode = std::get<1>(info.param);
    return ChTimestepper::GetTypeAsString(std::get<0>(info.param)) + (mode == ChLinkLockBrake::Mode::ROTATION ? "_rotation" : "_translation");
}

INSTANTIATE_TEST_SUITE_P(Physics,
                         ChLinkLockBrakeTest,
                         ::testing::Combine(::testing::Values(ChTimestepper::Type::EULER_IMPLICIT,
                                                              ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED,
                                                              ChTimestepper::Type::EULER_IMPLICIT_PROJECTED,
                                                              ChTimestepper::Type::TRAPEZOIDAL,
                                                              ChTimestepper::Type::TRAPEZOIDAL_LINEARIZED,
                                                              ChTimestepper::Type::NEWMARK,
                                                              ChTimestepper::Type::HHT),
                                            ::testing::Values(ChLinkLockBrake::Mode::ROTATION, ChLinkLockBrake::Mode::TRANSLATEX)),
                         CaseName);
