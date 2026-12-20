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
// Unit test for the Newton iteration of the implicit integrators
//
// A body dropped under gravity falls the same distance whatever its mass. At the starting point of the Newton iteration,
// the dynamics residual measures the forces of the step rather than its error, so the integrators must take at least
// one Newton correction per step, also when the forces on a light body are below the absolute tolerance of the
// convergence test.
//
// =============================================================================

#include <iostream>
#include <string>

#include "gtest/gtest.h"

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;

// Distance fallen in 0.1 s by a body of the given mass, dropped from rest under gravity, with steps of 1 ms. The
// absolute tolerance of the Newton convergence test is 1e-4, the value used in the Chrono demos.
static double FallDistance(ChTimestepper::Type type, double mass) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    sys.SetTimestepperType(type);
    auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    integrator->SetAbsTolerances(1e-4);
    integrator->SetStepControl(false);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(mass);
    body->SetInertiaXX(ChVector3d(mass, mass, mass));
    sys.AddBody(body);

    for (int i = 0; i < 100; i++)
        sys.DoStepDynamics(1e-3);

    return -body->GetPos().z();
}

class ChTimestepperImplicitTest : public ::testing::TestWithParam<ChTimestepper::Type> {};

TEST_P(ChTimestepperImplicitTest, fall_does_not_depend_on_the_mass) {
    auto type = GetParam();
    double heavy = FallDistance(type, 1);
    double light = FallDistance(type, 1e-6);
    std::cout << ChTimestepper::GetTypeAsString(type) << ": distance fallen with mass 1: " << heavy << ", with mass 1e-6: " << light << std::endl;

    // Free fall over 0.1 s, within the error of the integrators at this step
    EXPECT_NEAR(heavy, 0.5 * 9.81 * 0.1 * 0.1, 0.02 * heavy);
    EXPECT_NEAR(light, heavy, 1e-9 * heavy);
}

static std::string TypeName(const ::testing::TestParamInfo<ChTimestepper::Type>& info) {
    return ChTimestepper::GetTypeAsString(info.param);
}

INSTANTIATE_TEST_SUITE_P(Core,
                         ChTimestepperImplicitTest,
                         ::testing::Values(ChTimestepper::Type::EULER_IMPLICIT,
                                           ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED,
                                           ChTimestepper::Type::EULER_IMPLICIT_PROJECTED,
                                           ChTimestepper::Type::TRAPEZOIDAL,
                                           ChTimestepper::Type::TRAPEZOIDAL_LINEARIZED,
                                           ChTimestepper::Type::NEWMARK,
                                           ChTimestepper::Type::HHT),
                         TypeName);
