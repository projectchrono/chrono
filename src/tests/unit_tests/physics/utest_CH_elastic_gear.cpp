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
// Test for the transmission ratio of ChShaftsElasticGear set from the primitive radii.
//
// A pinion (radius Ra) driven at constant speed w1 by a speed motor meshes with a wheel (radius Rb) loaded by a
// constant torque TL. In steady state the teeth deflection is constant, so that
//    w2 = t * w1,  with t = -Ra/Rb for external gears (counter-rotating) and t = +Ra/Rb for an internal (ring) gear,
// the mesh torque on the wheel balances the load, T2 = -TL, and the mesh is ideal (no power loss):
//    T1 * w1 + T2 * w2 = 0,  i.e. T2 = -T1/t,
// with T1 the mesh torque on the pinion, which the motor balances.
//
// =============================================================================

#include <cmath>

#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsLoads.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"

#include "gtest/gtest.h"

using namespace chrono;

class ElasticGearRatioTest : public ::testing::TestWithParam<bool> {};

TEST_P(ElasticGearRatioTest, steady_state) {
    bool internal = GetParam();

    double Ra = 0.05;
    double Rb = 0.1;
    double w1 = 20;
    double TL = 2;
    double k = 1e5;   // teeth stiffness: k*Rb^2 = 1000 Nm/rad on the wheel
    double c = 1e3;   // teeth damping: damping ratio 0.35 for the wheel inertia below
    double J1 = 0.1;  // pinion inertia
    double J2 = 0.2;  // wheel inertia

    double t = internal ? Ra / Rb : -Ra / Rb;

    ChSystemSMC sys;
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());

    auto housing = chrono_types::make_shared<ChShaft>();
    housing->SetFixed(true);
    sys.AddShaft(housing);

    auto pinion = chrono_types::make_shared<ChShaft>();
    pinion->SetInertia(J1);
    pinion->SetPosDt(w1);
    sys.AddShaft(pinion);

    auto wheel = chrono_types::make_shared<ChShaft>();
    wheel->SetInertia(J2);
    wheel->SetAppliedLoad(TL);
    sys.AddShaft(wheel);

    auto motor = chrono_types::make_shared<ChShaftsMotorSpeed>();
    motor->Initialize(pinion, housing);
    motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionConst>(w1));
    sys.Add(motor);

    auto gear = chrono_types::make_shared<ChShaftsElasticGear>(pinion, wheel, k, c, Ra);
    gear->SetTransmissionRatioFromRadii(Ra, Rb, internal);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    loads->Add(gear);
    sys.Add(loads);

    EXPECT_DOUBLE_EQ(gear->GetTransmissionRatio(), t);
    EXPECT_DOUBLE_EQ(gear->GetGearRadius2(), Rb);

    double h = 1e-3;
    while (sys.GetChTime() < 1.5)
        sys.DoStepDynamics(h);

    // Steady speeds
    EXPECT_NEAR(pinion->GetPosDt(), w1, 1e-6);
    EXPECT_NEAR(wheel->GetPosDt(), t * w1, 1e-3);

    // Mesh torques on the two shafts (contact force F tangent to the primitives)
    double F = gear->GetContactForce();
    double T1 = Ra * F;
    double T2 = -(Ra / t) * F;
    EXPECT_NEAR(T2, -TL, 1e-3);
    EXPECT_NEAR(std::abs(F), TL / Rb, 1e-3);
    EXPECT_NEAR(T1 * pinion->GetPosDt() + T2 * wheel->GetPosDt(), 0, 1e-3);

    // The motor balances the mesh torque on the pinion: input torque T_in = -T1 and T2 = -T_in * Rb/Ra for external
    // gears (T2 = +T_in * Rb/Ra for an internal gear)
    double T_in = motor->GetMotorLoad();
    std::cout << "w2 = " << wheel->GetPosDt() << "  F = " << F << "  T1 = " << T1 << "  T2 = " << T2 << "  motor = " << T_in << std::endl;
    EXPECT_NEAR(T_in, -T1, 1e-3);
    EXPECT_NEAR(T2, (internal ? 1 : -1) * T_in * Rb / Ra, 1e-3);
}

INSTANTIATE_TEST_SUITE_P(ChShaftsElasticGear, ElasticGearRatioTest, ::testing::Values(false, true));
