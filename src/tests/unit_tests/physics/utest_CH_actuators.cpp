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
// Unit tests for the actuators:
// - RSDA: tracking of the actuator angle over several revolutions, in both directions; the torque law, including its
//   constant term; the reaction torque between two free bodies
// - TSDA: the force law, including its constant term
// - hydraulic actuator with a throttle valve: the flows between the directional valve, hose 3, and the piston side
//
// =============================================================================

#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChActuatorRSDA.h"
#include "chrono/physics/ChActuatorTSDA.h"
#include "chrono/physics/ChHydraulicActuator.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/solver/ChDirectSolverLS.h"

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

// Between two free bodies, the actuator torque acts on the second body and its reaction on the first, so that bodies
// with equal inertia spin up at equal and opposite rates.
TEST(ChActuatorRSDA, reaction_torque) {
    const double t0 = 3;  // constant torque
    const double I = 2;   // moment of inertia of each body

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));

    auto body1 = chrono_types::make_shared<ChBody>();
    body1->SetInertiaXX(ChVector3d(I, I, I));
    sys.AddBody(body1);

    auto body2 = chrono_types::make_shared<ChBody>();
    body2->SetInertiaXX(ChVector3d(I, I, I));
    sys.AddBody(body2);

    // Actuator with its axis along the absolute Z axis, applying a constant torque only
    auto actuator = chrono_types::make_shared<ChActuatorRSDA>();
    actuator->SetConstantTorque(t0);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0));
    actuator->Connect(body1, body2, ChFrame<>());
    sys.Add(actuator);

    const double step = 1e-3;
    const int num_steps = 100;
    for (int i = 0; i < num_steps; i++)
        sys.DoStepDynamics(step);

    double omega = t0 / I * num_steps * step;
    ASSERT_NEAR(body2->GetAngVelParent().z(), +omega, 1e-10);
    ASSERT_NEAR(body1->GetAngVelParent().z(), -omega, 1e-10);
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

// -----------------------------------------------------------------------------

// Hydraulic actuator with a throttle valve, with a blocked cylinder and an open directional valve (as in
// demo_MBS_hydraulic_actuator). The directional valve feeds hose 3, and the throttle valve passes the flow on to the
// piston side, so the piston side starts filling only once hose 3 is above it.
TEST(ChHydraulicActuator3, throttle_valve) {
    const double pP = 7.6e6;        // pump pressure
    const double pT = 0.1e6;        // tank pressure
    const double p1 = 4.163e6;      // initial piston-side pressure
    const double p2 = 3.461e6;      // initial rod-side pressure
    const double U0 = 0.5;          // directional valve spool position (held constant by the input)
    const double hose3V = 4.71e-5;  // volume of hose 3 (between the directional and throttle valves)
    const double Bo = 1500e6;       // oil bulk modulus
    const double Bh = 150e6;        // hose bulk modulus

    ChSystemSMC sys;

    auto actuator = chrono_types::make_shared<ChHydraulicActuator3>();
    actuator->SetPressures(pP, pT);
    actuator->SetBulkModuli(Bo, Bh, 31500e6);
    actuator->SetHoseVolumes(3.14e-5, 7.85e-5, hose3V);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(U0));
    actuator->Cylinder().SetInitialChamberLengths(0.221, 0.221);
    actuator->Cylinder().SetInitialChamberPressures(p1, p2);
    actuator->DirectionalValve().SetInitialSpoolPosition(U0);
    actuator->SetActuatorInitialLength(0.5);
    sys.Add(actuator);

    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto integrator = std::static_pointer_cast<ChTimestepperEulerImplicit>(sys.GetTimestepper());
    integrator->SetMaxIters(50);
    integrator->SetAbsTolerances(1e-4, 1e2);

    // Pressure rate of hose 3 per unit net inflow (effective bulk modulus over volume)
    const double Be3 = 1 / (1 / Bo + 1 / Bh);
    const double rate3 = Be3 / hose3V;

    // Hose 3 starts at the piston-side pressure
    auto y0 = actuator->GetInitialStates();
    ASSERT_DOUBLE_EQ(y0(3), p1);

    // Initially, no flow passes the throttle valve: the piston side does not fill, and hose 3 takes the valve flow
    sys.Update(0.0);
    {
        const auto& rhs = actuator->GetRHS();
        double Q0 = actuator->DirectionalValve().ComputeVolumeFlows(U0, Vec2(p1, p2), pP, pT)(0);
        ASSERT_GT(Q0, 0);
        ASSERT_DOUBLE_EQ(rhs(1), 0.0);
        ASSERT_NEAR(rhs(3), rate3 * Q0, 1e-12 * rate3 * Q0);
    }

    // Once hose 3 is above the piston side, the directional valve works against the hose 3 pressure, and the throttle
    // valve flow leaves hose 3 for the piston side
    for (int i = 0; i < 5; i++) {
        actuator->SetActuatorLength(0.5, 0.0);
        sys.DoStepDynamics(1e-4);
    }
    sys.Update(sys.GetChTime());
    {
        const auto& y = actuator->GetStates();
        const auto& rhs = actuator->GetRHS();
        ASSERT_GT(y(3), y(1));
        double Q0 = actuator->DirectionalValve().ComputeVolumeFlows(y(0), Vec2(y(3), y(2)), pP, pT)(0);
        double Q31 = actuator->ThrottleValve().ComputeVolumeFlow(y(3), y(1));
        ASSERT_GT(Q31, 0);
        ASSERT_GT(rhs(1), 0);
        ASSERT_NEAR(rhs(3), rate3 * (Q0 - Q31), 1e-12 * rate3 * std::abs(Q0));
    }
}
