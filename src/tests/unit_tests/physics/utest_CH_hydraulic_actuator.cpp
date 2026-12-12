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
// Unit tests for the hydraulic actuators (ChHydraulicActuator2, ChHydraulicActuator3).
//
// The oil volume i (hose plus cylinder chamber) has the volume V_i = Vh_i + A_i * L_i and the effective bulk modulus
//    1/Be_i = 1/Bo + (A_i * L_i / V_i) / Bc + (Vh_i / V_i) / Bh
// (a hose volume alone: 1/Be = 1/Bo + 1/Bh), and its pressure rate is dp_i/dt = (Be_i / V_i) * (net inflow).
// The cylinder force is F = p1 * A1 - p2 * A2 - c * sd, with the viscous friction c = 1e5 N*s/m of ChHydraulicCylinder
// (away from the end dampers), sd the actuator rate.
// The valves are orifices with the flow Q = Cv * sign(dp) * sqrt(|dp|) above the laminar limit, with Cv = Q_n/sqrt(dp_n)
// for the directional valve (nominal flow Q_n at dp_n, times the spool position U) and Cv = Cd * A * sqrt(2/rho) for the
// throttle valve (Merritt, Hydraulic Control Systems, 1967, ch. 3).
//
// 1. Initial actuator state: an actuator attached to two bodies reports, before the first update, the length of its
//    initial configuration (chamber lengths L1, L2 as set) and the rate of the body motion along its axis.
// 2. A ChHydraulicActuator2 with a closed directional valve acts on its oil volumes through the actuator rate only:
//       dp1/dt = -(Be1 / V1) * A1 * sd,   dp2/dt = (Be2 / V2) * A2 * sd
//    The pressure rates must be evaluated at the actuator rate of the current body states (as set before the
//    update), not at the one of the previous update.
// 3. ChHydraulicActuator3: the directional valve connects the pump to the hose volume 3 and the rod-side chamber 2 to
//    the tank, and the throttle valve connects volume 3 to the piston-side chamber 1:
//       dp1/dt = (Be1 / V1) * (Q31 - A1 * sd),  dp2/dt = (Be2 / V2) * (A2 * sd - Q2T),  dp3/dt = (Be3 / V3) * (QP3 - Q31)
//    with QP3 = Cv * U * sqrt(pP - p3), Q2T = Cv * U * sqrt(p2 - pT) and Q31 = Cv_t * sign(p3 - p1) * sqrt(|p3 - p1|).
//    The net volume flow of the circuit is QP3 - Q2T.
//
// =============================================================================

#include <cmath>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChHydraulicActuator.h"
#include "chrono/functions/ChFunctionConst.h"

#include "gtest/gtest.h"

using namespace chrono;

// Effective bulk modulus of a hose and cylinder chamber volume
static double EffectiveBulkModulus(double Bo, double Bh, double Bc, double Vh, double Vc) {
    double V = Vh + Vc;
    return 1 / (1 / Bo + (Vc / V) / Bc + (Vh / V) / Bh);
}

// -----------------------------------------------------------------------------

TEST(ChHydraulicActuator, initial_state) {
    const double pistonD = 0.08;
    const double rodD = 0.035;
    const double p1 = 4e6;
    const double p2 = 3e6;
    const double c = 1e5;  // viscous friction of the cylinder

    ChSystemNSC sys;

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    // Actuator from the body at (0.3, 0.4, 0) to the ground at the origin: length 0.5, axis (0.6, 0.8, 0).
    // The body moves at (0.3, 0.4, 0.2), with the component sd = 0.3 * 0.6 + 0.4 * 0.8 = 0.5 along the axis.
    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(ChVector3d(0.3, 0.4, 0));
    body->SetPosDt(ChVector3d(0.3, 0.4, 0.2));
    sys.AddBody(body);

    auto actuator = chrono_types::make_shared<ChHydraulicActuator2>();
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0.0));
    actuator->Cylinder().SetDimensions(pistonD, rodD);
    actuator->Cylinder().SetInitialChamberLengths(0.2, 0.25);
    actuator->Cylinder().SetInitialChamberPressures(p1, p2);
    actuator->Initialize(body, ground, false, body->GetPos(), ChVector3d(0, 0, 0));
    sys.Add(actuator);

    // Before any update: the actuator is at its initial length (chamber lengths as set) and extends at the rate sd
    const double A1 = CH_PI * pistonD * pistonD / 4;
    const double A2 = A1 - CH_PI * rodD * rodD / 4;
    const double sd = 0.5;
    const double force = p1 * A1 - p2 * A2 - c * sd;
    EXPECT_NEAR(actuator->GetActuatorForce(), force, 1e-9 * std::abs(force));

    // A stand-alone actuator without prescribed length is at its initial stroke, at rest
    auto standalone = chrono_types::make_shared<ChHydraulicActuator2>();
    standalone->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0.0));
    standalone->Cylinder().SetDimensions(pistonD, rodD);
    standalone->Cylinder().SetInitialChamberLengths(0.2, 0.25);
    standalone->Cylinder().SetInitialChamberPressures(p1, p2);
    const double force0 = p1 * A1 - p2 * A2;
    EXPECT_NEAR(standalone->GetActuatorForce(), force0, 1e-9 * std::abs(force0));
}

// -----------------------------------------------------------------------------

TEST(ChHydraulicActuator, pressure_rates_current_rate) {
    // Circuit and cylinder parameters
    const double Bo = 1500e6;
    const double Bh = 150e6;
    const double Bc = 31500e6;
    const double Vh1 = 3.14e-5;
    const double Vh2 = 7.85e-5;
    const double pistonD = 0.08;
    const double rodD = 0.035;
    const double L1 = 0.2;
    const double L2 = 0.25;
    const double p1 = 4e6;
    const double p2 = 3e6;

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(ChVector3d(0, 0, 0.5));
    sys.AddBody(body);

    auto actuator = chrono_types::make_shared<ChHydraulicActuator2>();
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0.0));  // closed valve
    actuator->SetBulkModuli(Bo, Bh, Bc);
    actuator->SetHoseVolumes(Vh1, Vh2);
    actuator->Cylinder().SetDimensions(pistonD, rodD);
    actuator->Cylinder().SetInitialChamberLengths(L1, L2);
    actuator->Cylinder().SetInitialChamberPressures(p1, p2);
    actuator->DirectionalValve().SetInitialSpoolPosition(0);
    actuator->Initialize(ground, body, false, ChVector3d(0, 0, 0), ChVector3d(0, 0, 0.5));
    sys.Add(actuator);

    // Expected pressure rates per unit actuator rate (undeformed chamber lengths)
    const double A1 = CH_PI * pistonD * pistonD / 4;
    const double A2 = A1 - CH_PI * rodD * rodD / 4;
    const double Vc1 = A1 * L1;
    const double Vc2 = A2 * L2;
    const double V1 = Vh1 + Vc1;
    const double V2 = Vh2 + Vc2;
    const double Be1 = 1 / (1 / Bo + (Vc1 / V1) / Bc + (Vh1 / V1) / Bh);
    const double Be2 = 1 / (1 / Bo + (Vc2 / V2) / Bc + (Vh2 / V2) / Bh);

    // Body at rest, then extending the actuator at rate sd (the actuator points from the body to the ground)
    sys.Update();
    EXPECT_NEAR(actuator->GetRHS()(1), 0.0, 1e-6);
    EXPECT_NEAR(actuator->GetRHS()(2), 0.0, 1e-6);

    const double sd = 0.1;
    body->SetPosDt(ChVector3d(0, 0, sd));
    sys.Update();

    const double pd1 = -(Be1 / V1) * A1 * sd;
    const double pd2 = (Be2 / V2) * A2 * sd;
    EXPECT_NEAR(actuator->GetRHS()(0), 0.0, 1e-12);
    EXPECT_NEAR(actuator->GetRHS()(1), pd1, 1e-9 * std::abs(pd1));
    EXPECT_NEAR(actuator->GetRHS()(2), pd2, 1e-9 * std::abs(pd2));

    // The actuator force follows the same actuator rate (pressures unchanged, viscous friction of the cylinder)
    const double c = 1e5;
    const double force = p1 * A1 - p2 * A2 - c * sd;
    EXPECT_NEAR(actuator->GetActuatorForce(), force, 1e-9 * std::abs(force));
}

// -----------------------------------------------------------------------------

TEST(ChHydraulicActuator, three_volume_flows) {
    // Circuit and cylinder parameters
    const double Bo = 1500e6;
    const double Bh = 150e6;
    const double Bc = 31500e6;
    const double Vh1 = 3.14e-5;
    const double Vh2 = 7.85e-5;
    const double Vh3 = 4.71e-5;
    const double pistonD = 0.08;
    const double rodD = 0.035;
    const double L1 = 0.2;
    const double L2 = 0.25;
    const double p1 = 3e6;
    const double p2 = 2e6;
    const double p3 = 0;  // initial pressure of the hose volume 3 (ChHydraulicActuator3)
    const double pP = 7.6e6;
    const double pT = 0.1e6;
    const double U = 0.5;  // spool position (constant input)

    // Directional valve: 24 l/min at 35 bar; throttle valve: orifice of 6 mm, discharge coefficient 0.8, oil 850 kg/m^3
    const double Qn = 24e-3 / 60;
    const double dpn = 35e5;
    const double Dt = 0.006;
    const double rho = 850;
    const double Cd = 0.8;
    const double limit = 2e5;

    ChSystemNSC sys;

    auto actuator = chrono_types::make_shared<ChHydraulicActuator3>();
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(U));
    actuator->SetPressures(pP, pT);
    actuator->SetBulkModuli(Bo, Bh, Bc);
    actuator->SetHoseVolumes(Vh1, Vh2, Vh3);
    actuator->Cylinder().SetDimensions(pistonD, rodD);
    actuator->Cylinder().SetInitialChamberLengths(L1, L2);
    actuator->Cylinder().SetInitialChamberPressures(p1, p2);
    actuator->DirectionalValve().SetCharacteristicParameters(limit, Qn, dpn);
    actuator->DirectionalValve().SetInitialSpoolPosition(U);
    actuator->ThrottleValve().SetParameters(Dt, rho, limit, Cd);
    actuator->SetActuatorInitialLength(0.5);
    sys.Add(actuator);

    sys.Setup();
    sys.Update();
    ASSERT_EQ(actuator->GetRHS().size(), 4);

    // All pressure differences are above the laminar limit
    const double Cv = Qn / std::sqrt(dpn);
    const double Cv_t = Cd * (CH_PI * Dt * Dt / 4) * std::sqrt(2 / rho);
    const double QP3 = Cv * U * std::sqrt(pP - p3);
    const double Q2T = Cv * U * std::sqrt(p2 - pT);
    const double Q31 = Cv_t * std::copysign(std::sqrt(std::abs(p3 - p1)), p3 - p1);

    const double A1 = CH_PI * pistonD * pistonD / 4;
    const double A2 = A1 - CH_PI * rodD * rodD / 4;
    const double V1 = Vh1 + A1 * L1;
    const double V2 = Vh2 + A2 * L2;
    const double V3 = Vh3;
    const double Be1 = EffectiveBulkModulus(Bo, Bh, Bc, Vh1, A1 * L1);
    const double Be2 = EffectiveBulkModulus(Bo, Bh, Bc, Vh2, A2 * L2);
    const double Be3 = EffectiveBulkModulus(Bo, Bh, Bc, Vh3, 0);

    const double pd1 = (Be1 / V1) * Q31;
    const double pd2 = -(Be2 / V2) * Q2T;
    const double pd3 = (Be3 / V3) * (QP3 - Q31);

    const auto& rhs = actuator->GetRHS();
    EXPECT_NEAR(rhs(0), 0.0, 1e-12);
    EXPECT_NEAR(rhs(1), pd1, 1e-9 * std::abs(pd1));
    EXPECT_NEAR(rhs(2), pd2, 1e-9 * std::abs(pd2));
    EXPECT_NEAR(rhs(3), pd3, 1e-9 * std::abs(pd3));

    // Conservation of the oil volume: the volume changes add up to the net flow from the pump to the tank
    double dV = (V1 / Be1) * rhs(1) + (V2 / Be2) * rhs(2) + (V3 / Be3) * rhs(3);
    EXPECT_NEAR(dV, QP3 - Q2T, 1e-9 * QP3);
}
