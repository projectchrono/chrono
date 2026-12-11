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
// - RSDA: tracking of the actuator angle over several revolutions, in both directions; the angle at the quarter turns
//   and with the rotor tilted off the actuator axis; the torque law, including its constant term; the reaction torque
//   between two free bodies
// - TSDA: the force law, including its constant term
// - linear actuator kinematics: the length, its rate and its acceleration for two bodies in general motion
// - linear actuator visual carriers: their frames, with the default and a user-set reference direction, and stand-alone
// - TSDA with a reflected mass (an inerter): the added inertia along the actuator axis, none across it, and none at
//   constant actuator length
// - hydraulic actuator with a throttle valve: the flows between the directional valve, hose 3, and the piston side
// - hydraulic actuators with an initial load: the equilibrium initial state of both circuits (closed spool, least change
//   of the pressures, tank pressure as their lower bound), and a slider held at rest from the first step
// - PMSM: the electromagnetic torque with unequal inductances
// - electromechanical actuator: the equilibrium initial conditions (against the values of the paper), the analytic
//   Jacobian, and an actuator lifting a slider (holding it in place, then moving it at the commanded speed)
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChActuatorRSDA.h"
#include "chrono/physics/ChActuatorTSDA.h"
#include "chrono/physics/ChHydraulicActuator.h"
#include "chrono/physics/ChElectromechanicalActuator.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/assets/ChVisualShapeBox.h"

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

// The actuator angle is the rotation of body 2 about the actuator axis, in all four quadrants and at the quarter turns
// (where rounding can put the computed sine of the angle just outside [-1, 1]), also when body 2 is tilted off that axis
// (as a joint violation would do).
TEST(ChActuatorRSDA, angle_extraction) {
    for (double tilt : {0.0, 1e-3}) {  // rotation of the rotor about its own Y axis
        for (double angle : {0.4, CH_PI_2, 2.5, -2.5, -CH_PI_2, -0.4}) {
            ChSystemNSC sys;

            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            sys.AddBody(ground);

            auto rotor = chrono_types::make_shared<ChBody>();
            sys.AddBody(rotor);

            // Actuator with its axis along the absolute Z axis
            auto actuator = chrono_types::make_shared<ChActuatorRSDA>();
            actuator->Connect(ground, rotor, ChFrame<>());
            sys.Add(actuator);

            rotor->SetRot(QuatFromAngleZ(angle) * QuatFromAngleY(tilt));
            sys.Update(0.0);

            ASSERT_NEAR(actuator->GetActuatorAngle(), angle, 1e-12) << "at rotor angle " << angle << " and tilt " << tilt;
        }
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

// The actuator length, its rate and its acceleration for two bodies in general motion, against finite differences of
// the attachment point trajectories. Each body moves with constant linear and angular accelerations, the angular
// velocity and acceleration being given in the body frame.
TEST(ChLinearActuator, kinematics) {
    struct Motion {
        ChVector3d pos, vel, acc;  // center of mass (absolute frame)
        ChQuaterniond rot;         // orientation
        ChVector3d wvel, wacc;     // angular velocity and acceleration (body frame)
    };
    const Motion m1{ChVector3d(0.1, -0.3, 0.2), ChVector3d(0.5, 0.2, -0.4), ChVector3d(-1.2, 0.7, 0.3), QuatFromAngleAxis(0.4, ChVector3d(1, 2, 3).GetNormalized()),
                    ChVector3d(0.8, -1.1, 0.6), ChVector3d(2.0, 0.5, -1.5)};
    const Motion m2{ChVector3d(1.4, 0.9, -0.6), ChVector3d(-0.3, 0.6, 0.1), ChVector3d(0.4, -0.9, 1.1), QuatFromAngleAxis(-0.7, ChVector3d(-2, 1, 1).GetNormalized()),
                    ChVector3d(-0.5, 1.3, 0.9), ChVector3d(-1.0, 2.5, 0.4)};
    const ChVector3d loc1(0.3, -0.2, 0.5);  // attachment point on body 1 (body frame)
    const ChVector3d loc2(-0.4, 0.1, 0.2);  // attachment point on body 2 (body frame)

    // Attachment point at time t; the orientation advances by the rotation vector w*t + alpha*t^2/2 in the body frame
    auto point = [](const Motion& m, const ChVector3d& loc, double t) {
        ChVector3d pos = m.pos + m.vel * t + 0.5 * t * t * m.acc;
        ChQuaterniond rot = m.rot * QuatFromRotVec(m.wvel * t + 0.5 * t * t * m.wacc);
        return pos + rot.Rotate(loc);
    };
    auto length = [&](double t) { return (point(m1, loc1, t) - point(m2, loc2, t)).Length(); };

    ChSystemNSC sys;

    auto body1 = chrono_types::make_shared<ChBody>();
    auto body2 = chrono_types::make_shared<ChBody>();
    for (auto& [body, m] : {std::make_pair(body1, m1), std::make_pair(body2, m2)}) {
        body->SetPos(m.pos);
        body->SetRot(m.rot);
        body->SetPosDt(m.vel);
        body->SetPosDt2(m.acc);
        body->SetAngVelLocal(m.wvel);
        body->SetAngAccLocal(m.wacc);  // after the angular velocity, which it uses
        sys.AddBody(body);
    }

    auto actuator = chrono_types::make_shared<ChActuatorTSDA>();
    actuator->Connect(body1, body2, true, loc1, loc2);
    sys.Add(actuator);
    sys.Update(0.0);

    const double h = 1e-4;
    double s_fd = length(0);
    double sd_fd = (length(h) - length(-h)) / (2 * h);
    double sdd_fd = (length(h) - 2 * length(0) + length(-h)) / (h * h);

    ASSERT_NEAR(actuator->GetActuatorLength(), s_fd, 1e-12);
    ASSERT_NEAR(actuator->GetActuatorVelocity(), sd_fd, 1e-7);
    ASSERT_NEAR(actuator->GetActuatorAcceleration(), sdd_fd, 1e-5);
}

// The frames of the visual carriers of a linear actuator: origins at the end points, X axis from end point 1 toward end
// point 2, Z axis along the component perpendicular to X of the reference direction (fixed in body 1). In a planar
// mechanism, the default reference direction is the pin axis; with bodies in general positions, the frames follow the
// bodies for a reference direction set by the user. For an actuator not attached to bodies, the carriers lie along the
// X axis of the absolute frame. Shapes added to a carrier leave the actuator's own visual model unchanged.
TEST(ChLinearActuator, visual_carriers) {
    ChSystemNSC sys;

    // Planar mechanism in the YZ plane: bodies turned about the X axis, attachment points in their YZ planes
    auto body1 = chrono_types::make_shared<ChBody>();
    body1->SetPos(ChVector3d(0, -0.3, 0.2));
    body1->SetRot(QuatFromAngleX(0.4));
    sys.AddBody(body1);

    auto body2 = chrono_types::make_shared<ChBody>();
    body2->SetPos(ChVector3d(0, 0.9, -0.6));
    body2->SetRot(QuatFromAngleX(-0.7));
    sys.AddBody(body2);

    const ChVector3d loc1(0, -0.2, 0.5);  // attachment point on body 1 (body frame)
    const ChVector3d loc2(0, 0.1, 0.2);   // attachment point on body 2 (body frame)

    auto actuator = chrono_types::make_shared<ChActuatorTSDA>();
    actuator->Connect(body1, body2, true, loc1, loc2);
    sys.Add(actuator);

    auto carrier1 = actuator->GetVisualCarrier1();
    auto carrier2 = actuator->GetVisualCarrier2();
    carrier1->AddVisualShape(chrono_types::make_shared<ChVisualShapeBox>(0.1, 0.1, 0.1));
    ASSERT_EQ(actuator->GetVisualModel(), nullptr);

    // Check the carrier frames against the current end points, for the given reference direction (body 1 frame)
    auto check_frames = [&](const ChVector3d& dir) {
        ChVector3d p1 = body1->TransformPointLocalToParent(loc1);
        ChVector3d p2 = body2->TransformPointLocalToParent(loc2);
        ChVector3d x = (p2 - p1).GetNormalized();
        ChVector3d ref = body1->TransformDirectionLocalToParent(dir);
        ChVector3d z = (ref - Vdot(ref, x) * x).GetNormalized();
        ChFrame<> X1 = carrier1->GetVisualModelFrame();
        ChFrame<> X2 = carrier2->GetVisualModelFrame();
        ASSERT_NEAR((X1.GetPos() - p1).Length(), 0, 1e-12);
        ASSERT_NEAR((X2.GetPos() - p2).Length(), 0, 1e-12);
        for (const auto& X : {X1, X2}) {
            ASSERT_NEAR((X.GetRotMat().GetAxisX() - x).Length(), 0, 1e-12);
            ASSERT_NEAR((X.GetRotMat().GetAxisZ() - z).Length(), 0, 1e-12);
        }
    };

    // Default reference direction: the pin axis (X axis of body 1), from the connection on
    check_frames(VECT_X);
    sys.Update(0.0);
    check_frames(VECT_X);

    // Bodies in general positions, with a reference direction set by the user
    body1->SetPos(ChVector3d(0.1, -0.3, 0.2));
    body1->SetRot(QuatFromAngleAxis(0.4, ChVector3d(1, 2, 3).GetNormalized()));
    body2->SetPos(ChVector3d(1.4, 0.9, -0.6));
    body2->SetRot(QuatFromAngleAxis(-0.7, ChVector3d(-2, 1, 1).GetNormalized()));
    const ChVector3d dir(1, -1, 2);
    actuator->SetVisualCarrierDirection(dir);
    sys.Update(0.0);
    check_frames(dir);

    // Actuator not attached to bodies
    ChSystemNSC sys_standalone;
    auto standalone = chrono_types::make_shared<ChActuatorTSDA>();
    sys_standalone.Add(standalone);
    standalone->SetActuatorLength(0.8, 0.1);
    sys_standalone.Update(0.0);
    ChFrame<> X1 = standalone->GetVisualCarrier1()->GetVisualModelFrame();
    ChFrame<> X2 = standalone->GetVisualCarrier2()->GetVisualModelFrame();
    ASSERT_NEAR(X1.GetPos().Length(), 0, 1e-12);
    ASSERT_NEAR((X2.GetPos() - ChVector3d(0.8, 0, 0)).Length(), 0, 1e-12);
    ASSERT_NEAR((X1.GetRotMat() - ChMatrix33<>(1)).norm(), 0, 1e-12);
    ASSERT_NEAR((X2.GetRotMat() - ChMatrix33<>(1)).norm(), 0, 1e-12);
}

// An inerter (ChActuatorTSDA with a reflected mass) between the ground and a free body. Along the actuator axis, the
// body accelerates as if its mass were increased by the reflected mass, also over several steps (which checks the
// mass-times-velocity terms of the residual); across the axis, the body is unaffected.
TEST(ChActuatorTSDA, reflected_mass_translation) {
    const double m = 2;    // body mass
    const double mr = 50;  // reflected mass
    const double f = 30;   // constant actuator force, pushing the body away from the ground
    const double step = 1e-3;

    // System with the body below the ground point, so that the actuator axis is along Z
    auto create = [&](ChSystem& sys, const ChVector3d& gravity) {
        sys.SetGravitationalAcceleration(gravity);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);

        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(m);
        body->SetPos(ChVector3d(0, 0, -2));
        sys.AddBody(body);

        auto actuator = chrono_types::make_shared<ChActuatorTSDA>();
        actuator->SetConstantForce(f);
        actuator->SetReflectedMass(mr);
        actuator->Connect(ground, body, true, VNULL, VNULL);
        sys.Add(actuator);

        return std::make_pair(body, actuator);
    };

    // Along the axis, over several steps from rest
    {
        ChSystemSMC sys;
        auto [body, actuator] = create(sys, VNULL);
        for (int n = 1; n <= 10; n++) {
            sys.DoStepDynamics(step);
            ASSERT_NEAR(body->GetPosDt2().z(), -f / (m + mr), 1e-12) << "at step " << n;
            ASSERT_NEAR(body->GetPosDt().z(), -n * step * f / (m + mr), 1e-12) << "at step " << n;
            ASSERT_NEAR(actuator->GetActuatorVelocity(), n * step * f / (m + mr), 1e-12) << "at step " << n;
            ASSERT_NEAR(actuator->GetActuatorAcceleration(), f / (m + mr), 1e-10) << "at step " << n;
        }
    }

    // Across the axis (gravity along X), in the first step from rest
    {
        const double gx = 4;
        ChSystemSMC sys;
        auto [body, actuator] = create(sys, ChVector3d(gx, 0, 0));
        sys.DoStepDynamics(step);
        ASSERT_NEAR(body->GetPosDt2().x(), gx, 1e-10);
        ASSERT_NEAR(body->GetPosDt2().z(), -f / (m + mr), 1e-10);
    }
}

// A body turning at a constant rate about a revolute joint at the ground attachment point keeps the actuator length
// constant (s'' = 0), so an inerter changes neither the motion nor the joint reaction. The terms of s'' in the body
// accelerations and in the body velocities are each large, so this checks that they cancel.
TEST(ChActuatorTSDA, reflected_mass_rotation) {
    const double m = 1;      // body mass
    const double mr = 10;    // reflected mass
    const double omega = 2;  // angular velocity
    const double step = 1e-4;
    const int num_steps = 100;

    struct Result {
        double omega;     // final angular velocity
        double reaction;  // magnitude of the final joint reaction force
        double sdd;       // final actuator length acceleration
    };

    auto run = [&](double reflected_mass) {
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);

        // Body with its center of mass at distance 1 from the joint, turning about Z
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(m);
        body->SetInertiaXX(ChVector3d(0.1, 0.1, 0.1));
        body->SetPos(ChVector3d(1, 0, 0));
        body->SetPosDt(ChVector3d(0, omega, 0));
        body->SetAngVelParent(ChVector3d(0, 0, omega));
        sys.AddBody(body);

        auto joint = chrono_types::make_shared<ChLinkRevolute>();
        joint->Initialize(ground, body, ChFrame<>(VNULL, QUNIT));
        sys.AddLink(joint);

        // Actuator from the joint to a body point beyond the center of mass, at distance 2 from the joint
        auto actuator = chrono_types::make_shared<ChActuatorTSDA>();
        actuator->SetReflectedMass(reflected_mass);
        actuator->Connect(ground, body, false, VNULL, ChVector3d(2, 0, 0));
        sys.Add(actuator);

        for (int i = 0; i < num_steps; i++)
            sys.DoStepDynamics(step);

        return Result{body->GetAngVelParent().z(), joint->GetReaction2().force.Length(), actuator->GetActuatorAcceleration()};
    };

    auto r0 = run(0);
    auto r1 = run(mr);

    // An error in the velocity terms would change the reaction by about mr * omega^2 = 40, ten times the reaction
    ASSERT_NEAR(r0.reaction, m * omega * omega, 1e-3);
    ASSERT_NEAR(r1.omega, r0.omega, 1e-9);
    ASSERT_NEAR(r1.reaction, r0.reaction, 0.02 * r0.reaction);
    ASSERT_NEAR(r1.sdd, 0.0, 1e-2);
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

// With an initial load, a hydraulic actuator (with either circuit) starts in equilibrium with it at rest: the spool is
// closed, even if an open initial position was set, the cylinder force balances the load, and all state rates are zero.
// The pressures are the least change of the user-specified ones, a change along (A1, -A2), unless one of them would
// fall below the tank pressure, where it is then held.
TEST(ChHydraulicActuator, initial_load) {
    const double pT = 0.1e6;                        // tank pressure
    const Vec2 p0(4.163e6, 3.461e6);                // user-specified initial pressures (they carry a load of about 6858.5)
    const double loads[] = {0, 15e3, 45e3, -30e3};  // the last two hold the rod-side and the piston-side pressure at pT

    for (int circuit = 2; circuit <= 3; circuit++) {
        for (double load : loads) {
            std::string label = "circuit with " + std::to_string(circuit) + " volumes, load " + std::to_string(load);

            std::shared_ptr<ChHydraulicActuatorBase> actuator;
            if (circuit == 2)
                actuator = chrono_types::make_shared<ChHydraulicActuator2>();
            else
                actuator = chrono_types::make_shared<ChHydraulicActuator3>();

            ChSystemSMC sys;
            actuator->SetPressures(7.6e6, pT);
            actuator->Cylinder().SetInitialChamberLengths(0.221, 0.221);
            actuator->Cylinder().SetInitialChamberPressures(p0(0), p0(1));
            actuator->DirectionalValve().SetInitialSpoolPosition(0.3);
            actuator->SetActuatorInitialLength(0.5);
            actuator->SetInitialLoad(load);
            sys.Add(actuator);

            // Force balance and closed spool, before the first step
            const Vec2& A = actuator->Cylinder().GetAreas();
            auto p = actuator->GetCylinderPressures();
            ASSERT_NEAR(actuator->GetActuatorForce(0.0), load, 1e-9 * 1e4) << label;
            ASSERT_EQ(actuator->GetValvePosition(), 0.0) << label;

            // Least change of the pressures, or one pressure held at the tank pressure
            if (load == 45e3) {
                ASSERT_EQ(p[1], pT) << label;
            } else if (load == -30e3) {
                ASSERT_EQ(p[0], pT) << label;
            } else {
                ASSERT_GT(std::min(p[0], p[1]), pT) << label;
                double cross = (p[0] - p0(0)) * (-A(1)) - (p[1] - p0(1)) * A(0);
                ASSERT_NEAR(cross, 0.0, 1e-6) << label;
            }

            // Zero state rates; in the 3-volume circuit, hose 3 starts at the piston-side pressure
            sys.Update(0.0);
            const auto& rhs = actuator->GetRHS();
            for (int i = 0; i < rhs.size(); i++)
                ASSERT_EQ(rhs(i), 0.0) << label << ", state " << i;
            if (circuit == 3)
                ASSERT_EQ(actuator->GetStates()(3), p[0]) << label;
        }
    }
}

// An attached hydraulic actuator given the weight of a slider as its initial load holds the slider at rest from the
// first step, although the user-specified pressures carry a different load.
TEST(ChHydraulicActuator2, initial_load_holds_slider) {
    const double mass = 500;
    const double gravity = 9.81;
    const double step = 1e-4;

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -gravity));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    auto slider = chrono_types::make_shared<ChBody>();
    slider->SetMass(mass);
    slider->SetPos(ChVector3d(0, 0, 1));
    sys.AddBody(slider);

    auto prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
    prismatic->Initialize(ground, slider, ChFrame<>(ChVector3d(0, 0, 1), QUNIT));
    sys.AddLink(prismatic);

    // Actuator below the slider, with the valve kept closed
    auto actuator = chrono_types::make_shared<ChHydraulicActuator2>();
    actuator->Cylinder().SetInitialChamberLengths(0.221, 0.221);
    actuator->Cylinder().SetInitialChamberPressures(4.163e6, 3.461e6);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0));
    actuator->SetInitialLoad(mass * gravity);
    actuator->Connect(ground, slider, true, VNULL, VNULL);
    sys.Add(actuator);

    for (int i = 0; i < 1000; i++)
        sys.DoStepDynamics(step);

    ASSERT_NEAR(slider->GetPos().z(), 1.0, 1e-9);
    ASSERT_NEAR(actuator->GetActuatorForce(sys.GetChTime()), mass * gravity, 1e-6 * mass * gravity);
}

// -----------------------------------------------------------------------------

// The electromagnetic torque of a motor with unequal inductances, against the form of Eq. (21) in Agundez et al. (2026),
// and the round trip between stator currents and flux linkages.
TEST(ChPMSMotor, torque) {
    const double p = 4;
    const double psi_pm = 1.356;
    const double Ld = 1.5e-3;
    const double Lq = 2.5e-3;

    ChPMSMotor motor;
    motor.SetInductances(Ld, Lq);

    ChVector2d current(-20, 35);
    ChVector2d flux = motor.CalcFluxLinkages(current);
    ChVector2d current2 = motor.CalcCurrents(flux);
    ASSERT_NEAR(current2.x(), current.x(), 1e-12);
    ASSERT_NEAR(current2.y(), current.y(), 1e-12);

    double torque = 1.5 * p * (flux.y() / Lq) * (psi_pm - (Lq - Ld) / Ld * (flux.x() - psi_pm));
    ASSERT_NEAR(motor.CalcTorque(flux), torque, 1e-12 * std::abs(torque));
}

// With the static loads of the lift and tilt actuators of the log crane in Agundez et al. (2026), the initial states
// are the equilibrium of Eq. (51): the actuator force balances the load and the state rates vanish. The paper reports
// x_w exactly and the small states x_iq and psi_q rounded to one significant digit.
TEST(ChElectromechanicalActuator, initial_conditions) {
    const double ratio = 3.95e-4;  // transmission ratio of both actuators

    struct Case {
        double xw;        // speed controller state (exact)
        double xiq;       // q-axis current controller state (rounded)
        double psiq;      // q-axis flux linkage (rounded)
        double tol_xiq;   // half a unit of the last digit of xiq
        double tol_psiq;  // half a unit of the last digit of psiq
    };

    for (const auto& c : {Case{9.345, 0.015, 0.002, 5e-4, 5e-4}, Case{-2.370, -0.004, -0.0006, 5e-4, 5e-5}}) {
        const double load = c.xw / ratio;

        ChSystemSMC sys;
        auto actuator = chrono_types::make_shared<ChElectromechanicalActuator>();
        actuator->SetActuatorInitialLength(1.25);
        actuator->SetInitialLoad(load);
        sys.Add(actuator);

        auto y0 = actuator->GetInitialStates();
        ASSERT_NEAR(y0(0), c.xw, 1e-12);
        ASSERT_NEAR(y0(1), 0.0, 1e-15);
        ASSERT_NEAR(y0(2), c.xiq, c.tol_xiq);
        ASSERT_NEAR(y0(3), 1.356, 1e-15);
        ASSERT_NEAR(y0(4), c.psiq, c.tol_psiq);

        ASSERT_NEAR(actuator->GetReflectedMass(), 0.2 / (ratio * ratio), 1e-6);
        ASSERT_NEAR(actuator->GetActuatorForce(0.0), load, 1e-9 * std::abs(load));

        sys.Update(0.0);
        const auto& rhs = actuator->GetRHS();
        for (int i = 0; i < 5; i++)
            ASSERT_NEAR(rhs(i), 0.0, 1e-9) << "rate of state " << i;
    }
}

// The equilibrium for unequal inductances and a nonzero d-axis current reference, with a speed reference that differs
// from the initial motor speed: the actuator force balances the load, the d-axis current is at its reference, and
// only the speed controller state changes.
TEST(ChElectromechanicalActuator, initial_conditions_general) {
    const double load = 5e4;
    const double input = 0.3;  // normalized speed reference

    ChSystemSMC sys;
    auto actuator = chrono_types::make_shared<ChElectromechanicalActuator>();
    actuator->Motor().SetInductances(1.5e-3, 2.5e-3);
    actuator->Controller().SetCurrentReferenceD(-20);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(input));
    actuator->SetActuatorInitialLength(1.0);
    actuator->SetInitialLoad(load);
    sys.Add(actuator);
    actuator->GetInitialStates();

    ASSERT_NEAR(actuator->GetActuatorForce(0.0), load, 1e-9 * load);
    ASSERT_NEAR(actuator->GetMotorCurrents().x(), -20, 1e-12);

    sys.Update(0.0);
    const auto& rhs = actuator->GetRHS();
    double speed_ref = input * actuator->Controller().GetMaxSpeed();
    ASSERT_NEAR(rhs(0), actuator->Controller().GetSpeedGainI() * speed_ref, 1e-9);
    for (int i = 1; i < 5; i++)
        ASSERT_NEAR(rhs(i), 0.0, 1e-9) << "rate of state " << i;
}

// Access to the right-hand side and the Jacobian of the actuator dynamics
class TestElectromechanicalActuator : public ChElectromechanicalActuator {
  public:
    void RHS(double time, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) { CalculateRHS(time, y, rhs); }
    void Jac(double time, const ChVectorDynamic<>& y, ChMatrixDynamic<>& J) {
        ChVectorDynamic<> rhs(5);
        CalculateRHS(time, y, rhs);
        J.setZero(5, 5);
        CalculateJac(time, y, rhs, J);
    }
};

// The analytic Jacobian of the actuator dynamics against central differences, for unequal inductances, a nonzero
// d-axis current reference, and a moving actuator with a nonzero speed reference.
TEST(ChElectromechanicalActuator, jacobian) {
    auto actuator = chrono_types::make_shared<TestElectromechanicalActuator>();
    actuator->Motor().SetInductances(1.5e-3, 2.5e-3);
    actuator->Controller().SetCurrentReferenceD(-20);
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionConst>(0.4));
    actuator->SetActuatorLength(1.1, 0.03);

    ChVectorDynamic<> y(5);
    y << 12.0, -0.3, 0.05, 1.32, 0.09;

    ChMatrixDynamic<> J;
    actuator->Jac(0.0, y, J);

    for (int j = 0; j < 5; j++) {
        double h = 1e-6 * std::max(1.0, std::abs(y(j)));
        ChVectorDynamic<> yp = y;
        ChVectorDynamic<> ym = y;
        yp(j) += h;
        ym(j) -= h;
        ChVectorDynamic<> fp(5);
        ChVectorDynamic<> fm(5);
        actuator->RHS(0.0, yp, fp);
        actuator->RHS(0.0, ym, fm);
        for (int i = 0; i < 5; i++) {
            double fd = (fp(i) - fm(i)) / (2 * h);
            ASSERT_NEAR(J(i, j), fd, 1e-6 * std::max(1.0, std::abs(fd))) << "entry (" << i << "," << j << ")";
        }
    }
}

// An actuator lifting a slider on a vertical prismatic joint. With a zero speed reference and the initial load set to
// the weight, the slider stays in place. After a smooth step of the speed reference, the actuator speed settles at
// K_t * omega_ref, and the force on the load returns to the weight.
TEST(ChElectromechanicalActuator, lift) {
    const double mass = 2000;
    const double gravity = 9.81;
    const double input = 0.5;  // normalized speed reference after the step
    const double step = 1e-3;

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -gravity));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    auto slider = chrono_types::make_shared<ChBody>();
    slider->SetMass(mass);
    slider->SetPos(ChVector3d(0, 0, 1));
    sys.AddBody(slider);

    auto prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
    prismatic->Initialize(ground, slider, ChFrame<>(ChVector3d(0, 0, 1), QUNIT));
    sys.AddLink(prismatic);

    auto actuator = chrono_types::make_shared<ChElectromechanicalActuator>();
    actuator->SetInputFunction(chrono_types::make_shared<ChFunctionSineStep>(ChVector2d(0.5, 0), ChVector2d(0.6, input)));
    actuator->SetInitialLoad(mass * gravity);
    actuator->Connect(ground, slider, true, VNULL, VNULL);
    sys.Add(actuator);

    // Hold
    while (sys.GetChTime() < 0.5 - step / 2)
        sys.DoStepDynamics(step);
    ASSERT_NEAR(slider->GetPos().z(), 1.0, 1e-9);
    ASSERT_NEAR(actuator->GetLoadForce(), mass * gravity, 1e-6 * mass * gravity);

    // Move at constant speed
    while (sys.GetChTime() < 1.0 - step / 2)
        sys.DoStepDynamics(step);
    double speed = actuator->GetTransmissionRatio() * input * actuator->Controller().GetMaxSpeed();
    ASSERT_NEAR(actuator->GetActuatorVelocity(), speed, 1e-4 * speed);
    ASSERT_NEAR(actuator->GetLoadForce(), mass * gravity, 1e-3 * mass * gravity);
}
