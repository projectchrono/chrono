// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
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
// Tests for ChShaft and related components.
//
// =============================================================================

#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftsTorsionSpring.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"

#include "gtest/gtest.h"

using namespace chrono;

class ChShaftTest : public ::testing::TestWithParam<ChContactMethod> {
  protected:
    ChShaftTest() {
        // Create the mechanical system
        switch (GetParam()) {
            case ChContactMethod::SMC:
                system = new ChSystemSMC();
                break;
            case ChContactMethod::NSC:
                system = new ChSystemNSC();
                break;
        }
        system->SetGravityY();

        // Edit system settings
        if (GetParam() == ChContactMethod::NSC)
            system->SetSolverType(ChSolver::Type::APGD);

        if (system->GetSolver()->IsIterative())
            system->GetSolver()->AsIterative()->SetMaxIterations(150);
    }

    ~ChShaftTest() { delete system; }

    ChSystem* system;
};

// -----------------------------------------------------------------------------
// Two shafts (inertias J1 and J2, respectively) connected through a gear with
// transmission ratio r.  A constant torque T is applied to the first shaft.
//
//             A           B
//         T  ||---[ r ]---||
//
// The analytical solution is obtained from:
//    J1 * acc1 = T + Tr1
//    J2 * acc2 = Tr2
//    acc2 = r * acc1
//    Tr1 = -r * Tr2
// as
//    acc1 = T / (J1 + J2 * r^2)
//    acc2 = r * acc1
//    Tr2 = J2 * acc2
//    Tr1 = -r * Tr2
// -----------------------------------------------------------------------------
TEST_P(ChShaftTest, shaft_shaft) {
    // Parameters
    double J1 = 10;   // inertia of first shaft
    double J2 = 100;  // inertia of second shaft
    double r = -0.1;  // gear transmission ratio
    double T = 6;     // torque applied to first shaft

    // Create two 1-D shaft objects, with a constant torque applied to the first shaft.
    // By default, a ChShaft is free to rotate.
    auto shaftA = chrono_types::make_shared<ChShaft>();
    shaftA->SetInertia(J1);
    shaftA->SetAppliedLoad(T);
    system->Add(shaftA);

    auto shaftB = chrono_types::make_shared<ChShaft>();
    shaftB->SetInertia(J2);
    system->Add(shaftB);

    // Create a connection between the two shafts with a given transmission ratio.
    auto gearAB = chrono_types::make_shared<ChShaftsGear>();
    gearAB->Initialize(shaftA, shaftB);
    gearAB->SetTransmissionRatio(r);
    system->Add(gearAB);

    // Perform the simulation and verify results.
    double tol_pos = 1e-3;
    double tol_vel = 1e-4;
    double tol_acc = 1e-4;
    double tol_trq = 1e-4;

    double time_end = 0.5;
    double time_step = 1e-3;
    double time = 0;

    while (time < time_end) {
        system->DoStepDynamics(time_step);
        time += time_step;

        // Verify solution
        double acc1_an = T / (J1 + J2 * r * r);
        double acc2_an = r * acc1_an;

        double Tr2_an = J2 * acc2_an;
        double Tr1_an = -r * Tr2_an;

        double vel1_an = acc1_an * time;
        double vel2_an = acc2_an * time;

        double pos1_an = acc1_an * time * time / 2;
        double pos2_an = acc2_an * time * time / 2;

        double pos1 = shaftA->GetPos();
        double vel1 = shaftA->GetPosDt();
        double acc1 = shaftA->GetPosDt2();

        double pos2 = shaftB->GetPos();
        double vel2 = shaftB->GetPosDt();
        double acc2 = shaftB->GetPosDt2();

        double Tr1 = gearAB->GetReaction1();
        double Tr2 = gearAB->GetReaction2();

        ASSERT_NEAR(pos1, pos1_an, tol_pos);
        ASSERT_NEAR(pos2, pos2_an, tol_pos);

        ASSERT_NEAR(vel1, vel1_an, tol_vel);
        ASSERT_NEAR(vel2, vel2_an, tol_vel);

        ASSERT_NEAR(acc1, acc1_an, tol_acc);
        ASSERT_NEAR(acc2, acc2_an, tol_acc);

        ASSERT_NEAR(Tr1, Tr1_an, tol_trq);
        ASSERT_NEAR(Tr2, Tr2_an, tol_trq);
    }

    ////std::cout << "Time: " << time << "\n"
    ////          << "  shaft A rot: " << shaftA->GetPos() << "  speed: " << shaftA->GetPosDt()
    ////          << "  accel: " << shaftA->GetPosDt2() << "\n"
    ////          << "  shaft B rot: " << shaftB->GetPos() << "  speed: " << shaftB->GetPosDt()
    ////          << "  accel: " << shaftB->GetPosDt2() << "\n"
    ////          << "  torque on A side: " << gearAB->GetReaction1()
    ////          << "  torque on B side: " << gearAB->GetReaction2() << "\n\n\n";
}

// -----------------------------------------------------------------------------
// Test for shaft-body constraints: shaftA connected to bodyB.
// In this example we also add a 'torsional spring damper', shown as [ t ]
// that connects shafts A and C (C is shown as * because fixed).
// An external torque is applied to bodyB
//
//               B             A           C
//         Ta   <>---[ bs ]---||---[ t ]---*
//
// -----------------------------------------------------------------------------
TEST_P(ChShaftTest, shaft_body) {
    // Create 'A', a 1D shaft
    auto shaftA = chrono_types::make_shared<ChShaft>();
    shaftA->SetInertia(9);
    system->Add(shaftA);

    // Create 'C', a 1D shaft, fixed
    auto shaftC = chrono_types::make_shared<ChShaft>();
    shaftC->SetFixed(true);
    system->Add(shaftC);

    // Create 'B', a 3D rigid body
    auto bodyB = chrono_types::make_shared<ChBody>();
    bodyB->AddAccumulator();                                // single accumlator on this body (index = 0)
    bodyB->AccumulateTorque(0, ChVector3d(0, 0, 3), true);  // set some constant torque to body
    system->Add(bodyB);

    // Make the torsional spring-damper between shafts A and C.
    auto shaft_torsionAC = chrono_types::make_shared<ChShaftsTorsionSpring>();
    shaft_torsionAC->Initialize(shaftA, shaftC);
    shaft_torsionAC->SetTorsionalStiffness(40);
    shaft_torsionAC->SetTorsionalDamping(0);
    system->Add(shaft_torsionAC);

    // Make the shaft 'A' connected to the rotation of the 3D body 'B'.
    // We must specify the direction (in body coordinates) along which the
    // shaft will affect the body.
    auto shaftbody_connection = chrono_types::make_shared<ChShaftBodyRotation>();
    ChVector3d shaftdir(VECT_Z);
    shaftbody_connection->Initialize(shaftA, bodyB, shaftdir);
    system->Add(shaftbody_connection);

    // Perform the simulation and verify results.
    double tol_pos = 1e-3;
    double tol_vel = 1e-4;
    double tol_acc = 1e-4;
    double tol_trq = 1e-4;

    double time_end = 0.5;
    double time_step = 1e-3;
    double time = 0;

    while (time < time_end) {
        system->DoStepDynamics(time_step);
        time += time_step;
    }

    // Validate solution at t = 0.5, using the Chrono reference solution (h = 1e-3)

    double posA = 0.0345404;  // shaftA angle
    double velA = 0.126221;   // shaftA angular velocity
    double accA = 0.162343;   // shaftA angular acceleration

    double avelB = 0.126221;  // z component of bodyB angular velocity
    double aaccB = 0.162343;  // z component of bodyB angular acceleration

    double spring_trqA = -1.38162;  // spring torque on shaftA
    double spring_trqC = 1.38162;   // spring torque on shaftC

    double trqA = -2.83766;  // reaction on shaftA
    double trqB = 2.83766;   // reaction on bodyB (z component)

    ASSERT_NEAR(shaftA->GetPos(), posA, tol_pos);
    ASSERT_NEAR(shaftA->GetPosDt(), velA, tol_vel);
    ASSERT_NEAR(shaftA->GetPosDt2(), accA, tol_acc);

    ASSERT_NEAR(bodyB->GetAngVelLocal().z(), avelB, tol_acc);
    ASSERT_NEAR(bodyB->GetAngAccLocal().z(), aaccB, tol_acc);

    ASSERT_NEAR(shaft_torsionAC->GetReaction1(), spring_trqA, tol_trq);
    ASSERT_NEAR(shaft_torsionAC->GetReaction2(), spring_trqC, tol_trq);

    ASSERT_NEAR(shaftbody_connection->GetTorqueReactionOnShaft(), trqA, tol_trq);
    ASSERT_NEAR(shaftbody_connection->GetTorqueReactionOnBody().z(), trqB, tol_trq);

    ////std::cout << "Time: " << time << "\n"
    ////          << "  shaft A rot: " << shaftA->GetPos() << "  speed: " << shaftA->GetPosDt()
    ////          << "  accel: " << shaftA->GetPosDt2() << "\n"
    ////          << "  body B angular speed on z: " << bodyB->GetAngVelLocal().z() << "  accel on z: " <<
    /// bodyB->GetAngAccLocal().z() /          << "\n" /          << "  AC spring, torque on A side: " <<
    /// shaft_torsionAC->GetReaction1() /          << "  torque on C side: " <<
    /// shaft_torsionAC->GetReaction2() << "\n" /          << "  torque on shaft A: " <<
    /// shaftbody_connection->GetTorqueReactionOnShaft() << "\n" /          << "  torque on body B: " <<
    /// shaftbody_connection->GetTorqueReactionOnBody().x() << " " /          <<
    /// shaftbody_connection->GetTorqueReactionOnBody().y() << " " /          <<
    /// shaftbody_connection->GetTorqueReactionOnBody().z() << " " /          << "\n\n\n";
}

// -----------------------------------------------------------------------------
// Two shafts A and B, connected by a clutch [ c ]. Shafts starts with nonzero
// speed, and are free to rotate independently until the clutch is activated.
// After activation, the shafts decelerate until they have the same speed.
//
//       A           B
//  Ta  ||---[ c ]---||
//
// TODO: validate results
// -----------------------------------------------------------------------------
TEST_P(ChShaftTest, clutch) {
    // Create a ChShaft that starts with nonzero angular velocity
    auto shaftA = chrono_types::make_shared<ChShaft>();
    shaftA->SetInertia(0.5);
    shaftA->SetPosDt(30);
    system->Add(shaftA);

    // Create another ChShaft, with opposite initial angular velocity
    auto shaftB = chrono_types::make_shared<ChShaft>();
    shaftB->SetInertia(0.6);
    shaftB->SetPosDt(-10);
    system->Add(shaftB);

    // Create a ChShaftsClutch, that represents a simplified model
    // of a clutch between two ChShaft objects (something that limits
    // the max transmitted torque, up to slippage).
    auto clutchAB = chrono_types::make_shared<ChShaftsClutch>();
    clutchAB->Initialize(shaftA, shaftB);
    clutchAB->SetTorqueLimit(60);
    clutchAB->SetModulation(0);
    system->Add(clutchAB);

    // Perform the simulation and verify results.
    double time_end = 1.5;
    double time_step = 1e-3;
    double time = 0;

    while (time < time_end) {
        system->DoStepDynamics(time_step);
        time += time_step;

        if (time > 0.8)
            clutchAB->SetModulation(1);

        ////std::cout << "Time: " << time << "\n"
        ////          << "  shaft A rot: " << shaftA->GetPos() << "  speed: " << shaftA->GetPosDt()
        ////          << "  accel: " << shaftA->GetPosDt2() << "\n"
        ////          << "  shaft B rot: " << shaftB->GetPos() << "  speed: " << shaftB->GetPosDt()
        ////          << "  accel: " << shaftB->GetPosDt2() << "\n"
        ////          << "  torque on A side: " << clutchAB->GetReaction1()
        ////          << "  torque on B side: " << clutchAB->GetReaction2() << "\n";
    }

    ////std::cout << "Time: " << time << "\n"
    ////          << "  shaft A rot: " << shaftA->GetPos() << "  speed: " << shaftA->GetPosDt()
    ////          << "  accel: " << shaftA->GetPosDt2() << "\n"
    ////          << "  shaft B rot: " << shaftB->GetPos() << "  speed: " << shaftB->GetPosDt()
    ////          << "  accel: " << shaftB->GetPosDt2() << "\n"
    ////          << "  torque on A side: " << clutchAB->GetReaction1()
    ////          << "  torque on B side: " << clutchAB->GetReaction2() << "\n\n\n";
}

// -----------------------------------------------------------------------------
// TODO: validate results
// -----------------------------------------------------------------------------
TEST_P(ChShaftTest, shaft_shaft_shaft) {
    // Create shaft A, with applied torque
    auto shaftA = chrono_types::make_shared<ChShaft>();
    shaftA->SetInertia(0.5);
    shaftA->SetAppliedLoad(10);
    system->Add(shaftA);

    // Create shaft B
    auto shaftB = chrono_types::make_shared<ChShaft>();
    shaftB->SetInertia(0.5);
    system->Add(shaftB);

    // Create shaft C, that will be fixed (to be used as truss of epicycloidal reducer)
    auto shaftC = chrono_types::make_shared<ChShaft>();
    shaftC->SetFixed(true);
    system->Add(shaftC);

    // Create a ChShaftsPlanetary, that represents a simplified model
    // of a planetary gear between THREE ChShaft objects (ex.: a car differential)
    // An epicycloidal reducer is a special type of planetary gear.
    auto planetaryBAC = chrono_types::make_shared<ChShaftsPlanetary>();
    planetaryBAC->Initialize(shaftB, shaftA, shaftC);  // output, carrier, fixed

    // We can set the ratios of the planetary using a simplified formula, for the
    // so called 'Willis' case. Imagine we hold fixed the carrier (shaft B in epic. reducers),
    // and leave free the truss C (the outer gear with inner teeth in our reducer); which is
    // the transmission ratio t0 that we get? It is simply t0=-Za/Zc, with Z = num of teeth of gears.
    // So just use the following to set all the three ratios automatically:
    double t0 = -50.0 / 100.0;  // suppose, in the reducer, that pinion A has 50 teeth and truss has 100 inner teeth.
    planetaryBAC->SetTransmissionRatioOrdinary(t0);
    system->Add(planetaryBAC);

    // Now, let's make a shaft D, that is fixed, and used for the right side
    // of a clutch (so the clutch will act as a brake).
    auto shaftD = chrono_types::make_shared<ChShaft>();
    shaftD->SetFixed(true);
    system->Add(shaftD);

    // Make the brake. It is, in fact a clutch between shafts B and D, where
    // D is fixed as a truss, so the clutch will operate as a brake.
    auto clutchBD = chrono_types::make_shared<ChShaftsClutch>();
    clutchBD->Initialize(shaftB, shaftD);
    clutchBD->SetTorqueLimit(60);
    system->Add(clutchBD);

    // Perform the simulation and verify results.
    double time_end = 0.5;
    double time_step = 1e-3;
    double time = 0;

    while (time < time_end) {
        system->DoStepDynamics(time_step);
        time += time_step;

        ////std::cout << "Time: " << time << "\n"
        ////          << "  shaft A rot: " << shaftA->GetPos() << "  speed: " << shaftA->GetPosDt()
        ////          << "  accel: " << shaftA->GetPosDt2() << "\n"
        ////          << "  shaft B rot: " << shaftB->GetPos() << "  speed: " << shaftB->GetPosDt()
        ////          << "  accel: " << shaftB->GetPosDt2() << "\n"
        ////          << "  planetary react torques on shafts:\n"
        ////          << "     on A: " << planetaryBAC->GetReaction2()
        ////          << "     on B: " << planetaryBAC->GetReaction1()
        ////          << "     on C: " << planetaryBAC->GetTorqueReactionOn3() << "\n";
    }

    ////std::cout << "Time: " << time << "\n"
    ////          << "  shaft A rot: " << shaftA->GetPos() << "  speed: " << shaftA->GetPosDt()
    ////          << "  accel: " << shaftA->GetPosDt2() << "\n"
    ////          << "  shaft B rot: " << shaftB->GetPos() << "  speed: " << shaftB->GetPosDt()
    ////          << "  accel: " << shaftB->GetPosDt2() << "\n"
    ////          << "  planetary react torques on shafts:\n"
    ////          << "     on A: " << planetaryBAC->GetReaction2()
    ////          << "     on B: " << planetaryBAC->GetReaction1()
    ////          << "     on C: " << planetaryBAC->GetTorqueReactionOn3() << "\n\n\n";
}

// Angled gearbox corotation invariance: when two shafts and the housing body
// share a pure rigid-body angular velocity (no relative shaft speeds), the
// constraint must be identically satisfied with zero reaction torque.
//    t0 * w1 - w2 + (d2 - t0 * d1) . w_body = 0
// With w_body = (20, 0, 0), d1 = (1, 0, 0), d2 = (0, 1, 0), t0 = 0.5, and
// w1 = d1 . w_body = 20, w2 = d2 . w_body = 0, velocities remain constant.
TEST_P(ChShaftTest, gearbox_angled_corotation) {
    system->SetGravitationalAcceleration(VNULL);
    if (system->GetSolver()->IsIterative())
        system->GetSolver()->AsIterative()->SetTolerance(1e-10);
    double ratio = 0.5;
    ChVector3d w_body(20.0, 0.0, 0.0);
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetMass(1.0);
    truss->SetInertiaXX(ChVector3d(2.0, 2.0, 2.0));
    truss->SetAngVelLocal(w_body);
    system->Add(truss);
    auto shaft1 = chrono_types::make_shared<ChShaft>();
    shaft1->SetInertia(1.0);
    shaft1->SetPosDt(w_body.x());
    system->Add(shaft1);
    auto shaft2 = chrono_types::make_shared<ChShaft>();
    shaft2->SetInertia(1.0);
    shaft2->SetPosDt(w_body.y());
    system->Add(shaft2);
    ChVector3d dir1(1.0, 0.0, 0.0);
    ChVector3d dir2(0.0, 1.0, 0.0);
    auto gearbox = chrono_types::make_shared<ChShaftsGearboxAngled>();
    gearbox->Initialize(shaft1, shaft2, truss, dir1, dir2);
    gearbox->SetTransmissionRatio(ratio);
    system->Add(gearbox);
    double dt = 1e-3;
    for (int i = 0; i < 100; ++i) {
        system->DoStepDynamics(dt);
    }
    ASSERT_NEAR(shaft1->GetPosDt(), 20.0, 1e-8);
    ASSERT_NEAR(shaft2->GetPosDt(), 0.0, 1e-8);
    ASSERT_NEAR(truss->GetAngVelLocal().x(), 20.0, 1e-8);
    ASSERT_NEAR(truss->GetAngVelLocal().y(), 0.0, 1e-8);
    ASSERT_NEAR(truss->GetAngVelLocal().z(), 0.0, 1e-8);
    ASSERT_NEAR(gearbox->GetReaction1(), 0.0, 1e-8);
    ASSERT_NEAR(gearbox->GetReaction2(), 0.0, 1e-8);
    ASSERT_NEAR(gearbox->GetTorqueReactionOnBody().Length(), 0.0, 1e-8);
}

// Angled gearbox under applied input torque T1 on a free isotropic truss body,
// also verifying normalization of non-unit shaft directions passed to Initialize.
//    J1 * acc1 = T1 + t0 * L
//    J2 * acc2 = -L
//    Ib * acc_body = (d2 - t0 * d1) * L
//    t0 * acc1 - acc2 + (d2 - t0 * d1) . acc_body = 0
TEST_P(ChShaftTest, gearbox_angled_reaction) {
    system->SetGravitationalAcceleration(VNULL);
    if (system->GetSolver()->IsIterative())
        system->GetSolver()->AsIterative()->SetTolerance(1e-10);
    double J1 = 2.0;
    double J2 = 4.0;
    double Ib = 10.0;
    double ratio = 0.5;
    double T1 = 10.0;
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetMass(1.0);
    truss->SetInertiaXX(ChVector3d(Ib, Ib, Ib));
    system->Add(truss);
    auto shaft1 = chrono_types::make_shared<ChShaft>();
    shaft1->SetInertia(J1);
    shaft1->SetAppliedLoad(T1);
    system->Add(shaft1);
    auto shaft2 = chrono_types::make_shared<ChShaft>();
    shaft2->SetInertia(J2);
    system->Add(shaft2);
    ChVector3d dir1(3.0, 0.0, 0.0);
    ChVector3d dir2(0.0, 4.0, 0.0);
    auto gearbox = chrono_types::make_shared<ChShaftsGearboxAngled>();
    gearbox->Initialize(shaft1, shaft2, truss, dir1, dir2);
    gearbox->SetTransmissionRatio(ratio);
    system->Add(gearbox);
    ASSERT_NEAR(gearbox->GetShaftDirection1().x(), 1.0, 1e-12);
    ASSERT_NEAR(gearbox->GetShaftDirection1().y(), 0.0, 1e-12);
    ASSERT_NEAR(gearbox->GetShaftDirection1().z(), 0.0, 1e-12);
    ASSERT_NEAR(gearbox->GetShaftDirection2().x(), 0.0, 1e-12);
    ASSERT_NEAR(gearbox->GetShaftDirection2().y(), 1.0, 1e-12);
    ASSERT_NEAR(gearbox->GetShaftDirection2().z(), 0.0, 1e-12);
    ChVector3d d1(1.0, 0.0, 0.0);
    ChVector3d d2(0.0, 1.0, 0.0);
    double L_an = -(ratio * T1 / J1) / (ratio * ratio / J1 + 1.0 / J2 + (1.0 + ratio * ratio) / Ib);
    double Tr1_an = ratio * L_an;
    double Tr2_an = -L_an;
    ChVector3d Tbody_an = (d2 - ratio * d1) * L_an;
    double acc1_an = (T1 + Tr1_an) / J1;
    double acc2_an = Tr2_an / J2;
    ChVector3d accb_an = Tbody_an / Ib;
    double dt = 1e-3;
    for (int i = 0; i < 100; ++i) {
        system->DoStepDynamics(dt);
    }
    double tol = 1e-6;
    ASSERT_NEAR(gearbox->GetReaction1(), Tr1_an, tol);
    ASSERT_NEAR(gearbox->GetReaction2(), Tr2_an, tol);
    ASSERT_NEAR(gearbox->GetTorqueReactionOnBody().x(), Tbody_an.x(), tol);
    ASSERT_NEAR(gearbox->GetTorqueReactionOnBody().y(), Tbody_an.y(), tol);
    ASSERT_NEAR(gearbox->GetTorqueReactionOnBody().z(), Tbody_an.z(), tol);
    ASSERT_NEAR(shaft1->GetPosDt2(), acc1_an, tol);
    ASSERT_NEAR(shaft2->GetPosDt2(), acc2_an, tol);
    ASSERT_NEAR(truss->GetAngAccLocal().x(), accb_an.x(), tol);
    ASSERT_NEAR(truss->GetAngAccLocal().y(), accb_an.y(), tol);
    ASSERT_NEAR(truss->GetAngAccLocal().z(), accb_an.z(), tol);
    ChVector3d net_torque = gearbox->GetReaction1() * d1 + gearbox->GetReaction2() * d2 + gearbox->GetTorqueReactionOnBody();
    ASSERT_NEAR(net_torque.Length(), 0.0, tol);
}

INSTANTIATE_TEST_SUITE_P(Physics, ChShaftTest, ::testing::Values(ChContactMethod::NSC, ChContactMethod::SMC));
