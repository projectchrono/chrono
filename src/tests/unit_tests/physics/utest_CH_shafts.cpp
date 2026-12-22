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

#include <string>

#include "chrono/core/ChDataPath.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsFreewheel.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsGearbox.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftsTorqueConverter.h"
#include "chrono/physics/ChShaftsTorsionSpring.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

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

    double trqA = 2.83766;   // reaction on shaftA
    double trqB = -2.83766;  // reaction on bodyB (z component)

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

INSTANTIATE_TEST_SUITE_P(Physics, ChShaftTest, ::testing::Values(ChContactMethod::NSC, ChContactMethod::SMC));

// -----------------------------------------------------------------------------
// Clutches and freewheels between two shafts of unit inertia, with the VI solvers, which bound the torque of these
// couplings within each step, and with linear solvers (direct or Krylov), with which a clutch is stuck or slipping, and
// a freewheel engaged or free, for a whole step, as decided at its start, so that a change lags by one or two steps.
// -----------------------------------------------------------------------------

struct SolverCase {
    const char* name;
    ChSolver::Type solver;
    ChTimestepper::Type integrator;
};

const SolverCase solver_cases[] = {{"PSOR_EulerLinearized", ChSolver::Type::PSOR, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED},
                                   {"APGD_EulerLinearized", ChSolver::Type::APGD, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED},
                                   {"SparseLU_EulerLinearized", ChSolver::Type::SPARSE_LU, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED},
                                   {"SparseQR_EulerLinearized", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED},
                                   {"SparseLU_Euler", ChSolver::Type::SPARSE_LU, ChTimestepper::Type::EULER_IMPLICIT},
                                   {"SparseLU_HHT", ChSolver::Type::SPARSE_LU, ChTimestepper::Type::HHT},
                                   {"MINRES_HHT", ChSolver::Type::MINRES, ChTimestepper::Type::HHT}};

std::string SolverCaseName(const ::testing::TestParamInfo<SolverCase>& info) {
    return info.param.name;
}

// Two shafts of unit inertia, solved with the given solver and integrator
struct ShaftPair {
    ChSystemNSC sys;
    std::shared_ptr<ChShaft> shaft1;
    std::shared_ptr<ChShaft> shaft2;

    explicit ShaftPair(const SolverCase& c) {
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolverType(c.solver);
        sys.SetTimestepperType(c.integrator);
        if (auto vi = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys.GetSolver())) {
            vi->SetMaxIterations(200);
            vi->SetTolerance(1e-12);
        }
        if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper()))
            hht->SetStepControl(false);
        shaft1 = chrono_types::make_shared<ChShaft>();
        shaft1->SetInertia(1);
        sys.AddShaft(shaft1);
        shaft2 = chrono_types::make_shared<ChShaft>();
        shaft2->SetInertia(1);
        sys.AddShaft(shaft2);
    }

    bool Advance(double time_end) {
        while (sys.GetChTime() < time_end - 1e-9)
            if (!sys.DoStepDynamics(1e-3))
                return false;
        return true;
    }

    bool LinearSolver() { return !std::dynamic_pointer_cast<ChIterativeSolverVI>(sys.GetSolver()); }

    double RelativeRotation() const { return shaft1->GetPos() - shaft2->GetPos(); }
};

// -----------------------------------------------------------------------------
// A clutch with the torque T = 30 on the first shaft and the torque limit Tc = 10. The clutch slips and transmits Tc,
// so the shafts accelerate at T - Tc and Tc; a released clutch (modulation 0) transmits nothing.
// -----------------------------------------------------------------------------

// Two shafts of unit inertia joined by a clutch with torque limit 10
struct ClutchModel : public ShaftPair {
    std::shared_ptr<ChShaftsClutch> clutch;

    explicit ClutchModel(const SolverCase& c) : ShaftPair(c) {
        clutch = chrono_types::make_shared<ChShaftsClutch>();
        clutch->Initialize(shaft1, shaft2);
        clutch->SetTorqueLimit(10);
        sys.Add(clutch);
    }
};

class ChShaftsClutchTest : public ::testing::TestWithParam<SolverCase> {};

// A lag of up to two steps changes the speeds by less than the step size times the applied torque
const double clutch_tolerance = 1e-3 * 30;

TEST_P(ChShaftsClutchTest, slip_and_release) {
    for (double modulation : {1.0, 0.0}) {
        ClutchModel m(GetParam());
        m.shaft1->SetAppliedLoad(30);
        m.clutch->SetModulation(modulation);
        ASSERT_TRUE(m.Advance(1));
        const double transmitted = 10 * modulation;
        EXPECT_NEAR(m.shaft1->GetPosDt(), 30 - transmitted, clutch_tolerance) << "modulation " << modulation;
        EXPECT_NEAR(m.shaft2->GetPosDt(), transmitted, clutch_tolerance) << "modulation " << modulation;
        EXPECT_NEAR(m.clutch->GetReaction1(), -transmitted, 1e-6) << "modulation " << modulation;
        EXPECT_EQ(m.clutch->IsSlipping(), m.LinearSolver()) << "modulation " << modulation;
    }
}

TEST_P(ChShaftsClutchTest, reengagement) {
    // The drive stops at 0.5 s, when the shafts turn at 10 and 5. The clutch torque then brings them to the common
    // speed 7.5 (at 0.75 s), after which the clutch stays stuck and transmits nothing.
    ClutchModel m(GetParam());
    m.shaft1->SetAppliedLoad(30);
    ASSERT_TRUE(m.Advance(0.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 10, clutch_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 5, clutch_tolerance);
    m.shaft1->SetAppliedLoad(0);
    ASSERT_TRUE(m.Advance(1));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 7.5, clutch_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 7.5, clutch_tolerance);
    EXPECT_NEAR(m.shaft1->GetPosDt() - m.shaft2->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(m.clutch->GetReaction1(), 0, 1e-6);
    EXPECT_FALSE(m.clutch->IsSlipping());
}

TEST_P(ChShaftsClutchTest, brake) {
    // A brake (shaft 2 fixed) stops a shaft that starts at speed 5, at 0.5 s, and then holds it
    ClutchModel m(GetParam());
    m.shaft2->SetFixed(true);
    m.shaft1->SetPosDt(5);
    ASSERT_TRUE(m.Advance(0.25));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 2.5, clutch_tolerance);
    EXPECT_NEAR(m.clutch->GetReaction1(), -10, 1e-6);
    EXPECT_EQ(m.clutch->IsSlipping(), m.LinearSolver());
    ASSERT_TRUE(m.Advance(1));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(m.clutch->GetReaction1(), 0, 1e-6);
    EXPECT_FALSE(m.clutch->IsSlipping());
}

TEST_P(ChShaftsClutchTest, alternating_load) {
    // A brake (shaft 2 fixed) with the small torque limit 1 cannot hold shaft 1, which starts at the speed 0.5, against
    // the load 10 -+ 1000, alternating from step to step. Shaft 1 slips: its speed alternates by about 1 from step to
    // step and changes sign in the first 0.05 s, where the load, not the brake, reverses the slip. The mean of two
    // successive speeds starts at 0.5 - 0.49 and grows at 10 per second, less the brake torque once the speed keeps its
    // sign: it reaches 0.01 + 10 - 0.95 = 9.06 at 1 s.
    ClutchModel m(GetParam());
    m.shaft2->SetFixed(true);
    m.clutch->SetTorqueLimit(1);
    m.shaft1->SetPosDt(0.5);
    double speed = 0.5;
    double mean = 0;
    for (int i = 0; i < 1000; i++) {
        m.shaft1->SetAppliedLoad(i % 2 == 0 ? 10 - 1000 : 10 + 1000);
        ASSERT_TRUE(m.sys.DoStepDynamics(1e-3));
        mean = 0.5 * (speed + m.shaft1->GetPosDt());
        speed = m.shaft1->GetPosDt();
    }
    EXPECT_NEAR(mean, 0.01 + 10 - 0.95, 0.1);
    EXPECT_EQ(m.clutch->IsSlipping(), m.LinearSolver());
}

TEST_P(ChShaftsClutchTest, checkpoint_restart) {
    // A restart from a checkpoint taken while the clutch slips repeats the run (to roundoff, with iterative solvers)
    const std::string out_dir = GetChronoTestOutputPath() + "/ch_shafts/";
    ASSERT_TRUE(CreateOutputDirectory(out_dir));
    const std::string file = out_dir + "clutch_" + GetParam().name + ".txt";
    ClutchModel run(GetParam());
    run.shaft1->SetAppliedLoad(30);
    ASSERT_TRUE(run.Advance(0.3));
    {
        ChCheckpointASCII cp(ChCheckpoint::Type::SYSTEM);
        cp.Save(&run.sys);
        cp.WriteFile(file);
    }
    ASSERT_TRUE(run.Advance(0.6));
    EXPECT_NEAR(run.shaft1->GetPosDt() - run.shaft2->GetPosDt(), 6, clutch_tolerance);  // still slipping

    ClutchModel restart(GetParam());
    restart.shaft1->SetAppliedLoad(30);
    {
        ChCheckpointASCII cp(ChCheckpoint::Type::SYSTEM);
        cp.ReadFile(file);
        cp.Load(&restart.sys);
    }
    ASSERT_TRUE(restart.Advance(0.6));
    EXPECT_NEAR(restart.shaft1->GetPosDt(), run.shaft1->GetPosDt(), 1e-10);
    EXPECT_NEAR(restart.shaft2->GetPosDt(), run.shaft2->GetPosDt(), 1e-10);
    EXPECT_NEAR(restart.clutch->GetReaction1(), run.clutch->GetReaction1(), 1e-10);
    EXPECT_EQ(restart.clutch->IsSlipping(), run.clutch->IsSlipping());
}

TEST_P(ChShaftsClutchTest, redundant) {
    // Three stuck clutches over-constrain two shafts: one between them and one from each to a fixed shaft, like a
    // locked differential with both brakes of its axle. They hold the torque 5 on shaft 1, and the shafts stay at rest.
    ClutchModel m(GetParam());
    if (!m.LinearSolver())
        GTEST_SKIP() << "the VI solvers converge slowly when couplings over-constrain the shafts";
    auto ground = chrono_types::make_shared<ChShaft>();
    ground->SetFixed(true);
    m.sys.AddShaft(ground);
    auto brake1 = chrono_types::make_shared<ChShaftsClutch>();
    brake1->Initialize(m.shaft1, ground);
    brake1->SetTorqueLimit(10);
    m.sys.Add(brake1);
    auto brake2 = chrono_types::make_shared<ChShaftsClutch>();
    brake2->Initialize(m.shaft2, ground);
    brake2->SetTorqueLimit(10);
    m.sys.Add(brake2);
    m.shaft1->SetAppliedLoad(5);
    ASSERT_TRUE(m.Advance(1));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(m.clutch->GetReaction1() + brake1->GetReaction1(), -5, 1e-6);
    EXPECT_FALSE(m.clutch->IsSlipping());
    EXPECT_FALSE(brake1->IsSlipping());
    EXPECT_FALSE(brake2->IsSlipping());
}

INSTANTIATE_TEST_SUITE_P(Physics, ChShaftsClutchTest, ::testing::ValuesIn(solver_cases), SolverCaseName);

// -----------------------------------------------------------------------------
// A freewheel, free forward unless set otherwise: shaft 1 turns freely forward relative to shaft 2, and drives it when
// it would turn backward relative to it. With the torque 30 on shaft 1 until 0.5 s and -30 after, shaft 1 runs free
// (speed 15 at 0.5 s), slows down, and drives shaft 2 once it would turn backward relative to it: at 1.0 s in jamming
// mode, and in ratcheting mode (24 teeth) only after turning back to the last tooth passed, 0.170 rad behind, at
// 1.1065 s. The two shafts then turn together, at -7.5 at 1.5 s.
// -----------------------------------------------------------------------------

// Two shafts of unit inertia joined by a freewheel, in jamming mode or in ratcheting mode with 24 teeth
struct FreewheelModel : public ShaftPair {
    std::shared_ptr<ChShaftsFreewheel> freewheel;

    FreewheelModel(const SolverCase& c, bool jamming, bool free_forward = true) : ShaftPair(c) {
        freewheel = chrono_types::make_shared<ChShaftsFreewheel>();
        if (jamming)
            freewheel->SetJammingMode();
        else
            freewheel->SetRatchetingModeTeeth(24);
        if (!free_forward)
            freewheel->SetFreeBackward();  // before the initialization, which must keep it
        freewheel->Initialize(shaft1, shaft2);
        sys.Add(freewheel);
    }

    // Advance with the torque T on shaft 1 until 0.5 s and -T after
    bool Drive(double torque, double time_end) {
        while (sys.GetChTime() < time_end - 1e-9) {
            shaft1->SetAppliedLoad(sys.GetChTime() < 0.5 - 1e-9 ? torque : -torque);
            if (!sys.DoStepDynamics(1e-3))
                return false;
        }
        return true;
    }
};

class ChShaftsFreewheelTest : public ::testing::TestWithParam<SolverCase> {};

// A lag of up to two steps changes the speeds by up to two steps of the applied torque
const double freewheel_tolerance = 3 * 1e-3 * 30;

// Angle between two teeth of the ratcheting freewheel
const double tooth_step = CH_2PI / 24;

TEST_P(ChShaftsFreewheelTest, jamming) {
    FreewheelModel m(GetParam(), true);
    ASSERT_TRUE(m.Drive(30, 0.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 15, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 0, 1e-6);
    EXPECT_FALSE(m.freewheel->IsEngaged());
    ASSERT_TRUE(m.Drive(30, 1.05));
    EXPECT_NEAR(m.shaft1->GetPosDt(), -0.75, freewheel_tolerance);
    EXPECT_NEAR(m.shaft1->GetPosDt() - m.shaft2->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 15, freewheel_tolerance);
    EXPECT_EQ(m.freewheel->IsEngaged(), m.LinearSolver());
    const double held = m.RelativeRotation();
    ASSERT_TRUE(m.Drive(30, 1.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.RelativeRotation(), held, 1e-6);
}

TEST_P(ChShaftsFreewheelTest, ratcheting) {
    FreewheelModel m(GetParam(), false);
    ASSERT_TRUE(m.Drive(30, 0.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 15, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 0, 1e-6);
    EXPECT_FALSE(m.freewheel->IsEngaged());
    ASSERT_TRUE(m.Drive(30, 1.05));  // turning back to the last tooth passed
    EXPECT_NEAR(m.shaft1->GetPosDt(), -1.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 0, 1e-6);
    EXPECT_FALSE(m.freewheel->IsEngaged());
    ASSERT_TRUE(m.Drive(30, 1.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 15, freewheel_tolerance);
    EXPECT_NEAR(m.RelativeRotation(), 28 * tooth_step, 1e-6);  // held at the last tooth passed
    EXPECT_NEAR(m.freewheel->GetConstraintViolation(), 0, 1e-6);
    EXPECT_EQ(m.freewheel->IsEngaged(), m.LinearSolver());
}

TEST_P(ChShaftsFreewheelTest, release) {
    // Engaged from the start by the torque -30 on shaft 1, so that both shafts turn at -7.5 at 0.5 s, and released by
    // the torque 60, with which shaft 1 runs forward on its own while shaft 2 keeps its speed
    FreewheelModel m(GetParam(), true);
    m.shaft1->SetAppliedLoad(-30);
    ASSERT_TRUE(m.Advance(0.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 15, freewheel_tolerance);
    EXPECT_EQ(m.freewheel->IsEngaged(), m.LinearSolver());
    m.shaft1->SetAppliedLoad(60);
    ASSERT_TRUE(m.Advance(1));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 22.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), -7.5, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 0, 1e-6);
    EXPECT_FALSE(m.freewheel->IsEngaged());
}

TEST_P(ChShaftsFreewheelTest, free_backward) {
    // The ratcheting test mirrored: free backward, with the torque -30 until 0.5 s and 30 after
    FreewheelModel m(GetParam(), false, false);
    ASSERT_TRUE(m.Drive(-30, 0.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), -15, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 0, 1e-6);
    ASSERT_TRUE(m.Drive(-30, 1.05));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 1.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), 0, 1e-6);
    ASSERT_TRUE(m.Drive(-30, 1.5));
    EXPECT_NEAR(m.shaft1->GetPosDt(), 7.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 7.5, freewheel_tolerance);
    EXPECT_NEAR(m.freewheel->GetReaction1(), -15, freewheel_tolerance);
    EXPECT_NEAR(m.RelativeRotation(), -28 * tooth_step, 1e-6);
    EXPECT_EQ(m.freewheel->IsEngaged(), m.LinearSolver());
}

TEST_P(ChShaftsFreewheelTest, initial_rotation) {
    // Shafts that start with a relative rotation behind the tooth at 0 stay where they are: the ratchet starts from the
    // relative rotation of the shafts when the simulation starts
    FreewheelModel m(GetParam(), false);
    m.shaft1->SetPos(-1);
    ASSERT_TRUE(m.Advance(0.5));
    EXPECT_NEAR(m.RelativeRotation(), -1, 1e-9);
    EXPECT_NEAR(m.shaft1->GetPosDt(), 0, 1e-9);
    EXPECT_NEAR(m.shaft2->GetPosDt(), 0, 1e-9);
}

TEST_P(ChShaftsFreewheelTest, violation) {
    // The violation is the distance past the last tooth passed, here after shaft 1 is moved back by hand
    FreewheelModel m(GetParam(), false);
    m.shaft1->SetPos(1);  // the last tooth passed is then the third one, at 3 x 2 pi / 24 = 0.785
    ASSERT_TRUE(m.Advance(1e-3));
    EXPECT_NEAR(m.freewheel->GetConstraintViolation(), 0, 1e-12);
    m.shaft1->SetPos(0.5);
    EXPECT_NEAR(m.freewheel->GetConstraintViolation(), 0.5 - 3 * tooth_step, 1e-12);
}

TEST_P(ChShaftsFreewheelTest, checkpoint_restart) {
    // A restart from a checkpoint taken while shaft 1 turns back to the last tooth passed repeats the run
    const std::string out_dir = GetChronoTestOutputPath() + "/ch_shafts/";
    ASSERT_TRUE(CreateOutputDirectory(out_dir));
    const std::string file = out_dir + "freewheel_" + GetParam().name + ".txt";
    FreewheelModel run(GetParam(), false);
    ASSERT_TRUE(run.Drive(30, 1.05));
    {
        ChCheckpointASCII cp(ChCheckpoint::Type::SYSTEM);
        cp.Save(&run.sys);
        cp.WriteFile(file);
    }
    ASSERT_TRUE(run.Drive(30, 1.5));

    FreewheelModel restart(GetParam(), false);
    {
        ChCheckpointASCII cp(ChCheckpoint::Type::SYSTEM);
        cp.ReadFile(file);
        cp.Load(&restart.sys);
    }
    ASSERT_TRUE(restart.Drive(30, 1.5));
    EXPECT_NEAR(restart.shaft1->GetPosDt(), run.shaft1->GetPosDt(), 1e-10);
    EXPECT_NEAR(restart.shaft2->GetPosDt(), run.shaft2->GetPosDt(), 1e-10);
    EXPECT_NEAR(restart.RelativeRotation(), run.RelativeRotation(), 1e-10);
    EXPECT_NEAR(restart.freewheel->GetReaction1(), run.freewheel->GetReaction1(), 1e-10);
    EXPECT_EQ(restart.freewheel->IsEngaged(), run.freewheel->IsEngaged());
}

TEST_P(ChShaftsFreewheelTest, redundant) {
    // An engaged freewheel and a stuck clutch between the same shafts over-constrain them. The torque -5 on shaft 1,
    // which engages the freewheel, turns both shafts together.
    FreewheelModel m(GetParam(), true);
    if (!m.LinearSolver())
        GTEST_SKIP() << "the VI solvers converge slowly when couplings over-constrain the shafts";
    auto clutch = chrono_types::make_shared<ChShaftsClutch>();
    clutch->Initialize(m.shaft1, m.shaft2);
    clutch->SetTorqueLimit(10);
    m.sys.Add(clutch);
    m.shaft1->SetAppliedLoad(-5);
    ASSERT_TRUE(m.Advance(1));
    EXPECT_NEAR(m.shaft1->GetPosDt(), -2.5, freewheel_tolerance);
    EXPECT_NEAR(m.shaft1->GetPosDt() - m.shaft2->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(m.freewheel->GetReaction1() + clutch->GetReaction1(), 2.5, 1e-6);
    EXPECT_EQ(m.freewheel->IsEngaged(), m.LinearSolver());
    EXPECT_FALSE(clutch->IsSlipping());
}

INSTANTIATE_TEST_SUITE_P(Physics, ChShaftsFreewheelTest, ::testing::ValuesIn(solver_cases), SolverCaseName);

// -----------------------------------------------------------------------------
// Constraints imposed at velocity level only: gearboxes with a body as truss, shaft-body couplings, and gears, planetary
// gears and speed motors that do not track the phase or the angle. A step of any integrator, and the velocity level of
// the assembly, remove an error of the constrained speeds: those that solve for the new velocities impose the speed
// relations on them, and those that iterate on increments drive the residuals of the speed relations to zero.
// -----------------------------------------------------------------------------

const SolverCase speed_cases[] = {{"SparseQR_EulerLinearized", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED},
                                  {"SparseQR_EulerProjected", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT_PROJECTED},
                                  {"SparseQR_Euler", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::EULER_IMPLICIT},
                                  {"SparseQR_Trapezoidal", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::TRAPEZOIDAL},
                                  {"SparseQR_TrapezoidalLinearized", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::TRAPEZOIDAL_LINEARIZED},
                                  {"SparseQR_Newmark", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::NEWMARK},
                                  {"SparseQR_HHT", ChSolver::Type::SPARSE_QR, ChTimestepper::Type::HHT}};

// Shafts of unit inertia joined to each other, and to a free body that spins and moves, by all the constraints imposed
// at velocity level only, with initial speeds that violate every speed relation
struct SpeedConstraintModel {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> body;
    std::shared_ptr<ChShaft> gearbox_in, gearbox_out;    // gearbox with ratio 0.24, on the body about z
    std::shared_ptr<ChShaft> angled_in, angled_out;      // angled gearbox with ratio 2, on the body about x and y
    std::shared_ptr<ChShaft> rotation_shaft;             // rotation of the body about rotation_dir
    std::shared_ptr<ChShaft> translation_shaft;          // speed of a point of the body along translation_dir
    std::shared_ptr<ChShaft> gear_in, gear_out;          // gear with ratio 3
    std::shared_ptr<ChShaft> carrier, planet1, planet2;  // differential: w_carrier = (w_planet1 + w_planet2) / 2
    std::shared_ptr<ChShaft> motor_out, motor_in;        // speed motor with speed 3
    ChVector3d gearbox_dir = VECT_Z;
    ChVector3d angled_dir1 = VECT_X;
    ChVector3d angled_dir2 = VECT_Y;
    ChVector3d rotation_dir = ChVector3d(0, 0.6, 0.8);
    ChVector3d translation_dir = VECT_X;
    ChVector3d translation_pos = ChVector3d(0.2, 0.1, -0.3);

    std::shared_ptr<ChShaft> AddShaft(double speed) {
        auto shaft = chrono_types::make_shared<ChShaft>();
        shaft->SetInertia(1);
        shaft->SetPosDt(speed);
        sys.AddShaft(shaft);
        return shaft;
    }

    explicit SpeedConstraintModel(const SolverCase& c) {
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolverType(c.solver);
        sys.SetTimestepperType(c.integrator);
        if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper()))
            hht->SetStepControl(false);

        body = chrono_types::make_shared<ChBody>();
        body->SetMass(2);
        body->SetInertiaXX(ChVector3d(1, 2, 3));
        body->SetRot(QuatFromAngleZ(CH_PI / 6));
        body->SetPosDt(ChVector3d(1, 2, 0));
        body->SetAngVelLocal(ChVector3d(0.5, -0.3, 0.8));
        sys.AddBody(body);

        gearbox_in = AddShaft(10);
        gearbox_out = AddShaft(0);
        auto gearbox = chrono_types::make_shared<ChShaftsGearbox>();
        gearbox->Initialize(gearbox_in, gearbox_out, body, gearbox_dir);
        gearbox->SetTransmissionRatio(0.24);
        sys.Add(gearbox);

        angled_in = AddShaft(3);
        angled_out = AddShaft(-1);
        auto angled = chrono_types::make_shared<ChShaftsGearboxAngled>();
        angled->Initialize(angled_in, angled_out, body, angled_dir1, angled_dir2);
        angled->SetTransmissionRatio(2);
        sys.Add(angled);

        rotation_shaft = AddShaft(4);
        auto rotation = chrono_types::make_shared<ChShaftBodyRotation>();
        rotation->Initialize(rotation_shaft, body, rotation_dir);
        sys.Add(rotation);

        translation_shaft = AddShaft(0);
        auto translation = chrono_types::make_shared<ChShaftBodyTranslation>();
        translation->Initialize(translation_shaft, body, translation_dir, translation_pos);
        sys.Add(translation);

        gear_in = AddShaft(1);
        gear_out = AddShaft(0);
        auto gear = chrono_types::make_shared<ChShaftsGear>();
        gear->Initialize(gear_in, gear_out);
        gear->SetTransmissionRatio(3);
        gear->AvoidPhaseDrift(false);
        sys.Add(gear);

        carrier = AddShaft(1);
        planet1 = AddShaft(4);
        planet2 = AddShaft(0);
        auto planetary = chrono_types::make_shared<ChShaftsPlanetary>();
        planetary->Initialize(carrier, planet1, planet2);
        planetary->SetTransmissionRatios(1, -0.5, -0.5);
        planetary->AvoidPhaseDrift(false);
        sys.Add(planetary);

        motor_out = AddShaft(0);
        motor_in = AddShaft(0);
        auto motor = chrono_types::make_shared<ChShaftsMotorSpeed>();
        motor->Initialize(motor_out, motor_in);
        motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionConst>(3));
        motor->AvoidDrift(false);
        sys.Add(motor);
    }

    // Residuals of the speed relations, as the left-hand sides of the constraint equations
    std::vector<double> SpeedResiduals() const {
        ChVector3d w = body->GetAngVelLocal();
        ChVector3d v = body->GetPosDt();
        return {0.24 * gearbox_in->GetPosDt() - gearbox_out->GetPosDt() + 0.76 * Vdot(gearbox_dir, w),
                2 * angled_in->GetPosDt() - angled_out->GetPosDt() + Vdot(angled_dir2 - 2 * angled_dir1, w),
                Vdot(Vnorm(rotation_dir), w) - rotation_shaft->GetPosDt(),
                Vdot(body->TransformDirectionLocalToParent(translation_dir), v) + Vdot(Vcross(translation_pos, translation_dir), w) - translation_shaft->GetPosDt(),
                3 * gear_in->GetPosDt() - gear_out->GetPosDt(),
                carrier->GetPosDt() - 0.5 * planet1->GetPosDt() - 0.5 * planet2->GetPosDt(),
                motor_out->GetPosDt() - motor_in->GetPosDt() - 3};
    }

    // Residuals of the speed relations differentiated in time, as the left-hand sides of the acceleration-level
    // constraint equations; for the point of the body, d/dt (R d) = R (w x d) with the angular velocity w in the body frame
    std::vector<double> AccelerationResiduals() const {
        ChVector3d w = body->GetAngVelLocal();
        ChVector3d wdt = body->GetAngAccLocal();
        ChVector3d v = body->GetPosDt();
        ChVector3d vdt = body->GetPosDt2();
        return {0.24 * gearbox_in->GetPosDt2() - gearbox_out->GetPosDt2() + 0.76 * Vdot(gearbox_dir, wdt),
                2 * angled_in->GetPosDt2() - angled_out->GetPosDt2() + Vdot(angled_dir2 - 2 * angled_dir1, wdt),
                Vdot(Vnorm(rotation_dir), wdt) - rotation_shaft->GetPosDt2(),
                Vdot(body->TransformDirectionLocalToParent(Vcross(w, translation_dir)), v) + Vdot(body->TransformDirectionLocalToParent(translation_dir), vdt) +
                    Vdot(Vcross(translation_pos, translation_dir), wdt) - translation_shaft->GetPosDt2(),
                3 * gear_in->GetPosDt2() - gear_out->GetPosDt2(),
                carrier->GetPosDt2() - 0.5 * planet1->GetPosDt2() - 0.5 * planet2->GetPosDt2(),
                motor_out->GetPosDt2() - motor_in->GetPosDt2()};
    }
};

class ChShaftsSpeedConstraintTest : public ::testing::TestWithParam<SolverCase> {};

TEST_P(ChShaftsSpeedConstraintTest, speed_errors) {
    SpeedConstraintModel m(GetParam());
    for (double res : m.SpeedResiduals())
        ASSERT_GT(std::abs(res), 0.1);

    // The integrators that solve one linear system per step take the Jacobians at the start of the step (or at a
    // predicted state), so the relation of the point of the body (index 3), whose Jacobian turns with the body, holds to
    // first order in the step size
    auto type = GetParam().integrator;
    bool linearized =
        type == ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED || type == ChTimestepper::Type::EULER_IMPLICIT_PROJECTED || type == ChTimestepper::Type::TRAPEZOIDAL_LINEARIZED;
    auto tolerance = [&](size_t i) { return i == 3 && linearized ? 2e-3 : 1e-6; };

    // One step removes the errors, and the speed relations hold while the body spins and moves
    ASSERT_TRUE(m.sys.DoStepDynamics(1e-3));
    auto res1 = m.SpeedResiduals();
    for (size_t i = 0; i < res1.size(); i++)
        EXPECT_NEAR(res1[i], 0, tolerance(i)) << "after one step, relation " << i;

    while (m.sys.GetChTime() < 0.2 - 1e-9)
        ASSERT_TRUE(m.sys.DoStepDynamics(1e-3));
    auto res2 = m.SpeedResiduals();
    for (size_t i = 0; i < res2.size(); i++)
        EXPECT_NEAR(res2[i], 0, tolerance(i)) << "at 0.2 s, relation " << i;
}

TEST_P(ChShaftsSpeedConstraintTest, overwritten_speed) {
    // An input shaft driven by the torque T = 500 through a gearbox with ratio t = 0.24 on a fixed truss, with the speed
    // of the output shaft set to zero before every step, as by a shaft transmission on a driveline that keeps it still.
    // Through the stopped output shaft, the gearbox holds the input shaft: in each step of size h, the input shaft
    // reaches the speed h T / (J t^2) = 8.681, with J = 0.5 the inertia of each shaft, at which the gearbox passes the
    // torque T / t = 2083.3 to the output shaft.
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolverType(GetParam().solver);
    sys.SetTimestepperType(GetParam().integrator);
    if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper()))
        hht->SetStepControl(false);
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetFixed(true);
    sys.AddBody(truss);
    auto input = chrono_types::make_shared<ChShaft>();
    input->SetInertia(0.5);
    input->SetAppliedLoad(500);
    sys.AddShaft(input);
    auto output = chrono_types::make_shared<ChShaft>();
    output->SetInertia(0.5);
    sys.AddShaft(output);
    auto gearbox = chrono_types::make_shared<ChShaftsGearbox>();
    ChVector3d dir = VECT_X;
    gearbox->Initialize(input, output, truss, dir);
    gearbox->SetTransmissionRatio(0.24);
    sys.Add(gearbox);

    const double step = 5e-4;
    while (sys.GetChTime() < 0.3 - 1e-9) {
        output->SetPosDt(0);
        ASSERT_TRUE(sys.DoStepDynamics(step));
    }
    EXPECT_NEAR(0.24 * input->GetPosDt() - output->GetPosDt(), 0, 1e-6);
    EXPECT_NEAR(input->GetPosDt(), step * 500 / (0.5 * 0.24 * 0.24), 1e-2 * 8.681);
    EXPECT_NEAR(gearbox->GetReaction2(), 500 / 0.24, 1e-2 * 2083.3);
}

INSTANTIATE_TEST_SUITE_P(Physics, ChShaftsSpeedConstraintTest, ::testing::ValuesIn(speed_cases), SolverCaseName);

TEST(ChShaftsSpeedConstraint, assembly) {
    // The velocity level of the assembly removes the errors of the constrained speeds, and its acceleration level
    // satisfies the speed relations differentiated in time, including the term of the point of the body that turns
    // with it
    SpeedConstraintModel m(speed_cases[0]);
    ASSERT_EQ(m.sys.DoAssembly(AssemblyAnalysis::Level::VELOCITY | AssemblyAnalysis::Level::ACCELERATION), AssemblyAnalysis::ExitFlag::SUCCESS);
    auto res = m.SpeedResiduals();
    for (size_t i = 0; i < res.size(); i++)
        EXPECT_NEAR(res[i], 0, 1e-10) << "speed relation " << i;
    auto acc = m.AccelerationResiduals();
    for (size_t i = 0; i < acc.size(); i++)
        EXPECT_NEAR(acc[i], 0, 1e-6) << "acceleration relation " << i;
}

// -----------------------------------------------------------------------------
// Torque converter with the maps of the HMMWV automatic transmission, whose capacity factor stays finite at the speed
// ratio 1. The impeller (inertia 0.5) drives the turbine (inertia 0.3); the stator is fixed. A converter transmits no
// torque without slip, so its torques change sign continuously at the speed ratio 1, where the power flow reverses.
// -----------------------------------------------------------------------------

struct ConverterModel {
    ChSystemNSC sys;
    std::shared_ptr<ChShaft> impeller;
    std::shared_ptr<ChShaft> turbine;
    std::shared_ptr<ChShaftsTorqueConverter> converter;

    explicit ConverterModel(ChTimestepper::Type type) {
        sys.SetSolverType(ChSolver::Type::SPARSE_LU);
        sys.SetTimestepperType(type);
        if (auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper())) {
            integrator->SetStepControl(false);
            integrator->SetMaxIters(50);
            integrator->SetAbsTolerances(1e-4, 1e2);
        }

        impeller = chrono_types::make_shared<ChShaft>();
        impeller->SetInertia(0.5);
        sys.AddShaft(impeller);
        turbine = chrono_types::make_shared<ChShaft>();
        turbine->SetInertia(0.3);
        sys.AddShaft(turbine);
        auto stator = chrono_types::make_shared<ChShaft>();
        stator->SetFixed(true);
        sys.AddShaft(stator);

        auto capacity = chrono_types::make_shared<ChFunctionInterp>();
        capacity->AddPoint(0.00, 15);
        capacity->AddPoint(0.25, 15);
        capacity->AddPoint(0.50, 15);
        capacity->AddPoint(0.75, 16);
        capacity->AddPoint(0.90, 18);
        capacity->AddPoint(1.00, 35);
        auto ratio = chrono_types::make_shared<ChFunctionInterp>();
        ratio->AddPoint(0.00, 2.00);
        ratio->AddPoint(0.25, 1.80);
        ratio->AddPoint(0.50, 1.50);
        ratio->AddPoint(0.75, 1.15);
        ratio->AddPoint(1.00, 1.00);

        converter = chrono_types::make_shared<ChShaftsTorqueConverter>();
        converter->Initialize(impeller, turbine, stator);
        converter->SetCurveCapacityFactor(capacity);
        converter->SetCurveTorqueRatio(ratio);
        sys.Add(converter);
    }

    // Torques of the converter on the impeller and on the turbine at the given speeds
    std::pair<double, double> Torques(double impeller_speed, double turbine_speed) {
        impeller->SetPosDt(impeller_speed);
        turbine->SetPosDt(turbine_speed);
        converter->Update(0, UpdateFlags::UPDATE_ALL);
        return {converter->GetTorqueReactionOnInput(), converter->GetTorqueReactionOnOutput()};
    }
};

TEST(ChShaftsTorqueConverter, continuous_at_coupling) {
    // Away from the speed ratio 1, the torques follow the maps: at the speed ratio 0.5, the torque on the impeller is
    // -(100 / 15)^2, and the torque on the turbine 1.5 times its opposite
    ConverterModel m(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto half = m.Torques(100, 50);
    EXPECT_NEAR(half.first, -std::pow(100.0 / 15, 2), 1e-9);
    EXPECT_NEAR(half.second, 1.5 * std::pow(100.0 / 15, 2), 1e-9);

    // Just below and just above the speed ratio 1, the torques vanish
    auto below = m.Torques(100, 100 * (1 - 1e-6));
    auto above = m.Torques(100, 100 * (1 + 1e-6));
    EXPECT_NEAR(below.first, 0, 1e-3);
    EXPECT_NEAR(below.second, 0, 1e-3);
    EXPECT_NEAR(above.first, 0, 1e-3);
    EXPECT_NEAR(above.second, 0, 1e-3);
}

class ChShaftsTorqueConverterTest : public ::testing::TestWithParam<ChTimestepper::Type> {};

TEST_P(ChShaftsTorqueConverterTest, unloaded_turbine) {
    // The impeller, driven by the torque 100, starts at the speed 100 and the turbine at rest. Once the turbine has
    // caught up, both accelerate at 100 / (0.5 + 0.3) = 125, the turbine slightly slower than the impeller, which
    // transmits it the torque 0.3 * 125 = 37.5. The Newton iterations of the implicit integrators converge at every step.
    ConverterModel m(GetParam());
    m.impeller->SetAppliedLoad(100);
    m.impeller->SetPosDt(100);
    double speed = 0;
    for (int i = 0; i < 3000; i++) {
        if (i == 2900)
            speed = m.turbine->GetPosDt();
        ASSERT_TRUE(m.sys.DoStepDynamics(1e-3));
    }
    EXPECT_NEAR((m.turbine->GetPosDt() - speed) / 0.1, 125, 0.5);
    EXPECT_NEAR(m.converter->GetTorqueReactionOnOutput(), 37.5, 0.5);
    EXPECT_GT(m.converter->GetSpeedRatio(), 0.98);
    EXPECT_LT(m.converter->GetSpeedRatio(), 1);
    if (auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(m.sys.GetTimestepper()))
        EXPECT_EQ(integrator->GetNumTerminated(), 0u);
}

static std::string ConverterCaseName(const ::testing::TestParamInfo<ChTimestepper::Type>& info) {
    return ChTimestepper::GetTypeAsString(info.param);
}

INSTANTIATE_TEST_SUITE_P(Physics,
                         ChShaftsTorqueConverterTest,
                         ::testing::Values(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, ChTimestepper::Type::EULER_IMPLICIT, ChTimestepper::Type::HHT),
                         ConverterCaseName);
