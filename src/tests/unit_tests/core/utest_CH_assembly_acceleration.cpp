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
// Authors: Dan Negrut
// =============================================================================
//
// Tests for DoAssembly at the ACCELERATION level: the acceleration and reaction it
// reports must be the constrained ones, including the quadratic-velocity term.
//
// A point mass on a ChLinkDistance (pendulum, pivot at the origin, length L) has
// the closed-form constrained acceleration
//     a = g - (g . phat + |v|^2 / L) phat
// and constraint force on the bob  F = -m (g . phat + |v|^2 / L) phat  (toward the
// pivot), where phat is the unit vector from pivot to bob and v is the (tangential)
// velocity. The |v|^2 / L term is what a velocity-increment "acceleration" omits
// (issue #846), so the tests run at several angular speeds; omega = 0 is the case
// that always passed. The quadratic-velocity term is obtained by finite
// differences of the velocity residual Cq v + Ct over 1e-6 time units; its roundoff
// is about 1e-9 |v|. The tests run at L = 1 and L = 100, with the Barzilai-Borwein
// iterative solver and with a direct sparse solver.
//
// The finite differences use only states ahead of the current one, so that the
// accelerations are those with which the motion continues, also if the command of a
// motor starts at the current time. They must be as accurate at large times as at
// t = 0. In a kinematic analysis, they are taken over a fraction of the time step, so
// that the accelerations do not depend on the time unit of the model.
//
// Requested without the VELOCITY level, the ACCELERATION level keeps the positions and
// velocities and solves the acceleration-level equations at the current state. Without
// unilateral constraints, it does so also after the VELOCITY level, so the residual of
// the linear solver is not amplified. With unilateral constraints, the accelerations
// come from a linearized step over the internal step dt = 1e-6, which decides the
// active set at velocity level and amplifies the velocity residual by 1/dt.
//
// The VELOCITY level projects the velocities onto the velocity-level constraints. It
// keeps a consistent velocity, does not turn a position-level constraint violation
// into a velocity, leaves alone the states that items keep at velocity level without
// a constraint on them (the integrated angle of a speed motor, the states of an ODE
// item), and keeps a unilateral constraint inactive while it is open.
//
// The accuracy check of DoAssembly compares each acceleration-level constraint residual
// with the terms of its own equation. Its estimate must be the same for a model built in
// meters and in millimeters, and it must stay at roundoff level for exact solves of rows
// that carry no load (a pendulum at rest with a generic orientation, and an FEA beam,
// whose node masses come from KRM blocks), also if other parts of the model are loaded.
// Accelerations that are not finite must be reported as inaccurate.
//
// DoAssembly also reports the relative residuals of the position- and velocity-level
// constraints at the state it leaves. They must be at roundoff level for a consistent
// state, report a state that the ACCELERATION level keeps although it violates the
// constraints, and be the same in meters and in millimeters. The size of the model that
// scales the position residual includes the bounding boxes of the physics items other
// than bodies, links and meshes, and the residual of a fix reads its offset over that
// size, or its misalignment in radians, divided by the number of its bodies that move.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionConstAcc.h"
#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/functions/ChFunctionPoly23.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChExternalDynamicsODE.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChAssemblyAnalysis.h"

#ifdef CHRONO_FEA
    #include "chrono/fea/ChBeamSectionCableANCF.h"
    #include "chrono/fea/ChBeamSectionEuler.h"
    #include "chrono/fea/ChBuilderBeam.h"
    #include "chrono/fea/ChLinkNodeNode.h"
    #include "chrono/fea/ChMesh.h"
#endif

using namespace chrono;

namespace {

const double G = 9.81;
const double M = 1.0;
const double theta = 35.0 * 3.14159265358979323846 / 180.0;

struct Pendulum {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> bob;
    std::shared_ptr<ChLinkDistance> link;
    ChVector3d phat;  // pivot -> bob
    double L;
    double omega;

    Pendulum(double omega_, double L_, ChSolver::Type solver) : L(L_), omega(omega_) {
        sys.SetGravitationalAcceleration(ChVector3d(0, -G, 0));
        if (solver != ChSolver::Type::PSOR)
            sys.SetSolverType(solver);

        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);

        bob = chrono_types::make_shared<ChBody>();
        bob->SetMass(M);
        bob->SetInertiaXX(ChVector3d(1e-2, 1e-2, 1e-2));
        phat = ChVector3d(std::sin(theta), -std::cos(theta), 0);
        ChVector3d that(std::cos(theta), std::sin(theta), 0);  // tangent
        bob->SetPos(phat * L);
        bob->SetPosDt(that * (omega * L));
        sys.Add(bob);

        link = chrono_types::make_shared<ChLinkDistance>();
        link->Initialize(ground, bob, false, ChVector3d(0, 0, 0), phat * L, true);
        sys.AddLink(link);
    }

    // Closed form at the bob velocity v, of which only the part normal to the rod (the tangential velocity) enters.
    double Lambda(const ChVector3d& v) const {
        ChVector3d vt = v - phat * Vdot(v, phat);
        return Vdot(ChVector3d(0, -G, 0), phat) + vt.Length2() / L;
    }
    ChVector3d ExactAcc(const ChVector3d& v) const { return ChVector3d(0, -G, 0) - phat * Lambda(v); }
    ChVector3d ExactForceOnBob(const ChVector3d& v) const { return phat * (-M * Lambda(v)); }

    // Reaction on the bob (body 2 of the link) in the absolute frame.
    ChVector3d ReactionOnBobAbs() const { return link->GetFrame2Abs().TransformDirectionLocalToParent(link->GetReaction2().force); }
};

struct PendulumResult {
    double acc_err;         // |a_chrono - a_exact|
    double acc_err_radial;  // (a_chrono - a_exact) . phat
    double react_err;       // |F_chrono - F_exact| (vectors, absolute frame)
    double angacc;          // |alpha| (must stay ~0: the constraint force acts at the COM)
    double vel_drift;       // |v_after - v_before|
};

PendulumResult RunPendulum(double omega, double L, ChSolver::Type solver, int action) {
    Pendulum p(omega, L, solver);
    ChVector3d v_before = p.bob->GetPosDt();

    auto flag = p.sys.DoAssembly(action);
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);

    // Compare with the closed form at the published velocity (the velocity level keeps the consistent initial velocity,
    // see vel_drift).
    ChVector3d v_after = p.bob->GetPosDt();
    ChVector3d d = p.bob->GetPosDt2() - p.ExactAcc(v_after);
    PendulumResult r;
    r.acc_err = d.Length();
    r.acc_err_radial = Vdot(d, p.phat);
    r.react_err = (p.ReactionOnBobAbs() - p.ExactForceOnBob(v_after)).Length();
    r.angacc = p.bob->GetAngAccParent().Length();
    r.vel_drift = (v_after - v_before).Length();
    return r;
}

// Minimal integrable whose solver fails on the acceleration-level solve (the second call to
// StateSolveCorrection) and records whether accelerations were nevertheless published.
class FailingIntegrable : public ChIntegrableIIorder {
  public:
    int num_solves = 0;
    bool acc_scattered = false;
    virtual unsigned int GetNumCoordsPosLevel() override { return 1; }
    virtual unsigned int GetNumCoordsVelLevel() override { return 1; }
    virtual void StateGather(ChState& x, ChStateDelta& v, double& T) override {
        x(0) = 0;
        v(0) = 0;
        T = 0;
    }
    virtual void StateScatter(const ChState& x, const ChStateDelta& v, const double T, UpdateFlags update_flags) override {}
    virtual void StateScatterAcceleration(const ChStateDelta& a) override { acc_scattered = true; }
    virtual void LoadResidual_F(ChVectorDynamic<>& R, const double c) override {}
    virtual void LoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) override {}
    virtual void LoadConstraint_C(ChVectorDynamic<>& Qc, const double c, const double c_vel, const bool do_clamp = false, const double mclam = 1e30) override {}
    virtual void LoadConstraint_Ct(ChVectorDynamic<>& Qc, const double c, const double c_vel) override {}
    virtual bool StateSolveCorrection(ChStateDelta& Dv,
                                      ChVectorDynamic<>& L,
                                      const ChVectorDynamic<>& R,
                                      const ChVectorDynamic<>& Qc,
                                      const double c_a,
                                      const double c_v,
                                      const double c_x,
                                      const ChState& x,
                                      const ChStateDelta& v,
                                      const double T,
                                      bool force_state_scatter,
                                      UpdateFlags update_flags,
                                      bool call_setup,
                                      bool call_analyze) override {
        num_solves++;
        Dv.setConstant(0.0);
        return num_solves < 2;  // velocity-level step succeeds, acceleration-level step fails
    }
};

// One-degree-of-freedom particle of mass m under a velocity-dependent force F = f0 - b v (so dF/dv = -b
// is nonzero), solving its own linear system exactly with whatever factors it is given. The published
// acceleration must equal F(v)/m at the published velocity, which only holds if the acceleration-level
// solve carries no dF/dv or dF/dx factors (they belong to an integration step, not to an evaluation of
// the acceleration at the current state).
class DampedParticle : public ChIntegrableIIorder {
  public:
    double m = 2.0, b = 3.0, f0 = 5.0;
    double x = 0, v = 1.5, a = 0, T = 0;
    bool a_published = false;
    virtual unsigned int GetNumCoordsPosLevel() override { return 1; }
    virtual unsigned int GetNumCoordsVelLevel() override { return 1; }
    virtual void StateGather(ChState& xs, ChStateDelta& vs, double& Ts) override {
        xs(0) = x;
        vs(0) = v;
        Ts = T;
    }
    virtual void StateScatter(const ChState& xs, const ChStateDelta& vs, const double Ts, UpdateFlags update_flags) override {
        x = xs(0);
        v = vs(0);
        T = Ts;
    }
    virtual void StateScatterAcceleration(const ChStateDelta& as) override {
        a = as(0);
        a_published = true;
    }
    virtual void LoadResidual_F(ChVectorDynamic<>& R, const double c) override { R(0) += c * (f0 - b * v); }
    virtual void LoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) override { R(0) += c * m * w(0); }
    virtual void LoadConstraint_C(ChVectorDynamic<>& Qc, const double c, const double c_vel, const bool do_clamp = false, const double mclam = 1e30) override {}
    virtual void LoadConstraint_Ct(ChVectorDynamic<>& Qc, const double c, const double c_vel) override {}
    virtual bool StateSolveCorrection(ChStateDelta& Dv,
                                      ChVectorDynamic<>& L,
                                      const ChVectorDynamic<>& R,
                                      const ChVectorDynamic<>& Qc,
                                      const double c_a,
                                      const double c_v,
                                      const double c_x,
                                      const ChState& xs,
                                      const ChStateDelta& vs,
                                      const double Ts,
                                      bool force_state_scatter,
                                      UpdateFlags update_flags,
                                      bool call_setup,
                                      bool call_analyze) override {
        Dv(0) = R(0) / (c_a * m + c_v * (-b));  // [c_a M + c_v dF/dv + c_x dF/dx] Dv = R, with dF/dx = 0
        return true;
    }
};

}  // namespace

TEST(AssemblyAnalysis, acceleration_level_includes_quadratic_velocity_term) {
    // The old velocity-increment path was off by omega^2 L along the rod (up to 9 m/s^2 at L = 1). The velocity level
    // keeps the consistent initial velocity.
    for (double L : {1.0, 100.0}) {
        for (ChSolver::Type solver : {ChSolver::Type::BARZILAIBORWEIN, ChSolver::Type::SPARSE_QR}) {
            const double tol = 1e-6;  // the solver residual is not amplified (see file header)
            for (double omega : {0.0, 1.0, 2.0, 3.0}) {
                PendulumResult r = RunPendulum(omega, L, solver, AssemblyAnalysis::Level::FULL);
                std::cout << "L = " << L << "  solver = " << (solver == ChSolver::Type::SPARSE_QR ? "SPARSE_QR" : "BB       ") << "  omega = " << omega
                          << "  |a err| = " << r.acc_err << "  radial = " << r.acc_err_radial << "  |F err| = " << r.react_err << "  |alpha| = " << r.angacc
                          << "  |v drift| = " << r.vel_drift << std::endl;
                EXPECT_LT(r.vel_drift, 1e-10) << "L = " << L << " omega = " << omega;
                EXPECT_LT(r.acc_err, tol) << "L = " << L << " omega = " << omega;
                EXPECT_LT(r.react_err, tol) << "L = " << L << " omega = " << omega;
                EXPECT_LT(r.angacc, 1e-9) << "L = " << L << " omega = " << omega;
            }
        }
    }
}

TEST(AssemblyAnalysis, acceleration_only_action_keeps_velocity) {
    // Level::ACCELERATION alone computes the acceleration and reaction at the current state and keeps the velocity.
    const double tol = 1e-6;  // the solver residual is not amplified (see file header)
    for (double L : {1.0, 100.0}) {
        for (ChSolver::Type solver : {ChSolver::Type::BARZILAIBORWEIN, ChSolver::Type::SPARSE_QR}) {
            for (double omega : {0.0, 1.0, 2.0, 3.0}) {
                PendulumResult r = RunPendulum(omega, L, solver, AssemblyAnalysis::Level::ACCELERATION);
                std::cout << "ACCELERATION only: L = " << L << "  solver = " << (solver == ChSolver::Type::SPARSE_QR ? "SPARSE_QR" : "BB       ") << "  omega = " << omega
                          << "  |a err| = " << r.acc_err << "  |F err| = " << r.react_err << "  |alpha| = " << r.angacc << "  |v drift| = " << r.vel_drift << std::endl;
                EXPECT_EQ(r.vel_drift, 0.0) << "L = " << L << " omega = " << omega;
                EXPECT_LT(r.acc_err, tol) << "L = " << L << " omega = " << omega;
                EXPECT_LT(r.react_err, tol) << "L = " << L << " omega = " << omega;
                EXPECT_LT(r.angacc, 1e-9) << "L = " << L << " omega = " << omega;
            }
        }
    }
}

TEST(AssemblyAnalysis, acceleration_only_action_keeps_an_inconsistent_state) {
    // The bob is off the circle (the distance constraint is violated) and its velocity has a radial component (so the
    // velocity-level constraint is violated too). Level::ACCELERATION alone keeps both and returns the acceleration that
    // satisfies the acceleration-level constraint equation at this state. With d the actual distance from the pivot and
    // v_t the tangential velocity, a = g - (g . phat + |v_t|^2 / d) phat and F = -m (g . phat + |v_t|^2 / d) phat.
    Pendulum p(0.0, 1.0, ChSolver::Type::SPARSE_QR);
    const ChVector3d that(std::cos(theta), std::sin(theta), 0);
    const double d = 1.001;
    const double vt = 2.0;
    const ChVector3d pos = p.phat * d;
    const ChVector3d vel = that * vt + p.phat * 0.5;
    p.bob->SetPos(pos);
    p.bob->SetPosDt(vel);

    auto flag = p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
    EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::SUCCESS);

    const double lambda = Vdot(ChVector3d(0, -G, 0), p.phat) + vt * vt / d;
    const ChVector3d a_exact = ChVector3d(0, -G, 0) - p.phat * lambda;
    const ChVector3d F_exact = p.phat * (-M * lambda);
    std::cout << "inconsistent state: |a err| = " << (p.bob->GetPosDt2() - a_exact).Length() << "  |F err| = " << (p.ReactionOnBobAbs() - F_exact).Length() << std::endl;
    EXPECT_EQ((p.bob->GetPos() - pos).Length(), 0.0);
    EXPECT_EQ((p.bob->GetPosDt() - vel).Length(), 0.0);
    EXPECT_LT((p.bob->GetPosDt2() - a_exact).Length(), 1e-6);
    EXPECT_LT((p.ReactionOnBobAbs() - F_exact).Length(), 1e-6);
}

TEST(AssemblyAnalysis, acceleration_only_action_refuses_unilateral_constraints) {
    // An open unilateral constraint would act as closed in the acceleration-level equations, so DoAssembly() does not
    // perform the analysis without the velocity level on a system with unilateral constraints, and leaves the state alone.
    Pendulum p(2.0, 1.0, ChSolver::Type::BARZILAIBORWEIN);
    p.link->SetMode(ChLinkDistance::Mode::UNILATERAL_MAXDISTANCE);
    const ChVector3d pos = p.bob->GetPos();
    const ChVector3d vel = p.bob->GetPosDt();
    const int acc = AssemblyAnalysis::Level::ACCELERATION;
    for (int action : {acc, AssemblyAnalysis::Level::POSITION | acc}) {
        auto flag = p.sys.DoAssembly(action);
        EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::UNSUPPORTED_UNILATERAL) << "action = " << action;
        EXPECT_EQ((p.bob->GetPos() - pos).Length(), 0.0) << "action = " << action;
        EXPECT_EQ((p.bob->GetPosDt() - vel).Length(), 0.0) << "action = " << action;
    }
}

TEST(AssemblyAnalysis, acceleration_follows_speed_motor_command) {
    // A rotor driven by a ChLinkMotorRotationSpeed with speed w(t) = w0 + k t, spinning at w(t0) at time t0. The command
    // enters the constraint only through Ct, so the angular acceleration k comes from the time derivative of the
    // velocity residual, with and without the velocity level. The motor torque is then Izz k. With the angle-drift
    // avoidance of the motor (the default), the angle constraint uses the integrated angle, kept in the velocity of the
    // motor's internal variable, which the velocity level must leave alone: advancing it by w dt without the rotor would
    // violate the angle constraint by w dt and give an angular acceleration of about w/dt.
    const double w0 = 2.0;
    const double k = 0.5;
    const double t0 = 0.3;
    const double Izz = 3.0;
    const double tol = 1e-6;
    struct Case {
        int action;
        bool avoid_drift;
    };
    for (Case c : {Case{AssemblyAnalysis::Level::ACCELERATION, true}, Case{AssemblyAnalysis::Level::ACCELERATION, false}, Case{AssemblyAnalysis::Level::FULL, true},
                   Case{AssemblyAnalysis::Level::FULL, false}}) {
        const int action = c.action;
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        auto rotor = chrono_types::make_shared<ChBody>();
        rotor->SetMass(2.0);
        rotor->SetInertiaXX(ChVector3d(1.0, 2.0, Izz));
        sys.Add(rotor);
        auto motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
        motor->Initialize(rotor, ground, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
        motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionRamp>(w0, k));
        motor->AvoidAngleDrift(c.avoid_drift);
        sys.AddLink(motor);
        sys.SetChTime(t0);
        rotor->SetAngVelParent(ChVector3d(0, 0, w0 + k * t0));

        auto flag = sys.DoAssembly(action);
        std::cout << "speed motor, avoid drift = " << c.avoid_drift << ", action = " << action << ": alpha = " << rotor->GetAngAccParent()
                  << "  torque = " << motor->GetMotorTorque() << std::endl;
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED) << "action = " << action << " avoid drift = " << c.avoid_drift;
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE) << "action = " << action << " avoid drift = " << c.avoid_drift;
        EXPECT_LT((rotor->GetAngAccParent() - ChVector3d(0, 0, k)).Length(), tol) << "action = " << action << " avoid drift = " << c.avoid_drift;
        EXPECT_LT(rotor->GetPosDt2().Length(), 1e-9) << "action = " << action << " avoid drift = " << c.avoid_drift;
        EXPECT_NEAR(motor->GetMotorTorque(), Izz * k, tol) << "action = " << action << " avoid drift = " << c.avoid_drift;
    }
}

TEST(AssemblyAnalysis, velocity_level_projects_the_velocities) {
    // The bob is off the circle (the distance constraint is violated by 1e-3) and its velocity has a radial component.
    // The velocity level alone keeps the position and removes the radial component, the smallest velocity change in the
    // metric of the mass matrix that satisfies the velocity-level constraint. The position-level violation must not
    // become a velocity (C/dt would be 1e3 here).
    Pendulum p(0.0, 1.0, ChSolver::Type::SPARSE_QR);
    const ChVector3d that(std::cos(theta), std::sin(theta), 0);
    const ChVector3d pos = p.phat * 1.001;
    const ChVector3d vel_t = that * 2.0;
    p.bob->SetPos(pos);
    p.bob->SetPosDt(vel_t + p.phat * 0.5);

    auto flag = p.sys.DoAssembly(AssemblyAnalysis::Level::VELOCITY);
    std::cout << "velocity level with a position error: |v - v_t| = " << (p.bob->GetPosDt() - vel_t).Length() << std::endl;
    EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::SUCCESS);
    EXPECT_EQ((p.bob->GetPos() - pos).Length(), 0.0);
    EXPECT_LT((p.bob->GetPosDt() - vel_t).Length(), 1e-12);
    EXPECT_LT(p.bob->GetAngVelParent().Length(), 1e-12);
}

namespace {

// First-order ODE item y' = 2, y(0) = 1, whose state is kept in the velocity part of the system state.
class ConstantRateODE : public ChExternalDynamicsODE {
  public:
    virtual ConstantRateODE* Clone() const override { return new ConstantRateODE(*this); }
    virtual unsigned int GetNumStates() const override { return 1; }

  private:
    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override { y0(0) = 1.0; }
    virtual void CalculateRHS(double time, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) override { rhs(0) = 2.0; }
};

}  // namespace

TEST(AssemblyAnalysis, velocity_level_keeps_states_without_constraints) {
    // The full assembly must leave the state of an ODE item alone (a dynamics step would advance it by dt times its
    // rate). The pendulum gives the levels constraints to satisfy.
    Pendulum p(2.0, 1.0, ChSolver::Type::SPARSE_QR);
    auto ode = chrono_types::make_shared<ConstantRateODE>();
    p.sys.Add(ode);

    auto flag = p.sys.DoAssembly(AssemblyAnalysis::Level::FULL);
    std::cout << "ODE item: y - y0 = " << ode->GetStates()(0) - 1.0 << std::endl;
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
    EXPECT_NEAR(ode->GetStates()(0), 1.0, 1e-12);
}

TEST(AssemblyAnalysis, velocity_level_unilateral_constraint) {
    // A rope (ChLinkDistance in UNILATERAL_MAXDISTANCE mode) keeps the bob at most L = 1 from the pivot. The velocity
    // level alone, with the bob inside the circle (slack rope), on it (taut), and beyond it (the constraint violated by
    // 1e-3), and with a tangential velocity plus an outward or inward radial component. A slack rope stays inactive,
    // and a taut or overstretched one only stops the outward motion, keeping the tangential velocity: the violation
    // must not become a velocity (C/dt would be 1e3 beyond the circle).
    const ChVector3d that(std::cos(theta), std::sin(theta), 0);
    struct Case {
        double d;      // distance of the bob from the pivot
        double v_out;  // outward radial velocity
        bool stopped;  // whether the rope stops the radial motion
    };
    for (Case c : {Case{0.9, 0.5, false}, Case{1.0, 0.5, true}, Case{1.0, -0.5, false}, Case{1.001, 0.0, false}, Case{1.001, 0.5, true}}) {
        Pendulum p(0.0, 1.0, ChSolver::Type::BARZILAIBORWEIN);
        p.link->SetMode(ChLinkDistance::Mode::UNILATERAL_MAXDISTANCE);
        const ChVector3d vel = that * 2.0 + p.phat * c.v_out;
        p.bob->SetPos(p.phat * c.d);
        p.bob->SetPosDt(vel);

        auto flag = p.sys.DoAssembly(AssemblyAnalysis::Level::VELOCITY);
        const ChVector3d expected = c.stopped ? that * 2.0 : vel;
        std::cout << "rope, d = " << c.d << "  v_out = " << c.v_out << ": |v - expected| = " << (p.bob->GetPosDt() - expected).Length() << std::endl;
        EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::SUCCESS) << "d = " << c.d << " v_out = " << c.v_out;
        EXPECT_LT((p.bob->GetPosDt() - expected).Length(), 1e-8) << "d = " << c.d << " v_out = " << c.v_out;
    }
}

TEST(AssemblyAnalysis, full_assembly_with_unilateral_constraint) {
    // With a unilateral constraint, the full assembly decides at velocity level whether it acts. A taut rope
    // (ChLinkDistance in UNILATERAL_MAXDISTANCE mode, the bob at distance L = 1 and moving on the circle) gives the
    // acceleration and the reaction of the bilateral pendulum, while a slack one (the bob at 0.9) leaves the bob in free
    // fall, without reaction.
    for (double d : {1.0, 0.9}) {
        Pendulum p(2.0, 1.0, ChSolver::Type::BARZILAIBORWEIN);
        p.link->SetMode(ChLinkDistance::Mode::UNILATERAL_MAXDISTANCE);
        p.bob->SetPos(p.phat * d);

        auto flag = p.sys.DoAssembly(AssemblyAnalysis::Level::FULL);
        const ChVector3d v = p.bob->GetPosDt();
        const ChVector3d a_exact = d == 1.0 ? p.ExactAcc(v) : ChVector3d(0, -G, 0);
        const ChVector3d F_exact = d == 1.0 ? p.ExactForceOnBob(v) : ChVector3d(0, 0, 0);
        std::cout << "full assembly, rope at d = " << d << ": |a err| = " << (p.bob->GetPosDt2() - a_exact).Length() << "  |F err| = " << (p.ReactionOnBobAbs() - F_exact).Length()
                  << std::endl;
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED) << "d = " << d;
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE) << "d = " << d;
        EXPECT_LT((p.bob->GetPosDt2() - a_exact).Length(), 1e-6) << "d = " << d;
        EXPECT_LT((p.ReactionOnBobAbs() - F_exact).Length(), 1e-6) << "d = " << d;
    }
}

TEST(AssemblyAnalysis, free_body_gets_gravity_and_no_reactions) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, -G, 0));
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(M);
    body->SetInertiaXX(ChVector3d(1e-2, 1e-2, 1e-2));
    body->SetPos(ChVector3d(0.3, 0.2, 0.1));
    body->SetPosDt(ChVector3d(1, 2, 3));
    sys.Add(body);

    auto flag = sys.DoAssembly(AssemblyAnalysis::Level::FULL);
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
    EXPECT_EQ(sys.GetNumConstraints(), 0u);
    EXPECT_LT((body->GetPosDt2() - ChVector3d(0, -G, 0)).Length(), 1e-9);
    EXPECT_LT(body->GetAngAccParent().Length(), 1e-9);
}

TEST(AssemblyAnalysis, frame_kinematics_keeps_the_requested_step_and_consistent_accelerations) {
    // DoFrameKinematics() advances time by the system step after each DoAssembly(FULL); the assembly
    // must not leave its internal 1e-6 step behind in the system.
    Pendulum p(2.0, 1.0, ChSolver::Type::BARZILAIBORWEIN);
    auto flag = p.sys.DoFrameKinematics(0.002, 0.001);
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
    EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
    EXPECT_DOUBLE_EQ(p.sys.GetStep(), 0.001);
    EXPECT_NEAR(p.sys.GetChTime(), 0.002, 1e-9);
    EXPECT_LT((p.bob->GetPosDt2() - p.ExactAcc(p.bob->GetPosDt())).Length(), 1e-3);
}

TEST(AssemblyAnalysis, frame_kinematics_ends_assembled_at_frame_time) {
    // A body driven by a ChLinkMotorRotationAngle with angle(t) = t. After DoFrameKinematics(), the
    // configuration must correspond to the frame end time, not to the start of the last step (issue #851).
    // The second frame ends with a shortened last step.
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.Add(ground);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(ChVector3d(1, 0, 0));
    sys.Add(body);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    motor->Initialize(body, ground, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
    motor->SetAngleFunction(chrono_types::make_shared<ChFunctionRamp>(0, 1));
    sys.AddLink(motor);

    for (double frame_time : {0.5, 1.05}) {
        auto flag = sys.DoFrameKinematics(frame_time, 0.1);
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
        EXPECT_NEAR(sys.GetChTime(), frame_time, 1e-12);
        EXPECT_NEAR(motor->GetMotorAngle(), frame_time, 1e-9);
        EXPECT_LT((body->GetPos() - ChVector3d(std::cos(frame_time), std::sin(frame_time), 0)).Length(), 1e-9);
        EXPECT_NEAR(body->GetAngVelParent().z(), 1.0, 1e-6);
    }
}

TEST(AssemblyAnalysis, velocity_dependent_force_acceleration_is_F_over_m) {
    DampedParticle p;
    ChAssemblyAnalysis analysis(p);
    auto flag = analysis.AssemblyAnalysis(AssemblyAnalysis::Level::VELOCITY | AssemblyAnalysis::Level::ACCELERATION, 1e-6);
    EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::SUCCESS);
    EXPECT_TRUE(p.a_published);
    double a_exact = (p.f0 - p.b * p.v) / p.m;  // at the published velocity
    std::cout << "damped particle: a = " << p.a << "  exact F(v)/m = " << a_exact << std::endl;
    EXPECT_NEAR(p.a, a_exact, 1e-8);
}

TEST(AssemblyAnalysis, motor_driven_body_matches_prescribed_motion) {
    // A body whose center of mass sits at radius r from a motor axis (z through the origin), driven by a
    // ChLinkMotorRotationAngle with a time-dependent angle whose first and second derivatives are both
    // nonzero at the assembly time. The rheonomic constraint exercises the Ct part of the velocity level
    // and the time part of the quadratic-velocity term. Exact: angular velocity thetad and angular
    // acceleration thetadd about z; a_COM = alpha x r_vec - thetad^2 r_vec. Gravity off to isolate it.
    //
    // Six coupled constraints (revolute lock + angle). The body starts at rest while the motor prescribes a
    // nonzero speed, so the velocity level must change the velocities, which the default PSOR settings do
    // only to a residual of about 1e-2 here. Without unilateral constraints, the accelerations come directly
    // from the acceleration-level equations at the projected state, so this residual is not amplified (as a
    // velocity increment over the internal step of 1e-6, it would give an acceleration error of about 1e4).
    // PSOR still leaves an acceleration error of about 0.2, which DoAssembly() must report as
    // ACCELERATION_INACCURATE, unless the tolerance of that check is raised (its estimate is about 4e-4 here,
    // as the wrong solution also inflates the terms it is compared with). The accuracy assertions use the
    // direct sparse solver and the Barzilai-Borwein solver.
    const double r = 0.8;
    const double pi = 3.14159265358979323846;
    struct Case {
        ChSolver::Type solver;
        double acc_tol;  // tolerance of the acceleration accuracy check (0: default)
    };
    for (Case c : {Case{ChSolver::Type::SPARSE_QR, 0}, Case{ChSolver::Type::BARZILAIBORWEIN, 0}, Case{ChSolver::Type::PSOR, 0},
                   Case{ChSolver::Type::PSOR, 1e30}}) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        if (c.solver != ChSolver::Type::PSOR)
            sys.SetSolverType(c.solver);
        EXPECT_DOUBLE_EQ(sys.GetAssemblyAccelerationTolerance(), 1e-4);
        if (c.acc_tol > 0)
            sys.SetAssemblyAccelerationTolerance(c.acc_tol);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(1.5);
        body->SetInertiaXX(ChVector3d(0.1, 0.1, 0.1));
        body->SetPos(ChVector3d(r, 0, 0));
        sys.Add(body);
        auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        motor->Initialize(body, ground, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
        // angle(t) = shift + A sin(2 pi f t + pi/4) with shift = -A sin(pi/4): angle(0) = 0, angle'(0) != 0, angle''(0) != 0
        auto fun = chrono_types::make_shared<ChFunctionSine>(0.3, 2.0, pi / 4, -0.3 * std::sin(pi / 4));
        motor->SetAngleFunction(fun);
        sys.AddLink(motor);
        ASSERT_NEAR(fun->GetVal(0.0), 0.0, 1e-12);
        const double thd = fun->GetDer(0.0);
        const double thdd = fun->GetDer2(0.0);

        auto flag = sys.DoAssembly(AssemblyAnalysis::Level::FULL);
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);

        ChVector3d rvec = body->GetPos();
        ChVector3d w_exact(0, 0, thd), al_exact(0, 0, thdd);
        ChVector3d v_exact = Vcross(w_exact, rvec);
        ChVector3d a_exact = Vcross(al_exact, rvec) + Vcross(w_exact, Vcross(w_exact, rvec));
        double v_err = (body->GetPosDt() - v_exact).Length();
        double a_err = (body->GetPosDt2() - a_exact).Length();
        const char* name = c.solver == ChSolver::Type::SPARSE_QR ? "SPARSE_QR" : (c.solver == ChSolver::Type::PSOR ? "PSOR     " : "BB       ");
        std::cout << "motor, solver = " << name << "  thd = " << thd << " thdd = " << thdd << "  w.z = " << body->GetAngVelParent().z()
                  << "  alpha.z = " << body->GetAngAccParent().z() << "  |v err| = " << v_err << "  |a err| = " << a_err
                  << "  check estimate = " << sys.GetAssemblyAccelerationError() << std::endl;
        if (c.solver == ChSolver::Type::PSOR) {
            // inaccurate accelerations, reported unless the check is effectively disabled, but not amplified
            if (c.acc_tol > 0)
                EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
            else
                EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
            EXPECT_LT(a_err, 1.0);
            continue;
        }
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
        EXPECT_LT(sys.GetAssemblyAccelerationError(), 1e-9);
        EXPECT_LT((rvec - ChVector3d(r, 0, 0)).Length(), 1e-9);  // position-level assembly left the consistent configuration alone
        EXPECT_LT(v_err, 1e-6);
        EXPECT_LT((body->GetAngVelParent() - w_exact).Length(), 1e-6);
        EXPECT_LT(a_err, 1e-6);
        EXPECT_LT((body->GetAngAccParent() - al_exact).Length(), 1e-6);
    }
}

namespace {

// A rotor at the origin driven about z by an angle motor or, if 'speed' is true, by a speed motor, without gravity.
struct DrivenRotor {
    static constexpr double Izz = 3.0;
    ChSystemNSC sys;
    std::shared_ptr<ChBody> rotor;
    std::shared_ptr<ChLinkMotorRotation> motor;

    DrivenRotor(std::shared_ptr<ChFunction> command, bool speed = false) {
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        rotor = chrono_types::make_shared<ChBody>();
        rotor->SetInertiaXX(ChVector3d(1.0, 2.0, Izz));
        sys.Add(rotor);
        if (speed)
            motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
        else
            motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        motor->Initialize(rotor, ground, ChFrame<>());
        motor->SetMotorFunction(command);
        sys.AddLink(motor);
    }
};

// Setpoint that follows sin(5 t)
class SineSetpoint : public ChFunctionSetpointCallback {
  public:
    virtual SineSetpoint* Clone() const override { return new SineSetpoint(*this); }
    virtual double SetpointCallback(double t) override { return std::sin(5 * t); }
};

}  // namespace

TEST(AssemblyAnalysis, acceleration_at_the_start_of_a_prescribed_motion) {
    // Commands that start at t = 0 from rest with an acceleration, and are constant or not defined before. At t = 0, the
    // angular acceleration is the one after the start, and the motor torque is Izz times it.
    struct Case {
        std::string name;
        std::shared_ptr<ChFunction> command;
        bool speed;
        double alpha;
    };
    const std::vector<Case> cases = {
        {"ChFunctionConstAcc", chrono_types::make_shared<ChFunctionConstAcc>(1.0, 0.5, 0.5, 1.0), false, 4.0},
        {"ChFunctionPoly23", chrono_types::make_shared<ChFunctionPoly23>(1.0, 0.0, 1.0), false, 6.0},
        {"not defined for t < 0", chrono_types::make_shared<ChFunctionLambda>([](double t) { return t * t + std::pow(t, 4.5); }), false, 2.0},
        {"speed from t = 0", chrono_types::make_shared<ChFunctionLambda>([](double t) { return t < 0 ? 0.0 : 3 * t; }), true, 3.0},
    };
    for (const auto& c : cases) {
        for (int action : {(int)AssemblyAnalysis::Level::ACCELERATION, (int)AssemblyAnalysis::Level::FULL}) {
            DrivenRotor model(c.command, c.speed);
            auto flag = model.sys.DoAssembly(action);
            const double alpha = model.rotor->GetAngAccParent().z();
            std::cout << "start of a motion, " << c.name << ", action = " << action << ": alpha = " << alpha << " (exact " << c.alpha
                      << "), torque = " << model.motor->GetMotorTorque() << std::endl;
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED) << c.name;
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE) << c.name;
            EXPECT_NEAR(alpha, c.alpha, 1e-7) << c.name;
            EXPECT_NEAR(model.motor->GetMotorTorque(), DrivenRotor::Izz * c.alpha, 1e-6) << c.name;
        }
    }
}

TEST(AssemblyAnalysis, acceleration_far_from_time_zero) {
    // The same motion at different times T. The spacing of the representable numbers at T = 1e8 is 1.5e-8, more than 1% of
    // the interval of 1e-6 over which the motor command is differenced.
    const double w = 2.0;
    const double alpha = 5.0;
    for (double T : {0.0, 1e4, 1e6, 1e8}) {
        DrivenRotor model(chrono_types::make_shared<ChFunctionLambda>([=](double t) { return w * (t - T) + alpha * (t - T) * (t - T) / 2; }));
        model.sys.SetChTime(T);
        model.rotor->SetAngVelParent(ChVector3d(0, 0, w));
        model.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        const double error = model.rotor->GetAngAccParent().z() / alpha - 1;
        std::cout << "T = " << T << ": relative error of alpha = " << error << std::endl;
        EXPECT_LT(std::abs(error), 1e-7) << "T = " << T;
    }
}

TEST(AssemblyAnalysis, kinematics_do_not_depend_on_the_time_unit) {
    // A rotor with the angle A sin(W t), in a kinematic analysis with 500 steps of 1 ms, for models in microseconds,
    // milliseconds, seconds, and minutes. The command provides its derivatives (ChFunctionSine) or only its values (a
    // lambda function, whose derivatives are finite differences over an interval that is fixed in the time unit of the
    // model, so that they lose accuracy in milliseconds). The last case has coarse steps, of 0.8 rad of the sine.
    const double A = 1.5;
    const double W = 8.0;
    struct Case {
        std::string unit;
        double seconds;  // time unit in seconds
        bool lambda;
        double step;  // in seconds
        double tol;   // relative to A W^2
    };
    const std::vector<Case> cases = {{"us", 1e-6, false, 1e-3, 1e-6}, {"ms", 1e-3, false, 1e-3, 1e-6}, {"s", 1, false, 1e-3, 1e-6}, {"min", 60, false, 1e-3, 1e-6},
                                     {"ms", 1e-3, true, 1e-3, 5e-2},  {"s", 1, true, 1e-3, 5e-5},      {"s", 1, false, 0.1, 1e-6}};
    for (const auto& c : cases) {
        const double w = W * c.seconds;
        std::shared_ptr<ChFunction> command;
        if (c.lambda)
            command = chrono_types::make_shared<ChFunctionLambda>([=](double t) { return A * std::sin(w * t); });
        else
            command = chrono_types::make_shared<ChFunctionSine>(A, w / CH_2PI);
        DrivenRotor model(command);
        const double step = c.step / c.seconds;
        double error = 0;
        for (int i = 1; i <= 50; i++) {
            // Frames of 10 steps, the last step of each with DoStepKinematics()
            auto flag = model.sys.DoFrameKinematics((10 * i - 1) * step, step);
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED) << c.unit;
            flag = model.sys.DoStepKinematics(step);
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED) << c.unit;
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE) << c.unit;
            const double alpha = model.rotor->GetAngAccParent().z() / (c.seconds * c.seconds);
            error = std::max(error, std::abs(alpha + A * W * W * std::sin(w * model.sys.GetChTime())) / (A * W * W));
        }
        std::cout << "kinematics, time in " << c.unit << ", steps of " << c.step << " s, " << (c.lambda ? "lambda function" : "ChFunctionSine")
                  << ": relative error of alpha = " << error << std::endl;
        EXPECT_LT(error, c.tol) << c.unit;
    }
}

TEST(AssemblyAnalysis, kinematics_with_a_setpoint_function) {
    // A setpoint function computes its derivatives from the previous setpoint and holds them until the next one, so the
    // motor does not prescribe any acceleration. The finite differences, which update the motor at several times, must not
    // turn the updates of the setpoint into one.
    DrivenRotor model(chrono_types::make_shared<SineSetpoint>());
    const double step = 1e-2;
    double largest = 0;
    for (int i = 0; i < 20; i++) {
        const double t = model.sys.GetChTime();
        model.sys.DoStepKinematics(step);
        EXPECT_NEAR(model.rotor->GetAngVelParent().z(), (std::sin(5 * (t + step)) - std::sin(5 * t)) / step, 1e-6);
        largest = std::max(largest, std::abs(model.rotor->GetAngAccParent().z()));
    }
    std::cout << "setpoint function: largest angular acceleration = " << largest << std::endl;
    EXPECT_LT(largest, 1e-6);
}

TEST(AssemblyAnalysis, acceleration_level_solve_failure_is_reported_and_not_published) {
    FailingIntegrable integrable;
    ChAssemblyAnalysis analysis(integrable);
    auto flag = analysis.AssemblyAnalysis(AssemblyAnalysis::Level::VELOCITY | AssemblyAnalysis::Level::ACCELERATION, 1e-6);
    EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
    EXPECT_EQ(integrable.num_solves, 2);
    EXPECT_FALSE(integrable.acc_scattered);
}

namespace {

// A body hanging below a revolute joint whose axis has a generic direction, spinning about that axis, with products of
// inertia. Lengths (and gravity, velocities, inertias accordingly) are scaled by 'scale', so that scale = 1000 gives
// the same model in millimeters as scale = 1 in meters. With omega = 0, the body is at rest.
struct SpinningPendulum {
    ChSystemNSC sys;

    SpinningPendulum(double scale, double omega, ChSolver::Type solver) {
        sys.SetGravitationalAcceleration(ChVector3d(0, -9.81 * scale, 0));
        if (solver != ChSolver::Type::PSOR)
            sys.SetSolverType(solver);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        ChQuaterniond rot = QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized());
        ChVector3d axis = rot.Rotate(ChVector3d(0, 0, 1));
        ChVector3d pivot = ChVector3d(0.1, 0.2, -0.3) * scale;
        ChVector3d com = pivot + ChVector3d(0, -0.5, 0) * scale;
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(2.0);
        body->SetInertiaXX(ChVector3d(0.1, 0.2, 0.3) * (scale * scale));
        body->SetInertiaXY(ChVector3d(0.01, 0.02, 0.03) * (scale * scale));
        body->SetPos(com);
        body->SetRot(rot);
        body->SetAngVelParent(axis * omega);
        body->SetPosDt(Vcross(axis * omega, com - pivot));
        sys.Add(body);
        auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
        joint->Initialize(body, ground, ChFrame<>(pivot, rot));
        sys.AddLink(joint);
    }
};

// Physics item without coordinates whose bounding box is given, standing for an item with positions of its own that
// are not those of bodies, links or meshes of the system (for example, the nodes of a mesh that it owns).
class BoxItem : public ChPhysicsItem {
  public:
    explicit BoxItem(const ChAABB& box) : m_box(box) {}
    virtual ChAABB GetTotalAABB() const override { return m_box; }

  private:
    ChAABB m_box;
};

// Two bodies at the origin joined by a fix with its frames at their centers of mass; the second body can be fixed.
struct FixPair {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> body1;
    std::shared_ptr<ChBody> body2;

    FixPair(bool body2_fixed) {
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
        body1 = chrono_types::make_shared<ChBody>();
        sys.Add(body1);
        body2 = chrono_types::make_shared<ChBody>();
        body2->SetFixed(body2_fixed);
        sys.Add(body2);
        auto fix = chrono_types::make_shared<ChLinkMateFix>();
        fix->Initialize(body1, body2);
        sys.Add(fix);
    }
};

}  // namespace

TEST(AssemblyAnalysis, accuracy_check_is_unit_independent) {
    // The spinning pendulum in meters and in millimeters, with the default PSOR solver. Its constraint residuals grow by
    // the factor 1000 of the length unit, but the estimate of the accuracy check is a ratio to the terms of each
    // equation, so it and the exit flag must not change. The estimate (about 3e-7) is below the default tolerance and
    // above a tolerance of 1e-7. The two estimates agree to roundoff (about 1e-11 relative) and are compared to 1e-8.
    for (int level : {AssemblyAnalysis::Level::ACCELERATION, AssemblyAnalysis::Level::FULL}) {
        for (double tol : {1e-4, 1e-7}) {
            double estimate[2];
            AssemblyAnalysis::ExitFlag flag[2];
            for (int k = 0; k < 2; k++) {
                SpinningPendulum p(k == 0 ? 1.0 : 1000.0, 3.0, ChSolver::Type::PSOR);
                p.sys.SetAssemblyAccelerationTolerance(tol);
                flag[k] = p.sys.DoAssembly(level);
                estimate[k] = p.sys.GetAssemblyAccelerationError();
            }
            std::cout << "unit change, level = " << level << "  tolerance = " << tol << "  estimate in m = " << estimate[0] << "  in mm = " << estimate[1]
                      << "  relative difference = " << std::abs(estimate[1] - estimate[0]) / estimate[0] << std::endl;
            EXPECT_NEAR(estimate[1], estimate[0], 1e-8 * estimate[0]);
            EXPECT_EQ(flag[1], flag[0]);
            if (tol == 1e-4)
                EXPECT_NE(flag[0], AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
            else
                EXPECT_EQ(flag[0], AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
        }
    }
}

TEST(AssemblyAnalysis, accuracy_check_accepts_exact_solves) {
    // With a direct solver, every constraint residual is at roundoff level. So are all the terms of a row that carries
    // no load, as in the pendulum at rest with a generic orientation and in an FEA beam clamped to the ground; the check
    // scales each row with the forces on the bodies or nodes it connects, so these rows must not raise its estimate.
    for (int level : {AssemblyAnalysis::Level::ACCELERATION, AssemblyAnalysis::Level::FULL}) {
        for (double omega : {0.0, 3.0}) {
            SpinningPendulum p(1.0, omega, ChSolver::Type::SPARSE_QR);
            auto flag = p.sys.DoAssembly(level);
            std::cout << "exact solve, pendulum, level = " << level << "  omega = " << omega << "  estimate = " << p.sys.GetAssemblyAccelerationError() << std::endl;
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
            EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
            EXPECT_LT(p.sys.GetAssemblyAccelerationError(), 1e-9);
        }

#ifdef CHRONO_FEA
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        auto mesh = chrono_types::make_shared<fea::ChMesh>();
        auto section = chrono_types::make_shared<fea::ChBeamSectionEulerEasyRectangular>(0.02, 0.01, 2e9, 0.8e9, 1000);
        ChQuaterniond rot = QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized());
        fea::ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 6, ChVector3d(0, 0, 0), rot.Rotate(ChVector3d(1, 0, 0)), rot.Rotate(ChVector3d(0, 1, 0)));
        sys.Add(mesh);
        auto clamp = chrono_types::make_shared<ChLinkMateFix>();
        clamp->Initialize(builder.GetLastBeamNodes().front(), ground, ChFrame<>(ChVector3d(0, 0, 0), rot));
        sys.Add(clamp);
        auto flag = sys.DoAssembly(level);
        std::cout << "exact solve, FEA beam, level = " << level << "  estimate = " << sys.GetAssemblyAccelerationError() << std::endl;
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
        EXPECT_LT(sys.GetAssemblyAccelerationError(), 1e-9);
#endif
    }
}

#ifdef CHRONO_FEA
TEST(AssemblyAnalysis, accuracy_check_ignores_roundoff_of_unloaded_rows) {
    // Accurate solves of loaded models with a constraint whose terms are all at the roundoff level of the solution, so
    // that the residual of its equations is not small compared with them.
    // - Two identical cables side by side, without gravity, with the same force on their first nodes and a joint between
    //   their last nodes. The joint carries no load, and no force acts on the joined nodes: they accelerate, equally, only
    //   through the consistent mass matrix.
    // - A cantilever with a force at its tip, solved with GMRES, which leaves residuals at the roundoff level of the
    //   largest accelerations. No force acts on the clamped node yet, and it does not accelerate.
    struct Case {
        std::string name;
        ChSolver::Type solver;
        int num_elements;
        bool cables;
    };
    const std::vector<Case> cases = {{"cables, 1 element, SPARSE_QR", ChSolver::Type::SPARSE_QR, 1, true},
                                     {"cables, 10 elements, GMRES", ChSolver::Type::GMRES, 10, true},
                                     {"cantilever, GMRES", ChSolver::Type::GMRES, 6, false}};
    for (const auto& c : cases) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        sys.SetSolverType(c.solver);
        auto mesh = chrono_types::make_shared<fea::ChMesh>();
        mesh->SetAutomaticGravity(false);
        sys.Add(mesh);
        const ChVector3d force(1, 2, 3);
        if (c.cables) {
            auto section = chrono_types::make_shared<fea::ChBeamSectionCableANCF>();
            section->SetDiameter(0.015);
            section->SetYoungModulus(1e7);
            std::shared_ptr<fea::ChNodeFEAxyzD> last[2];
            for (auto& node : last) {
                fea::ChBuilderCableANCF builder;
                builder.BuildBeam(mesh, section, c.num_elements, ChVector3d(0.1, 0.2, 0.3), ChVector3d(0.9, 0.7, -0.4));
                builder.GetLastBeamNodes().front()->SetForce(force);
                node = builder.GetLastBeamNodes().back();
            }
            auto joint = chrono_types::make_shared<fea::ChLinkNodeNode>();
            joint->Initialize(last[0], last[1]);
            sys.Add(joint);
        } else {
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            sys.Add(ground);
            auto section = chrono_types::make_shared<fea::ChBeamSectionEulerEasyRectangular>(0.02, 0.01, 2e9, 0.8e9, 1000);
            const ChQuaterniond rot = QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized());
            fea::ChBuilderBeamEuler builder;
            builder.BuildBeam(mesh, section, c.num_elements, ChVector3d(0, 0, 0), rot.Rotate(ChVector3d(1, 0, 0)), rot.Rotate(ChVector3d(0, 1, 0)));
            builder.GetLastBeamNodes().back()->SetForce(force);
            auto clamp = chrono_types::make_shared<ChLinkMateFix>();
            clamp->Initialize(builder.GetLastBeamNodes().front(), ground, ChFrame<>(ChVector3d(0, 0, 0), rot));
            sys.Add(clamp);
        }
        auto flag = sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        std::cout << "unloaded rows, " << c.name << ": estimate = " << sys.GetAssemblyAccelerationError() << std::endl;
        EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::SUCCESS) << c.name;
        EXPECT_LT(sys.GetAssemblyAccelerationError(), 1e-6) << c.name;
    }
}
#endif

TEST(AssemblyAnalysis, accuracy_check_reports_accelerations_that_are_not_finite) {
    // A rotor whose motor command is not a number after t = 0, and a free body with a force that is not a number, which no
    // constraint equation sees. The check must not take their accelerations for accurate ones.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    DrivenRotor driven(chrono_types::make_shared<ChFunctionLambda>([nan](double t) { return t > 0 ? nan : 0.0; }));
    DrivenRotor loaded(chrono_types::make_shared<ChFunctionRamp>(0, 0));
    auto body = chrono_types::make_shared<ChBody>();
    loaded.sys.Add(body);
    const auto index = body->AddAccumulator();
    body->AccumulateForce(index, ChVector3d(nan, 0, 0), ChVector3d(0, 0, 0), false);
    for (auto* sys : {&driven.sys, &loaded.sys}) {
        auto flag = sys->DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        std::cout << "accelerations that are not finite: " << driven.rotor->GetAngAccParent().z() << ", " << body->GetPosDt2().x()
                  << ", estimate = " << sys->GetAssemblyAccelerationError() << std::endl;
        EXPECT_EQ(flag, AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE);
        EXPECT_GT(sys->GetAssemblyAccelerationError(), sys->GetAssemblyAccelerationTolerance());
    }
    EXPECT_TRUE(std::isnan(driven.rotor->GetAngAccParent().z()));
    EXPECT_TRUE(std::isnan(body->GetPosDt2().x()));
}

TEST(AssemblyAnalysis, residual_report_of_a_consistent_state) {
    // A pendulum in a consistent state, at rest and spinning: the velocity residual is zero at rest (all terms vanish)
    // and at roundoff level when spinning, and the position residual is at roundoff level.
    for (double omega : {0.0, 3.0}) {
        Pendulum p(omega, 1.0, ChSolver::Type::SPARSE_QR);
        p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        std::cout << "consistent pendulum, omega = " << omega << "  position residual = " << p.sys.GetAssemblyPositionResidual()
                  << "  velocity residual = " << p.sys.GetAssemblyVelocityResidual() << std::endl;
        EXPECT_LT(p.sys.GetAssemblyPositionResidual(), 1e-14);
        if (omega == 0)
            EXPECT_EQ(p.sys.GetAssemblyVelocityResidual(), 0.0);
        else
            EXPECT_LT(p.sys.GetAssemblyVelocityResidual(), 1e-14);
    }
}

TEST(AssemblyAnalysis, residual_report_of_an_inconsistent_state) {
    // The pendulum bob is moved off the rod by delta times its length and given a radial velocity of 0.1 along with its
    // tangential velocity of 1. The ACCELERATION level keeps this state and reports its residuals: the position residual
    // is the violation over the size of the model (the rod length) and the sum of the direction cosines of the rod
    // (sin + cos of 35 degrees), so it is proportional to delta, and the velocity residual is the radial velocity over
    // the sum of the magnitudes of the velocity terms of the rod equation (about 0.11). FULL then assembles the state
    // and leaves both residuals at roundoff level.
    const double deltas[2] = {1e-3, 2e-3};
    double pos_residual[2];
    for (int k = 0; k < 2; k++) {
        Pendulum p(1.0, 1.0, ChSolver::Type::SPARSE_QR);
        p.bob->SetPos(p.phat * (1.0 + deltas[k]));
        p.bob->SetPosDt(p.bob->GetPosDt() + p.phat * 0.1);
        auto flag = p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        EXPECT_NE(flag, AssemblyAnalysis::ExitFlag::NOT_CONVERGED);
        EXPECT_EQ(p.bob->GetPos(), p.phat * (1.0 + deltas[k]));  // the state is kept
        pos_residual[k] = p.sys.GetAssemblyPositionResidual();
        double vel_residual = p.sys.GetAssemblyVelocityResidual();
        std::cout << "inconsistent pendulum, delta = " << deltas[k] << "  position residual = " << pos_residual[k] << "  velocity residual = " << vel_residual << std::endl;
        double expected = deltas[k] / ((1.0 + deltas[k]) * (std::sin(theta) + std::cos(theta)));
        EXPECT_NEAR(pos_residual[k], expected, 1e-6 * expected);
        EXPECT_GT(vel_residual, 0.1);
        EXPECT_LT(vel_residual, 0.12);

        p.sys.DoAssembly(AssemblyAnalysis::Level::FULL);
        std::cout << "  after FULL: position residual = " << p.sys.GetAssemblyPositionResidual() << "  velocity residual = " << p.sys.GetAssemblyVelocityResidual() << std::endl;
        EXPECT_LT(p.sys.GetAssemblyPositionResidual(), 1e-9);
        EXPECT_LT(p.sys.GetAssemblyVelocityResidual(), 1e-12);
    }
}

TEST(AssemblyAnalysis, residual_report_is_unit_independent) {
    // The spinning pendulum in meters and in millimeters, its body moved off the revolute joint and rotated about an axis
    // oblique to it, with velocities that violate the joint. The ACCELERATION level keeps the state, and the residuals of
    // its length and angle constraints are ratios, so they must be the same in both units.
    double pos_residual[2];
    double vel_residual[2];
    for (int k = 0; k < 2; k++) {
        double scale = k == 0 ? 1.0 : 1000.0;
        SpinningPendulum p(scale, 3.0, ChSolver::Type::SPARSE_QR);
        auto body = p.sys.GetBodies()[1];
        body->SetPos(body->GetPos() + ChVector3d(1e-3, -2e-3, 0.5e-3) * scale);
        body->SetRot(QuatFromAngleAxis(1e-3, ChVector3d(1, 0, 0)) * body->GetRot());
        body->SetPosDt(body->GetPosDt() + ChVector3d(0.01, 0.02, -0.01) * scale);
        body->SetAngVelParent(body->GetAngVelParent() + ChVector3d(0, 0.01, 0));
        p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        pos_residual[k] = p.sys.GetAssemblyPositionResidual();
        vel_residual[k] = p.sys.GetAssemblyVelocityResidual();
    }
    std::cout << "unit change, position residual in m = " << pos_residual[0] << "  in mm = " << pos_residual[1] << "  velocity residual in m = " << vel_residual[0]
              << "  in mm = " << vel_residual[1] << std::endl;
    EXPECT_GT(pos_residual[0], 1e-4);
    EXPECT_GT(vel_residual[0], 1e-3);
    EXPECT_NEAR(pos_residual[1], pos_residual[0], 1e-8 * pos_residual[0]);
    EXPECT_NEAR(vel_residual[1], vel_residual[0], 1e-8 * vel_residual[0]);
}

TEST(AssemblyAnalysis, residual_report_includes_the_boxes_of_other_items) {
    // A fix with an offset delta along x between two parts whose extent the system does not see, as for items that keep
    // their nodes in a mesh of their own. The bodies sit at the fix, so the size of the model collapses to the offset,
    // and the residual reads 1 / n, with n the number of bodies of the fix that move (the change of its x row adds up
    // over them). An item with the default, inverted, bounding box changes nothing. An item whose bounding box encloses
    // the parts makes the size of the model the diagonal D of that box, and the residual reads delta / (n D).
    const double delta = 1e-3;
    const ChAABB extent(ChVector3d(-2, -1, -0.5), ChVector3d(2, 1, 0.5));
    const double D = extent.Size().Length();
    for (bool body2_fixed : {false, true}) {
        double n = body2_fixed ? 1 : 2;
        FixPair p(body2_fixed);
        p.body1->SetPos(ChVector3d(delta, 0, 0));
        p.sys.Add(chrono_types::make_shared<BoxItem>(ChAABB()));
        p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        double collapsed = p.sys.GetAssemblyPositionResidual();
        p.sys.Add(chrono_types::make_shared<BoxItem>(extent));
        p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        double residual = p.sys.GetAssemblyPositionResidual();
        std::cout << "fix offset, moving bodies = " << n << "  residual without the extent = " << collapsed << "  with it = " << residual << "  expected = " << delta / (n * D)
                  << std::endl;
        EXPECT_NEAR(collapsed, 1 / n, 1e-12);
        EXPECT_NEAR(residual, delta / (n * D), 1e-12 * delta);
    }
}

TEST(AssemblyAnalysis, residual_report_of_a_misaligned_fix) {
    // The rotation rows of a fix hold the vector part of the relative quaternion, sin(theta/2) for a misalignment theta
    // about one of its axes, and change by cos(theta/2)/2 under a unit rotation of each body that moves. The residual of
    // a fix misaligned by theta is therefore 2 tan(theta/2), about theta in radians, when one of its bodies is fixed, and
    // tan(theta/2), half of that, when both move.
    const double angle = 1e-3;
    for (bool body2_fixed : {false, true}) {
        FixPair p(body2_fixed);
        p.body1->SetRot(QuatFromAngleZ(angle));
        p.sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
        double residual = p.sys.GetAssemblyPositionResidual();
        double expected = (body2_fixed ? 2 : 1) * std::tan(angle / 2);
        std::cout << "fix misalignment, angle = " << angle << "  body 2 fixed = " << body2_fixed << "  residual = " << residual << "  expected = " << expected << std::endl;
        EXPECT_NEAR(residual, expected, 1e-12 * expected);
    }
}
