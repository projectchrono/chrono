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
// Tests for the starting point of the Newton iteration in the HHT and Newmark integrators. Each Newton iteration
// updates the new state from the new accelerations a_new with the formulas of the method,
//     x_new = x + v h + a h^2 (1/2 - beta) + a_new h^2 beta
//     v_new = v + a h (1 - gamma) + a_new h gamma
// so the first iterate must satisfy them too, for the initial guess of a_new. The tests count the Newton iterations
// per step, with step size control off, for a pendulum swinging under gravity and for an FEA beam clamped to a hub
// that a motor spins up, and bound their mean. A starting point that does not satisfy the formulas (x_new = x + v h
// and v_new = v for a_new = 0) takes 4 iterations in every step of the beam with HHT, and 2 in almost every step of
// the pendulum with Newmark. Newmark is tested on the pendulum only: its convergence test compares the dynamics
// residual with an absolute tolerance, which the forces of the stiff beam cannot reach in floating point.
//
// =============================================================================

#include <iostream>
#include <map>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/fea/ChBeamSectionEuler.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;

namespace {

enum class Model { PENDULUM, BEAM };

struct Statistics {
    std::map<unsigned int, int> iterations;  // number of steps for each number of Newton iterations
    unsigned int terminated = 0;             // number of steps that ended at the iteration limit
};

Statistics Simulate(Model model, ChTimestepper::Type type) {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.Add(ground);

    double step = 0;
    int num_steps = 0;
    if (model == Model::PENDULUM) {
        // A pendulum released at rest from the horizontal position.
        sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));
        auto bob = chrono_types::make_shared<ChBody>();
        bob->SetMass(1);
        bob->SetInertiaXX(ChVector3d(0.01, 0.01, 0.01));
        bob->SetPos(ChVector3d(1, 0, 0));
        sys.Add(bob);
        auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
        joint->Initialize(ground, bob, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
        sys.AddLink(joint);
        step = 1e-3;
        num_steps = 1000;
    } else {
        // A beam clamped to a hub that a motor spins up with a constant angular acceleration, without gravity.
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        auto hub = chrono_types::make_shared<ChBody>();
        hub->SetMass(1);
        hub->SetInertiaXX(ChVector3d(0.1, 0.1, 0.1));
        sys.Add(hub);
        auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        motor->Initialize(hub, ground, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
        auto angle = chrono_types::make_shared<ChFunctionPoly>();
        angle->SetCoefficients(std::vector<double>{0, 0, 1});  // angle = t^2, angular acceleration 2
        motor->SetAngleFunction(angle);
        sys.AddLink(motor);
        auto mesh = chrono_types::make_shared<fea::ChMesh>();
        auto section = chrono_types::make_shared<fea::ChBeamSectionEulerEasyRectangular>(0.05, 0.02, 2e11, 0.8e11, 7800);
        fea::ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 8, ChVector3d(0, 0, 0), ChVector3d(2, 0, 0), ChVector3d(0, 1, 0));
        sys.Add(mesh);
        auto clamp = chrono_types::make_shared<ChLinkMateFix>();
        clamp->Initialize(builder.GetLastBeamNodes().front(), hub, ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
        sys.Add(clamp);
        step = 2e-3;
        num_steps = 250;
    }

    sys.SetTimestepperType(type);
    auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    integrator->SetStepControl(false);
    integrator->SetMaxIters(10);
    integrator->AcceptTerminatedStep(true);

    Statistics stats;
    for (int i = 0; i < num_steps; i++) {
        sys.DoStepDynamics(step);
        stats.iterations[integrator->GetNumStepIterations()]++;
    }
    stats.terminated = integrator->GetNumTerminated();
    return stats;
}

}  // namespace

TEST(TimestepperPredictor, newton_iterations) {
    struct Case {
        ChTimestepper::Type type;
        Model model;
        double max_mean_iterations;  // bound on the mean number of Newton iterations per step
    };
    for (Case c :
         {Case{ChTimestepper::Type::HHT, Model::PENDULUM, 3.0}, Case{ChTimestepper::Type::HHT, Model::BEAM, 3.2}, Case{ChTimestepper::Type::NEWMARK, Model::PENDULUM, 1.1}}) {
        Statistics stats = Simulate(c.model, c.type);
        int num_steps = 0;
        int num_iterations = 0;
        for (const auto& [n, count] : stats.iterations) {
            num_steps += count;
            num_iterations += n * count;
        }
        double mean = double(num_iterations) / num_steps;
        const char* name = c.type == ChTimestepper::Type::HHT ? "HHT    " : "Newmark";
        std::cout << name << (c.model == Model::PENDULUM ? "  pendulum" : "  beam    ") << "  Newton iterations per step:";
        for (const auto& [n, count] : stats.iterations)
            std::cout << "  " << n << ": " << count;
        std::cout << "  mean: " << mean << "  terminated: " << stats.terminated << std::endl;
        EXPECT_EQ(stats.terminated, 0u) << name;
        EXPECT_LE(mean, c.max_mean_iterations) << name;
    }
}
