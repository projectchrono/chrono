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
// Damping of stiff items under the linearized implicit Euler integrators.
//
// A body rotates about a revolute joint, slowed by a ChLoadBodyBodyBushingGeneric whose only
// non-zero entry is a rotational damping c. Backward Euler, linearized about the current state,
// gives exactly  w_new = w_old / (1 + h c / I)  per step, at any h c / I. A right-hand side that
// counts the damping force twice gives (1 - h c / I) / (1 + h c / I) instead (twice the damping,
// and a sign flip every step once h c > I).
//
// =============================================================================

#include <cmath>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/solver/ChDirectSolverLS.h"

#include "gtest/gtest.h"

using namespace chrono;

static void CheckDamping(ChTimestepper::Type type, double hc_over_I) {
    const double I = 1e-3;
    const double h = 1e-3;
    const double c = hc_over_I * I / h;
    const double w0 = 1.0;

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(type);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(1);
    body->SetInertiaXX(ChVector3d(I, I, I));
    sys.AddBody(body);

    ChFramed frame(ChVector3d(0, 0, 0), QUNIT);
    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
    joint->Initialize(body, ground, ChFrame<>(frame));
    sys.AddLink(joint);

    ChMatrix66d K;
    K.setZero();
    ChMatrix66d R;
    R.setZero();
    R(5, 5) = c;
    auto bushing = chrono_types::make_shared<ChLoadBodyBodyBushingGeneric>(body, ground, frame, K, R);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    loads->Add(bushing);

    body->SetAngVelLocal(ChVector3d(0, 0, w0));

    double w_expected = w0;
    for (int k = 0; k < 5; k++) {
        sys.DoStepDynamics(h);
        w_expected /= (1 + hc_over_I);
        double w = body->GetAngVelParent().z();
        ASSERT_NEAR(w, w_expected, 1e-6 * std::abs(w0)) << "step " << k << ", h c / I = " << hc_over_I;
    }
}

TEST(ChTimestepperEulerImplicitLinearized, stiff_damping) {
    for (double r : {0.01, 0.1, 1.0, 10.0, 1000.0})
        CheckDamping(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, r);
}

TEST(ChTimestepperEulerImplicitProjected, stiff_damping) {
    for (double r : {0.01, 0.1, 1.0, 10.0, 1000.0})
        CheckDamping(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED, r);
}
