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
// Test for ChLinkLockClearance initialized with concentric markers (zero eccentricity), as obtained from
// Initialize(body1, body2, frame).
//
// At zero eccentricity the contact direction is undefined and the centripetal term v_t^2 / r of the imposed relative
// acceleration has r = 0. The link must remain well defined: finite relative acceleration and marker frames, and no
// contact force while the eccentricity is below the clearance. A shaft moving at constant speed v across the hole
// (no gravity) then translates freely, x(t) = v * t, for v * t < clearance.
//
// =============================================================================

#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChSystemNSC.h"

#include "gtest/gtest.h"

using namespace chrono;

TEST(ChLinkLockClearance, concentric_initial_markers) {
    const double v = 0.5;  // initial speed of the shaft, across the hole axis

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);

    auto hole = chrono_types::make_shared<ChBody>();
    hole->SetFixed(true);
    sys.Add(hole);

    auto shaft = chrono_types::make_shared<ChBody>();
    shaft->SetMass(1);
    shaft->SetInertiaXX(ChVector3d(1, 1, 1));
    shaft->SetPosDt(ChVector3d(v, 0, 0));
    sys.Add(shaft);

    auto link = chrono_types::make_shared<ChLinkLockClearance>();
    link->Initialize(shaft, hole, ChFramed());  // both markers at the origin, axis Z
    sys.AddLink(link);
    double clearance = link->GetClearance();

    // First update at zero eccentricity
    sys.Setup();
    sys.Update();
    EXPECT_EQ(link->GetEccentricity(), 0.0);
    ASSERT_TRUE(link->GetRelCoordsysViolationDt2().pos.eigen().allFinite());
    ASSERT_TRUE(link->GetMarker2()->GetAbsCoordsys().rot.eigen().allFinite());
    EXPECT_NEAR(link->GetMarker2()->GetAbsCoordsys().rot.Length(), 1.0, 1e-12);
    ASSERT_TRUE(link->GetContactNormalAbs().eigen().allFinite());

    // Free motion inside the clearance
    double time_step = 1e-3;
    double t_end = 0.5 * clearance / v;
    while (sys.GetChTime() < t_end - time_step / 2) {
        sys.DoStepDynamics(time_step);
        ASSERT_TRUE(shaft->GetPos().eigen().allFinite()) << "t = " << sys.GetChTime();
        ASSERT_TRUE(link->GetRelCoordsysViolationDt2().pos.eigen().allFinite()) << "t = " << sys.GetChTime();
    }
    EXPECT_NEAR(shaft->GetPos().x(), v * sys.GetChTime(), 1e-9);
    EXPECT_NEAR(shaft->GetPos().y(), 0.0, 1e-9);
    EXPECT_NEAR(shaft->GetPosDt().x(), v, 1e-9);
    EXPECT_NEAR(link->GetEccentricity(), v * sys.GetChTime(), 1e-9);
    EXPECT_NEAR(link->GetContactForceAbs().Length(), 0.0, 1e-9);
}
