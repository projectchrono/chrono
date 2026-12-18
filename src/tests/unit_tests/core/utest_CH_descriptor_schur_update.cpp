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
// ChSystemDescriptor::SchurComplementUpdateConstraints must update the Schur
// complement of every active constraint, also when inactive constraints are in
// the descriptor's list ahead of it.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;

TEST(ChSystemDescriptor, SchurComplementWithInactiveConstraint) {
    ChVariablesGeneric v1(1), v2(1);
    for (auto* v : {&v1, &v2}) {
        v->GetMass()(0, 0) = 1;
        v->GetInvMass()(0, 0) = 1;
    }

    // Two identical constraints on the same pair of variables; the first one is inactive
    // (e.g. a contact between two bodies that were put to sleep).
    ChConstraintTwoGeneric c1(&v1, &v2), c2(&v1, &v2);
    for (auto* c : {&c1, &c2}) {
        c->Get_Cq_a()(0) = 1;
        c->Get_Cq_b()(0) = -1;
    }
    c1.SetActive(false);

    ChSystemDescriptor descriptor;
    descriptor.BeginInsertion();
    descriptor.InsertVariables(&v1);
    descriptor.InsertVariables(&v2);
    descriptor.InsertConstraint(&c1);
    descriptor.InsertConstraint(&c2);
    descriptor.EndInsertion();
    ASSERT_EQ(descriptor.CountActiveConstraints(), 1u);

    descriptor.SchurComplementUpdateConstraints(false);

    // g = Cq_a M_a^-1 Cq_a^T + Cq_b M_b^-1 Cq_b^T = 1 + 1
    EXPECT_DOUBLE_EQ(c2.GetSchurComplement(), 2.0);
}
