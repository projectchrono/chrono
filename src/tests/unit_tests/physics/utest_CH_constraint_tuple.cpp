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
// Test for the Jacobian products of ChConstraintTwoTuples with a 3-variable tuple
// (as used e.g. by contacts on FEA triangle meshes).
//
// A constraint couples a tuple of 3 variable sets (a triangle) with a tuple of
// 1 variable set (a node). For a vector x with distinct entries at the offsets of
// each variable set, the product [Cq]*x computed by AddJacobianTimesVectorInto must
// equal the explicit sum  Cq_1*x_1 + Cq_2*x_2 + Cq_3*x_3 + Cq_4*x_4, as well as the
// product of the Jacobian row assembled by PasteJacobianInto with x.
//
// =============================================================================

#include "chrono/solver/ChConstraintTuple.h"
#include "chrono/solver/ChConstraintTwoTuples.h"
#include "chrono/solver/ChVariablesGeneric.h"

#include "gtest/gtest.h"

using namespace chrono;

TEST(ChConstraintTuple, jacobian_times_vector_3vars) {
    // Four variable sets with 3 DOFs each, stored consecutively in the system vector
    ChVariablesGeneric v1(3), v2(3), v3(3), v4(3);
    v1.SetOffset(0);
    v2.SetOffset(3);
    v3.SetOffset(6);
    v4.SetOffset(9);

    auto tuple_a = new ChConstraintTuple_3vars<3, 3, 3>(&v1, &v2, &v3);
    auto tuple_b = new ChConstraintTuple_1vars<3>(&v4);
    tuple_a->Cq1() << 1.0, 2.0, 3.0;
    tuple_a->Cq2() << -1.0, 0.5, 4.0;
    tuple_a->Cq3() << 2.0, -3.0, 0.25;
    tuple_b->Cq1() << 0.5, 1.5, -2.0;

    ChConstraintTwoTuples constraint;
    constraint.SetTuples(tuple_a, tuple_b);

    ChVectorDynamic<> x(12);
    for (int i = 0; i < 12; i++)
        x(i) = 1.0 + 0.1 * i * i;

    // Explicit product
    double expected = tuple_a->Cq1().dot(x.segment(0, 3)) + tuple_a->Cq2().dot(x.segment(3, 3)) + tuple_a->Cq3().dot(x.segment(6, 3)) + tuple_b->Cq1().dot(x.segment(9, 3));

    double result = 0;
    constraint.AddJacobianTimesVectorInto(result, x);
    EXPECT_NEAR(result, expected, 1e-12 * std::abs(expected));

    // Same product through the assembled Jacobian row
    ChSparseMatrix Cq(1, 12);
    constraint.PasteJacobianInto(Cq, 0, 0);
    Cq.makeCompressed();
    ChVectorDynamic<> Cqx = Cq * x;
    EXPECT_NEAR(Cqx(0), expected, 1e-12 * std::abs(expected));
}
