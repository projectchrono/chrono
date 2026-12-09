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
//
// Test of the principal values and directions of symmetric Voigt tensors.
//
// A stress tensor is built as S = R * diag(s1, s2, s3) * R^T with a known
// rotation R, so its principal values are s1, s2, s3 and its principal
// directions are the columns of R (spectral theorem for symmetric matrices).
//
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>

#include "gtest/gtest.h"

#include "chrono/core/ChMatrix33.h"
#include "chrono/core/ChRotation.h"
#include "chrono/core/ChTensors.h"

using namespace chrono;

TEST(ChVoigtTensor, principal_directions) {
    // Principal stresses, in increasing order (the order returned by the eigenvector solver)
    const std::array<double, 3> s = {-40.0, 25.0, 130.0};

    // Rotation whose columns are the expected principal directions
    ChMatrix33<> R(QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()));

    ChMatrix33<> D;
    D.setZero();
    D(0, 0) = s[0];
    D(1, 1) = s[1];
    D(2, 2) = s[2];
    ChMatrix33<> T = R * D * R.transpose();

    ChStressTensor<> stress;
    stress.ConvertFromMatrix(T);

    double e1, e2, e3;
    ChVector3d dir1, dir2, dir3;
    stress.ComputePrincipalStressesDirections(e1, e2, e3, dir1, dir2, dir3);

    const double tol = 1e-10 * s[2];
    ASSERT_NEAR(e1, s[0], tol);
    ASSERT_NEAR(e2, s[1], tol);
    ASSERT_NEAR(e3, s[2], tol);

    const std::array<double, 3> e = {e1, e2, e3};
    const std::array<ChVector3d, 3> dir = {dir1, dir2, dir3};
    for (int i = 0; i < 3; i++) {
        // Unit length, and parallel to the i-th column of R (up to sign)
        ASSERT_NEAR(dir[i].Length(), 1.0, 1e-12);
        ChVector3d r(R(0, i), R(1, i), R(2, i));
        ASSERT_NEAR(std::abs(Vdot(dir[i], r)), 1.0, 1e-12);

        // Eigenpair: T * d = e * d
        ChVector3d Td = T * dir[i];
        ASSERT_NEAR((Td - e[i] * dir[i]).Length(), 0.0, tol);

        // Mutually orthogonal
        for (int j = i + 1; j < 3; j++)
            ASSERT_NEAR(Vdot(dir[i], dir[j]), 0.0, 1e-12);
    }

    // The closed-form eigenvalues give the same set (in decreasing order)
    double c1, c2, c3;
    stress.ComputePrincipalStresses(c1, c2, c3);
    std::array<double, 3> c = {c1, c2, c3};
    std::sort(c.begin(), c.end());
    for (int i = 0; i < 3; i++)
        ASSERT_NEAR(c[i], s[i], 1e-8 * s[2]);
}
