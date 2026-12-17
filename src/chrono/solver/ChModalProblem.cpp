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

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include "chrono/solver/ChModalProblem.h"

namespace chrono {

ChModalProblem::ChModalProblem(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq, bool scale_constraints)
    : m_num_masses(0), m_mean_stiffness(0), m_shift(0), m_constraint_size(1) {
    const int n = static_cast<int>(M.rows());
    double max_stiffness = 0;
    for (int i = 0; i < n; i++) {
        const double mass = M.coeff(i, i);
        if (mass > 0) {
            const double stiffness = std::abs(K.coeff(i, i)) / mass;
            max_stiffness = std::max(max_stiffness, stiffness);
            m_mean_stiffness += stiffness;
            m_num_masses++;
        }
    }
    m_mean_stiffness /= std::max(1, m_num_masses);

    m_coordinate_scales.resize(n);
    for (int i = 0; i < n; i++) {
        if (M.coeff(i, i) > 0)
            m_coordinate_scales(i) = 1 / std::sqrt(M.coeff(i, i));
        else
            m_coordinate_scales(i) = K.coeff(i, i) > 0 && max_stiffness > 0 ? std::sqrt(max_stiffness / K.coeff(i, i)) : 1;
    }
    m_M = Scale(M);
    m_K = Scale(K);
    m_Cq = Cq * m_coordinate_scales.asDiagonal();
    m_constraint_scales = ChVectorDynamic<>::Ones(Cq.rows());
    for (int i = 0; i < m_Cq.rows() && scale_constraints; i++) {
        const double norm = m_Cq.row(i).norm();
        if (norm > 0) {
            m_constraint_scales(i) = 1 / norm;
            m_Cq.row(i) *= m_constraint_scales(i);
        }
    }
}

void ChModalProblem::Factorize(double w2) {
    ClearFactorization();
    const int n = GetNumCoordinates();
    const int m = GetNumConstraints();
    std::vector<Eigen::Triplet<double>> entries;
    entries.reserve(m_M.nonZeros() + m_K.nonZeros() + 2 * m_Cq.nonZeros() + m);
    double size = 0;  // mean magnitude of the diagonal entries, the factor of the constraints
    for (int i = 0; i < n; i++) {
        for (ChSparseMatrix::InnerIterator it(m_K, i); it; ++it)
            entries.emplace_back(i, static_cast<int>(it.col()), it.value());
        for (ChSparseMatrix::InnerIterator it(m_M, i); it; ++it)
            entries.emplace_back(i, static_cast<int>(it.col()), -w2 * it.value());
        size += std::abs(m_K.coeff(i, i) - w2 * m_M.coeff(i, i)) / n;
    }
    m_constraint_size = size > 0 ? size : 1;
    for (int i = 0; i < m; i++) {
        for (ChSparseMatrix::InnerIterator it(m_Cq, i); it; ++it) {
            entries.emplace_back(n + i, static_cast<int>(it.col()), m_constraint_size * it.value());
            entries.emplace_back(static_cast<int>(it.col()), n + i, m_constraint_size * it.value());
        }
        entries.emplace_back(n + i, n + i, -1e-14 * m_constraint_size);  // keeps the matrix regular if the constraints are redundant
    }
    Eigen::SparseMatrix<double, Eigen::ColMajor> A(n + m, n + m);
    A.setFromTriplets(entries.begin(), entries.end());
    auto factorization = std::make_unique<Factorization>();
    factorization->compute(A);
    if (factorization->info() != Eigen::Success)
        throw std::invalid_argument("ChModalProblem: factorization failed (shift at a natural frequency, or a coordinate without mass and stiffness?)");
    m_factorization = std::move(factorization);
    m_shift = w2;
}

Eigen::MatrixXd ChModalProblem::Solve(const Eigen::Ref<const Eigen::MatrixXd>& f) const {
    const int n = GetNumCoordinates();
    const int m = GetNumConstraints();
    if (m == 0)
        return m_factorization->solve(f);
    Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(n + m, f.cols());
    rhs.topRows(n) = f;
    Eigen::MatrixXd x = m_factorization->solve(rhs);
    x.bottomRows(m) *= m_constraint_size;
    return x;
}

ChVectorDynamic<> ChModalProblem::GetMultipliers(double lambda, const ChVectorDynamic<>& u) const {
    // the equations of the mode, written with the factorized matrix
    const ChVectorDynamic<> f = -(lambda + m_shift) * (m_M * u);
    return Solve(f).bottomRows(GetNumConstraints());
}

}  // end namespace chrono
