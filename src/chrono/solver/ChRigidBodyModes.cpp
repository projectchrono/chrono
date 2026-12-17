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
#include <limits>
#include <random>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <Eigen/QR>
#include <Eigen/SVD>
#include <Eigen/SparseLU>

#include "chrono/solver/ChRigidBodyModes.h"

namespace chrono {

namespace {

// Operator T = (K + s*M)^-1 * M on the coordinates that satisfy the constraints: the product u = T*x is the solution of
// [K + s*M, Cq'; Cq, 0] * [u; mu] = [M*x; 0]. Its eigenvalues are 1 / (w^2 + s), with the angular frequencies w.
class ShiftedStiffness {
  public:
    ShiftedStiffness(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq) : m_M(M), m_K(K), m_Cq(Cq) {}

    // Factorize the matrix for the given shift.
    void Factorize(double s) {
        const int n = static_cast<int>(m_M.rows());
        const int m = static_cast<int>(m_Cq.rows());
        std::vector<Eigen::Triplet<double>> entries;
        entries.reserve(m_M.nonZeros() + m_K.nonZeros() + 2 * m_Cq.nonZeros());
        double size = 0;  // mean magnitude of the diagonal entries, to scale the constraints
        for (int i = 0; i < n; i++) {
            for (ChSparseMatrix::InnerIterator it(m_K, i); it; ++it)
                entries.emplace_back(i, static_cast<int>(it.col()), it.value());
            for (ChSparseMatrix::InnerIterator it(m_M, i); it; ++it)
                entries.emplace_back(i, static_cast<int>(it.col()), s * it.value());
            size += std::abs(m_K.coeff(i, i) + s * m_M.coeff(i, i)) / n;
        }
        for (int i = 0; i < m; i++) {
            for (ChSparseMatrix::InnerIterator it(m_Cq, i); it; ++it) {
                entries.emplace_back(n + i, static_cast<int>(it.col()), size * it.value());
                entries.emplace_back(static_cast<int>(it.col()), n + i, size * it.value());
            }
            entries.emplace_back(n + i, n + i, -1e-14 * size);  // keeps the matrix regular if the constraints are redundant
        }
        Eigen::SparseMatrix<double, Eigen::ColMajor> A(n + m, n + m);
        A.setFromTriplets(entries.begin(), entries.end());
        m_lu.compute(A);
        if (m_lu.info() != Eigen::Success)
            throw std::invalid_argument("ChRigidBodyModes: factorization failed (is there a coordinate without mass and stiffness?)");
    }

    // Product with the columns of X.
    Eigen::MatrixXd Apply(const Eigen::MatrixXd& X) const {
        Eigen::MatrixXd B = Eigen::MatrixXd::Zero(m_M.rows() + m_Cq.rows(), X.cols());
        B.topRows(X.rows()) = m_M * X;
        const Eigen::MatrixXd U = m_lu.solve(B);
        return U.topRows(X.rows());
    }

  private:
    const ChSparseMatrix& m_M;
    const ChSparseMatrix& m_K;
    const ChSparseMatrix& m_Cq;
    Eigen::SparseLU<Eigen::SparseMatrix<double, Eigen::ColMajor>, Eigen::COLAMDOrdering<int>> m_lu;
};

Eigen::MatrixXd Orthonormalize(const Eigen::MatrixXd& X) {
    return Eigen::HouseholderQR<Eigen::MatrixXd>(X).householderQ() * Eigen::MatrixXd::Identity(X.rows(), X.cols());
}

}  // namespace

ChRigidBodyModes::ChRigidBodyModes() : m_rounding_error(0) {}

void ChRigidBodyModes::Find(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq) {
    const int n = static_cast<int>(M.rows());
    const double epsilon = std::numeric_limits<double>::epsilon();
    m_modes.resize(n, 0);
    m_scales.resize(n);
    m_frequencies.clear();
    m_rounding_error = 0;
    if (n == 0)
        return;

    // Scale the coordinates to unit masses (those without mass, by their stiffness) and the constraints to unit rows, so that
    // the result does not depend on the units
    double largest_ratio = 0;
    double mean_ratio = 0;
    int num_masses = 0;
    for (int i = 0; i < n; i++) {
        if (M.coeff(i, i) > 0) {
            const double ratio = std::abs(K.coeff(i, i)) / M.coeff(i, i);
            largest_ratio = std::max(largest_ratio, ratio);
            mean_ratio += ratio;
            num_masses++;
        }
    }
    mean_ratio /= std::max(1, num_masses);
    for (int i = 0; i < n; i++) {
        if (M.coeff(i, i) > 0)
            m_scales(i) = 1 / std::sqrt(M.coeff(i, i));
        else
            m_scales(i) = K.coeff(i, i) > 0 && largest_ratio > 0 ? std::sqrt(largest_ratio / K.coeff(i, i)) : 1;
    }
    const ChSparseMatrix M_scaled = m_scales.asDiagonal() * M * m_scales.asDiagonal();
    const ChSparseMatrix K_scaled = m_scales.asDiagonal() * K * m_scales.asDiagonal();
    const ChSparseMatrix K_abs = K_scaled.cwiseAbs();
    ChSparseMatrix Cq_scaled = Cq * m_scales.asDiagonal();
    for (int i = 0; i < Cq_scaled.rows(); i++) {
        const double norm = Cq_scaled.row(i).norm();
        if (norm > 0)
            Cq_scaled.row(i) /= norm;
    }

    // The shift: far below the squares of the elastic frequencies, but above the rounding errors of the stiffness matrix
    double s = mean_ratio > 0 ? 1000 * epsilon * mean_ratio : 1;
    ShiftedStiffness op(M_scaled, K_scaled, Cq_scaled);
    op.Factorize(s);

    std::mt19937 generator;
    auto random_vectors = [&generator, n](int num_vectors) {
        Eigen::MatrixXd X(n, num_vectors);
        for (int j = 0; j < num_vectors; j++) {
            for (int i = 0; i < n; i++)
                X(i, j) = 2.0 * generator() / generator.max() - 1;
        }
        return X;
    };

    int q = std::min(8, n);  // number of vectors in the block
    Eigen::MatrixXd X = Orthonormalize(op.Apply(random_vectors(q)));
    int num_rigid_before = -1;
    double w1_before = 0;
    double elastic_before = 0;
    const int max_iterations = 100;
    for (int iteration = 0; iteration < max_iterations; iteration++) {
        const Eigen::MatrixXd TX = op.Apply(X);

        // Squares of the frequencies in the subspace, from the eigenvalues of T. Zero eigenvalues, up to roundoff, belong to
        // coordinates without mass and to constraints: they correspond to values far above those of all modes.
        const Eigen::VectorXcd theta = Eigen::EigenSolver<Eigen::MatrixXd>(X.transpose() * TX, false).eigenvalues();
        std::vector<double> w2;
        for (int i = 0; i < q; i++) {
            const double value = std::abs(1.0 / theta(i) - s);
            if (std::abs(theta(i)) > 1e-14 * theta.cwiseAbs().maxCoeff() && value < 1e3 * n * mean_ratio)
                w2.push_back(value);
        }
        std::sort(w2.begin(), w2.end());

        // For a vector of the subspace, |s*T*x - x| is zero if x is a rigid-body mode, and w^2 / (w^2 + s) for another mode: the
        // singular vectors of s*T*X - X with the smallest singular values give the rigid-body modes
        const Eigen::JacobiSVD<Eigen::MatrixXd> svd(s * TX - X, Eigen::ComputeThinV);
        const Eigen::MatrixXd P = X * svd.matrixV();

        // Rounding errors in w^2: those of the strain energy, whose terms cancel for a rigid-body mode
        m_rounding_error = 0;
        for (int i = 0; i < q; i++) {
            const Eigen::VectorXd p = P.col(i);
            const double mass = p.dot(M_scaled * p);
            if (mass > 0)
                m_rounding_error = std::max(m_rounding_error, epsilon * p.cwiseAbs().dot(K_abs * p.cwiseAbs()) / mass);
        }
        int num_rigid = 0;
        while (num_rigid < q && s * svd.singularValues()(q - 1 - num_rigid) <= std::max(2 * m_rounding_error, 1e-13 * s))
            num_rigid++;
        const double w1 = static_cast<int>(w2.size()) > num_rigid ? std::sqrt(w2[num_rigid]) : 0;

        // The iteration ends when the first elastic frequency has settled, and so has the smallest singular value that does not
        // count as zero: as long as it decreases, it may still belong to a rigid-body mode
        const double elastic = num_rigid < q ? s * svd.singularValues()(q - 1 - num_rigid) : 0;
        const bool settled =
            num_rigid == num_rigid_before && std::abs(w1 - w1_before) <= 0.02 * w1 && std::abs(elastic - elastic_before) <= std::max(0.02 * elastic, m_rounding_error);

        if (w1 > 0 && w2.back() < s && s > 2000 * m_rounding_error) {
            // The shift is above all these frequencies, as with a light and very stiff part in the model: lower it
            s = std::max(w1 * w1, 1000 * m_rounding_error);
            op.Factorize(s);
            num_rigid_before = -1;
        } else if (settled) {
            if (num_rigid < q || q == n) {
                m_modes = m_scales.asDiagonal() * P.rightCols(num_rigid);
                m_frequencies.assign(num_rigid, 0.0);
                for (size_t i = num_rigid; i < w2.size(); i++)
                    m_frequencies.push_back(std::sqrt(w2[i]));
                return;
            }
            // All vectors are rigid-body modes, and there may be more: enlarge the block
            const int num_more = std::min(q, n - q);
            Eigen::MatrixXd Y(n, q + num_more);
            Y << X, op.Apply(random_vectors(num_more));
            X = Orthonormalize(Y);
            q += num_more;
            num_rigid_before = -1;
            continue;
        } else {
            num_rigid_before = num_rigid;
            w1_before = w1;
            elastic_before = elastic;
        }
        X = Orthonormalize(TX);
    }
    throw std::runtime_error("ChRigidBodyModes: the subspace iteration did not converge");
}

}  // end namespace chrono
