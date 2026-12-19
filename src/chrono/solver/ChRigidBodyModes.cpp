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

#include "chrono/solver/ChRigidBodyModes.h"

namespace chrono {

namespace {

Eigen::MatrixXd Orthonormalize(const Eigen::MatrixXd& X) {
    return Eigen::HouseholderQR<Eigen::MatrixXd>(X).householderQ() * Eigen::MatrixXd::Identity(X.rows(), X.cols());
}

}  // namespace

ChRigidBodyModes::ChRigidBodyModes() : m_rounding_error(0) {}

void ChRigidBodyModes::Find(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq) {
    ChModalProblem problem(M, K, Cq);
    Find(problem);
}

void ChRigidBodyModes::Find(ChModalProblem& problem) {
    const int n = problem.GetNumCoordinates();
    const double epsilon = std::numeric_limits<double>::epsilon();
    m_modes.resize(n, 0);
    m_scaled_modes.resize(n, 0);
    m_frequencies.clear();
    m_rounding_error = 0;
    if (n == 0)
        return;

    const ChSparseMatrix& M = problem.GetMassMatrix();
    const ChSparseMatrix K_abs = problem.GetStiffnessMatrix().cwiseAbs();

    // The shift: far below the squares of the elastic frequencies, but above the rounding errors of the stiffness matrix
    double s = problem.GetMeanStiffness() > 0 ? 1000 * epsilon * problem.GetMeanStiffness() : 1;
    problem.Factorize(-s);
    auto apply = [&problem, &M, n](const Eigen::MatrixXd& X) { return Eigen::MatrixXd(problem.Solve(M * X).topRows(n)); };  // the operator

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
    Eigen::MatrixXd X = Orthonormalize(apply(random_vectors(q)));
    int num_rigid_before = -1;
    double w1_before = 0;
    double elastic_before = 0;
    const int max_iterations = 100;
    for (int iteration = 0; iteration < max_iterations; iteration++) {
        const Eigen::MatrixXd TX = apply(X);

        // Squares of the frequencies in the subspace, from the eigenvalues of T. Zero eigenvalues, up to roundoff, belong to
        // coordinates without mass and to constraints: they correspond to values far above those of all modes.
        const Eigen::VectorXcd theta = Eigen::EigenSolver<Eigen::MatrixXd>(X.transpose() * TX, false).eigenvalues();
        std::vector<double> w2;
        for (int i = 0; i < q; i++) {
            const double value = std::abs(1.0 / theta(i) - s);
            if (std::abs(theta(i)) > 1e-14 * theta.cwiseAbs().maxCoeff() && value < problem.GetFrequencyLimit())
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
            const double mass = p.dot(M * p);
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
            problem.Factorize(-s);
            num_rigid_before = -1;
        } else if (settled) {
            if (num_rigid < q || q == n) {
                m_scaled_modes = P.rightCols(num_rigid);
                m_modes = problem.GetCoordinateScales().asDiagonal() * m_scaled_modes;
                m_frequencies.assign(num_rigid, 0.0);
                for (size_t i = num_rigid; i < w2.size(); i++)
                    m_frequencies.push_back(std::sqrt(w2[i]));
                return;
            }
            // All vectors are rigid-body modes, and there may be more: enlarge the block
            const int num_more = std::min(q, n - q);
            Eigen::MatrixXd Y(n, q + num_more);
            Y << X, apply(random_vectors(num_more));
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

double ChRigidBodyModes::GetShiftDistance(double w2) const {
    if (w2 > 0)
        return std::min(std::max(1e6 * m_rounding_error, 2e-5 * w2), 0.1 * w2);
    const double first = std::pow(GetFirstElasticFrequency(), 2);
    return first > 0 ? std::min(std::max(1e6 * m_rounding_error, 1e-8 * first), 0.25 * first) : 1e6 * m_rounding_error;
}

double ChRigidBodyModes::GetShift(double w2) const {
    double shift = w2;
    for (double w : m_frequencies) {
        const double distance = GetShiftDistance(w * w);
        if (std::abs(w * w - shift) < distance)
            shift = w * w + distance;
    }
    return shift;
}

}  // end namespace chrono
