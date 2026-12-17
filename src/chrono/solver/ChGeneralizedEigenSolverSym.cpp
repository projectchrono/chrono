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
// Authors: Alessandro Tasora
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/core/ChMatrix.h"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <Spectra/SymGEigsShiftSolver.h>
#include <Spectra/MatOp/SymShiftInvert.h>
#include <Spectra/MatOp/SparseSymMatProd.h>
#include <Spectra/Util/SimpleRandom.h>

using namespace Spectra;
using namespace Eigen;

namespace chrono {

namespace {

// View a row-major sparse matrix as a column-major one, without copying. The view is the transpose of the matrix, which
// is the matrix itself for the symmetric A and B of this solver.
Eigen::Map<Eigen::SparseMatrix<double, Eigen::ColMajor, int>> getColMajorSparseMatrix(const ChSparseMatrix& mat) {
    return Eigen::Map<Eigen::SparseMatrix<double, Eigen::ColMajor, int>>(const_cast<ChSparseMatrix&>(mat).rows(), const_cast<ChSparseMatrix&>(mat).cols(),
                                                                         const_cast<ChSparseMatrix&>(mat).nonZeros(), const_cast<ChSparseMatrix&>(mat).outerIndexPtr(),
                                                                         const_cast<ChSparseMatrix&>(mat).innerIndexPtr(), const_cast<ChSparseMatrix&>(mat).valuePtr());
}

using ShiftInvertOp = SymShiftInvert<double, Eigen::Sparse, Eigen::Sparse>;
using MassOp = SparseSymMatProd<double>;

// Operator of the Lanczos iteration, x -> scale * P * (A - shift * B)^-1 * P' * x, where P = I - V * V' * B projects onto
// the complement of a set V of known eigenvectors, orthonormal in B. Applied to B * x, it has the eigenvalues
// scale / (lambda - shift), but zero for the eigenvectors in V. Projecting on both sides keeps it symmetric in the inner
// product of B, although the eigenvectors in V are only as accurate as the tolerance of the solver.
class LanczosOperator {
  public:
    using Scalar = double;

    LanczosOperator(const ShiftInvertOp& shift_invert, const MassOp& mass, const ChMatrixDynamic<double>& V) : m_shift_invert(shift_invert), m_mass(mass), m_V(V), m_scale(1) {}

    void SetScale(double scale) { m_scale = scale; }

    Eigen::Index rows() const { return m_shift_invert.rows(); }
    Eigen::Index cols() const { return m_shift_invert.cols(); }

    // Called by Spectra, when the matrix is already factored.
    void set_shift(const double&) {}

    void perform_op(const double* x_in, double* y_out) const {
        Eigen::Map<ChVectorDynamic<double>> y(y_out, rows());
        if (m_V.cols() == 0) {
            m_shift_invert.perform_op(x_in, y_out);
        } else {
            Eigen::Map<const ChVectorDynamic<double>> x(x_in, rows());
            ChVectorDynamic<double> v = m_V * (m_V.transpose() * x);
            ChVectorDynamic<double> Bv(rows());
            m_mass.perform_op(v.data(), Bv.data());
            v = x - Bv;
            m_shift_invert.perform_op(v.data(), y_out);
            m_mass.perform_op(y_out, Bv.data());
            y -= m_V * (m_V.transpose() * Bv);
        }
        y *= m_scale;
    }

  private:
    const ShiftInvertOp& m_shift_invert;
    const MassOp& m_mass;
    const ChMatrixDynamic<double>& m_V;
    double m_scale;
};

// Eigenpairs found by a Lanczos iteration.
struct LanczosResult {
    ChMatrixDynamic<double> eigvects;  // eigenvectors, orthonormal in B
    ChVectorDynamic<double> eigvals;   // eigenvalues
    CompInfo info = CompInfo::NotComputed;
    int num_converged = 0;
    int num_iterations = 0;
    int num_operations = 0;
};

// The shift-and-invert operator has zero eigenvalues for the constraints, where the eigenvalues of the problem are
// infinite. Roundoff makes them small numbers: those below this fraction of the largest eigenvalue are taken for zero.
const double zero_eigval_tol = 1e-14;

// Find the eigenpairs closest to the shift, except those of the eigenvectors in V, with a Lanczos iteration that starts
// from a random vector. Infinite eigenvalues are left out, and nothing is computed if the norm of the operator is not above
// 'min_norm'.
LanczosResult RunLanczos(const ShiftInvertOp& shift_invert,
                         MassOp& mass,
                         const ChMatrixDynamic<double>& V,
                         double shift,
                         int num_modes,
                         int subspace_size,
                         unsigned long seed,
                         double min_norm,
                         int max_iterations,
                         double tolerance) {
    LanczosOperator op(shift_invert, mass, V);
    const Eigen::Index n = op.rows();
    LanczosResult result;
    result.eigvects.resize(n, 0);
    ChVectorDynamic<double> start = SimpleRandom<double>(seed).random_vec(n);
    ChVectorDynamic<double> x(n);
    ChVectorDynamic<double> Bx(n);
    ChVectorDynamic<double> y(n);

    // Estimate the norm of the operator (in the inner product of B) from its effect on the start vector, and scale the
    // operator to a norm of the order of one: Spectra compares eigenvalues and residuals with absolute numbers. The scale is
    // a power of two, which does not change the roundoff.
    mass.perform_op(start.data(), Bx.data());
    const double start_norm = std::sqrt(start.dot(Bx));
    op.perform_op(Bx.data(), y.data());
    mass.perform_op(y.data(), Bx.data());
    const double norm = std::sqrt(y.dot(Bx)) / start_norm;
    result.num_operations = 1;
    if (!(norm > min_norm))
        return result;
    const double scale = std::exp2(-std::round(std::log2(norm)));
    op.SetScale(scale);

    // With a zero shift (the operator does not use it), Spectra returns the eigenvalues (lambda - shift) / scale.
    SymGEigsShiftSolver<LanczosOperator, MassOp, GEigsMode::ShiftInvert> eigen_solver(op, mass, num_modes, subspace_size, 0.0);
    eigen_solver.init(start.data());
    result.num_converged = static_cast<int>(eigen_solver.compute(SortRule::LargestMagn, max_iterations, tolerance));
    result.info = eigen_solver.info();
    result.num_iterations = static_cast<int>(eigen_solver.num_iterations());
    result.num_operations += static_cast<int>(eigen_solver.num_operations());

    ChVectorDynamic<double> scaled_eigvals = eigen_solver.eigenvalues();
    ChMatrixDynamic<double> ritz_vectors = eigen_solver.eigenvectors();
    std::vector<int> finite;
    for (int i = 0; i < result.num_converged; i++) {
        if (std::abs(scaled_eigvals(i)) * zero_eigval_tol <= scaled_eigvals.cwiseAbs().minCoeff())
            finite.push_back(i);
    }

    // Purify the Ritz vectors: x <- (lambda - shift) * (A - shift * B)^-1 * B * x, then B-normalize.
    // With constraints, B is singular (zero block for the Lagrange multipliers), and the B-orthogonal Lanczos
    // iteration does not control the components of the Ritz vectors in the null space of B. One more application of
    // the shift-and-invert operator makes them consistent.
    result.eigvects.resize(n, finite.size());
    result.eigvals.resize(finite.size());
    for (int i = 0; i < static_cast<int>(finite.size()); i++) {
        x = ritz_vectors.col(finite[i]);
        mass.perform_op(x.data(), Bx.data());
        op.perform_op(Bx.data(), y.data());
        y *= scaled_eigvals(finite[i]);
        mass.perform_op(y.data(), Bx.data());
        result.eigvects.col(i) = y / std::sqrt(y.dot(Bx));
        result.eigvals(i) = shift + scale * scaled_eigvals(finite[i]);
    }

    return result;
}

}  // namespace

void ChGeneralizedEigenSolverSym::GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& freq) {
    freq.resize(eigvals.size());

    for (auto i = 0; i < eigvals.size(); i++) {
        freq(i) = GetNaturalFrequency(eigvals(i));
    }
}

int ChGeneralizedEigenSolverLanczos::Solve(const ChSparseMatrix& A,
                                           const ChSparseMatrix& B,
                                           ChMatrixDynamic<ScalarType>& eigvects,
                                           ChVectorDynamic<ScalarType>& eigvals,
                                           int num_modes,
                                           ScalarType shift) const {
    // The basis of the Krylov subspace is orthonormal in B, whose rows are zero for the constraints: it cannot have more
    // vectors than B has nonzero rows. It must have at least one more than the number of eigenpairs computed.
    int rank = 0;
    for (int i = 0; i < B.outerSize(); i++) {
        for (ChSparseMatrix::InnerIterator it(B, i); it; ++it) {
            if (it.value() != 0) {
                rank++;
                break;
            }
        }
    }
    num_modes = std::min(num_modes, rank - 1);
    if (num_modes < 1) {
        eigvects.resize(A.rows(), 0);
        eigvals.resize(0);
        return 0;
    }
    const int min_subspace_size = 20;
    const int m = std::min(std::max(2 * num_modes, min_subspace_size), rank);

    m_timer_eigen_setup.start();
    ShiftInvertOp op(getColMajorSparseMatrix(A), getColMajorSparseMatrix(B));
    MassOp Bop(getColMajorSparseMatrix(B));
    op.set_shift(shift);
    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();

    LanczosResult result = RunLanczos(op, Bop, ChMatrixDynamic<double>(A.rows(), 0), shift, num_modes, m, 0, 0.0, m_max_iterations, m_tolerance);
    eigvects = result.eigvects;
    eigvals = result.eigvals;

    // A Krylov method finds further eigenvectors of a repeated eigenvalue only through roundoff. If it converges before, an
    // eigenpair is missing, and one farther from the shift has taken its place. Look for the closest eigenpair among those
    // not found, from another start vector, and put it in the place of the farthest one found while it is closer. The seed
    // is far from that of the first iteration, since small seeds give correlated vectors.
    int num_missed = 0;
    int num_operations = result.num_operations;
    const int m_check = std::min(min_subspace_size, rank - num_modes);
    const bool check_missed = eigvals.size() == num_modes && m_check > 1;
    while (check_missed && num_missed < num_modes) {
        ChVectorDynamic<double> distance = (eigvals.array() - shift).abs();
        int farthest;
        distance.maxCoeff(&farthest);
        LanczosResult check = RunLanczos(op, Bop, eigvects, shift, 1, m_check, 1000 + num_missed, zero_eigval_tol / distance.minCoeff(), m_max_iterations, m_tolerance);
        num_operations += check.num_operations;
        if (check.eigvals.size() == 0 || !(std::abs(check.eigvals(0) - shift) < (1 - 1e-6) * distance(farthest)))
            break;
        eigvects.col(farthest) = check.eigvects.col(0);
        eigvals(farthest) = check.eigvals(0);
        num_missed++;
    }

    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();

    const int num_found = static_cast<int>(eigvals.size());
    if (m_sort_ritz_pairs)
        SortRitzPairs(eigvals, eigvects, [](const ChVectorDynamic<ScalarType>& eigv, int a, int b) { return std::abs(eigv(a)) < std::abs(eigv(b)); });

    if (m_verbose) {
        if (result.info != CompInfo::Successful) {
            std::cout << "Lanczos eigenvalue solver FAILED." << std::endl;
            if (result.info == CompInfo::NotComputed)
                std::cout << " Error: not computed." << std::endl;
            if (result.info == CompInfo::NotConverging)
                std::cout << " Error: not converging." << std::endl;
            if (result.info == CompInfo::NumericalIssue)
                std::cout << " Error: numerical issue." << std::endl;
        } else {
            std::cout << "Lanczos eigenvalue solver successful." << std::endl;
        }
        std::cout << " nconv   = " << result.num_converged << std::endl;
        std::cout << " niter   = " << result.num_iterations << std::endl;
        std::cout << " nops    = " << num_operations << std::endl;
        std::cout << " n_modes = " << num_modes << std::endl;
        std::cout << " missed  = " << num_missed << " (found by the check for repeated eigenvalues)" << std::endl;

        ChVectorDynamic<ScalarType> x(A.rows());
        ChVectorDynamic<ScalarType> Bx(A.rows());
        ChVectorDynamic<ScalarType> y(A.rows());
        for (int i = 0; i < num_found; i++) {
            x = eigvects.col(i);
            Bop.perform_op(x.data(), Bx.data());
            op.perform_op(Bx.data(), y.data());
            ChVectorDynamic<ScalarType> residual = y - x / (eigvals(i) - shift);
            std::cout << "   Eig " << i << "= " << eigvals(i) << "; res: " << residual.lpNorm<Eigen::Infinity>() << std::endl;
        }
    }

    m_timer_solution_postprocessing.stop();

    return num_found;
}

//-------------------------------------------------------------------------------------------------------------------

}  // end namespace chrono
