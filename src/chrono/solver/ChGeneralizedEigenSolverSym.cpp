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
#include <limits>
#include <vector>

#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"
#include "chrono/solver/ChModeSearch.h"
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

// Shift-and-invert operator x -> -(K - t*M)^-1 * x of an undamped system with constraints, with the current factorization of its
// modal problem. Applied to M * x, it has the eigenvalues 1 / (lambda + t), where lambda = -w^2 for the angular frequencies w.
class ModalShiftInvertOp {
  public:
    ModalShiftInvertOp(const ChModalProblem& problem) : m_problem(problem) {}

    Eigen::Index rows() const { return m_problem.GetNumCoordinates(); }
    Eigen::Index cols() const { return m_problem.GetNumCoordinates(); }

    void perform_op(const double* x_in, double* y_out) const {
        Eigen::Map<const ChVectorDynamic<double>> x(x_in, rows());
        Eigen::Map<ChVectorDynamic<double>> y(y_out, rows());
        y = -m_problem.Solve(x).topRows(rows());
    }

  private:
    const ChModalProblem& m_problem;
};

// Operator of the Lanczos iteration, x -> scale * P * (A - shift * B)^-1 * P' * x, where P = I - V * V' * B projects onto
// the complement of a set V of known eigenvectors, orthonormal in B. Applied to B * x, it has the eigenvalues
// scale / (lambda - shift), but zero for the eigenvectors in V. Projecting on both sides keeps it symmetric in the inner
// product of B, although the eigenvectors in V are only as accurate as the tolerance of the solver.
template <typename ShiftInvertType>
class LanczosOperator {
  public:
    using Scalar = double;

    LanczosOperator(const ShiftInvertType& shift_invert, const MassOp& mass, const ChMatrixDynamic<double>& V) : m_shift_invert(shift_invert), m_mass(mass), m_V(V), m_scale(1) {}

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
    const ShiftInvertType& m_shift_invert;
    const MassOp& m_mass;
    const ChMatrixDynamic<double>& m_V;
    double m_scale;
};

// Settings of a Lanczos iteration.
struct LanczosSettings {
    int max_iterations;  // maximum number of iterations
    double tolerance;    // convergence tolerance
    double max_eigval;   // largest magnitude of a finite eigenvalue (infinity if not known)
};

// Eigenpairs found by a Lanczos iteration.
struct LanczosResult {
    ChMatrixDynamic<double> eigvects;  // eigenvectors, orthonormal in B
    ChVectorDynamic<double> eigvals;   // eigenvalues
    CompInfo info = CompInfo::NotComputed;
    int num_converged = 0;
    int num_iterations = 0;
    int num_operations = 0;
    int num_missed = 0;  // number of eigenpairs found by the check for repeated eigenvalues
};

// The shift-and-invert operator has zero eigenvalues for the constraints, where the eigenvalues of the problem are
// infinite. Roundoff makes them small numbers: those below this fraction of the largest eigenvalue are taken for zero.
const double zero_eigval_tol = 1e-14;

// Find the eigenpairs closest to the shift, except those of the eigenvectors in V, with a Lanczos iteration that starts
// from a random vector. Infinite eigenvalues are left out, and nothing is computed if the norm of the operator is not above
// 'min_norm'.
template <typename ShiftInvertType>
LanczosResult RunLanczos(const ShiftInvertType& shift_invert,
                         MassOp& mass,
                         const ChMatrixDynamic<double>& V,
                         double shift,
                         int num_modes,
                         int subspace_size,
                         unsigned long seed,
                         double min_norm,
                         const LanczosSettings& settings) {
    LanczosOperator<ShiftInvertType> op(shift_invert, mass, V);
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
    SymGEigsShiftSolver<LanczosOperator<ShiftInvertType>, MassOp, GEigsMode::ShiftInvert> eigen_solver(op, mass, num_modes, subspace_size, 0.0);
    eigen_solver.init(start.data());
    result.num_converged = static_cast<int>(eigen_solver.compute(SortRule::LargestMagn, settings.max_iterations, settings.tolerance));
    result.info = eigen_solver.info();
    result.num_iterations = static_cast<int>(eigen_solver.num_iterations());
    result.num_operations += static_cast<int>(eigen_solver.num_operations());

    ChVectorDynamic<double> scaled_eigvals = eigen_solver.eigenvalues();
    ChMatrixDynamic<double> ritz_vectors = eigen_solver.eigenvectors();
    std::vector<int> finite;
    for (int i = 0; i < result.num_converged; i++) {
        const bool is_finite = std::isfinite(settings.max_eigval) ? std::abs(shift + scale * scaled_eigvals(i)) <= settings.max_eigval
                                                                  : std::abs(scaled_eigvals(i)) * zero_eigval_tol <= scaled_eigvals.cwiseAbs().minCoeff();
        if (is_finite)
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

// Append the columns of W to those of V.
ChMatrixDynamic<double> AppendColumns(const ChMatrixDynamic<double>& V, const ChMatrixDynamic<double>& W) {
    ChMatrixDynamic<double> VW(V.rows(), V.cols() + W.cols());
    VW << V, W;
    return VW;
}

// Find the eigenpair that remains if all others are known, those of the eigenvectors in V. The operator of the Lanczos iteration
// then maps every vector to a multiple of the remaining eigenvector. The eigenpair is added to 'result' if its eigenvalue is
// finite.
template <typename ShiftInvertType>
void FindLastEigenpair(const ShiftInvertType& shift_invert,
                       MassOp& mass,
                       const ChMatrixDynamic<double>& V,
                       double shift,
                       double min_norm,
                       const LanczosSettings& settings,
                       LanczosResult& result) {
    LanczosOperator<ShiftInvertType> op(shift_invert, mass, V);
    const Eigen::Index n = op.rows();
    ChVectorDynamic<double> x = SimpleRandom<double>(2000).random_vec(n);
    ChVectorDynamic<double> y(n);
    ChVectorDynamic<double> Bx(n);
    ChVectorDynamic<double> By(n);
    double eigval = 0;
    for (int i = 0; i < 3; i++) {
        mass.perform_op(x.data(), Bx.data());
        op.perform_op(Bx.data(), y.data());
        mass.perform_op(y.data(), By.data());
        result.num_operations++;
        const double norm = std::sqrt(y.dot(By));
        if (!(norm > min_norm * std::sqrt(x.dot(Bx))))
            return;
        eigval = shift + x.dot(Bx) / x.dot(By);
        x = y / norm;
    }
    if (!(std::abs(eigval) <= settings.max_eigval))
        return;
    const int num_found = static_cast<int>(result.eigvals.size());
    result.eigvals.conservativeResize(num_found + 1);
    result.eigvects.conservativeResize(n, num_found + 1);
    result.eigvals(num_found) = eigval;
    result.eigvects.col(num_found) = x;
}

// Find the num_modes eigenpairs closest to the shift, except those of the known eigenvectors in V. The number of the others is
// at most 'rank', the number of nonzero rows of B less that of the known eigenvectors.
template <typename ShiftInvertType>
LanczosResult
FindEigenpairs(const ShiftInvertType& shift_invert, MassOp& mass, const ChMatrixDynamic<double>& V, double shift, int num_modes, int rank, const LanczosSettings& settings) {
    LanczosResult result;
    result.info = CompInfo::Successful;
    result.eigvects.resize(shift_invert.rows(), 0);

    // The basis of the Krylov subspace is orthonormal in B, whose rows are zero for the constraints: it cannot have more
    // vectors than B has nonzero rows. It must have at least one more than the number of eigenpairs computed.
    const int min_subspace_size = 20;
    const int num_lanczos = std::min(num_modes, rank - 1);
    if (num_lanczos > 0)
        result = RunLanczos(shift_invert, mass, V, shift, num_lanczos, std::min(std::max(2 * num_lanczos, min_subspace_size), rank), 0, 0.0, settings);

    // A Krylov method finds further eigenvectors of a repeated eigenvalue only through roundoff. If it converges before, an
    // eigenpair is missing, and one farther from the shift has taken its place. Look for the closest eigenpair among those
    // not found, from another start vector, and put it in the place of the farthest one found while it is closer. The seed
    // is far from that of the first iteration, since small seeds give correlated vectors.
    const int m_check = std::min(min_subspace_size, rank - num_lanczos);
    const bool check_missed = num_lanczos > 0 && result.eigvals.size() == num_lanczos && m_check > 1;
    while (check_missed && result.num_missed < num_lanczos) {
        const ChVectorDynamic<double> distance = (result.eigvals.array() - shift).abs();
        int farthest;
        distance.maxCoeff(&farthest);
        const LanczosResult check =
            RunLanczos(shift_invert, mass, AppendColumns(V, result.eigvects), shift, 1, m_check, 1000 + result.num_missed, zero_eigval_tol / distance.minCoeff(), settings);
        result.num_operations += check.num_operations;
        if (check.eigvals.size() == 0 || !(std::abs(check.eigvals(0) - shift) < (1 - 1e-6) * distance(farthest)))
            break;
        result.eigvects.col(farthest) = check.eigvects.col(0);
        result.eigvals(farthest) = check.eigvals(0);
        result.num_missed++;
    }

    // The iteration cannot find the last of all eigenpairs
    if (rank > 0 && num_modes >= rank && result.eigvals.size() == rank - 1) {
        const double min_norm = rank > 1 ? zero_eigval_tol / (result.eigvals.array() - shift).abs().minCoeff() : 0;
        FindLastEigenpair(shift_invert, mass, AppendColumns(V, result.eigvects), shift, min_norm, settings, result);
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
    // B has a zero row for each constraint: the number of finite eigenvalues is at most that of the other rows
    int rank = 0;
    for (int i = 0; i < B.outerSize(); i++) {
        for (ChSparseMatrix::InnerIterator it(B, i); it; ++it) {
            if (it.value() != 0) {
                rank++;
                break;
            }
        }
    }
    num_modes = std::min(num_modes, rank);
    if (num_modes < 1) {
        eigvects.resize(A.rows(), 0);
        eigvals.resize(0);
        return 0;
    }

    m_timer_eigen_setup.start();
    ShiftInvertOp op(getColMajorSparseMatrix(A), getColMajorSparseMatrix(B));
    MassOp Bop(getColMajorSparseMatrix(B));
    op.set_shift(shift);
    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();
    const LanczosSettings settings{m_max_iterations, m_tolerance, std::numeric_limits<double>::infinity()};
    const LanczosResult result = FindEigenpairs(op, Bop, ChMatrixDynamic<double>(A.rows(), 0), shift, num_modes, rank, settings);
    eigvects = result.eigvects;
    eigvals = result.eigvals;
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
        std::cout << " nops    = " << result.num_operations << std::endl;
        std::cout << " n_modes = " << num_modes << std::endl;
        std::cout << " missed  = " << result.num_missed << " (found by the check for repeated eigenvalues)" << std::endl;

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

// -----------------------------------------------------------------------------
// Modes of an undamped system.

int ChGeneralizedEigenSolverSym::SolveUndamped(const ChSparseMatrix& M,
                                               const ChSparseMatrix& K,
                                               const ChSparseMatrix& Cq,
                                               ChMatrixDynamic<ScalarType>& eigvects,
                                               ChVectorDynamic<ScalarType>& eigvals,
                                               const std::list<std::pair<int, double>>& requests,
                                               bool scaleCq,
                                               bool positions_only) const {
    return SolveUndampedGeneralized(*this, M, K, Cq, eigvects, eigvals, requests, scaleCq, positions_only);
}

namespace {

// Search for the modes of an undamped system with the Lanczos method.
class LanczosModeSearch : public ChUndampedModeSearch<double> {
  public:
    LanczosModeSearch(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq, bool scale_constraints, double tolerance, int max_iterations)
        : ChUndampedModeSearch<double>(M, K, Cq, scale_constraints, tolerance, max_iterations), m_mass(getColMajorSparseMatrix(m_problem.GetMassMatrix())), m_low_shift(0) {}

    virtual void Setup() override {
        ChUndampedModeSearch<double>::Setup();
        m_low_shift = m_problem.GetShift();
    }

  private:
    // The shift of the rigid-body modes: their factorization serves the elastic modes of lowest frequency as well.
    virtual double GetLowShift() const override { return m_low_shift; }

    virtual void SetupOperator(double shift) override {
        if (!m_problem.IsFactorized(shift))
            m_problem.Factorize(shift);
    }

    virtual ChVectorDynamic<double> ApplyOperator(const ChVectorDynamic<double>& x) override { return m_problem.Solve(m_problem.GetMassMatrix() * x).topRows(x.size()); }

    virtual ChVectorDynamic<double> GetMultipliers(const Mode& mode) override { return m_problem.GetMultipliers(mode.lambda, mode.u); }

    virtual void FindElasticModes(int num_modes, int num_elastic, double w2, std::vector<Mode>& modes) override {
        const double shift = m_problem.GetShift();
        const double offset = std::abs(shift - w2);
        const size_t num_rigid = modes.size();
        const int rank = m_problem.GetNumMasses() - static_cast<int>(num_rigid);
        const LanczosSettings settings{m_max_iterations, m_tolerance, m_problem.GetFrequencyLimit()};
        const ModalShiftInvertOp op(m_problem);

        // The iteration finds the modes closest to the shift. If this was moved from w2, the modes closest to w2 may be others:
        // they are complete if all modes as close to w2 as the last one wanted are among those found
        int num = shift > 0 && offset > 0 ? num_elastic + 1 : num_elastic;
        while (true) {
            const LanczosResult result = FindEigenpairs(op, m_mass, m_rigid_body_modes, -shift, num, rank, settings);
            const int num_found = static_cast<int>(result.eigvals.size());
            m_status.converged = result.info == CompInfo::Successful;
            m_status.shift = -shift;
            m_status.num_iterations += result.num_iterations;
            m_status.num_missed += result.num_missed;

            modes.resize(num_rigid);
            double farthest = 0;
            for (int i = 0; i < num_found; i++) {
                modes.push_back({result.eigvals(i), std::abs(result.eigvals(i) + w2), -1, result.eigvects.col(i), {}});
                farthest = std::max(farthest, std::abs(result.eigvals(i) + shift));
            }
            if (offset == 0 || num_found < num || num >= rank)
                return;
            std::vector<double> distances;
            for (const auto& mode : modes)
                distances.push_back(mode.distance);
            if (static_cast<int>(distances.size()) >= num_modes) {
                std::nth_element(distances.begin(), distances.begin() + num_modes - 1, distances.end());
                if (farthest >= (1 - 1e-6) * distances[num_modes - 1] + offset)
                    return;
            }
            num += std::max(4, num / 4);
        }
    }

    MassOp m_mass;       // products with the mass matrix
    double m_low_shift;  // shift of the rigid-body modes
};

}  // namespace

int ChGeneralizedEigenSolverLanczos::SolveUndamped(const ChSparseMatrix& M,
                                                   const ChSparseMatrix& K,
                                                   const ChSparseMatrix& Cq,
                                                   ChMatrixDynamic<ScalarType>& eigvects,
                                                   ChVectorDynamic<ScalarType>& eigvals,
                                                   const std::list<std::pair<int, double>>& requests,
                                                   bool scaleCq,
                                                   bool positions_only) const {
    LanczosModeSearch search(M, K, Cq, scaleCq, m_tolerance, m_max_iterations);
    return SolveModes(search, requests, positions_only, eigvects, eigvals);
}

}  // end namespace chrono
