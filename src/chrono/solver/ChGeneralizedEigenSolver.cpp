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
// Authors: Alessandro Tasora, Dario Mangoni
// =============================================================================

#include <algorithm>
#include <iostream>
#include <vector>

#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/solver/ChKrylovSchurEig.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/core/ChMatrix.h"

#include <Eigen/Core>
#include <Eigen/SparseCore>

using namespace Eigen;

namespace chrono {

namespace {

// Shift-and-invert operator of a generalized eigenvalue problem, on the unknowns that the matrix B multiplies.
// The operator (A - sigma*B)^-1 * B depends on the unknowns with nonzero columns in B only. The others, such as the Lagrange
// multipliers of constraints, add nothing but zero eigenvalues to it, the infinite eigenvalues of the problem, which
// roundoff can turn into spurious ones.
class ReducedShiftInvertOperator : public ChKrylovSchurEig::Operator {
  public:
    ReducedShiftInvertOperator(const ChSparseMatrix& A,
                               const ChSparseMatrix& B,
                               std::complex<double> sigma,
                               std::shared_ptr<ChDirectSolverLScomplex> linear_solver,
                               const std::vector<int>& unknowns)
        : m_operator(A, B, sigma, linear_solver), m_unknowns(unknowns), m_x(A.rows()), m_y(A.rows()) {}

    virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) override { y = ApplyFull(x)(m_unknowns); }

    // The product with all unknowns: for an eigenvector x of this operator, an eigenvector of the problem.
    const ChVectorDynamic<std::complex<double>>& ApplyFull(const ChVectorDynamic<std::complex<double>>& x) {
        m_x.setZero();
        m_x(m_unknowns) = x;
        m_operator.Apply(m_x, m_y);
        return m_y;
    }

  private:
    ChKrylovSchurEig::ShiftInvertOperator m_operator;
    const std::vector<int> m_unknowns;
    ChVectorDynamic<std::complex<double>> m_x;
    ChVectorDynamic<std::complex<double>> m_y;
};

}  // namespace

void ChGeneralizedEigenSolver::GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& natural_freq) {
    natural_freq.resize(eigvals.size());

    for (int i = 0; i < eigvals.size(); ++i) {
        natural_freq(i) = GetNaturalFrequency(eigvals(i));
    }
}

void ChGeneralizedEigenSolver::GetDampedFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damped_freq) {
    damped_freq.resize(eigvals.size());

    for (int i = 0; i < eigvals.size(); ++i) {
        damped_freq(i) = eigvals(i).imag() / CH_2PI;
    }
}

void ChGeneralizedEigenSolver::GetDampingRatios(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damp_ratios) {
    damp_ratios.resize(eigvals.size());

    for (int i = 0; i < eigvals.size(); ++i) {
        damp_ratios(i) = -eigvals(i).real() / std::abs(eigvals(i));
    }
}

ChGeneralizedEigenSolverKrylovSchur::ChGeneralizedEigenSolverKrylovSchur(std::shared_ptr<ChDirectSolverLScomplex> linear_solver) : m_linear_solver(linear_solver) {}

int ChGeneralizedEigenSolverKrylovSchur::Solve(const ChSparseMatrix& A,  ///< input A matrix
                                               const ChSparseMatrix& B,  ///< input B matrix
                                               ChMatrixDynamic<ScalarType>& eigvects,
                                               ChVectorDynamic<ScalarType>& eigvals,
                                               int num_modes,
                                               ScalarType sigma) const {
    // The unknowns that B multiplies: the problem has at most as many finite eigenvalues
    std::vector<bool> multiplied(B.cols(), false);
    for (int i = 0; i < B.outerSize(); i++) {
        for (ChSparseMatrix::InnerIterator it(B, i); it; ++it) {
            if (it.value() != 0)
                multiplied[it.col()] = true;
        }
    }
    std::vector<int> unknowns;
    for (int i = 0; i < B.cols(); i++) {
        if (multiplied[i])
            unknowns.push_back(i);
    }
    const int n = static_cast<int>(unknowns.size());

    num_modes = std::min(num_modes, n);
    if (num_modes < 1) {
        eigvects.resize(A.rows(), 0);
        eigvals.resize(0);
        return 0;
    }

    // Dimension of the Krylov subspace
    const int m = std::min(std::max(2 * num_modes, m_min_subspace_size), n);

    // Setup the Krylov Schur solver:
    m_timer_eigen_setup.start();
    ChVectorDynamic<ScalarType> v1;
    v1.setRandom(n);  // note: to make deterministic may be preceded by something like  std::srand((unsigned int)1234567);

    // Shift-and-invert operator of the generalized eigenvalue problem
    ReducedShiftInvertOperator op(A, B, sigma, m_linear_solver, unknowns);

    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();

    ChKrylovSchurEig eigen_solver;
    eigen_solver.SetMaxIterations(m_max_iterations);
    eigen_solver.SetTolerance(m_tolerance);
    ChMatrixDynamic<ScalarType> op_eigvects;
    ChVectorDynamic<ScalarType> op_eigvals;
    bool converged = eigen_solver.Solve(op, v1, num_modes, m, op_eigvects, op_eigvals);
    int niter = eigen_solver.GetNumIterations();

    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();

    // The eigenvalues come by decreasing magnitude. Infinite eigenvalues of the problem are zero eigenvalues of the operator,
    // up to roundoff: leave them out.
    int nconv = 0;
    while (nconv < op_eigvals.size() && std::abs(op_eigvals(nconv)) > 1e-14 * std::abs(op_eigvals(0)))
        nconv++;

    // Eigenpairs of the problem: the eigenvalues are transformed back, and one more product with the operator gives the
    // eigenvectors with all unknowns
    eigvals.resize(nconv);
    eigvects.resize(A.rows(), nconv);
    for (int i = 0; i < nconv; ++i) {
        eigvals(i) = (1.0 / op_eigvals(i)) + sigma;
        eigvects.col(i) = (op.ApplyFull(op_eigvects.col(i)) / op_eigvals(i)).normalized();
    }

    if (m_sort_ritz_pairs)
        SortRitzPairs(eigvals, eigvects, [](const ChVectorDynamic<ScalarType>& eigv, int a, int b) {
            return std::abs(eigv(a)) < std::abs(eigv(b));
        });

    m_timer_solution_postprocessing.stop();

    if (m_verbose) {
        if (!converged) {
            std::cout << "KrylovSchurEig FAILED." << std::endl;
            std::cout << " shift   = (" << sigma.real() << "," << sigma.imag() << ")" << std::endl;
            std::cout << " nconv = " << nconv << std::endl;
            std::cout << " niter = " << niter << std::endl;
        } else {
            std::cout << "KrylovSchurEig successful." << std::endl;
            std::cout << " shift   = (" << sigma.real() << "," << sigma.imag() << ")" << std::endl;
            std::cout << " nconv   = " << nconv << std::endl;
            std::cout << " niter   = " << niter << std::endl;
            std::cout << " missed  = " << eigen_solver.GetNumMissed() << " (found by the search for repeated eigenvalues)" << std::endl;
        }

        ChVectorDynamic<ScalarType> resCallback(A.rows());
        for (int i = 0; i < nconv; i++) {
            ChVectorDynamic<ScalarType> v = eigvects.col(i);
            resCallback = op.ApplyFull(v(unknowns)) - v / (eigvals(i) - sigma);
            std::cout << "   Eig " << i << "= " << eigvals(i).real() << ", " << eigvals(i).imag() << "i "
                      << "   freq= " << GetNaturalFrequency(eigvals(i)) << " Hz"
                      << "; res: " << resCallback.lpNorm<Eigen::Infinity>() << std::endl;
        }
    }

    return nconv;
}

}  // end namespace chrono
