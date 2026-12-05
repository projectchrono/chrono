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

#include <iomanip>

#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/solver/ChKrylovSchurEig.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/core/ChMatrix.h"

#include <Eigen/Core>
#include <Eigen/SparseCore>

using namespace Eigen;

namespace chrono {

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
    // The Krylov subspace has at most A.rows() - 1 dimensions, at least one more than the number of eigenvalues computed
    int m = std::max(2 * num_modes, m_min_subspace_size);
    if (m > A.rows() - 1)
        m = A.rows() - 1;
    if (num_modes > m - 1)
        num_modes = m - 1;
    if (num_modes < 1) {
        eigvects.resize(A.rows(), 0);
        eigvals.resize(0);
        return 0;
    }

    // Setup the Krylov Schur solver:
    m_timer_eigen_setup.start();
    // ChVectorDynamic<ScalarType> eigen_values;
    // ChMatrixDynamic<ScalarType> eigen_vectors;
    ChVectorDynamic<ScalarType> v1;
    v1.setRandom(A.cols());  // note: to make deterministic may be preceded by something like  std::srand((unsigned
                             // int)1234567);

    // Shift-and-invert operator of the generalized eigenvalue problem
    ChKrylovSchurEig::ShiftInvertOperator op(A, B, sigma, m_linear_solver);

    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();

    ChKrylovSchurEig eigen_solver;
    eigen_solver.SetMaxIterations(m_max_iterations);
    eigen_solver.SetTolerance(m_tolerance);
    bool converged = eigen_solver.Solve(op, v1, num_modes, m, eigvects, eigvals);
    int nconv = eigen_solver.GetNumConverged();
    int niter = eigen_solver.GetNumIterations();

    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();

    // Restore eigenvals, trasform back from shift-inverted problem to original problem:
    for (int i = 0; i < eigvals.rows(); ++i) {
        eigvals(i) = (1.0 / eigvals(i)) + sigma;
    }

    if (m_sort_ritz_pairs)
        SortRitzPairs(eigvals, eigvects, [](const ChVectorDynamic<ScalarType>& eigv, int a, int b) {
            return std::abs(eigv(a)) < std::abs(eigv(b));
        });

    // auto perm = GetPermutationMatrix(nconv, [&](int a, int b) {
    //     return std::abs(eigvals[a]) < std::abs(eigvals[b]);
    // });
    // eigvects = eigvects * perm;
    // eigvals = perm.transpose() * eigvals;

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
        }

        ChVectorDynamic<ScalarType> resCallback(A.rows());
        for (int i = 0; i < nconv; i++) {
            ChVectorDynamic<ScalarType> temp(A.rows());
            op.Apply(eigvects.col(i), temp);
            resCallback = temp - eigvects.col(i) / (eigvals(i) - sigma);
            std::cout << "   Eig " << i << "= " << eigvals(i).real() << ", " << eigvals(i).imag() << "i "
                      << "   freq= " << GetNaturalFrequency(eigvals(i)) << " Hz"
                      << "; res: " << resCallback.lpNorm<Eigen::Infinity>() << std::endl;
        }
    }

    return nconv;
}

}  // end namespace chrono
