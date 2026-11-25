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

#include <numeric>
#include <iomanip>

#include "chrono/solver/ChSymGenEigenvalueSolver.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/core/ChMatrix.h"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <Spectra/SymGEigsShiftSolver.h>
#include <Spectra/MatOp/SymShiftInvert.h>
#include <Spectra/MatOp/SparseSymMatProd.h>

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

}  // namespace

void ChSymGenEigenvalueSolver::GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals,
                                                     ChVectorDynamic<double>& freq) {
    freq.resize(eigvals.size());

    for (auto i = 0; i < eigvals.size(); i++) {
        freq(i) = GetNaturalFrequency(eigvals(i));
    }
}

int ChSymGenEigenvalueSolverLanczos::Solve(const ChSparseMatrix& A,
                                           const ChSparseMatrix& B,
                                           ChMatrixDynamic<ScalarType>& eigvects,
                                           ChVectorDynamic<ScalarType>& eigvals,
                                           int num_modes,
                                           ScalarType shift) const {
    m_timer_eigen_setup.start();

    int m = 2 * num_modes >= 20 ? 2 * num_modes : 20;  // minimum subspace size
    if (m > A.rows() - 1)
        m = A.rows() - 1;
    if (m <= num_modes)
        m = num_modes + 1;

    // Construct matrix operation objects using the wrapper classes
    using OpType = SymShiftInvert<double, Eigen::Sparse, Eigen::Sparse>;
    using BOpType = SparseSymMatProd<double>;
    OpType op(getColMajorSparseMatrix(A), getColMajorSparseMatrix(B));
    BOpType Bop(getColMajorSparseMatrix(B));

    // Eigen::SparseMatrix<double> A_colMajor = A;
    // Eigen::SparseMatrix<double> B_colMajor = B;
    // OpType op(A_colMajor, B_colMajor);
    // BOpType Bop(B_colMajor);

    SymGEigsShiftSolver<OpType, BOpType, GEigsMode::ShiftInvert> eigen_solver(op, Bop, num_modes, m, shift);

    eigen_solver.init();
    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();
    int nconv = eigen_solver.compute(SortRule::LargestMagn, max_iterations, tolerance);
    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();

    if (sort_ritz_pairs) {
        auto perm = GetPermutationMatrix(nconv, [&](int a, int b) {
            return std::abs(eigen_solver.eigenvalues()[a]) < std::abs(eigen_solver.eigenvalues()[b]);
        });
        eigvects = eigen_solver.eigenvectors() * perm;
        eigvals = perm.transpose() * eigen_solver.eigenvalues();
    } else {
        eigvects = eigen_solver.eigenvectors();
        eigvals = eigen_solver.eigenvalues();
    }

    // Purify the Ritz vectors: x <- (lambda - shift) * (A - shift * B)^-1 * B * x, then B-normalize.
    // With constraints, B is singular (zero block for the Lagrange multipliers), and the B-orthogonal Lanczos
    // iteration does not control the components of the Ritz vectors in the null space of B. One more application of
    // the shift-and-invert operator, whose factorization is still held by 'op', makes them consistent.
    {
        ChVectorDynamic<ScalarType> x(A.rows());
        ChVectorDynamic<ScalarType> Bx(A.rows());
        ChVectorDynamic<ScalarType> y(A.rows());
        for (int i = 0; i < eigvects.cols(); i++) {
            x = eigvects.col(i);
            Bop.perform_op(x.data(), Bx.data());
            op.perform_op(Bx.data(), y.data());
            y *= eigvals(i) - shift;
            Bop.perform_op(y.data(), Bx.data());
            eigvects.col(i) = y / std::sqrt(y.dot(Bx));
        }
    }

    if (verbose) {
        if (eigen_solver.info() != CompInfo::Successful) {
            std::cout << "Lanczos eigenvalue solver FAILED." << std::endl;
            if (eigen_solver.info() == CompInfo::NotComputed)
                std::cout << " Error: not computed." << std::endl;
            if (eigen_solver.info() == CompInfo::NotConverging)
                std::cout << " Error: not converging." << std::endl;
            if (eigen_solver.info() == CompInfo::NumericalIssue)
                std::cout << " Error: numerical issue." << std::endl;
            std::cout << " nconv  = " << nconv << std::endl;
            std::cout << " niter  = " << eigen_solver.num_iterations() << std::endl;
            std::cout << " nops   = " << eigen_solver.num_operations() << std::endl;
            return false;
        } else {
            std::cout << "Lanczos eigenvalue solver successful." << std::endl;
            std::cout << " nconv   = " << nconv << std::endl;
            std::cout << " niter   = " << eigen_solver.num_iterations() << std::endl;
            std::cout << " nops    = " << eigen_solver.num_operations() << std::endl;
            std::cout << " n_modes = " << num_modes << std::endl;
        }

        ChVectorDynamic<ScalarType> resCallback(A.rows());

        for (int i = 0; i < nconv; i++) {
            ChVectorDynamic<ScalarType> Bx(eigvects.col(i).rows());
            ChVectorDynamic<ScalarType> AsigmaBinv_Bx(eigvects.col(i).rows());
            // it is necessary to copy the eigenvector instead of using eigvects.col(i).data()
            ChVectorDynamic<ScalarType> cur_eigvect = eigvects.col(i);
            Bop.perform_op(cur_eigvect.data(), Bx.data());
            op.perform_op(Bx.data(), AsigmaBinv_Bx.data());
            resCallback = AsigmaBinv_Bx - eigvects.col(i) / (eigvals(i) - shift);
            std::cout << "   Eig " << i << "= " << eigvals(i) << "; res: " << resCallback.lpNorm<Eigen::Infinity>()
                      << std::endl;
        }
    }

    m_timer_solution_postprocessing.stop();

    return nconv;
}

//-------------------------------------------------------------------------------------------------------------------

}  // end namespace chrono
