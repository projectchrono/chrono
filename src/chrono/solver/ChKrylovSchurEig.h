// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2022 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Krylov-Schur method of G. W. Stewart, "A Krylov-Schur algorithm for large
// eigenproblems", SIAM J. Matrix Anal. Appl. 23(3):601-614, 2001.
// =============================================================================
// Authors: Alessandro Tasora
// =============================================================================

#ifndef CH_KRYLOV_SCHUR_EIG_H
#define CH_KRYLOV_SCHUR_EIG_H

#include <complex>
#include <memory>

#include "chrono/core/ChApiCE.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Krylov-Schur method for the eigenvalues of largest magnitude of a linear operator.
/// The operator A is given only through the products A*x (see Operator). The method finds the eigenvalues of A with
/// the largest magnitude, and their eigenvectors, in complex arithmetic. Applied to the shift-and-invert operator of a
/// generalized eigenvalue problem (see ShiftInvertOperator), it finds the eigenvalues of that problem closest to the
/// shift. See G. W. Stewart, "A Krylov-Schur algorithm for large eigenproblems", SIAM J. Matrix Anal. Appl.
/// 23(3):601-614, 2001.
/// A repeated eigenvalue is found with all its independent eigenvectors. A Krylov subspace contains only one of them, and
/// roundoff adds the others late or not at all; the method therefore looks for the eigenvalues that it missed in further
/// subspaces, from start vectors orthogonal to the eigenvectors already found.
class ChApi ChKrylovSchurEig {
  public:
    /// Interface for the linear operator whose eigenvalues are computed.
    /// A derived class implements the product y = A*x; how A is stored (dense, sparse, factorized) is up to it.
    class ChApi Operator {
      public:
        virtual ~Operator() {}

        /// Compute the product y = A*x.
        /// The vector y has the size of x when the function is called.
        virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) = 0;
    };

    /// Shift-and-invert operator of a generalized eigenvalue problem with sparse matrices and a complex shift.
    /// For the problem As*v = lambda*Bs*v and the shift sigma, the operator is A = (As - sigma*Bs)^-1 * Bs, whose
    /// eigenvalues are 1/(lambda - sigma). Each product A*x solves a linear system with the matrix As - sigma*Bs, which
    /// the constructor factorizes once.
    class ChApi ShiftInvertOperator : public Operator {
      public:
        /// Construct the operator and factorize As - sigma*Bs with the given direct solver.
        /// Throws std::invalid_argument if the factorization fails, as when sigma is an eigenvalue or almost one.
        ShiftInvertOperator(const ChSparseMatrix& As,                               ///< matrix As
                            const ChSparseMatrix& Bs,                               ///< matrix Bs
                            std::complex<double> sigma,                             ///< shift
                            std::shared_ptr<ChDirectSolverLScomplex> linear_solver  ///< direct solver for As - sigma*Bs
        );

        /// Compute the product y = A*x.
        virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) override;

      private:
        Eigen::SparseMatrix<std::complex<double>, Eigen::ColMajor> m_B;  ///< matrix Bs, in complex form
        std::shared_ptr<ChDirectSolverLScomplex> m_linear_solver;        ///< factorization of As - sigma*Bs
    };

    ChKrylovSchurEig();

    /// Set the maximum number of iterations (restarts) of the method (default: 500).
    /// The method also ends if no further eigenvalue converges in 40 iterations.
    void SetMaxIterations(int max_iterations) { m_max_iterations = max_iterations; }

    /// Set the convergence tolerance, relative to the magnitude of each eigenvalue (default: 1e-6).
    void SetTolerance(double tolerance) { m_tolerance = tolerance; }

    /// Compute the eigenvalues of largest magnitude of the operator, and their eigenvectors.
    /// The size of the problem is the size of v0. Only the converged eigenpairs are returned, GetNumConverged() of them
    /// (num_eigs if the method converged), by decreasing magnitude of the eigenvalues. The zero eigenvalues of a singular
    /// operator are not computed. Returns true if all requested eigenvalues converged. The sizes must satisfy
    /// 1 <= num_eigs < subspace_size <= v0.size(), or, for all eigenvalues, num_eigs = subspace_size = v0.size();
    /// otherwise, std::invalid_argument is thrown.
    bool Solve(Operator& op,                                     ///< operator A
               const ChVectorDynamic<std::complex<double>>& v0,  ///< start vector of the Krylov subspace (e.g., random)
               int num_eigs,                                     ///< number of requested eigenvalues
               int subspace_size,                                ///< largest dimension of the Krylov subspace
               ChMatrixDynamic<std::complex<double>>& eigvects,  ///< eigenvectors, as columns (resized)
               ChVectorDynamic<std::complex<double>>& eigvals    ///< eigenvalues (resized)
    );

    /// Get the number of converged eigenvalues in the last call to Solve().
    int GetNumConverged() const { return m_num_converged; }

    /// Get the number of iterations (restarts) used in the last call to Solve().
    int GetNumIterations() const { return m_num_iterations; }

    /// Get the number of eigenvalues that the first search missed in the last call to Solve().
    /// They are copies of repeated eigenvalues, found by the search in further subspaces.
    int GetNumMissed() const { return m_num_missed; }

  private:
    int m_max_iterations;  ///< maximum number of iterations
    double m_tolerance;    ///< convergence tolerance
    int m_num_converged;   ///< number of converged eigenvalues in the last call to Solve()
    int m_num_iterations;  ///< number of iterations in the last call to Solve()
    int m_num_missed;      ///< number of eigenvalues missed by the first search in the last call to Solve()
};

/// @} chrono_solver

}  // end namespace chrono

#endif
