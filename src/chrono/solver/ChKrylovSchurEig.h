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
#include <functional>
#include <memory>
#include <utility>
#include <vector>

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

    /// Linear system with constraints, for the shift-and-invert operators of the problems of a modal analysis.
    /// This is [S, Cq'; Cq, 0]*[u; mu] = [f; 0], where S is a combination of the matrices of the problem. The constraints are
    /// scaled to the size of the entries of S, and they may be redundant.
    class ChApi ConstrainedSystem {
      public:
        /// Construct the system for S = sum(factor*matrix) and factorize its matrix with the given direct solver.
        /// Throws std::invalid_argument if the factorization fails.
        ConstrainedSystem(const std::vector<std::pair<std::complex<double>, const ChSparseMatrix*>>& terms,  ///< factors and matrices
                          const ChSparseMatrix& Cq,                                                          ///< constraint Jacobian
                          std::shared_ptr<ChDirectSolverLScomplex> linear_solver                             ///< direct solver
        );

        /// Solve the system for the given right-hand side f.
        void Solve(const ChVectorDynamic<std::complex<double>>& f);

        /// Get the positions u of the last solution.
        auto GetPositions() const { return m_linear_solver->x().head(m_num_coordinates); }

        /// Get the Lagrange multipliers mu of the last solution.
        ChVectorDynamic<std::complex<double>> GetMultipliers() const { return m_constraint_scale * m_linear_solver->x().tail(m_rhs.size() - m_num_coordinates); }

      private:
        int m_num_coordinates;                                     ///< number of coordinates
        double m_constraint_scale;                                 ///< factor of the constraints
        ChVectorDynamic<std::complex<double>> m_rhs;               ///< right-hand side
        std::shared_ptr<ChDirectSolverLScomplex> m_linear_solver;  ///< factorization of the matrix
    };

    /// Shift-and-invert operator of a linear eigenvalue problem with constraints and a complex shift.
    /// The problem is (K + lambda*M)*u + Cq'*mu = 0 with Cq*u = 0, as for the undamped modes of a system with constraints, whose
    /// eigenvalues are lambda = -w^2 for the angular frequencies w. The operator works on the positions u, and has the
    /// eigenvalues 1/(lambda - sigma) for the shift sigma. Each product solves a linear system with the matrix
    /// [K + sigma*M, Cq'; Cq, 0], which the constructor factorizes once.
    class ChApi ConstrainedShiftInvertOperator : public Operator {
      public:
        /// Construct the operator and factorize its matrix with the given direct solver.
        /// Throws std::invalid_argument if the factorization fails, as when sigma is an eigenvalue or almost one.
        ConstrainedShiftInvertOperator(const ChSparseMatrix& M,                                ///< mass matrix
                                       const ChSparseMatrix& K,                                ///< stiffness matrix
                                       const ChSparseMatrix& Cq,                               ///< constraint Jacobian
                                       std::complex<double> sigma,                             ///< shift
                                       std::shared_ptr<ChDirectSolverLScomplex> linear_solver  ///< direct solver
        );

        /// Compute the product y = A*x.
        virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) override;

        /// Compute the Lagrange multipliers mu that belong to an eigenvalue lambda and the positions u of its eigenvector.
        ChVectorDynamic<std::complex<double>> GetMultipliers(std::complex<double> lambda, const ChVectorDynamic<std::complex<double>>& u);

      private:
        Eigen::SparseMatrix<std::complex<double>, Eigen::RowMajor> m_M;  ///< mass matrix, in complex form
        std::complex<double> m_sigma;                                    ///< shift
        ConstrainedSystem m_system;                                      ///< linear system of the products
    };

    /// Shift-and-invert operator of a quadratic eigenvalue problem with constraints and a complex shift.
    /// The problem is (lambda^2*M + lambda*R + K)*u + Cq'*mu = 0 with Cq*u = 0, as for the damped modes of a system with
    /// constraints. The operator works on the states x = [u; w] with w = lambda*u/g, and has the eigenvalues
    /// 1/(lambda - sigma) for the shift sigma. The scale g should have the order of magnitude of the wanted eigenvalues, so
    /// that u and w have similar magnitudes. Each product solves a linear system with the matrix
    /// [sigma^2*M + sigma*R + K, Cq'; Cq, 0], which the constructor factorizes once.
    class ChApi QuadraticShiftInvertOperator : public Operator {
      public:
        /// Construct the operator and factorize its matrix with the given direct solver.
        /// Throws std::invalid_argument if the factorization fails, as when sigma is an eigenvalue or almost one.
        QuadraticShiftInvertOperator(const ChSparseMatrix& M,                                ///< mass matrix
                                     const ChSparseMatrix& R,                                ///< damping matrix
                                     const ChSparseMatrix& K,                                ///< stiffness matrix
                                     const ChSparseMatrix& Cq,                               ///< constraint Jacobian
                                     std::complex<double> sigma,                             ///< shift
                                     double g,                                               ///< scale of the velocities
                                     std::shared_ptr<ChDirectSolverLScomplex> linear_solver  ///< direct solver
        );

        /// Compute the product y = A*x.
        virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) override;

        /// Compute the Lagrange multipliers mu that belong to an eigenvalue lambda and the positions u of its eigenvector.
        ChVectorDynamic<std::complex<double>> GetMultipliers(std::complex<double> lambda, const ChVectorDynamic<std::complex<double>>& u);

      private:
        Eigen::SparseMatrix<std::complex<double>, Eigen::RowMajor> m_M;  ///< mass matrix, in complex form
        Eigen::SparseMatrix<std::complex<double>, Eigen::RowMajor> m_R;  ///< damping matrix, in complex form
        std::complex<double> m_sigma;                                    ///< shift
        double m_g;                                                      ///< scale of the velocities
        ConstrainedSystem m_system;                                      ///< linear system of the products
    };

    /// Function that tells which eigenvalues are wanted.
    /// It receives the eigenvalues found so far, by decreasing magnitude (none if no eigenvalue has converged), and returns the
    /// magnitude down to which all eigenvalues are wanted (zero if more must be found in any case).
    using WantedMagnitude = std::function<double(const ChVectorDynamic<std::complex<double>>& eigvals)>;

    ChKrylovSchurEig();

    /// Set the maximum number of iterations (restarts) of the method (default: 500).
    /// The method also ends if no further eigenvalue converges in 40 iterations.
    void SetMaxIterations(int max_iterations) { m_max_iterations = max_iterations; }

    /// Set the convergence tolerance, relative to the magnitude of each eigenvalue (default: 1e-6).
    void SetTolerance(double tolerance) { m_tolerance = tolerance; }

    /// Leave an invariant subspace of the operator out of the computation (default: none).
    /// The columns of S span the subspace, for example eigenvectors that are known from elsewhere; they need not be
    /// orthonormal. Solve() then finds eigenvalues other than those of this subspace.
    void SetInvariantSubspace(const ChMatrixDynamic<std::complex<double>>& S) { m_invariant_subspace = S; }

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

    /// Compute all wanted eigenvalues of the operator, where those found decide which ones are wanted.
    /// The method first finds the num_eigs eigenvalues of largest magnitude, then further ones until it has all eigenvalues
    /// down to the magnitude that the function 'wanted' returns. All converged eigenpairs are returned, by decreasing
    /// magnitude, also those beyond the wanted ones. Returns true if all wanted eigenvalues were found, or if the operator has
    /// no further nonzero eigenvalues; otherwise, all those above GetCompleteMagnitude() were found. The subspace size does not
    /// include the subspace left out (see SetInvariantSubspace).
    bool Solve(Operator& op,                                     ///< operator A
               const ChVectorDynamic<std::complex<double>>& v0,  ///< start vector of the Krylov subspace (e.g., random)
               int num_eigs,                                     ///< number of eigenvalues to find first
               int subspace_size,                                ///< largest dimension of the first Krylov subspace
               const WantedMagnitude& wanted,                    ///< magnitude down to which eigenvalues are wanted
               ChMatrixDynamic<std::complex<double>>& eigvects,  ///< eigenvectors, as columns (resized)
               ChVectorDynamic<std::complex<double>>& eigvals    ///< eigenvalues (resized)
    );

    /// Get the number of converged eigenvalues in the last call to Solve().
    int GetNumConverged() const { return m_num_converged; }

    /// Get the number of iterations (restarts) used in the last call to Solve().
    int GetNumIterations() const { return m_num_iterations; }

    /// Get the magnitude above which the last call to Solve() found all eigenvalues.
    /// If the method did not converge, as for many eigenvalues close to each other, this is the largest magnitude of an
    /// eigenvalue that it may have missed (infinite if it made no iteration).
    double GetCompleteMagnitude() const { return m_complete_magnitude; }

    /// Get the number of eigenvalues that the first search missed in the last call to Solve().
    /// They are copies of repeated eigenvalues, found by the search in further subspaces.
    int GetNumMissed() const { return m_num_missed; }

  private:
    int m_max_iterations;  ///< maximum number of iterations
    double m_tolerance;    ///< convergence tolerance
    int m_num_converged;   ///< number of converged eigenvalues in the last call to Solve()
    int m_num_iterations;  ///< number of iterations in the last call to Solve()
    int m_num_missed;      ///< number of eigenvalues missed by the first search in the last call to Solve()

    double m_complete_magnitude;  ///< magnitude above which the last call to Solve() found all eigenvalues

    ChMatrixDynamic<std::complex<double>> m_invariant_subspace;  ///< subspace left out of the computation, as columns
};

/// @} chrono_solver

}  // end namespace chrono

#endif
