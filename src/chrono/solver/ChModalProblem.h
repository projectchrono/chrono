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

#ifndef CH_MODAL_PROBLEM_H
#define CH_MODAL_PROBLEM_H

#include <memory>

#include "chrono/core/ChApiCE.h"
#include "chrono/core/ChMatrix.h"

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Eigenvalue problem for the modes of a linear system with constraints, in scaled coordinates.
/// Without damping, the problem is (K - w^2*M)*u + Cq'*mu = 0 with Cq*u = 0, for the angular frequencies w. The coordinates are
/// scaled to unit masses (those without mass, by their stiffness) and the constraints to rows of unit norm, so that an
/// iterative solution does not depend on the units of the model. With the diagonal matrices D and S of the scale factors, the
/// scaled matrices are D*M*D, D*K*D, and S*Cq*D; a solution (u, mu) of the scaled problem stands for the solution (D*u, S*mu)
/// of the original one.
/// An object of this class also solves linear systems with the matrix of the problem, as the shift-and-invert methods of the
/// eigenvalue solvers need.
class ChApi ChModalProblem {
  public:
    /// Set up the problem from the mass matrix, the stiffness matrix, and the constraint Jacobian.
    /// The constraints are only scaled if scale_constraints is true (S is the identity otherwise).
    ChModalProblem(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq, bool scale_constraints = true);

    /// Get the number of coordinates.
    int GetNumCoordinates() const { return static_cast<int>(m_M.rows()); }

    /// Get the number of coordinates with mass.
    int GetNumMasses() const { return m_num_masses; }

    /// Get the number of constraints.
    int GetNumConstraints() const { return static_cast<int>(m_Cq.rows()); }

    /// Get the scaled mass matrix.
    const ChSparseMatrix& GetMassMatrix() const { return m_M; }

    /// Get the scaled stiffness matrix.
    const ChSparseMatrix& GetStiffnessMatrix() const { return m_K; }

    /// Get the scaled constraint Jacobian.
    const ChSparseMatrix& GetConstraintJacobian() const { return m_Cq; }

    /// Get the scale factors of the coordinates.
    const ChVectorDynamic<>& GetCoordinateScales() const { return m_coordinate_scales; }

    /// Get the scale factors of the constraints.
    const ChVectorDynamic<>& GetConstraintScales() const { return m_constraint_scales; }

    /// Scale another matrix of the system, such as the damping matrix, as the mass matrix.
    ChSparseMatrix Scale(const ChSparseMatrix& R) const { return m_coordinate_scales.asDiagonal() * R * m_coordinate_scales.asDiagonal(); }

    /// Get the mean ratio of the diagonal entries of the stiffness and mass matrices, a typical square of a high frequency.
    double GetMeanStiffness() const { return m_mean_stiffness; }

    /// Get an upper limit for the squares of the angular frequencies.
    /// The constraints and the coordinates without mass have infinite frequencies, which roundoff can make finite. They are
    /// far above this limit.
    double GetFrequencyLimit() const { return 1e3 * m_M.rows() * m_mean_stiffness; }

    /// Factorize the scaled matrix [K - w2*M, Cq'; Cq, 0], for linear systems with it.
    /// Throws std::invalid_argument if the factorization fails, as it can if w2 is the square of a natural frequency.
    void Factorize(double w2);

    /// Delete the factorization, to free its memory.
    void ClearFactorization() { m_factorization.reset(); }

    /// Return true if the current factorization is that for the shift w2.
    bool IsFactorized(double w2) const { return m_factorization && m_shift == w2; }

    /// Get the shift w2 of the last factorization.
    double GetShift() const { return m_shift; }

    /// Solve the linear system [K - w2*M, Cq'; Cq, 0]*[u; mu] = [f; 0], with the current factorization.
    /// The columns of the result are the solutions [u; mu] for the columns of f. The constraints may be redundant.
    Eigen::MatrixXd Solve(const Eigen::Ref<const Eigen::MatrixXd>& f) const;

    /// Compute the Lagrange multipliers mu of a mode with the eigenvalue lambda = -w^2 and the positions u.
    /// They satisfy (K + lambda*M)*u + Cq'*mu = 0. The current factorization should be one with a shift close to w^2.
    ChVectorDynamic<> GetMultipliers(double lambda, const ChVectorDynamic<>& u) const;

  private:
    using Factorization = Eigen::SparseLU<Eigen::SparseMatrix<double, Eigen::ColMajor>, Eigen::COLAMDOrdering<int>>;

    ChSparseMatrix m_M;                     ///< scaled mass matrix
    ChSparseMatrix m_K;                     ///< scaled stiffness matrix
    ChSparseMatrix m_Cq;                    ///< scaled constraint Jacobian
    ChVectorDynamic<> m_coordinate_scales;  ///< scale factors of the coordinates
    ChVectorDynamic<> m_constraint_scales;  ///< scale factors of the constraints
    int m_num_masses;                       ///< number of coordinates with mass
    double m_mean_stiffness;                ///< mean ratio of the diagonal entries of the stiffness and mass matrices

    std::unique_ptr<Factorization> m_factorization;  ///< current factorization
    double m_shift;                                  ///< its shift
    double m_constraint_size;                        ///< factor of the constraints in the factorized matrix
};

/// @} chrono_solver

}  // end namespace chrono

#endif
