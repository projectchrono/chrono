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

#ifndef CHGENERALIZEDEIGENSOLVER_H
#define CHGENERALIZEDEIGENSOLVER_H

#include "chrono/core/ChApiCE.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"
#include "chrono/solver/ChGeneralizedEigenSolverBase.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChTimer.h"
#include "chrono/utils/ChConstants.h"

#include <complex>
#include <list>
#include <utility>

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Base interface class for iterative eigenvalue solvers for generalized problem with real generic matrices.
/// Assumes shift-and-invert methods.
class ChApi ChGeneralizedEigenSolver : public ChGeneralizedEigenSolverBase<std::complex<double>> {
  public:
    ChGeneralizedEigenSolver() {}
    virtual ~ChGeneralizedEigenSolver() {};

    /// Solve the generalized eigenvalue problem A*eigvects = B*eigvects*diag(eigvals).
    /// A and B are real and possibly unsymmetric. Only the converged eigenpairs are returned: 'eigvects' is resized to
    /// [A.rows() x nconv] and 'eigvals' to [nconv], where nconv <= num_modes is the number of converged eigenvalues.
    /// Returns nconv.
    virtual int Solve(const ChSparseMatrix& A,
                      const ChSparseMatrix& B,
                      ChMatrixDynamic<ScalarType>& eigvects,
                      ChVectorDynamic<ScalarType>& eigvals,
                      int num_modes,
                      ScalarType sigma) const = 0;

    /// Find the modes of an undamped linear system with constraints.
    /// They are eigenpairs of the problem (K + lambda*M)*u + Cq'*mu = 0 with Cq*u = 0, where lambda = -w^2 for a mode with the
    /// angular frequency w. Each request is a number of modes and an angular frequency w0: the modes with the eigenvalues
    /// closest to -w0^2. Each mode is returned once, also if several requests find it. All modes of a repeated frequency are
    /// returned, with linearly independent vectors, including the rigid-body modes of a free structure or mechanism. With an
    /// unsymmetric stiffness matrix, eigenvalues can be complex. A conjugate pair is then one mode, represented by its
    /// eigenvalue with positive imaginary part. 'eigvects' is resized to the number of modes returned, one column each: the
    /// positions u only, or, if positions_only is false, [u; mu]. With scaleCq, the constraints are scaled in the linear
    /// systems to improve their conditioning. Returns the number of modes: fewer than requested if several requests share
    /// modes, if the system has no more, or if the iteration does not converge for the others, those farther away.
    /// The default implementation calls Solve() for each request. The base frequencies of a system with rigid-body modes must
    /// then be well above zero.
    virtual int SolveUndamped(const ChSparseMatrix& M,
                              const ChSparseMatrix& K,
                              const ChSparseMatrix& Cq,
                              ChMatrixDynamic<ScalarType>& eigvects,
                              ChVectorDynamic<ScalarType>& eigvals,
                              const std::list<std::pair<int, double>>& requests,
                              bool scaleCq = true,
                              bool positions_only = true) const;

    /// Find the modes of a damped linear system with constraints.
    /// They are eigenpairs of the quadratic problem (lambda^2*M + lambda*R + K)*u + Cq'*mu = 0 with Cq*u = 0. Each request is
    /// a number of modes and an angular frequency w >= 0: the modes with the eigenvalues closest to i*w. Each mode is
    /// returned once:
    /// - of an oscillating mode, the eigenvalue with positive imaginary part (its conjugate is the same mode);
    /// - all modes of a repeated eigenvalue;
    /// - the rigid-body modes of a free structure or mechanism, with a zero eigenvalue and linearly independent vectors; if
    ///   the damping resists such a motion, its decay rate is the eigenvalue of a further mode;
    /// - a mode found by several requests.
    /// 'eigvects' is resized to the number of modes returned, one column each with unit norm: the positions u only, or, if
    /// positions_only is false, [u; lambda*u; mu]. With scaleCq, the constraints are scaled in the linear systems to improve
    /// their conditioning. Returns the number of modes: fewer than requested if several requests share modes, if the system
    /// has no more, or if the iteration does not converge for the others, those farther away.
    /// The default implementation throws std::runtime_error.
    virtual int SolveQuadratic(const ChSparseMatrix& M,
                               const ChSparseMatrix& R,
                               const ChSparseMatrix& K,
                               const ChSparseMatrix& Cq,
                               ChMatrixDynamic<ScalarType>& eigvects,
                               ChVectorDynamic<ScalarType>& eigvals,
                               const std::list<std::pair<int, double>>& requests,
                               bool scaleCq = true,
                               bool positions_only = true) const;

    static void GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals,
                                      ChVectorDynamic<double>& natural_freq);

    static void GetDampedFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damped_freq);

    /// Compute the damping ratios -Re(lambda) / |lambda| of the modes from their eigenvalues (zero for a zero eigenvalue).
    static void GetDampingRatios(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damp_ratios);

    static double GetNaturalFrequency(ScalarType eigval) { return std::abs(eigval) / CH_2PI; };
};

/// Generalized iterative eigenvalue solver implementing Krylov-Schur shift-and-invert method for real generic matrices.
/// Features:
/// - generalized eigenvalue problem
/// - generic (i.e. also unsymmetric) sparse matrices
/// - shift-and-invert with complex shift
/// - all eigenvectors of a repeated eigenvalue
class ChApi ChGeneralizedEigenSolverKrylovSchur : public ChGeneralizedEigenSolver {
  public:
    /// Default: uses Eigen::SparseLU as factorization for the shift&invert,
    /// otherwise pass a custom complex sparse solver for faster factorization (ex. ChSolverComplexPardisoMKL)
    ChGeneralizedEigenSolverKrylovSchur(std::shared_ptr<ChDirectSolverLScomplex> linear_solver = chrono_types::make_shared<ChSolverSparseComplexLU>());

    virtual ~ChGeneralizedEigenSolverKrylovSchur() {};

    /// Solve the generalized eigenvalue problem A*eigvects = B*eigvects*diag(eigvals).
    /// A and B are real and possibly unsymmetric. Only the converged eigenpairs are returned: 'eigvects' is resized to
    /// [A.rows() x nconv] and 'eigvals' to [nconv], where nconv <= num_modes is the number of converged eigenvalues.
    /// The infinite eigenvalues due to constraints (zero columns of B) are left out. If num_modes is larger than the number
    /// of finite eigenvalues, all of them are returned.
    /// Returns nconv.
    virtual int Solve(const ChSparseMatrix& A,
                      const ChSparseMatrix& B,
                      ChMatrixDynamic<ScalarType>& eigvects,
                      ChVectorDynamic<ScalarType>& eigvals,
                      int num_modes,
                      ScalarType sigma) const override;

    /// Find the modes of an undamped linear system with constraints (see ChGeneralizedEigenSolver::SolveUndamped).
    /// The rigid-body modes are found first (see ChRigidBodyModes), and the iteration for the other modes leaves them out. The
    /// base frequency may have any value, including zero for a free structure and the natural frequencies. The mode shapes have
    /// unit norm. Those of real eigenvalues are real and, for symmetric matrices, orthogonal in the mass matrix.
    virtual int SolveUndamped(const ChSparseMatrix& M,
                              const ChSparseMatrix& K,
                              const ChSparseMatrix& Cq,
                              ChMatrixDynamic<ScalarType>& eigvects,
                              ChVectorDynamic<ScalarType>& eigvals,
                              const std::list<std::pair<int, double>>& requests,
                              bool scaleCq = true,
                              bool positions_only = true) const override;

    /// Find the modes of a damped linear system with constraints (see ChGeneralizedEigenSolver::SolveQuadratic).
    /// The rigid-body modes come from the undamped system, see ChRigidBodyModes, since they are the same with and without
    /// damping. The iteration for the other modes leaves them out: zero is a defective eigenvalue of the damped problem, on
    /// which an iteration converges badly. The base frequency may have any value, including zero for a free structure and
    /// the natural frequencies. The eigenvalues are accurate to the tolerance of the solver relative to their distance from
    /// the base frequency.
    /// With damping proportional to the stiffness, R = beta*K, the overdamped modes of a fine mesh crowd around -1/beta: the
    /// iteration does not converge for requests that reach so far, and returns the modes closer to the base frequency.
    virtual int SolveQuadratic(const ChSparseMatrix& M,
                               const ChSparseMatrix& R,
                               const ChSparseMatrix& K,
                               const ChSparseMatrix& Cq,
                               ChMatrixDynamic<ScalarType>& eigvects,
                               ChVectorDynamic<ScalarType>& eigvals,
                               const std::list<std::pair<int, double>>& requests,
                               bool scaleCq = true,
                               bool positions_only = true) const override;

  protected:
    std::shared_ptr<ChDirectSolverLScomplex> m_linear_solver;
};

/// @} chrono_solver

}  // end namespace chrono

#endif
