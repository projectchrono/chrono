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

    static void GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals,
                                      ChVectorDynamic<double>& natural_freq);

    static void GetDampedFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damped_freq);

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

  protected:
    std::shared_ptr<ChDirectSolverLScomplex> m_linear_solver;
};

/// @} chrono_solver

}  // end namespace chrono

#endif
