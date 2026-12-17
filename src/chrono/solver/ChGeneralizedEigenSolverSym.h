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

#ifndef CHGENERALIZEDEIGENSOLVERSYM_H
#define CHGENERALIZEDEIGENSOLVERSYM_H

#include "chrono/core/ChApiCE.h"
#include "chrono/solver/ChGeneralizedEigenSolverBase.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/utils/ChConstants.h"
#include <Eigen/SparseCore>

#include <complex>

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Base interface class for iterative eigenvalue solvers for generalized problem with real symmetric matrices.
/// The interfaces assumes shift-and-invert methods.
class ChApi ChGeneralizedEigenSolverSym : public ChGeneralizedEigenSolverBase<double> {
  public:
    ChGeneralizedEigenSolverSym() {}
    virtual ~ChGeneralizedEigenSolverSym() {};

    /// Solve the generalized eigenvalue problem A*eigvects = B*eigvects*diag(eigvals).
    /// A and B are real and symmetric. Only the converged eigenpairs are returned: 'eigvects' is resized to
    /// [A.rows() x nconv] and 'eigvals' to [nconv], where nconv <= num_modes is the number of converged eigenvalues.
    /// Returns nconv.
    virtual int Solve(const ChSparseMatrix& A,
                      const ChSparseMatrix& B,
                      ChMatrixDynamic<ScalarType>& eigvects,
                      ChVectorDynamic<ScalarType>& eigvals,
                      int num_modes,
                      ScalarType shift) const = 0;

    /// Retrieve the natural frequencies from an eigenvalues array.
    static void GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& freq);

    /// Retrieve the natural frequencies from an eigenvalue.
    static double GetNaturalFrequency(ScalarType eigval) { return std::sqrt(std::abs(eigval)) / CH_2PI; };
};

/// Generalized iterative eigenvalue solver implementing Lanczos shift-and-invert method for real symmetric matrices.
/// Features:
/// - generalized eigenvalue problem
/// - symmetric real sparse matrices
/// - shift-and-invert with real shift
/// - all eigenvectors of a repeated eigenvalue: a Lanczos iteration may miss some of them, so the solver then looks for
///   eigenpairs closer to the shift than those found, with shorter iterations
class ChApi ChGeneralizedEigenSolverLanczos : public ChGeneralizedEigenSolverSym {
  public:
    ChGeneralizedEigenSolverLanczos() {}
    virtual ~ChGeneralizedEigenSolverLanczos() {};

    /// Solve the generalized eigenvalue problem A*eigvects = B*eigvects*diag(eigvals).
    /// A and B are real and symmetric. Only the converged eigenpairs are returned: 'eigvects' is resized to
    /// [A.rows() x nconv] and 'eigvals' to [nconv], where nconv <= num_modes is the number of converged eigenvalues.
    /// The infinite eigenvalues due to constraints (zero rows of B) are left out. If num_modes is larger than the number of
    /// finite eigenvalues, all of them are returned; without constraints, at most all but one.
    /// Returns nconv.
    virtual int Solve(const ChSparseMatrix& A,
                      const ChSparseMatrix& B,
                      ChMatrixDynamic<ScalarType>& eigvects,
                      ChVectorDynamic<ScalarType>& eigvals,
                      int num_modes,
                      ScalarType shift) const override;
};

/// @} chrono_solver

}  // end namespace chrono

#endif
