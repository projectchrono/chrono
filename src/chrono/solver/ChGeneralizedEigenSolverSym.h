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
#include <list>
#include <utility>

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

    /// Find the modes of an undamped linear system with constraints.
    /// They are eigenpairs of the problem (K + lambda*M)*u + Cq'*mu = 0 with Cq*u = 0, where lambda = -w^2 for a mode with the
    /// angular frequency w. Each request is a number of modes and an angular frequency w0: the modes with the eigenvalues
    /// closest to -w0^2. Each mode is returned once, also if several requests find it. All modes of a repeated frequency are
    /// returned, with linearly independent vectors, including the rigid-body modes of a free structure or mechanism.
    /// 'eigvects' is resized to the number of modes returned, one column each: the positions u only, or, if positions_only is
    /// false, [u; mu]. With scaleCq, the constraints are scaled in the linear systems to improve their conditioning. Returns
    /// the number of modes: fewer than requested if several requests share modes, if the system has no more, or if the
    /// iteration does not converge for all.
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
    /// finite eigenvalues, all of them are returned.
    /// Returns nconv.
    virtual int Solve(const ChSparseMatrix& A,
                      const ChSparseMatrix& B,
                      ChMatrixDynamic<ScalarType>& eigvects,
                      ChVectorDynamic<ScalarType>& eigvals,
                      int num_modes,
                      ScalarType shift) const override;

    /// Find the modes of an undamped linear system with constraints (see ChGeneralizedEigenSolverSym::SolveUndamped).
    /// The rigid-body modes are found first (see ChRigidBodyModes), and the iteration for the other modes leaves them out. The
    /// base frequency may have any value, including zero for a free structure and the natural frequencies. For base frequencies
    /// below the first elastic one, both steps use the same factorization. The mode shapes have unit modal mass.
    virtual int SolveUndamped(const ChSparseMatrix& M,
                              const ChSparseMatrix& K,
                              const ChSparseMatrix& Cq,
                              ChMatrixDynamic<ScalarType>& eigvects,
                              ChVectorDynamic<ScalarType>& eigvals,
                              const std::list<std::pair<int, double>>& requests,
                              bool scaleCq = true,
                              bool positions_only = true) const override;
};

/// @} chrono_solver

}  // end namespace chrono

#endif
