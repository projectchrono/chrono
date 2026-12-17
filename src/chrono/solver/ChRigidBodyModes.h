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

#ifndef CH_RIGID_BODY_MODES_H
#define CH_RIGID_BODY_MODES_H

#include <vector>

#include "chrono/core/ChApiCE.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/solver/ChModalProblem.h"

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Rigid-body modes of a linear system with constraints.
/// The rigid-body modes are the motions without elastic forces, the vectors p with K*p + Cq'*mu = 0 and Cq*p = 0. A free
/// structure has six of them, a supported structure none; mechanisms and systems with several free parts have more. They are
/// modes of zero frequency, the same with and without damping.
/// They are found by subspace iteration with the operator (K + s*M)^-1*M on the coordinates that satisfy the constraints.
/// For a small shift s, all rigid-body modes belong to the same eigenvalue 1/s, much larger than the others, and a block
/// of vectors finds them together, whatever their number. A mode counts as rigid if its strain energy is not larger than the
/// rounding errors of its computation.
/// The iteration also gives estimates of the lowest natural frequencies and of the rounding errors, which help to choose the
/// shift of an iteration for the other modes.
class ChApi ChRigidBodyModes {
  public:
    ChRigidBodyModes();

    /// Find the rigid-body modes of a system with the given mass matrix, stiffness matrix, and constraint Jacobian.
    /// The stiffness matrix may be unsymmetric. Coordinates without mass must have stiffness.
    /// Throws std::invalid_argument if the matrix K + s*M with the constraints cannot be factorized, and std::runtime_error
    /// if the iteration does not converge.
    void Find(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq);

    /// Find the rigid-body modes of a modal problem.
    /// This leaves the problem with a factorization at the shift -s, far below the squares of the elastic frequencies.
    void Find(ChModalProblem& problem);

    /// Get the number of rigid-body modes.
    int GetNumModes() const { return static_cast<int>(m_modes.cols()); }

    /// Get the rigid-body modes, a basis of linearly independent vectors, as columns.
    const ChMatrixDynamic<>& GetModes() const { return m_modes; }

    /// Get the rigid-body modes in the scaled coordinates of a ChModalProblem, as orthonormal columns.
    const ChMatrixDynamic<>& GetScaledModes() const { return m_scaled_modes; }

    /// Get the lowest angular frequencies of the system without damping, by increasing value.
    /// The frequencies of the rigid-body modes, which come first, are zero. The first elastic frequency is accurate to a few
    /// percent, and the following ones, up to seven, are rough estimates. A system that cannot move has no frequencies.
    const std::vector<double>& GetFrequencies() const { return m_frequencies; }

    /// Get the first elastic frequency, to a few percent (zero if there is none).
    double GetFirstElasticFrequency() const { return static_cast<int>(m_frequencies.size()) > GetNumModes() ? m_frequencies[GetNumModes()] : 0; }

    /// Get the size of the rounding errors in the squares of the lowest angular frequencies.
    double GetRoundingError() const { return m_rounding_error; }

    /// Get the smallest distance between a shift and the square w2 of a natural frequency, zero for rigid-body modes.
    /// At a smaller distance, the rounding errors of a shift-and-invert operator spoil the other modes.
    double GetShiftDistance(double w2) const;

    /// Get a shift for an iteration around the square w2 of an angular frequency.
    /// This is w2 itself, or a slightly higher value if w2 is too close to the square of one of the known frequencies.
    double GetShift(double w2) const;

  private:
    ChMatrixDynamic<> m_modes;          ///< rigid-body modes, as columns
    ChMatrixDynamic<> m_scaled_modes;   ///< rigid-body modes in scaled coordinates, as orthonormal columns
    std::vector<double> m_frequencies;  ///< lowest angular frequencies
    double m_rounding_error;            ///< size of the rounding errors in the squares of these frequencies
};

/// @} chrono_solver

}  // end namespace chrono

#endif
