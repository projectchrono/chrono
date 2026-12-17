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
class ChApi ChRigidBodyModes {
  public:
    ChRigidBodyModes();

    /// Find the rigid-body modes of a system with the given mass matrix, stiffness matrix, and constraint Jacobian.
    /// The stiffness matrix may be unsymmetric. Coordinates without mass must have stiffness.
    /// Throws std::invalid_argument if the matrix K + s*M with the constraints cannot be factorized, and std::runtime_error
    /// if the iteration does not converge.
    void Find(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq);

    /// Get the number of rigid-body modes.
    int GetNumModes() const { return static_cast<int>(m_modes.cols()); }

    /// Get the rigid-body modes, a basis of linearly independent vectors, as columns.
    const ChMatrixDynamic<>& GetModes() const { return m_modes; }

    /// Get the lowest angular frequencies of the system without damping, by increasing value.
    /// The frequencies of the rigid-body modes, which come first, are zero. The first elastic frequency is accurate to a few
    /// percent, and the following ones, up to seven, are rough estimates.
    const std::vector<double>& GetFrequencies() const { return m_frequencies; }

    /// Get the size of the rounding errors in the squares of the lowest angular frequencies.
    double GetRoundingError() const { return m_rounding_error; }

    /// Get the factors that scale the coordinates to unit masses (those without mass, by their stiffness).
    /// With the diagonal matrix D of these factors, the scaled matrices are D*M*D, D*K*D, and Cq*D. An iteration on scaled
    /// coordinates does not depend on the units of the model.
    const ChVectorDynamic<>& GetCoordinateScales() const { return m_scales; }

  private:
    ChMatrixDynamic<> m_modes;          ///< rigid-body modes, as columns
    std::vector<double> m_frequencies;  ///< lowest angular frequencies
    double m_rounding_error;            ///< size of the rounding errors in the squares of these frequencies
    ChVectorDynamic<> m_scales;         ///< scale factors of the coordinates
};

/// @} chrono_solver

}  // end namespace chrono

#endif
