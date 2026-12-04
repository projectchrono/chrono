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

#ifndef CHMODALANALYSISDAMPED_H
#define CHMODALANALYSISDAMPED_H

#include "chrono/core/ChApiCE.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChTimer.h"
#include "chrono/physics/ChAssembly.h"
#include "chrono/physics/ChModalAnalysis.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/utils/ChConstants.h"

#include <complex>

namespace chrono {

/// @addtogroup chrono_physics
/// @{

/// Modal analysis of damped systems of the form (-w^2*M + i*w*R + K)*x = 0  s.t. Cq*x = 0.
/// with complex w (where w.length() = undamped nat.freq)
/// Each oscillating mode is returned once, by its eigenvalue with positive imaginary part.
class ChApi ChModalAnalysisDamped : public ChModalAnalysis {
  public:
    /// Creates a modal analysis for the damped case.
    /// \a n_lower_modes number of lowest modes to be found.
    /// \a base_freq frequency around which the modes will be found; for a free structure, use a value below the first
    /// elastic frequency and not lower than about a thousandth of it.
    /// \a scaleCq if true, the Cq matrix is scaled to improve conditioning.
    /// \a verbose if true, additional information is printed during the solution process.
    /// \a solver the inner eigensolver to be used.
    ChModalAnalysisDamped(int n_lower_modes,
                          double base_freq,
                          bool scaleCq = true,
                          bool verbose = false,
                          std::shared_ptr<ChGeneralizedEigenSolver> solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>())
        : ChModalAnalysis(n_lower_modes, base_freq, scaleCq, verbose), m_solver(solver) {};

    /// Creates a modal analysis for the damped case.
    /// \a freq_spans pair of number of modes and frequency around which the modes will be found.
    /// ill-conditioned problems.
    /// \a scaleCq if true, the Cq matrix is scaled to improve conditioning.
    /// \a verbose if true, additional information is printed during the solution process.
    /// \a solver the inner eigensolver to be used.
    ChModalAnalysisDamped(std::vector<ChFreqSpan> freq_spans,
                          bool scaleCq = true,
                          bool verbose = false,
                          std::shared_ptr<ChGeneralizedEigenSolver> solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>())
        : ChModalAnalysis(freq_spans, scaleCq, verbose), m_solver(solver) {};

    virtual ~ChModalAnalysisDamped() {};

    /// Solve the constrained eigenvalue problem retrieving it from the ChAssembly.
    /// Only the position part of the eigenvectors is returned, unless SetClipPositionCoords(false) is called.
    virtual int Solve(const ChAssembly& assembly,
                      ChMatrixDynamic<std::complex<double>>& eigvects,
                      ChVectorDynamic<std::complex<double>>& eigvals,
                      ChVectorDynamic<double>& freq,
                      ChVectorDynamic<double>& damp_ratios) const;

    /// Solve the constrained eigenvalue problem setting it up from individual matrices.
    /// Only the position part of the eigenvectors is returned, unless SetClipPositionCoords(false) is called.
    virtual int Solve(const ChSparseMatrix& K,
                      const ChSparseMatrix& R,
                      const ChSparseMatrix& M,
                      const ChSparseMatrix& Cq,
                      ChMatrixDynamic<std::complex<double>>& eigvects,
                      ChVectorDynamic<std::complex<double>>& eigvals,
                      ChVectorDynamic<double>& freq,
                      ChVectorDynamic<double>& damp_ratios) const;

    /// Get the inner eigensolver.
    std::shared_ptr<ChGeneralizedEigenSolver> GetEigenSolver() const { return m_solver; }

  protected:
    /// Return the shift for the modes near the given frequency: lightly damped modes have eigenvalues near i 2 pi f.
    static std::complex<double> GetShift(double freq) { return std::complex<double>(0, CH_2PI * freq); }

    std::shared_ptr<ChGeneralizedEigenSolver> m_solver;
};

/// @} chrono_physics

}  // end namespace chrono

#endif
