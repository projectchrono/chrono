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

#ifndef CHMODALANALYSISUNDAMPED_H
#define CHMODALANALYSISUNDAMPED_H

#include <cmath>

#include "chrono/core/ChMatrix.h"
#include "chrono/physics/ChModalAnalysis.h"
#include "chrono/utils/ChConstants.h"

namespace chrono {

/// @addtogroup chrono_physics
/// @{

/// Modal analysis of undamped systems (-w^2*M+K)*x = 0 s.t. Cq*x = 0
/// Contrary to eigensolvers, these classes deals directly with Chrono data structures, creating the appropriate setup
/// for running the inner eigensolver.
/// Multiple requests spanning different frequency ranges can be specified. Each mode is returned once, by its eigenvalue
/// -w^2. All modes of a repeated frequency are found, with linearly independent eigenvectors, and so are the rigid-body modes
/// of a free structure or mechanism, whose eigenvalue is zero.
/// The template parameter is the type of the inner eigensolver. ChGeneralizedEigenSolverLanczos is for symmetric matrices, and
/// returns mode shapes with unit modal mass; ChGeneralizedEigenSolverKrylovSchur is also for unsymmetric matrices, and returns
/// mode shapes with unit norm. With either, the base frequency may have any value, including zero for a free structure. With
/// an eigensolver that has only a Solve() function for the generalized eigenvalue problem, the base frequency of a free structure
/// must be well above zero, at least about a hundredth of the first elastic frequency.
template <typename EigenvalueSolverType>
class ChModalAnalysisUndamped : public ChModalAnalysis {
  public:
    using ScalarType = typename EigenvalueSolverType::ScalarType;

    /// Creates a modal analysis for the undamped case.
    /// \a n_lower_modes number of lowest modes to be found.
    /// \a base_freq frequency around which the modes will be found (default: zero, for the modes of lowest frequency).
    /// \a scaleCq if true, the Cq matrix is scaled to improve conditioning.
    /// \a verbose if true, additional information is printed during the solution process.
    /// \a solver the inner eigensolver to be used.
    ChModalAnalysisUndamped(int n_lower_modes,
                            double base_freq = 0,
                            bool scaleCq = true,
                            bool verbose = false,
                            std::shared_ptr<EigenvalueSolverType> solver = chrono_types::make_shared<EigenvalueSolverType>())
        : ChModalAnalysis(n_lower_modes, base_freq, scaleCq, verbose), m_solver(solver) {};

    /// Creates a modal analysis for the undamped case.
    /// \a freq_spans requests, each a number of modes and the frequency around which they will be found.
    /// \a scaleCq if true, the Cq matrix is scaled to improve conditioning.
    /// \a verbose if true, additional information is printed during the solution process.
    /// \a solver the inner eigensolver to be used.
    ChModalAnalysisUndamped(const std::vector<ChFreqSpan>& freq_spans,
                            bool scaleCq = true,
                            bool verbose = false,
                            std::shared_ptr<EigenvalueSolverType> solver = chrono_types::make_shared<EigenvalueSolverType>())
        : ChModalAnalysis(freq_spans, scaleCq, verbose), m_solver(solver) {};

    virtual ~ChModalAnalysisUndamped() {};

    /// Solve the constrained eigenvalue problem retrieving it from the ChAssembly.
    /// Only the position part of the eigenvectors is returned, unless SetClipPositionCoords(false) is called.
    int Solve(const ChAssembly& assembly,
              ChMatrixDynamic<ScalarType>& eigvects,
              ChVectorDynamic<ScalarType>& eigvals,
              ChVectorDynamic<double>& freq) const;

    /// Solve the constrained eigenvalue problem setting it up from individual matrices.
    /// Only the position part of the eigenvectors is returned, unless SetClipPositionCoords(false) is called.
    int Solve(const ChSparseMatrix& K,
              const ChSparseMatrix& M,
              const ChSparseMatrix& Cq,
              ChMatrixDynamic<ScalarType>& eigvects,
              ChVectorDynamic<ScalarType>& eigvals,
              ChVectorDynamic<double>& freq) const;

    /// Get the inner eigensolver.
    std::shared_ptr<EigenvalueSolverType> GetEigenSolver() const { return m_solver; }

  protected:
    /// Compute the natural frequencies of the modes from the eigenvalues of the undamped problem, -(2 pi f)^2.
    static void GetFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& freq) {
        freq.resize(eigvals.size());
        for (int i = 0; i < eigvals.size(); i++)
            freq(i) = std::sqrt(std::abs(eigvals(i))) / CH_2PI;
    }

    std::shared_ptr<EigenvalueSolverType> m_solver;
};

template <typename EigenvalueSolverType>
int ChModalAnalysisUndamped<EigenvalueSolverType>::Solve(const ChAssembly& assembly,
                                                         ChMatrixDynamic<ScalarType>& eigvects,
                                                         ChVectorDynamic<ScalarType>& eigvals,
                                                         ChVectorDynamic<double>& freq) const {
    ChSparseMatrix K;
    ChSparseMatrix M;
    ChSparseMatrix Cq;
    LoadMatrices(assembly, K, nullptr, M, Cq);

    return Solve(K, M, Cq, eigvects, eigvals, freq);
}

template <typename EigenvalueSolverType>
int ChModalAnalysisUndamped<EigenvalueSolverType>::Solve(const ChSparseMatrix& K,
                                                         const ChSparseMatrix& M,
                                                         const ChSparseMatrix& Cq,
                                                         ChMatrixDynamic<ScalarType>& eigvects,
                                                         ChVectorDynamic<ScalarType>& eigvals,
                                                         ChVectorDynamic<double>& freq) const {
    VerboseGuard<EigenvalueSolverType> guard(*m_solver, m_verbose);

    m_timer_eigen_solver.start();
    const int num_found = m_solver->SolveUndamped(M, K, Cq, eigvects, eigvals, GetRequests(), m_scale_Cq, m_clip_position_coords);
    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();
    GetFrequencies(eigvals, freq);
    m_timer_solution_postprocessing.stop();

    return num_found;
}

/// @} chrono_physics

}  // end namespace chrono

#endif
