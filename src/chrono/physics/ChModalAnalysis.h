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

#ifndef CHMODALANALYSIS_H
#define CHMODALANALYSIS_H

#include "chrono/core/ChApiCE.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChTimer.h"

#include <list>
#include <utility>
#include <vector>

namespace chrono {

class ChAssembly;

/// @addtogroup chrono_physics
/// @{

/// Base class for modal analysis.
/// Contrary to eigensolvers, these classes deals directly with Chrono data structures, creating the appropriate setup
/// for running the inner eigensolver.
/// Multiple requests spanning different frequency ranges can be specified.
/// The base frequency of a request may have any value, including zero for a free structure and the natural frequencies, with
/// the eigensolvers of Chrono. If the eigensolver returns an inaccurate mode, the analysis throws std::runtime_error.
class ChApi ChModalAnalysis {
  public:
    /// Request of a number of modes around a frequency.
    struct ChFreqSpan {
        int num_modes;  ///< number of modes, those with eigenvalues closest to the shift that corresponds to freq
        double freq;    ///< frequency around which the modes are found
    };

    /// Creates a modal analysis.
    /// \a n_lower_modes number of lowest modes to be found.
    /// \a base_freq frequency around which the modes will be found.
    /// \a scaleCq if true, the Cq matrix is scaled to improve conditioning.
    /// \a verbose if true, additional information is printed during the solution process.
    ChModalAnalysis(int n_lower_modes, double base_freq, bool scaleCq, bool verbose)
        : m_freq_spans({{n_lower_modes, base_freq}}), m_clip_position_coords(true), m_scale_Cq(scaleCq), m_verbose(verbose) {};

    /// Creates a modal analysis.
    /// \a freq_spans requests, each a number of modes and the frequency around which they will be found.
    /// \a scaleCq if true, the Cq matrix is scaled to improve conditioning.
    /// \a verbose if true, additional information is printed during the solution process.
    ChModalAnalysis(const std::vector<ChFreqSpan>& freq_spans, bool scaleCq, bool verbose)
        : m_freq_spans(freq_spans), m_clip_position_coords(true), m_scale_Cq(scaleCq), m_verbose(verbose) {};

    virtual ~ChModalAnalysis() {};

    /// Get the total number of requested modes.
    int GetNumRequestedModes() const;

    /// Clip the eigenvectors to only the position coordinates.
    void SetClipPositionCoords(bool val) { m_clip_position_coords = val; }

    /// Get the set of frequency spans for which modes are requested.
    const std::vector<ChFreqSpan>& GetFrequencySpans() const { return m_freq_spans; }

    /// Get cumulative time for matrix assembly.
    double GetTimeMatrixAssembly() const { return m_timer_matrix_assembly(); }

    /// Get cumulative time eigensolver solution.
    double GetTimeEigenSolver() const { return m_timer_eigen_solver(); }

    /// Get cumulative time for post-solver solution postprocessing.
    double GetTimeSolutionPostProcessing() const { return m_timer_solution_postprocessing(); }

  protected:
    /// Switches the diagnostic output of an eigensolver on while this object exists, if requested.
    template <typename EigenvalueSolverType>
    class VerboseGuard {
      public:
        VerboseGuard(EigenvalueSolverType& solver, bool verbose) : m_solver(solver), m_verbose(solver.IsVerbose()) {
            if (verbose)
                m_solver.SetVerbose(true);
        }
        ~VerboseGuard() { m_solver.SetVerbose(m_verbose); }

      private:
        EigenvalueSolverType& m_solver;
        bool m_verbose;
    };

    /// Load the stiffness, damping, and mass matrices and the constraint Jacobian of an assembly.
    /// The matrices are resized. The damping matrix is not loaded if R is a null pointer.
    void LoadMatrices(const ChAssembly& assembly, ChSparseMatrix& K, ChSparseMatrix* R, ChSparseMatrix& M, ChSparseMatrix& Cq) const;

    /// Get the requests for the eigensolver, each a number of modes and an angular frequency.
    std::list<std::pair<int, double>> GetRequests() const;

    mutable ChTimer m_timer_matrix_assembly;          ///< timer for matrix assembly
    mutable ChTimer m_timer_eigen_solver;             ///< timer for eigensolver solution
    mutable ChTimer m_timer_solution_postprocessing;  ///< timer for conversion of eigensolver solution

    std::vector<ChFreqSpan> m_freq_spans;  ///< frequency spans for which modes are requested

    bool m_clip_position_coords =
        true;                ///< store only the part of each eigenvector that refers to the position coordinates
    bool m_scale_Cq = true;  ///< if true, the Cq matrix is scaled to improve conditioning
    bool m_verbose = false;  ///< if true, additional information is printed during the solution process
};

/// @} chrono_physics

}  // end namespace chrono

#endif
