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

#include "chrono/physics/ChModalAnalysisDamped.h"

namespace chrono {

int ChModalAnalysisDamped::Solve(const ChAssembly& assembly,
                                 ChMatrixDynamic<std::complex<double>>& eigvects,
                                 ChVectorDynamic<std::complex<double>>& eigvals,
                                 ChVectorDynamic<double>& freq,
                                 ChVectorDynamic<double>& damp_ratios) const {
    ChSparseMatrix K;
    ChSparseMatrix R;
    ChSparseMatrix M;
    ChSparseMatrix Cq;
    LoadMatrices(assembly, K, &R, M, Cq);

    return Solve(K, R, M, Cq, eigvects, eigvals, freq, damp_ratios);
}

int ChModalAnalysisDamped::Solve(const ChSparseMatrix& K,
                                 const ChSparseMatrix& R,
                                 const ChSparseMatrix& M,
                                 const ChSparseMatrix& Cq,
                                 ChMatrixDynamic<std::complex<double>>& eigvects,
                                 ChVectorDynamic<std::complex<double>>& eigvals,
                                 ChVectorDynamic<double>& freq,
                                 ChVectorDynamic<double>& damp_ratios) const {
    VerboseGuard<ChGeneralizedEigenSolver> guard(*m_solver, m_verbose);

    m_timer_eigen_solver.start();
    const int num_modes = m_solver->SolveQuadratic(M, R, K, Cq, eigvects, eigvals, GetRequests(), m_scale_Cq, m_clip_position_coords);
    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();
    m_solver->GetNaturalFrequencies(eigvals, freq);
    m_solver->GetDampingRatios(eigvals, damp_ratios);
    m_timer_solution_postprocessing.stop();

    return num_modes;
}

}  // end namespace chrono
