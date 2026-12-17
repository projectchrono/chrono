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

#include <list>
#include <utility>

#include "chrono/physics/ChModalAnalysisDamped.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChSparsityPatternLearner.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/utils/ChConstants.h"

namespace chrono {

int ChModalAnalysisDamped::Solve(const ChAssembly& assembly,
                                 ChMatrixDynamic<std::complex<double>>& eigvects,
                                 ChVectorDynamic<std::complex<double>>& eigvals,
                                 ChVectorDynamic<double>& freq,
                                 ChVectorDynamic<double>& damp_ratios) const {
    // Building the matrices loads the KRM blocks and constraint Jacobians of the assembly's items, and the separate
    // descriptor sets the offsets of their variables and constraints. The system recomputes all of these at its next
    // solve; nothing else in the assembly changes.
    ChAssembly* assembly_nonconst = const_cast<ChAssembly*>(&assembly);

    m_timer_matrix_assembly.start();

    ChSystemDescriptor temp_descriptor;
    temp_descriptor.BeginInsertion();
    assembly_nonconst->InjectVariables(temp_descriptor);
    assembly_nonconst->InjectKRMMatrices(temp_descriptor);
    assembly_nonconst->InjectConstraints(temp_descriptor);
    temp_descriptor.EndInsertion();

    const int n_vars = temp_descriptor.CountActiveVariables();
    const int n_constr = temp_descriptor.CountActiveConstraints();

    // Allocate the matrices. Stiffness, damping and mass matrix have the same sparsity pattern
    ChSparsityPatternLearner KRM_spl(n_vars, n_vars);
    ChSparsityPatternLearner Cq_spl(n_constr, n_vars);
    temp_descriptor.PasteMassKRMMatrixInto(KRM_spl);
    temp_descriptor.PasteConstraintsJacobianMatrixInto(Cq_spl);

    ChSparseMatrix K(n_vars, n_vars);
    ChSparseMatrix R(n_vars, n_vars);
    ChSparseMatrix M(n_vars, n_vars);
    ChSparseMatrix Cq(n_constr, n_vars);
    KRM_spl.Apply(K);
    KRM_spl.Apply(R);
    KRM_spl.Apply(M);
    Cq_spl.Apply(Cq);

    // Stiffness matrix
    assembly_nonconst->LoadKRMMatrices(1.0, 0.0, 0.0);
    temp_descriptor.SetMassFactor(0.0);
    temp_descriptor.PasteMassKRMMatrixInto(K);

    // Damping matrix
    assembly_nonconst->LoadKRMMatrices(0.0, 1.0, 0.0);
    temp_descriptor.SetMassFactor(0.0);
    temp_descriptor.PasteMassKRMMatrixInto(R);

    // Mass matrix
    assembly_nonconst->LoadKRMMatrices(0.0, 0.0, 1.0);
    temp_descriptor.SetMassFactor(1.0);
    temp_descriptor.PasteMassKRMMatrixInto(M);

    // Constraint Jacobian
    assembly_nonconst->LoadConstraintJacobians();
    temp_descriptor.PasteConstraintsJacobianMatrixInto(Cq);

    K.makeCompressed();
    R.makeCompressed();
    M.makeCompressed();
    Cq.makeCompressed();

    m_timer_matrix_assembly.stop();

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
    std::list<std::pair<int, double>> requests;
    for (const auto& span : m_freq_spans)
        requests.push_back({span.num_modes, CH_2PI * span.freq});

    m_timer_eigen_solver.start();
    const int num_modes = m_solver->SolveQuadratic(M, R, K, Cq, eigvects, eigvals, requests, m_scale_Cq, m_clip_position_coords);
    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();
    m_solver->GetNaturalFrequencies(eigvals, freq);
    m_solver->GetDampingRatios(eigvals, damp_ratios);
    m_timer_solution_postprocessing.stop();

    return num_modes;
}

}  // end namespace chrono
