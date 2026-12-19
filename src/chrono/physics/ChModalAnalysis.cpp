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

#include "chrono/physics/ChModalAnalysis.h"
#include "chrono/core/ChSparsityPatternLearner.h"
#include "chrono/physics/ChAssembly.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/utils/ChConstants.h"

namespace chrono {

int ChModalAnalysis::GetNumRequestedModes() const {
    int num_modes = 0;
    for (const auto& span : m_freq_spans)
        num_modes += span.num_modes;

    return num_modes;
}

std::list<std::pair<int, double>> ChModalAnalysis::GetRequests() const {
    std::list<std::pair<int, double>> requests;
    for (const auto& span : m_freq_spans)
        requests.push_back({span.num_modes, CH_2PI * span.freq});

    return requests;
}

void ChModalAnalysis::LoadMatrices(const ChAssembly& assembly, ChSparseMatrix& K, ChSparseMatrix* R, ChSparseMatrix& M, ChSparseMatrix& Cq) const {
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

    // Stiffness, damping and mass matrix have the same sparsity pattern
    ChSparsityPatternLearner KRM_spl(n_vars, n_vars);
    ChSparsityPatternLearner Cq_spl(n_constr, n_vars);
    temp_descriptor.PasteMassKRMMatrixInto(KRM_spl);
    temp_descriptor.PasteConstraintsJacobianMatrixInto(Cq_spl);

    // Load one of the three matrices, selected by the factors
    auto load = [&](ChSparseMatrix& matrix, double K_factor, double R_factor, double M_factor) {
        matrix.resize(n_vars, n_vars);
        KRM_spl.Apply(matrix);
        assembly_nonconst->LoadKRMMatrices(K_factor, R_factor, M_factor);
        temp_descriptor.SetMassFactor(M_factor);
        temp_descriptor.PasteMassKRMMatrixInto(matrix);
        matrix.makeCompressed();
    };
    load(K, 1.0, 0.0, 0.0);
    if (R)
        load(*R, 0.0, 1.0, 0.0);
    load(M, 0.0, 0.0, 1.0);

    Cq.resize(n_constr, n_vars);
    Cq_spl.Apply(Cq);
    assembly_nonconst->LoadConstraintJacobians();
    temp_descriptor.PasteConstraintsJacobianMatrixInto(Cq);
    Cq.makeCompressed();

    m_timer_matrix_assembly.stop();
}

}  // namespace chrono
