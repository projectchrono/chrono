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
//
// Check the natural frequencies of a reduced modal assembly against those of the
// full one, with the modes from the eigenvalue solver for symmetric matrices. The
// assembly is a cross of identical beams with a square section, whose ends are the
// boundary nodes: many of its modes have the same frequency, and one missing from
// the reduction would change the frequencies of the reduced assembly.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>

#include <Eigen/Eigenvalues>

#include "chrono/fea/ChBeamSectionEuler.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
#include "chrono_modal/ChCmsAssembly.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

// Natural frequencies, by increasing value, of the problem K v = w^2 M v with dense symmetric matrices.
ChVectorDynamic<double> DenseFrequencies(const ChMatrixDynamic<>& K, const ChMatrixDynamic<>& M) {
    Eigen::MatrixXd K_sym = 0.5 * (K + K.transpose());
    Eigen::MatrixXd M_sym = 0.5 * (M + M.transpose());
    Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> solver(K_sym, M_sym, Eigen::EigenvaluesOnly);
    return solver.eigenvalues().cwiseAbs().cwiseSqrt() / CH_2PI;
}

// Reduce a cross of four steel beams (length 1, square section of width 0.02, 8 elements each) to its five boundary nodes
// and num_modes modes, and compare the lowest num_frequencies natural frequencies above those of the rigid-body modes.
void CheckReducedFrequencies(ChCmsAssembly::ReductionType type, int num_modes, double base_freq, int num_frequencies, double tolerance) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto assembly = chrono_types::make_shared<ChCmsAssembly>();
    assembly->SetReductionType(type);
    sys.Add(assembly);
    auto mesh_boundary = chrono_types::make_shared<ChMesh>();
    auto mesh_internal = chrono_types::make_shared<ChMesh>();
    assembly->AddMesh(mesh_boundary);
    assembly->AddInternalMesh(mesh_internal);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.02, 2e11, 8e10, 7800);
    auto center = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>());
    mesh_boundary->AddNode(center);
    for (const auto& end_pos : {ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(-1, 0, 0), ChVector3d(0, -1, 0)}) {
        auto end = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(end_pos));
        mesh_boundary->AddNode(end);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh_internal, section, 8, center, end, ChVector3d(0, 0, 1));
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    ChSparseMatrix K, M, Cq;
    assembly->GetSubassemblyMatrices(&K, nullptr, &M, &Cq);
    ASSERT_EQ(Cq.rows(), 0);
    const auto freq_full = DenseFrequencies(ChMatrixDynamic<>(K), ChMatrixDynamic<>(M));

    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> modal_analysis(num_modes, base_freq);
    assembly->DoModalReduction(modal_analysis);
    ASSERT_EQ(assembly->GetNumCoordinatesModal(), num_modes);
    const auto freq_reduced = DenseFrequencies(assembly->GetModalStiffnessMatrix(), assembly->GetModalMassMatrix());
    ASSERT_GE(freq_reduced.size(), 6 + num_frequencies);

    double max_error = 0;
    for (int i = 6; i < 6 + num_frequencies; i++)
        max_error = std::max(max_error, std::abs(freq_reduced(i) / freq_full(i) - 1));
    std::cout << num_modes << " modes, largest relative error of " << num_frequencies << " frequencies: " << max_error << std::endl;
    EXPECT_LT(max_error, tolerance);
}

TEST(ChCmsAssembly, reduced_frequencies_craig_bampton) {
    // The reduction keeps modes of the assembly with fixed boundary nodes, where each frequency belongs to four or eight
    // modes. It is an approximation, better than 1% for as many frequencies as modes; with one of the eight lowest modes
    // missing, the error is 10% or more.
    for (int num_modes : {8, 12, 16, 24})
        CheckReducedFrequencies(ChCmsAssembly::ReductionType::CRAIG_BAMPTON, num_modes, 1e-5, num_modes, 1e-2);
}

TEST(ChCmsAssembly, reduced_frequencies_herting) {
    // The reduction keeps modes of the free assembly, so it must reproduce their frequencies, also with the default base
    // frequency of the modal analysis, zero.
    for (double base_freq : {0.0, 1e-5, 1.0}) {
        for (int num_modes : {14, 22})
            CheckReducedFrequencies(ChCmsAssembly::ReductionType::HERTING, num_modes, base_freq, num_modes - 6, 1e-9);
    }
}
