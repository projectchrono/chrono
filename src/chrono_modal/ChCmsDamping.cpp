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

#include "chrono_modal/ChCmsDamping.h"
#include "chrono_modal/ChCmsAssembly.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"

namespace chrono {

using namespace fea;

namespace modal {

ChCmsDampingReductionR::ChCmsDampingReductionR(ChCmsAssembly& massembly) {
    massembly.GetSubassemblyMatrices(nullptr, &full_R, nullptr, nullptr);
}

void ChCmsDampingFactorRmm::ComputeR(ChCmsAssembly& assembly,
                                     const ChMatrixDynamic<>& modal_M,
                                     const ChMatrixDynamic<>& modal_K,
                                     const ChMatrixDynamic<>& Psi,
                                     ChMatrixDynamic<>& modal_R) const {
    unsigned int n_mod_coords = assembly.GetNumCoordinatesModal();
    unsigned int n_bou_coords = assembly.GetNumCoordinatesVelBoundary();

    ChVectorDynamic<> omegas = CH_2PI * assembly.GetUndampedFrequencies();
    ChVectorDynamic<> zetas;
    zetas.setZero(n_mod_coords);

    if (this->damping_factors.size() == n_mod_coords)
        zetas = this->damping_factors;
    if (this->damping_factors.size() > n_mod_coords)
        zetas = this->damping_factors.segment(0, n_mod_coords);
    if (this->damping_factors.size() < n_mod_coords) {
        zetas.segment(0, this->damping_factors.size()) = this->damping_factors;
        for (unsigned int i = this->damping_factors.size(); i < n_mod_coords; ++i) {
            zetas(i) = zetas(this->damping_factors.size() - 1);  // repeat last of user provided factors
        }
    }

    modal_R.setZero(modal_M.rows(), modal_M.cols());

    modal_R.block(n_bou_coords, n_bou_coords, n_mod_coords, n_mod_coords) =
        (2.0 * omegas.cwiseProduct(zetas)).asDiagonal();
}

void ChCmsDampingFactorRayleigh::ComputeR(ChCmsAssembly& assembly,
                                          const ChMatrixDynamic<>& modal_M,
                                          const ChMatrixDynamic<>& modal_K,
                                          const ChMatrixDynamic<>& Psi,
                                          ChMatrixDynamic<>& modal_R) const {
    // For the Rmm block: inherit parent function
    ChCmsDampingFactorRmm::ComputeR(assembly, modal_M, modal_K, Psi, modal_R);

    // For the Rbb block:
    int n_bou_coords = assembly.GetNumCoordinatesVelBoundary();

    modal_R.block(0, 0, n_bou_coords, n_bou_coords) = alpha * modal_M.block(0, 0, n_bou_coords, n_bou_coords) +
                                                      beta * modal_K.block(0, 0, n_bou_coords, n_bou_coords);
}

}  // end namespace modal

}  // end namespace chrono