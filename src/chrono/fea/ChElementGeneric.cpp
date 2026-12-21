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
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================

#include "chrono/fea/ChElementGeneric.h"
#include "chrono/physics/ChLoadable.h"
#include "chrono/physics/ChLoad.h"
#include "chrono/fea/ChLoaderGravity.h"

namespace chrono {
namespace fea {

void ChElementGeneric::Update() {
    m_forces_up_to_date = false;
}

void ChElementGeneric::EleIntLoadResidual_F(ChVectorDynamic<>& R, const double c) {
    ChVectorDynamic<> Fi(GetNumCoordsPosLevel());
    ComputeInternalForces(Fi);
    m_forces_up_to_date = true;
    Fi *= c;

    //// Attention: this is called from within a parallel OMP for loop.
    //// Must use atomic increment when updating the global vector R.

    unsigned int stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed()) {
            for (unsigned int j = 0; j < node_dofs; j++)
#pragma omp atomic
                R(GetNode(in)->NodeGetOffsetVelLevel() + j) += Fi(stride + j);
        }
        stride += GetNodeNumCoordsPosLevel(in);
    }
    // std::cout << "EleIntLoadResidual_F , R=" << R << std::endl;
}

void ChElementGeneric::EleIntLoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) {
    ChMatrixDynamic<> Mi(GetNumCoordsPosLevel(), GetNumCoordsPosLevel());
    ComputeMmatrixGlobal(Mi);

    ChVectorDynamic<> mqi(GetNumCoordsPosLevel());
    mqi.setZero();
    unsigned int stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed()) {
            mqi.segment(stride, node_dofs) = w.segment(GetNode(in)->NodeGetOffsetVelLevel(), node_dofs);
        }
        stride += GetNodeNumCoordsPosLevel(in);
    }

    ChVectorDynamic<> Fi = c * Mi * mqi;

    stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed())
            R.segment(GetNode(in)->NodeGetOffsetVelLevel(), node_dofs) += Fi.segment(stride, node_dofs);
        stride += GetNodeNumCoordsPosLevel(in);
    }
}

void ChElementGeneric::LoadResidualRvFromKRM(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) {
    // As in LoadKRMMatrices, the damping matrix may use quantities from the calculation of the internal forces
    if (!m_forces_up_to_date) {
        ChVectorDynamic<> Fi(GetNumCoordsPosLevel());
        ComputeInternalForces(Fi);
        m_forces_up_to_date = true;
    }

    ChMatrixDynamic<> Re(GetNumCoordsPosLevel(), GetNumCoordsPosLevel());
    Re.setZero();
    ComputeKRMmatricesGlobal(Re, 0, 1, 0);

    ChVectorDynamic<> wi(GetNumCoordsPosLevel());
    wi.setZero();
    unsigned int stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed())
            wi.segment(stride, node_dofs) = w.segment(GetNode(in)->NodeGetOffsetVelLevel(), node_dofs);
        stride += GetNodeNumCoordsPosLevel(in);
    }

    ChVectorDynamic<> Rw = c * (Re * wi);

    //// Attention: this is called from within a parallel OMP for loop.
    //// Must use atomic increment when updating the global vector R.

    stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed()) {
            for (unsigned int j = 0; j < node_dofs; j++)
#pragma omp atomic
                R(GetNode(in)->NodeGetOffsetVelLevel() + j) += Rw(stride + j);
        }
        stride += GetNodeNumCoordsPosLevel(in);
    }
}

void ChElementGeneric::EleIntLoadLumpedMass_Md(ChVectorDynamic<>& Md, double& error, const double c) {
    ChMatrixDynamic<> Mi(GetNumCoordsPosLevel(), GetNumCoordsPosLevel());
    ComputeMmatrixGlobal(Mi);

    ChVectorDynamic<> dMi = c * Mi.diagonal();

    error = Mi.sum() - Mi.diagonal().sum();

    unsigned int stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed())
            Md.segment(GetNode(in)->NodeGetOffsetVelLevel(), node_dofs) += dMi.segment(stride, node_dofs);
        stride += GetNodeNumCoordsPosLevel(in);
    }
}

void ChElementGeneric::EleIntLoadResidual_F_gravity(ChVectorDynamic<>& R, const ChVector3d& G_acc, const double c) {
    ChVectorDynamic<> Fg(GetNumCoordsPosLevel());
    ComputeGravityForces(Fg, G_acc);
    Fg *= c;

    //// Attention: this is called from within a parallel OMP for loop.
    //// Must use atomic increment when updating the global vector R.

    unsigned int stride = 0;
    for (unsigned int in = 0; in < GetNumNodes(); in++) {
        unsigned int node_dofs = GetNodeNumCoordsPosLevelActive(in);
        if (!GetNode(in)->IsFixed()) {
            for (unsigned int j = 0; j < node_dofs; j++)
#pragma omp atomic
                R(GetNode(in)->NodeGetOffsetVelLevel() + j) += Fg(stride + j);
        }
        stride += GetNodeNumCoordsPosLevel(in);
    }
}

// A default fall-back implementation of the ComputeGravityForces that will work for all elements inherited from
// ChLoadableUVW and with nonzero GetDensity().
void ChElementGeneric::ComputeGravityForces(ChVectorDynamic<>& Fg, const ChVector3d& G_acc) {
    Fg.setZero();

    // A null deleter: this is a hack to wrap "this" raw ptr, because the ChLoaderGravity needs it as a shared pointer
    std::shared_ptr<ChElementGeneric> this_wrapper{this, [](ChElementGeneric*) {}};

    if (auto loadable = std::dynamic_pointer_cast<ChLoadableUVW>(this_wrapper)) {
        if (G_acc != VNULL) {
            auto gravity_loader = chrono_types::make_shared<fea::ChLoaderGravity>(loadable);
            gravity_loader->SetGravitationalAcceleration(G_acc);
            gravity_loader->SetNumIntPoints(1);  //// TODO n. gauss points as parameter?
            auto gravity_load = chrono_types::make_shared<ChLoad>(gravity_loader);
            if (loadable->GetDensity()) {
                // temporary set loader target and compute generalized forces term
                gravity_load->ComputeQ(nullptr, nullptr);
                Fg = gravity_loader->Q;
            }
        }
    }
}

void ChElementGeneric::ComputeMmatrixGlobal(ChMatrixRef M) {
    ComputeKRMmatricesGlobal(M, 0, 0, 1.0);
}

void ChElementGeneric::InjectKRMMatrices(ChSystemDescriptor& descriptor) {
    descriptor.InsertKRMBlock(&Kmatr);
}

void ChElementGeneric::LoadKRMMatrices(double Kfactor, double Rfactor, double Mfactor) {
    ChMatrixDynamic<>& H = Kmatr.GetMatrix();

    if (Kfactor == 0 && Rfactor == 0) {
        ComputeMmatrixGlobal(H);
        H *= Mfactor;
        return;
    }

    // The time integrators and static analyses load the internal forces before the matrices, but other analyses may not
    if (!m_forces_up_to_date) {
        ChVectorDynamic<> Fi(GetNumCoordsPosLevel());
        ComputeInternalForces(Fi);
        m_forces_up_to_date = true;
    }

    ComputeKRMmatricesGlobal(H, Kfactor, Rfactor, Mfactor);
}

void ChElementGeneric::VariablesFbLoadInternalForces(double factor) {
    throw(std::runtime_error("ChElementGeneric::VariablesFbLoadInternalForces is deprecated"));
}

void ChElementGeneric::VariablesFbIncrementMq() {
    throw(std::runtime_error("ChElementGeneric::VariablesFbIncrementMq is deprecated"));
}

}  // end namespace fea
}  // end namespace chrono
