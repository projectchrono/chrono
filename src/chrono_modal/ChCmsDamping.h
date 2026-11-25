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

#ifndef CHCMSDAMPING_H
#define CHCMSDAMPING_H

#include "chrono_modal/ChApiModal.h"
#include "chrono/physics/ChAssembly.h"
#include <complex>

namespace chrono {
namespace modal {

/// @addtogroup modal
/// @{

// forward reference
class ChCmsAssembly;

/// Base class for damping models of modal reduced assemblies.
/// Children classes provide specialized damping models.
/// These classes are used as arguments in ChCmsAssembly::DoModalReduction(...) to define
/// which approach is used in order to build the damping matrix for the modal-reduced assembly.
class ChApiModal ChCmsDamping {
  public:
    virtual ~ChCmsDamping() {};

    // child class inherits this. They must compute the reduced R.
    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const = 0;
};

/// Class for no damping model
class ChApiModal ChCmsDampingNone : public ChCmsDamping {
  public:
    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const {
        modal_R.setZero(modal_M.rows(), modal_M.cols());
    }
};

/// Class for simple Rayleigh damping model
///     R^ = alpha*M^ + beta*K^
/// where M^ and K^ are the reduced matrices, both for boundary nodes and modal coords.
class ChApiModal ChCmsDampingRayleigh : public ChCmsDamping {
  public:
    /// Construct from the two coefficients in  R^ = alpha*M^ + beta*K^
    ChCmsDampingRayleigh(double malpha, double mbeta) : alpha(malpha), beta(mbeta) {};
    double alpha = 0;
    double beta = 0;

    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const {
        modal_R = alpha * modal_M + beta * modal_K;
    }
};

/// Class for setting the damping via N damping factors z_i of the internal mode coordinates.
///  R^ = [Rbb Rbm ]
///       [Rmb Rmm ]
/// with Rmm=diag { 2 z_1 w_1, 2 z_2 w_2, ..., 2 z_i w_i },  Rbb= 0,  Rbm = 0, Rmb = 0.
/// Note that for boundary nodes, zero damping is used.
class ChApiModal ChCmsDampingFactorRmm : public ChCmsDamping {
  public:
    /// Construct from the z_i in coefficients in  Rmm=diag { 2 z_1 w_1, 2 z_2 w_2, ..., 2 z_i w_i }
    ChCmsDampingFactorRmm(const ChVectorDynamic<>& factors) : damping_factors(factors) {};

    ChVectorDynamic<> damping_factors;

    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const;
};

/// Class for setting the damping via N damping factors z_i of the internal mode coordinates
/// and alpha-beta Rayleigh damping for the boundary nodes, assuming
///  R^ = [Rbb Rbm ]
///       [Rmb Rmm ]
/// with Rmm=diag { 2 z_1 w_1, 2 z_2 w_2, ..., 2 z_i w_i },
/// Rbb= alpha*Mbb + beta*Kbb,  Rbm = 0, Rmb = 0.
class ChApiModal ChCmsDampingFactorRayleigh : public ChCmsDampingFactorRmm {
  public:
    /// Construct from the z_i in coefficients in  Rmm=diag { 2 z_1 w_1, 2 z_2 w_2, ..., 2 z_i w_i }
    /// for modes, and from alpha-beta Rayleigh coefficients for boundary nodes
    ChCmsDampingFactorRayleigh(const ChVectorDynamic<>& factors, double malpha, double mbeta) : ChCmsDampingFactorRmm(factors), alpha(malpha), beta(mbeta) {};

    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const;

    double alpha;
    double beta;
};

/// Class for setting the damping via N damping factors z_i for all the modes
/// of the subassembly, where assembly n.modes = (boundary coords+internal modes)
///  R^ = V'^-1 * Dd * V^-1
/// with Dd=diag { 2 z_1 w_1, 2 z_2 w_2, ..., 2 z_i w_i },
/// and V = eigenvectors of (M^, K^). Note there can be more z_i than in the case of
/// ChCmsDampingFactorRmm, ex. if one has 2 dynamic modes and 6 static modes, here you can have 8 z_i.
class ChApiModal ChCmsDampingFactorAssembly : public ChCmsDamping {
  public:
    /// Construct from the z_i in coefficients in  Rmm=diag { 2 z_1 w_1, 2 z_2 w_2, ..., 2 z_i w_i }
    /// for modes, and from alpha-beta Rayleigh coefficients for boundary nodes
    ChCmsDampingFactorAssembly(const ChVectorDynamic<>& factors) : damping_factors(factors) {}

    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const;

    ChVectorDynamic<> damping_factors;
};

/// Class for damping as reduction of the original damping matrix via the eigenvectors of the undamped assembly,
/// i.e. the same eigenvectors used for reducing M and K as M^ = Psi'*M*Psi etc, as:
///    R^ = Psi'*R*Psi
/// where Psi contains static and real-valued eigenmodes of the undamped assembly. Simple but not always good.
class ChApiModal ChCmsDampingReductionR : public ChCmsDamping {
  public:
    /// Constructor for most cases, where you want to use the R matrix of the (not reduced) assembly.
    ChCmsDampingReductionR(ChCmsAssembly& massembly);

    /// Constructor for the case where you want to pass an R matrix from an external source: R=Rcustom.
    /// The Rcustom matrix must be of proper size, a square matrix of size (m_num_coords_vel_boundary +
    /// m_num_coords_vel_internal)
    ChCmsDampingReductionR(ChSparseMatrix& Rcustom) { full_R = Rcustom; }

    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const {
        modal_R = Psi.transpose() * full_R * Psi;
    }

    ChSparseMatrix full_R;
};

/// Class for damping defined with an user-defined matrix that could be obtained via external
/// tools such as Matlab or FEA. This is the most generic case.
///    R^ = Rcustom
/// where Rcustom is a square matrix of size (m_num_coords_vel_boundary + m_num_modes_coords_vel)
class ChApiModal ChCmsDampingCustom : public ChCmsDamping {
  public:
    /// Constructor where you pass a custom damping matrix Rcustom, related to the coordinates of the already reduced
    /// assembly. The Rcustom matrix must be of proper size, i.e. a square matrix of size (m_num_coords_vel_boundary +
    /// m_num_modes_coords_vel)
    ChCmsDampingCustom(ChSparseMatrix& Rcustom) { reduced_R = Rcustom; }

    virtual void ComputeR(ChCmsAssembly& assembly,
                          const ChMatrixDynamic<>& modal_M,
                          const ChMatrixDynamic<>& modal_K,
                          const ChMatrixDynamic<>& Psi,
                          ChMatrixDynamic<>& modal_R) const {
        modal_R = reduced_R;
    }

    ChSparseMatrix reduced_R;
};

/// @} modal

}  // end namespace modal
}  // end namespace chrono

#endif
