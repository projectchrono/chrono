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

#ifndef CHCONTINUUMPOISSON3D_H
#define CHCONTINUUMPOISSON3D_H

#include "chrono/fea/ChContinuumMaterial.h"

namespace chrono {
namespace fea {

/// @addtogroup chrono_fea
/// @{

/// Class for the basic properties of scalar fields P in 3D FEM problems
/// that can be described by PDEs of type
///    rho dP/dt - div([C_r] grad dP/dt) - div([C] grad P) = f
/// where the rate terms are optional (by default rho = 0 and [C_r] = 0, i.e. a Laplace / Poisson problem).
class ChApi ChContinuumPoisson3D : public ChContinuumMaterial {
  protected:
    ChMatrixDynamic<> ConstitutiveMatrix;      // constitutive matrix
    ChMatrixDynamic<> RateConstitutiveMatrix;  // constitutive matrix of the rate term

  public:
    ChContinuumPoisson3D() {
        ConstitutiveMatrix.setIdentity(3, 3);
        RateConstitutiveMatrix.setZero(3, 3);
    }
    ChContinuumPoisson3D(const ChContinuumPoisson3D& other) : ChContinuumMaterial(other) {
        ConstitutiveMatrix = other.ConstitutiveMatrix;
        RateConstitutiveMatrix = other.RateConstitutiveMatrix;
    }
    virtual ~ChContinuumPoisson3D() {}

    /// Get the constitutive matrix [C] to compute the bilinear form in the weak formulation
    ChMatrixDynamic<>& GetConstitutiveMatrix() { return ConstitutiveMatrix; }

    /// Get the constitutive matrix [C_r] of the rate term 'div [C_r] grad dP/dt', if any (default, zero).
    /// Finite elements use it with a consistent rate (damping) matrix, e.g. for the displacement current in
    /// electro-quasistatics.
    ChMatrixDynamic<>& GetRateConstitutiveMatrix() { return RateConstitutiveMatrix; }

    /// Get the rho multiplier for the 'rho dP/dt term', if any (default, none)
    virtual double Get_DtMultiplier() { return 0; }
};

/// @} chrono_fea

}  // end namespace fea
}  // end namespace chrono

#endif
