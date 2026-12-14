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

#ifndef CHCONTINUUMELECTROSTATICS_H
#define CHCONTINUUMELECTROSTATICS_H

#include "chrono/fea/ChContinuumPoisson3D.h"

namespace chrono {
namespace fea {

/// Class for material for FEA electrostatic problems.

class ChContinuumElectrostatics : public ChContinuumPoisson3D {
  private:
    double e_permittivity;

  public:
    ChContinuumElectrostatics() : e_permittivity(1) {}
    ChContinuumElectrostatics(const ChContinuumElectrostatics& other) : ChContinuumPoisson3D(other) {
        e_permittivity = other.e_permittivity;
    }
    virtual ~ChContinuumElectrostatics() {}

    /// Set the absolute permittivity constant of the material,
    /// expressed in Faraday per meter [F/m].
    /// Sets the conductivity matrix as isotropic (diagonal k)
    void SetPermittivity(double me) {
        e_permittivity = me;
        ConstitutiveMatrix.setZero();
        ConstitutiveMatrix.fillDiagonal(e_permittivity);
    }

    /// Set the absolute permittivity by using the relative
    /// permittivity er, since e = er*e0 with e0 the constant permittivity
    /// of vacuum, so this is easier than using SetPermittivity(),
    /// Examples: air er=1.000589, rubber er=7, water er=80, glass 4-10 (approx.)
    void SetRelativePermettivity(double re) { SetPermittivity(re * 8.854187817e-12); }

    /// Get the absolute permittivity constant of the material,
    /// expressed in Faraday per meter  [ F/m ].
    double GetPermittivity() const { return e_permittivity; }

    /// Get the permittivity matrix
    ChMatrixDynamic<> GetPermittivityMatrix() { return ConstitutiveMatrix; }
};

/// Class for material for FEA electro-quasistatic problems in imperfect dielectrics (leaky dielectrics, weakly
/// conducting media), with both permittivity e and conductivity s.
/// The potential V obeys the charge conservation law
///    - div(e grad dV/dt) - div(s grad V) = i
/// where i is the density of the injected current, so nodal loads are currents [A]. The conductivity s takes the
/// place of the constitutive matrix [C] of the Poisson problem, and the permittivity e that of the rate term [C_r]
/// (displacement current). A uniform material relaxes free charge with time constant e/s; at interfaces between
/// materials with different e/s, surface charge builds up (Maxwell-Wagner relaxation). A static analysis gives the
/// steady conduction field.
/// The transient analysis needs an initial potential that is consistent with the initial charge distribution, e.g.
/// the electrostatic solution of a ChContinuumElectrostatics problem with the same permittivity.

class ChContinuumConductiveDielectric : public ChContinuumPoisson3D {
  private:
    double e_permittivity;
    double conductivity;

  public:
    ChContinuumConductiveDielectric() : e_permittivity(1), conductivity(1) { RateConstitutiveMatrix.setIdentity(3, 3); }
    ChContinuumConductiveDielectric(const ChContinuumConductiveDielectric& other) : ChContinuumPoisson3D(other) {
        e_permittivity = other.e_permittivity;
        conductivity = other.conductivity;
    }
    virtual ~ChContinuumConductiveDielectric() {}

    /// Set the absolute permittivity constant of the material, expressed in Farad per meter [F/m].
    /// Sets the rate constitutive matrix as isotropic (diagonal e).
    void SetPermittivity(double me) {
        e_permittivity = me;
        RateConstitutiveMatrix.setZero();
        RateConstitutiveMatrix.fillDiagonal(e_permittivity);
    }

    /// Set the absolute permittivity by using the relative permittivity er, since e = er*e0 with e0 the
    /// permittivity of vacuum.
    void SetRelativePermittivity(double re) { SetPermittivity(re * 8.854187817e-12); }

    /// Get the absolute permittivity constant of the material, expressed in Farad per meter [F/m].
    double GetPermittivity() const { return e_permittivity; }

    /// Set the electrical conductivity of the material, expressed in Siemens per meter [S/m].
    /// Sets the constitutive matrix as isotropic (diagonal s).
    void SetConductivity(double ms) {
        conductivity = ms;
        ConstitutiveMatrix.setZero();
        ConstitutiveMatrix.fillDiagonal(conductivity);
    }

    /// Get the electrical conductivity of the material, expressed in Siemens per meter [S/m].
    double GetConductivity() const { return conductivity; }

    /// Get the charge relaxation time e/s of the material, in seconds [s].
    double GetRelaxationTime() const { return e_permittivity / conductivity; }
};

}  // end namespace fea
}  // end namespace chrono

#endif
