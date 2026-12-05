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
// Contributors: Dan Negrut
// =============================================================================
//
// SMC contact force law with physical coefficients, independent of the contactable masses.
//
// =============================================================================

#ifndef CH_CONTACT_FORCE_PHYSICAL_SMC_H
#define CH_CONTACT_FORCE_PHYSICAL_SMC_H

#include "chrono/core/ChApiCE.h"
#include "chrono/physics/ChSystemSMC.h"

namespace chrono {

/// @addtogroup chrono_physics
/// @{

/// Nonadhesive SMC force law with physical coefficients, independent of reported contactable masses.
/// Each pair supplies kn, gn, kt, gt through ChContactMaterialCompositeSMC, using Chrono's material composition strategy.
/// In Hooke mode Fn = max(0, kn*delta - gn*vn). Hertz mode multiplies this by sqrt(delta).
/// Hooke: kn, kt are forces per length and gn, gt forces per speed. Hertz: both are further divided by the square
/// root of a length.
/// gn and gt are absolute viscous damping coefficients, never multiplied by a contactable or effective mass.
/// The same penetration factor multiplies the tangential coefficients. Curvature is included in the supplied
/// material coefficients, not inferred from collision geometry. The constructor selects only the normal law.
/// Friction uses the composite material's mu_eff and Chrono's None or OneStep tangential displacement setting:
/// Ft = min((kt*h + gt)*|vt|, mu*Fn) for OneStep. None omits kt*h, retaining viscous friction as in native SMC.
/// This is regularized friction with finite creep, not a history-dependent static friction model.
/// Material elastic moduli, restitution, UsingMaterialProperties and the system contact-force model are ignored. Adhesion,
/// rolling/spinning resistance and MultiStep history are rejected. Install with SetContactForceTorqueAlgorithm.
class ChApi ChContactForcePhysicalSMC : public ChSystemSMC::ChContactForceTorqueSMC {
  public:
    /// Normal force law: linear in the penetration (Hooke) or scaled by its square root (Hertz).
    enum class Law { Hooke, Hertz };

    /// Create the force law; install it with ChSystemSMC::SetContactForceTorqueAlgorithm.
    explicit ChContactForcePhysicalSMC(Law law);

    /// Contact force on the pair (no torque); the contactable masses are not used.
    ChWrenchd CalculateForceTorque(const ChSystemSMC& sys,
                                   const ChVector3d& normal_dir,
                                   const ChVector3d& p1,
                                   const ChVector3d& p2,
                                   const ChVector3d& vel1,
                                   const ChVector3d& vel2,
                                   const ChContactMaterialCompositeSMC& mat,
                                   double delta,
                                   double eff_radius,
                                   double mass1,
                                   double mass2,
                                   ChContactable* objA,
                                   ChContactable* objB) const override;

  private:
    Law m_law;
};

/// @} chrono_physics

}  // namespace chrono

#endif
