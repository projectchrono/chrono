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

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChPhysicsItem.h"

namespace chrono {

ChContactForcePhysicalSMC::ChContactForcePhysicalSMC(Law law) : m_law(law) {
    if (law != Law::Hooke && law != Law::Hertz)
        throw std::invalid_argument("Physical SMC law " + std::to_string(int(law)) + " is unsupported");
}

ChWrenchd ChContactForcePhysicalSMC::CalculateForceTorque(const ChSystemSMC& sys,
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
                                                          ChContactable* objB) const {
    const double kn = mat.kn, gn = mat.gn, kt = mat.kt, gt = mat.gt;
    auto pair = [&]() {
        // The force callback has no contact-list index. Item identifiers locate the supplied pair instead.
        auto id = [](ChContactable* object) { return object && object->GetPhysicsItem() ? std::to_string(object->GetPhysicsItem()->GetIdentifier()) : std::string("unavailable"); };
        return "Physical SMC pair (item " + id(objA) + ", item " + id(objB) + ") ";
    };
    // Friction must oppose slip; a negative or nonfinite coefficient invalidates the Coulomb cap.
    if (!std::isfinite(mat.mu_eff) || mat.mu_eff < 0)
        throw std::invalid_argument(pair() + "mu_eff=" + std::to_string(mat.mu_eff) + "");
    auto validate = [&](double value, const char* name, bool positive = false) {
        if (!std::isfinite(value) || (positive ? value <= 0 : value < 0))
            throw std::invalid_argument(pair() + name + "=" + std::to_string(value) + "; need kn > 0 and gn, kt, gt >= 0");
    };
    validate(kn, "kn", true);
    validate(gn, "gn");
    validate(kt, "kt");
    validate(gt, "gt");
    if (sys.GetTangentialDisplacementModel() == ChSystemSMC::MultiStep || mat.adhesion_eff != 0 || mat.adhesionMultDMT_eff != 0 || mat.adhesionSPerko_eff != 0 ||
        mat.muRoll_eff != 0 || mat.muSpin_eff != 0)
        throw std::invalid_argument(
            pair() + "has adhesion, rolling, spinning, or MultiStep friction; supported: no adhesion, no rolling or spinning resistance, None or OneStep tangential displacement");
    if (delta <= 0)
        return {VNULL, VNULL};

    ChVector3d relative = vel2 - vel1;
    double vn = relative.Dot(normal_dir);
    ChVector3d tangent = relative - vn * normal_dir;
    double speed = tangent.Length();
    double scale = m_law == Law::Hertz ? std::sqrt(delta) : 1;
    // Never read mass1/mass2: the node proxy mass is unrelated to the coupled FE inertia.
    double normal = scale * std::max(0.0, kn * delta - gn * vn);
    ChVector3d force = normal * normal_dir;
    if (speed > 0 && speed >= sys.GetSlipVelocityThreshold()) {
        double history = sys.GetTangentialDisplacementModel() == ChSystemSMC::OneStep ? sys.GetStep() : 0;
        double friction = std::min(scale * (kt * history + gt) * speed, double(mat.mu_eff) * normal);
        force -= (friction / speed) * tangent;
    }
    return {force, VNULL};
}

}  // namespace chrono
