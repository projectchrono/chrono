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
// Authors: Radu Serban
// =============================================================================
//
// Base class for all steering subsystems
//
// =============================================================================

#include <cmath>

#include "chrono/utils/ChUtils.h"

#include "chrono_vehicle/wheeled_vehicle/ChSteering.h"

namespace chrono {
namespace vehicle {

ChSteering::ChSteering(const std::string& name) : ChPart(name), m_max_input_rate(10), m_input(0), m_input_time(0) {}

ChSteering::~ChSteering() {
    if (!IsInitialized())
        return;

    auto sys = m_link->GetSystem();
    if (!sys)
        return;

    sys->Remove(m_link);
}

void ChSteering::Initialize(std::shared_ptr<ChChassis> chassis,
                            const ChVector3d& location,
                            const ChQuaternion<>& rotation) {
    m_parent = chassis;
    m_rel_xform = ChFrame<>(location, rotation);
    m_obj_tag = VehicleObjTag::Generate(GetVehicleTag(), VehiclePartTag::STEERING);

    Construct(chassis, location, rotation);

    // The mechanism is assembled with a zero steering input
    m_input = 0;
    m_input_time = chassis->GetSystem()->GetChTime();

    // Mark as initialized
    ChPart::Initialize();
}

double ChSteering::UpdateInput(double time, double steering) {
    if (std::isinf(m_max_input_rate)) {
        m_input = steering;
    } else if (time > m_input_time) {
        double max_change = m_max_input_rate * (time - m_input_time);
        m_input += ChClamp(steering - m_input, -max_change, max_change);
    }
    m_input_time = time;
    return m_input;
}

}  // end namespace vehicle
}  // end namespace chrono
