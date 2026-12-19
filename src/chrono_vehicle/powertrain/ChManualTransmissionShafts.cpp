// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2023 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban, Marcel Offermans
// =============================================================================

#include "chrono/physics/ChSystem.h"

#include "chrono_vehicle/powertrain/ChManualTransmissionShafts.h"

namespace chrono {
namespace vehicle {

// Set the speed of the input shaft of a gearbox consistent with its ratio and the speeds of its output shaft and truss.
static void MatchGearboxInputSpeed(ChShaftsGearbox& gearbox) {
    double ratio = gearbox.GetTransmissionRatio();
    double truss_speed = Vdot(gearbox.GetShaftDirection(), gearbox.GetBodyTruss()->GetAngVelLocal());
    gearbox.GetShaft1()->SetPosDt((gearbox.GetShaft2()->GetPosDt() - (1 - ratio) * truss_speed) / ratio);
}

ChManualTransmissionShafts::ChManualTransmissionShafts(const std::string& name) : ChManualTransmission(name) {}

ChManualTransmissionShafts::~ChManualTransmissionShafts() {
    if (!IsInitialized())
        return;

    auto sys = m_motorshaft->GetSystem();
    if (!sys)
        return;

    sys->Remove(m_motorshaft);
    sys->Remove(m_driveshaft);
    sys->Remove(m_transmissionblock);
    sys->Remove(m_transmissionblock_to_body);
    sys->Remove(m_gears);
    sys->Remove(m_clutchShaft);
    sys->Remove(m_clutch);
    if (m_driveshaft_connection)
        sys->Remove(m_driveshaft_connection);
}

// -----------------------------------------------------------------------------
void ChManualTransmissionShafts::Initialize(std::shared_ptr<ChChassis> chassis) {
    ChTransmission::Initialize(chassis);

    assert(chassis->GetBody()->GetSystem());
    ChSystem* sys = chassis->GetBody()->GetSystem();

    // Create the motorshaft and driveshaft
    m_motorshaft = chrono_types::make_shared<ChShaft>();
    m_motorshaft->SetInertia(GetMotorshaftInertia());
    sys->AddShaft(m_motorshaft);

    m_driveshaft = chrono_types::make_shared<ChShaft>();
    m_driveshaft->SetInertia(GetDriveshaftInertia());
    sys->AddShaft(m_driveshaft);

    //// TODO: allow longitudinal/transversal transmission block?
    ////       get from engine?
    ChVector3d dir_transmissionblock(1, 0, 0);

    // Create the motor block.
    // ChShaftsThermalEngine connects this motor block to the motor shaft and applies the engine torque between them.
    m_transmissionblock = chrono_types::make_shared<ChShaft>();
    m_transmissionblock->SetInertia(GetTransmissionBlockInertia());
    sys->AddShaft(m_transmissionblock);

    // Create  a connection between the transmission block and the 3D rigid body that represents the chassis.
    m_transmissionblock_to_body = chrono_types::make_shared<ChShaftBodyRotation>();
    m_transmissionblock_to_body->Initialize(m_transmissionblock, chassis->GetBody(), dir_transmissionblock);
    sys->Add(m_transmissionblock_to_body);

    // Create the clutch, replacing the torque converter above. The clutch connects the crankshaft with the clutch shaft.
    m_clutchShaft = chrono_types::make_shared<ChShaft>();  // TODO what's the name of this shaft?
    m_clutchShaft->SetInertia(GetIngearShaftInertia());    // TODO for now reuse this one, naming?
    sys->AddShaft(m_clutchShaft);
    m_clutch = chrono_types::make_shared<ChShaftsClutch>();
    m_clutch->Initialize(m_motorshaft, m_clutchShaft);
    m_clutch->SetTorqueLimit(GetClutchTorqueLimit());
    m_clutch->SetModulation(1);
    sys->Add(m_clutch);

    // Create a gearbox, i.e a transmission ratio constraint between two shafts.
    // Note that differently from the basic ChShaftsGear, this also provides
    // the possibility of transmitting a reaction torque to the box (the truss).
    m_gears = chrono_types::make_shared<ChShaftsGearbox>();
    m_gears->Initialize(m_clutchShaft, m_driveshaft, chassis->GetBody(), dir_transmissionblock);
    m_gears->SetTransmissionRatio(m_current_gear_ratio);
    sys->Add(m_gears);

    ChPart::Initialize();
}

// -----------------------------------------------------------------------------
bool ChManualTransmissionShafts::ConnectDriveshaft(std::shared_ptr<ChShaft> driveline_shaft) {
    // Start from the driveline speed, with the shafts of the transmission consistent with it
    m_driveshaft->SetPosDt(driveline_shaft->GetPosDt());
    MatchGearboxInputSpeed(*m_gears);

    m_driveshaft_connection = chrono_types::make_shared<ChShaftsGear>();
    m_driveshaft_connection->Initialize(m_driveshaft, driveline_shaft);
    m_driveshaft_connection->SetTransmissionRatio(1);
    m_driveshaft->GetSystem()->Add(m_driveshaft_connection);

    return true;
}

// -----------------------------------------------------------------------------
// The gearbox constrains the shaft speeds without a position-level residual, so the speed mismatch left by a ratio
// change would persist with integrators that solve for state increments (HHT, Newmark, Newton-type implicit Euler).
// Project the system velocities on the constraints with the new ratio, as an instantaneous engagement would, conserving
// momentum.
void ChManualTransmissionShafts::OnGearShift() {
    if (m_gears) {
        m_gears->SetTransmissionRatio(m_current_gear_ratio);
        m_gears->GetSystem()->DoAssembly(AssemblyAnalysis::Level::VELOCITY);
    }
}

void ChManualTransmissionShafts::OnNeutralShift() {
    if (m_gears) {
        m_gears->SetTransmissionRatio(m_current_gear_ratio);
        m_gears->GetSystem()->DoAssembly(AssemblyAnalysis::Level::VELOCITY);
    }
}

// -----------------------------------------------------------------------------
void ChManualTransmissionShafts::Synchronize(double time,
                                             const DriverInputs& driver_inputs,
                                             double motorshaft_torque,
                                             double driveshaft_speed) {
    // Enforce inputs from engine (torque) and driveline (speed)
    m_motorshaft->SetAppliedLoad(motorshaft_torque);
    if (!m_driveshaft_connection)
        m_driveshaft->SetPosDt(driveshaft_speed);

    // Clutch
    if (GetCurrentGear() == 0) {
        m_clutch->SetModulation(0.0);
    } else {
        m_clutch->SetModulation(1.0 - driver_inputs.m_clutch);
    }
}

double ChManualTransmissionShafts::GetOutputDriveshaftTorque() const {
    return m_gears->GetReaction2();
}

double ChManualTransmissionShafts::GetOutputMotorshaftSpeed() const {
    return m_motorshaft->GetPosDt();
}

// -----------------------------------------------------------------------------

void ChManualTransmissionShafts::PopulateComponentList() {
    m_components.shafts.push_back(m_motorshaft);
    m_components.shafts.push_back(m_driveshaft);
    m_components.shafts.push_back(m_transmissionblock);
    m_components.shafts.push_back(m_clutchShaft);

    m_components.couples.push_back(m_clutch);
}

}  // end namespace vehicle
}  // end namespace chrono
