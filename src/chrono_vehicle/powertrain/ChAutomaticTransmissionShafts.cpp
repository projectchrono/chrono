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
// Authors: Radu Serban
// =============================================================================
//
// Automatic transmission model template based on ChShaft objects.
//
// =============================================================================

#include "chrono/physics/ChSystem.h"

#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"

namespace chrono {
namespace vehicle {

// Set the speed of the input shaft of a gearbox consistent with its ratio and the speeds of its output shaft and truss.
static void MatchGearboxInputSpeed(ChShaftsGearbox& gearbox) {
    double ratio = gearbox.GetTransmissionRatio();
    double truss_speed = Vdot(gearbox.GetShaftDirection(), gearbox.GetBodyTruss()->GetAngVelLocal());
    gearbox.GetShaft1()->SetPosDt((gearbox.GetShaft2()->GetPosDt() - (1 - ratio) * truss_speed) / ratio);
}

ChAutomaticTransmissionShafts::ChAutomaticTransmissionShafts(const std::string& name)
    : ChAutomaticTransmission(name), m_last_time_gearshift(0), m_gear_shift_latency(0.5) {}

ChAutomaticTransmissionShafts::~ChAutomaticTransmissionShafts() {
    if (!IsInitialized())
        return;

    auto sys = m_torqueconverter->GetSystem();
    if (!sys)
        return;

    sys->Remove(m_motorshaft);
    sys->Remove(m_driveshaft);
    sys->Remove(m_transmissionblock);
    sys->Remove(m_transmissionblock_to_body);
    sys->Remove(m_torqueconverter);
    sys->Remove(m_shaft_ingear);
    sys->Remove(m_gears);
    if (m_driveshaft_connection)
        sys->Remove(m_driveshaft_connection);
}

// -----------------------------------------------------------------------------
void ChAutomaticTransmissionShafts::Initialize(std::shared_ptr<ChChassis> chassis) {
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
    // ChShaftsThermalEngine connects this motor block to the motorshaft and applies the engine torque between them.
    m_transmissionblock = chrono_types::make_shared<ChShaft>();
    m_transmissionblock->SetInertia(GetTransmissionBlockInertia());
    sys->AddShaft(m_transmissionblock);

    // Create  a connection between the transmission block and the 3D rigid body that represents the chassis.
    m_transmissionblock_to_body = chrono_types::make_shared<ChShaftBodyRotation>();
    m_transmissionblock_to_body->Initialize(m_transmissionblock, chassis->GetBody(), dir_transmissionblock);
    sys->Add(m_transmissionblock_to_body);

    // Cache the upshift and downshift speeds (in rad/s)
    m_upshift_speed = GetUpshiftRPM() * CH_2PI / 60.0;
    m_downshift_speed = GetDownshiftRPM() * CH_2PI / 60.0;

    // CREATE  a 1 d.o.f. object: a 'shaft' with rotational inertia.
    // This represents the shaft that collects all inertias from torque converter to the gear.
    m_shaft_ingear = chrono_types::make_shared<ChShaft>();
    m_shaft_ingear->SetInertia(GetIngearShaftInertia());
    sys->AddShaft(m_shaft_ingear);

    // CREATE a torque converter and connect the shafts:
    // Input: motorshaft, output: shaft_ingear, stator: transmission block.
    m_torqueconverter = chrono_types::make_shared<ChShaftsTorqueConverter>();
    m_torqueconverter->Initialize(m_motorshaft, m_shaft_ingear, m_transmissionblock);
    sys->Add(m_torqueconverter);

    // To complete the setup of the torque converter, a capacity factor curve is needed:
    auto mK = chrono_types::make_shared<ChFunctionInterp>();
    SetTorqueConverterCapacityFactorMap(mK);
    m_torqueconverter->SetCurveCapacityFactor(mK);

    // To complete the setup of the torque converter, a torque ratio curve is needed:
    auto mT = chrono_types::make_shared<ChFunctionInterp>();
    SetTorqeConverterTorqueRatioMap(mT);
    m_torqueconverter->SetCurveTorqueRatio(mT);

    // Create a gearbox, i.e a transmission ratio constraint between two shafts.
    // Note that differently from the basic ChShaftsGear, this also provides
    // the possibility of transmitting a reaction torque to the box (the truss).
    m_gears = chrono_types::make_shared<ChShaftsGearbox>();
    m_gears->Initialize(m_shaft_ingear, m_driveshaft, chassis->GetBody(), dir_transmissionblock);
    m_gears->SetTransmissionRatio(m_current_gear_ratio);
    sys->Add(m_gears);
}

// -----------------------------------------------------------------------------
bool ChAutomaticTransmissionShafts::ConnectDriveshaft(std::shared_ptr<ChShaft> driveline_shaft) {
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
void ChAutomaticTransmissionShafts::OnGearShift() {
    if (m_gears) {
        m_gears->SetTransmissionRatio(m_current_gear_ratio);
        m_gears->GetSystem()->DoAssembly(AssemblyAnalysis::Level::VELOCITY);
    }
}

void ChAutomaticTransmissionShafts::OnNeutralShift() {
    if (m_gears) {
        m_gears->SetTransmissionRatio(m_current_gear_ratio);
        m_gears->GetSystem()->DoAssembly(AssemblyAnalysis::Level::VELOCITY);
    }
}

// -----------------------------------------------------------------------------
void ChAutomaticTransmissionShafts::Synchronize(double time,
                                                const DriverInputs& driver_inputs,
                                                double motorshaft_torque,
                                                double driveshaft_speed) {
    // Enforce inputs from engine (torque) and driveline (speed)
    m_motorshaft->SetAppliedLoad(motorshaft_torque);
    if (!m_driveshaft_connection)
        m_driveshaft->SetPosDt(driveshaft_speed);

    // To avoid bursts of gear shifts, do nothing if the last shift was too recent
    if (time - m_last_time_gearshift < m_gear_shift_latency)
        return;

    // Automatic gear selection (fixed latency state machine)
    if (m_shift_mode == ShiftMode::AUTOMATIC && m_drive_mode == DriveMode::FORWARD) {
        double gearshaft_speed = m_shaft_ingear->GetPosDt();
        if (gearshaft_speed > m_upshift_speed) {
            // upshift if possible
            if (m_current_gear < GetMaxGear()) {
                SetGear(m_current_gear + 1);
                m_last_time_gearshift = time;
            }
        } else if (gearshaft_speed < m_downshift_speed) {
            // downshift if possible
            if (m_current_gear > 1) {
                SetGear(m_current_gear - 1);
                m_last_time_gearshift = time;
            }
        }
    }
}

double ChAutomaticTransmissionShafts::GetOutputDriveshaftTorque() const {
    return m_gears->GetReaction2();
}

double ChAutomaticTransmissionShafts::GetOutputMotorshaftSpeed() const {
    return m_motorshaft->GetPosDt();
}

// -----------------------------------------------------------------------------

void ChAutomaticTransmissionShafts::PopulateComponentList() {
    m_components.shafts.push_back(m_motorshaft);
    m_components.shafts.push_back(m_driveshaft);
    m_components.shafts.push_back(m_transmissionblock);
    m_components.shafts.push_back(m_shaft_ingear);
}

}  // end namespace vehicle
}  // end namespace chrono
