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
// Authors: Radu Serban
// =============================================================================

#include "chrono/utils/ChConstants.h"
#include "chrono/physics/ChElectricDrive.h"

namespace chrono {

ChPMSMotor::ChPMSMotor() : m_num_pole_pairs(4), m_flux_pm(1.356), m_resistance(1.3e-2), m_inductance_d(2e-3), m_inductance_q(2e-3), m_rotor_inertia(0.2) {}

void ChPMSMotor::SetInductances(double inductance_d, double inductance_q) {
    m_inductance_d = inductance_d;
    m_inductance_q = inductance_q;
}

double ChPMSMotor::GetTorqueConstant() const {
    return 1.5 * m_num_pole_pairs * m_flux_pm;
}

ChVector2d ChPMSMotor::CalcCurrents(const ChVector2d& flux) const {
    return ChVector2d((flux.x() - m_flux_pm) / m_inductance_d, flux.y() / m_inductance_q);
}

ChVector2d ChPMSMotor::CalcFluxLinkages(const ChVector2d& current) const {
    return ChVector2d(m_inductance_d * current.x() + m_flux_pm, m_inductance_q * current.y());
}

double ChPMSMotor::CalcTorque(const ChVector2d& flux) const {
    ChVector2d current = CalcCurrents(flux);
    return 1.5 * m_num_pole_pairs * (flux.x() * current.y() - flux.y() * current.x());
}

ChVector2d ChPMSMotor::CalcFluxRates(const ChVector2d& voltage, const ChVector2d& flux, double speed) const {
    ChVector2d current = CalcCurrents(flux);
    double electrical_speed = m_num_pole_pairs * speed;
    return ChVector2d(voltage.x() - m_resistance * current.x() + electrical_speed * flux.y(), voltage.y() - m_resistance * current.y() - electrical_speed * flux.x());
}

// -----------------------------------------------------------------------------

ChFOCController::ChFOCController()
    : m_kp_speed(60),
      m_ki_speed(5000),
      m_kp_current_d(0.439),
      m_ki_current_d(28.6),
      m_kp_current_q(0.439),
      m_ki_current_q(28.6),
      m_current_ref_d(0),
      m_max_speed(1600 * CH_2PI / 60) {}

void ChFOCController::SetSpeedGains(double kp, double ki) {
    m_kp_speed = kp;
    m_ki_speed = ki;
}

void ChFOCController::SetCurrentGainsD(double kp, double ki) {
    m_kp_current_d = kp;
    m_ki_current_d = ki;
}

void ChFOCController::SetCurrentGainsQ(double kp, double ki) {
    m_kp_current_q = kp;
    m_ki_current_q = ki;
}

ChVector2d ChFOCController::CalcCurrentReferences(double speed_integral, double speed_error, double torque_constant) const {
    return ChVector2d(m_current_ref_d, (speed_integral + m_kp_speed * speed_error) / torque_constant);
}

ChVector2d ChFOCController::CalcVoltages(const ChVector2d& current_integrals, const ChVector2d& current_errors, const ChVector2d& flux, double electrical_speed) const {
    return ChVector2d(current_integrals.x() + m_kp_current_d * current_errors.x() - electrical_speed * flux.y(),
                      current_integrals.y() + m_kp_current_q * current_errors.y() + electrical_speed * flux.x());
}

ChVector3d ChFOCController::CalcIntegralRates(double speed_error, const ChVector2d& current_errors) const {
    return ChVector3d(m_ki_speed * speed_error, m_ki_current_d * current_errors.x(), m_ki_current_q * current_errors.y());
}

}  // end namespace chrono
