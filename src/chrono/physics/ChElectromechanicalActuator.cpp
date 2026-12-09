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

#include "chrono/physics/ChElectromechanicalActuator.h"
#include "chrono/physics/ChSystem.h"

namespace chrono {

ChElectromechanicalActuator::ChElectromechanicalActuator() : m_ratio(3.95e-4) {
    m_y0.setZero(5);
}

double ChElectromechanicalActuator::GetReflectedMass() const {
    return m_motor.GetRotorInertia() / (m_ratio * m_ratio);
}

double ChElectromechanicalActuator::GetMotorSpeedReference(double time) const {
    return m_controller.CalcSpeedReference(GetInput(time));
}

// The actuator states are allocated and set to their initial conditions during initialization. If the system was not
// initialized yet (before the first step), initialize the actuator now so that the initial values are reported.

double ChElectromechanicalActuator::GetMotorTorque() {
    if (!IsInitialized())
        InitializePhase(InitPhase::STATE);
    const auto& y = GetStates();
    return m_motor.CalcTorque(ChVector2d(y(3), y(4)));
}

ChVector2d ChElectromechanicalActuator::GetMotorCurrents() {
    if (!IsInitialized())
        InitializePhase(InitPhase::STATE);
    const auto& y = GetStates();
    return m_motor.CalcCurrents(ChVector2d(y(3), y(4)));
}

ChVector2d ChElectromechanicalActuator::GetMotorVoltages(double time) {
    if (!IsInitialized())
        InitializePhase(InitPhase::STATE);
    return CalcVoltages(GetStates(), GetMotorSpeedReference(time), GetMotorSpeed());
}

double ChElectromechanicalActuator::GetActuatorForce(double time) {
    return GetMotorTorque() / m_ratio;
}

double ChElectromechanicalActuator::GetLoadForce() {
    return GetMotorTorque() / m_ratio - GetReflectedMass() * GetActuatorAcceleration();
}

double ChElectromechanicalActuator::GetMechanicalPower() {
    return GetMotorTorque() * GetMotorSpeed();
}

double ChElectromechanicalActuator::GetElectricalPower(double time) {
    ChVector2d voltage = GetMotorVoltages(time);
    ChVector2d current = GetMotorCurrents();
    return 1.5 * (voltage.x() * current.x() + voltage.y() * current.y());
}

// -----------------------------------------------------------------------------

void ChElectromechanicalActuator::SetupInitialState() {
    // For an actuator attached to bodies, the length rate comes from the initial body states
    if (is_attached)
        UpdateKinematics();

    // Equilibrium states for the initial load, the initial speed reference, and the initial motor speed
    double time = GetSystem() ? GetSystem()->GetChTime() : 0;
    m_y0 = CalcEquilibriumStates(F0, GetMotorSpeedReference(time), sd / m_ratio);

    // Load the initial conditions of the external dynamics
    ChLinearActuator::SetupInitialState();
}

void ChElectromechanicalActuator::SetInitialConditions(ChVectorDynamic<>& y0) {
    y0 = m_y0;
}

ChVectorDynamic<> ChElectromechanicalActuator::CalcEquilibriumStates(double load, double speed_ref, double speed) const {
    double num_pole_pairs = m_motor.GetPolePairs();
    double flux_pm = m_motor.GetMagnetFluxLinkage();
    double resistance = m_motor.GetStatorResistance();
    double inductance_d = m_motor.GetInductanceD();
    double inductance_q = m_motor.GetInductanceQ();

    // Stator currents at their references, with an electromagnetic torque that balances the load:
    //   T_em = (3/2) * p * i_q * (psi_PM + (L_d - L_q) * i_d) = K_t * load
    double current_d = m_controller.GetCurrentReferenceD();
    double current_q = m_ratio * load / (1.5 * num_pole_pairs * (flux_pm + (inductance_d - inductance_q) * current_d));
    ChVector2d flux = m_motor.CalcFluxLinkages(ChVector2d(current_d, current_q));

    ChVectorDynamic<> y(5);
    y(0) = m_motor.GetTorqueConstant() * current_q - m_controller.GetSpeedGainP() * (speed_ref - speed);  // i_q,ref = i_q
    y(1) = resistance * current_d;                                                                        // zero rate of psi_d
    y(2) = resistance * current_q;                                                                        // zero rate of psi_q
    y(3) = flux.x();
    y(4) = flux.y();
    return y;
}

ChVector2d ChElectromechanicalActuator::CalcVoltages(const ChVectorDynamic<>& y, double speed_ref, double speed) const {
    ChVector2d flux(y(3), y(4));
    ChVector2d current = m_motor.CalcCurrents(flux);
    ChVector2d current_ref = m_controller.CalcCurrentReferences(y(0), speed_ref - speed, m_motor.GetTorqueConstant());
    double electrical_speed = m_motor.GetPolePairs() * speed;
    return m_controller.CalcVoltages(ChVector2d(y(1), y(2)), current_ref - current, flux, electrical_speed);
}

void ChElectromechanicalActuator::CalculateRHS(double time,                 // current time
                                               const ChVectorDynamic<>& y,  // current ODE states
                                               ChVectorDynamic<>& rhs       // output ODE right-hand side vector
) {
    // Motor speed and its reference
    double speed = sd / m_ratio;
    double speed_ref = GetMotorSpeedReference(time);
    double speed_error = speed_ref - speed;

    // Stator currents and their errors
    ChVector2d flux(y(3), y(4));
    ChVector2d current = m_motor.CalcCurrents(flux);
    ChVector2d current_ref = m_controller.CalcCurrentReferences(y(0), speed_error, m_motor.GetTorqueConstant());
    ChVector2d current_error = current_ref - current;

    // Stator voltages set by the controller
    double electrical_speed = m_motor.GetPolePairs() * speed;
    ChVector2d voltage = m_controller.CalcVoltages(ChVector2d(y(1), y(2)), current_error, flux, electrical_speed);

    // Rates of the controller integral states and of the flux linkages
    ChVector3d integral_rates = m_controller.CalcIntegralRates(speed_error, current_error);
    ChVector2d flux_rates = m_motor.CalcFluxRates(voltage, flux, speed);

    rhs(0) = integral_rates.x();
    rhs(1) = integral_rates.y();
    rhs(2) = integral_rates.z();
    rhs(3) = flux_rates.x();
    rhs(4) = flux_rates.y();
}

bool ChElectromechanicalActuator::CalculateJac(double time,                   // current time
                                               const ChVectorDynamic<>& y,    // current ODE states
                                               const ChVectorDynamic<>& rhs,  // current ODE right-hand side vector
                                               ChMatrixDynamic<>& J           // output Jacobian matrix
) {
    // With the decoupling feedforward of the controller, the speed-dependent terms of the motor voltage equations
    // cancel, and the right-hand side is linear in the states: the Jacobian is constant.
    //   x_w'   = K_iw * (omega_ref - omega)
    //   x_id'  = K_iid * (i_d,ref - i_d)
    //   x_iq'  = K_iiq * (i_q,ref - i_q)
    //   psi_d' = x_id + K_pid * (i_d,ref - i_d) - R_s * i_d
    //   psi_q' = x_iq + K_piq * (i_q,ref - i_q) - R_s * i_q
    // with i_d = (psi_d - psi_PM) / L_d, i_q = psi_q / L_q, and i_q,ref = (x_w + K_pw * (omega_ref - omega)) / K_T.
    double torque_constant = m_motor.GetTorqueConstant();
    double resistance = m_motor.GetStatorResistance();
    double inductance_d = m_motor.GetInductanceD();
    double inductance_q = m_motor.GetInductanceQ();
    double kp_d = m_controller.GetCurrentGainPD();
    double ki_d = m_controller.GetCurrentGainID();
    double kp_q = m_controller.GetCurrentGainPQ();
    double ki_q = m_controller.GetCurrentGainIQ();

    // J is set to zero before this call
    J(1, 3) = -ki_d / inductance_d;
    J(2, 0) = ki_q / torque_constant;
    J(2, 4) = -ki_q / inductance_q;
    J(3, 1) = 1;
    J(3, 3) = -(kp_d + resistance) / inductance_d;
    J(4, 0) = kp_q / torque_constant;
    J(4, 2) = 1;
    J(4, 4) = -(kp_q + resistance) / inductance_q;

    return true;
}

}  // end namespace chrono
