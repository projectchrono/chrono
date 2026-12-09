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
//
// Electromechanical actuator model based on the paper:
//   A.G. Agundez, A. Mikkola, D. Garcia-Vallejo, R. Serban, A. Mattsson,
//   P. Peltoniemi, "Dynamic simulation of constrained multibody systems with
//   electromechanical actuators using a monolithic approach," Multibody System
//   Dynamics, 68:141-168, 2026. DOI: 10.1007/s11044-025-10130-9
// =============================================================================

#ifndef CH_ELECTROMECHANICAL_ACTUATOR_H
#define CH_ELECTROMECHANICAL_ACTUATOR_H

#include "chrono/physics/ChActuator.h"
#include "chrono/physics/ChElectricDrive.h"

namespace chrono {

/// Electromechanical actuator (EMA): a linear actuator driven by a PMSM under field-oriented control.
/// The motor (see ChPMSMotor) drives the actuator through gearboxes and a ball screw, modeled together as a single
/// transmission ratio K_t: the actuator speed is s' = K_t * omega, with omega the motor speed. The force that the
/// actuator exerts on the load is
/// <pre>
///   F_L = T_em / K_t - (J / K_t^2) * s''
/// </pre>
/// where T_em is the electromagnetic torque of the motor and J its rotor inertia. The first term is the actuator force
/// (GetActuatorForce). The second is the inertia force of the rotor, whose reflected mass J / K_t^2 (GetReflectedMass)
/// enters the mass matrix of the system when the actuator is attached to bodies (see ChLinearActuator).
///
/// States:
///   - y(0): x_w -- integral state of the speed controller
///   - y(1): x_id -- integral state of the d-axis current controller
///   - y(2): x_iq -- integral state of the q-axis current controller
///   - y(3): psi_d -- d-axis stator flux linkage
///   - y(4): psi_q -- q-axis stator flux linkage
///
/// Input function:
///   The function returns the speed reference of the motor, normalized to the interval [-1,1]: omega_ref = U * omega_max
///   (see ChFOCController::SetMaxSpeed). Positive values extend the actuator.
///
/// Initial conditions:
///   The states are set to the equilibrium for the initial load (see SetInitialLoad; zero if not provided): the stator
///   currents are at their references, so that the electromagnetic torque balances the load. Only the speed controller
///   state changes from there if the initial actuator speed differs from the speed reference.
class ChApi ChElectromechanicalActuator : public ChLinearActuator {
  public:
    ChElectromechanicalActuator();
    ~ChElectromechanicalActuator() {}

    /// Access the motor of this actuator.
    ChPMSMotor& Motor() { return m_motor; }

    /// Access the controller of this actuator.
    ChFOCController& Controller() { return m_controller; }

    /// Set the transmission ratio K_t, the actuator speed per unit motor speed (default: 3.95e-4).
    void SetTransmissionRatio(double ratio) { m_ratio = ratio; }

    /// Get the transmission ratio K_t.
    double GetTransmissionRatio() const { return m_ratio; }

    /// Get the mass of the rotor reflected along the actuator axis, J / K_t^2.
    virtual double GetReflectedMass() const override;

    /// Get the actuator force at the specified time, T_em / K_t.
    /// This force does not include the inertia force of the rotor (see GetLoadForce). It can be used in a co-simulation
    /// interface, where the caller must carry the reflected mass of the rotor. If called before the system is
    /// initialized, the actuator is initialized and the force corresponding to its initial conditions is returned.
    virtual double GetActuatorForce(double time) override;

    /// Get the current force on the load, T_em / K_t - (J / K_t^2) * s''.
    /// For an actuator attached to bodies, s'' is evaluated from the body accelerations of the last step. For a
    /// stand-alone actuator, this is the actuator force.
    double GetLoadForce();

    /// Get the current motor speed, s' / K_t.
    double GetMotorSpeed() const { return sd / m_ratio; }

    /// Get the motor speed reference at the specified time.
    double GetMotorSpeedReference(double time) const;

    /// Get the current stator currents (i_d, i_q).
    ChVector2d GetMotorCurrents();

    /// Get the stator voltages (u_d, u_q) at the specified time.
    ChVector2d GetMotorVoltages(double time);

    /// Get the current electromagnetic torque of the motor.
    double GetMotorTorque();

    /// Get the current mechanical power of the motor, T_em * omega.
    double GetMechanicalPower();

    /// Get the electrical power drawn by the motor at the specified time, (3/2) * (u_d * i_d + u_q * i_q).
    double GetElectricalPower(double time);

  protected:
    /// Declare the EOM of this physics item as stiff.
    virtual bool IsStiff() const override { return true; }

    // Interface to ChExternalDynamicsODE

    virtual unsigned int GetNumStates() const override { return 5; }

    /// Initialization phase 2: calculate the initial states, then load them.
    virtual void SetupInitialState() override;

    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override;

    virtual void CalculateRHS(double time,                 ///< current time
                              const ChVectorDynamic<>& y,  ///< current ODE states
                              ChVectorDynamic<>& rhs       ///< output ODE right-hand side vector
                              ) override;

    virtual bool CalculateJac(double time,                   ///< current time
                              const ChVectorDynamic<>& y,    ///< current ODE states
                              const ChVectorDynamic<>& rhs,  ///< current ODE right-hand side vector
                              ChMatrixDynamic<>& J           ///< output Jacobian matrix
                              ) override;

  private:
    /// Calculate the stator voltages for the given states, speed reference, and motor speed.
    ChVector2d CalcVoltages(const ChVectorDynamic<>& y, double speed_ref, double speed) const;

    /// Calculate the equilibrium states for the given load, speed reference, and motor speed.
    ChVectorDynamic<> CalcEquilibriumStates(double load, double speed_ref, double speed) const;

    ChPMSMotor m_motor;            ///< permanent magnet synchronous motor
    ChFOCController m_controller;  ///< field-oriented controller
    double m_ratio;                ///< transmission ratio
    ChVectorDynamic<> m_y0;        ///< initial states
};

}  // end namespace chrono

#endif
