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
// Components of an electric drive: a permanent magnet synchronous motor (PMSM)
// and its field-oriented controller, based on the paper:
//   A.G. Agundez, A. Mikkola, D. Garcia-Vallejo, R. Serban, A. Mattsson,
//   P. Peltoniemi, "Dynamic simulation of constrained multibody systems with
//   electromechanical actuators using a monolithic approach," Multibody System
//   Dynamics, 68:141-168, 2026. DOI: 10.1007/s11044-025-10130-9
// =============================================================================

#ifndef CH_ELECTRIC_DRIVE_H
#define CH_ELECTRIC_DRIVE_H

#include "chrono/core/ChApiCE.h"
#include "chrono/core/ChVector2.h"
#include "chrono/core/ChVector3.h"

namespace chrono {

/// Permanent magnet synchronous motor (PMSM), modeled in the rotor-fixed d-q frame.
/// The stator flux linkages are related to the stator currents by
/// <pre>
///   psi_d = L_d * i_d + psi_PM,   psi_q = L_q * i_q
/// </pre>
/// and evolve according to the stator voltage equations
/// <pre>
///   psi_d' = u_d - R_s * i_d + omega_e * psi_q
///   psi_q' = u_q - R_s * i_q - omega_e * psi_d
/// </pre>
/// where omega_e = p * omega is the electrical speed, p the number of pole pairs, and omega the rotor speed. The
/// electromagnetic torque is T_em = (3/2) * p * (psi_d * i_q - psi_q * i_d).
///
/// The default parameters are those of the motor in Agundez et al. (2026), in SI units.
class ChApi ChPMSMotor {
  public:
    ChPMSMotor();

    /// Set the number of pole pairs (default: 4).
    void SetPolePairs(int num_pole_pairs) { m_num_pole_pairs = num_pole_pairs; }

    /// Set the flux linkage of the permanent magnets (default: 1.356).
    void SetMagnetFluxLinkage(double flux) { m_flux_pm = flux; }

    /// Set the stator resistance (default: 1.3e-2).
    void SetStatorResistance(double resistance) { m_resistance = resistance; }

    /// Set the d-axis and q-axis inductances (default: 2e-3 for both).
    void SetInductances(double inductance_d, double inductance_q);

    /// Set the moment of inertia of the rotor (default: 0.2).
    void SetRotorInertia(double inertia) { m_rotor_inertia = inertia; }

    int GetPolePairs() const { return m_num_pole_pairs; }
    double GetMagnetFluxLinkage() const { return m_flux_pm; }
    double GetStatorResistance() const { return m_resistance; }
    double GetInductanceD() const { return m_inductance_d; }
    double GetInductanceQ() const { return m_inductance_q; }
    double GetRotorInertia() const { return m_rotor_inertia; }

    /// Get the torque constant (3/2) * p * psi_PM.
    /// This is the torque per unit q-axis current when the d-axis current is zero.
    double GetTorqueConstant() const;

    /// Calculate the stator currents (i_d, i_q) from the flux linkages (psi_d, psi_q).
    ChVector2d CalcCurrents(const ChVector2d& flux) const;

    /// Calculate the flux linkages (psi_d, psi_q) from the stator currents (i_d, i_q).
    ChVector2d CalcFluxLinkages(const ChVector2d& current) const;

    /// Calculate the electromagnetic torque from the flux linkages (psi_d, psi_q).
    double CalcTorque(const ChVector2d& flux) const;

    /// Calculate the rates of change of the flux linkages.
    /// The arguments are the stator voltages (u_d, u_q), the flux linkages (psi_d, psi_q), and the rotor speed.
    ChVector2d CalcFluxRates(const ChVector2d& voltage, const ChVector2d& flux, double speed) const;

  private:
    int m_num_pole_pairs;    ///< number of pole pairs
    double m_flux_pm;        ///< flux linkage of the permanent magnets
    double m_resistance;     ///< stator resistance
    double m_inductance_d;   ///< d-axis inductance
    double m_inductance_q;   ///< q-axis inductance
    double m_rotor_inertia;  ///< moment of inertia of the rotor
};

/// Field-oriented controller of a PMSM, with an outer speed loop and inner current loops.
/// The speed controller is a PI controller that sets the q-axis current reference:
/// <pre>
///   i_q,ref = (x_w + K_pw * (omega_ref - omega)) / K_T,   x_w' = K_iw * (omega_ref - omega)
/// </pre>
/// where K_T = (3/2) * p * psi_PM is the torque constant of the motor (see ChPMSMotor), so that the numerator is the
/// torque reference. The d-axis current reference is a constant, usually zero. Two PI controllers set the stator
/// voltages from the current errors, with feedforward terms that cancel the speed-dependent terms of the motor voltage
/// equations:
/// <pre>
///   u_d = x_id + K_pid * (i_d,ref - i_d) - omega_e * psi_q,   x_id' = K_iid * (i_d,ref - i_d)
///   u_q = x_iq + K_piq * (i_q,ref - i_q) + omega_e * psi_d,   x_iq' = K_iiq * (i_q,ref - i_q)
/// </pre>
/// The speed reference is set by a normalized input U in [-1,1], with omega_ref = U * omega_max.
///
/// The default parameters are those of the controllers in Agundez et al. (2026), in SI units.
class ChApi ChFOCController {
  public:
    ChFOCController();

    /// Set the proportional and integral gains of the speed controller (default: 60 and 5000).
    void SetSpeedGains(double kp, double ki);

    /// Set the proportional and integral gains of the d-axis current controller (default: 0.439 and 28.6).
    void SetCurrentGainsD(double kp, double ki);

    /// Set the proportional and integral gains of the q-axis current controller (default: 0.439 and 28.6).
    void SetCurrentGainsQ(double kp, double ki);

    /// Set the d-axis current reference (default: 0).
    void SetCurrentReferenceD(double current) { m_current_ref_d = current; }

    /// Set the speed reference for the maximum normalized input of 1 (default: 1600 rpm, that is 167.55 rad/s).
    void SetMaxSpeed(double speed) { m_max_speed = speed; }

    double GetSpeedGainP() const { return m_kp_speed; }
    double GetSpeedGainI() const { return m_ki_speed; }
    double GetCurrentGainPD() const { return m_kp_current_d; }
    double GetCurrentGainID() const { return m_ki_current_d; }
    double GetCurrentGainPQ() const { return m_kp_current_q; }
    double GetCurrentGainIQ() const { return m_ki_current_q; }
    double GetCurrentReferenceD() const { return m_current_ref_d; }
    double GetMaxSpeed() const { return m_max_speed; }

    /// Calculate the speed reference for the given normalized input.
    double CalcSpeedReference(double input) const { return input * m_max_speed; }

    /// Calculate the current references (i_d,ref, i_q,ref).
    /// The arguments are the integral state of the speed controller, the speed error omega_ref - omega, and the torque
    /// constant of the motor.
    ChVector2d CalcCurrentReferences(double speed_integral, double speed_error, double torque_constant) const;

    /// Calculate the stator voltages (u_d, u_q).
    /// The arguments are the integral states of the current controllers (x_id, x_iq), the current errors
    /// (i_d,ref - i_d, i_q,ref - i_q), the motor flux linkages (psi_d, psi_q), and the electrical speed.
    ChVector2d CalcVoltages(const ChVector2d& current_integrals, const ChVector2d& current_errors, const ChVector2d& flux, double electrical_speed) const;

    /// Calculate the rates of change of the integral states (x_w, x_id, x_iq).
    /// The arguments are the speed error and the current errors (i_d,ref - i_d, i_q,ref - i_q).
    ChVector3d CalcIntegralRates(double speed_error, const ChVector2d& current_errors) const;

  private:
    double m_kp_speed;       ///< proportional gain of the speed controller
    double m_ki_speed;       ///< integral gain of the speed controller
    double m_kp_current_d;   ///< proportional gain of the d-axis current controller
    double m_ki_current_d;   ///< integral gain of the d-axis current controller
    double m_kp_current_q;   ///< proportional gain of the q-axis current controller
    double m_ki_current_q;   ///< integral gain of the q-axis current controller
    double m_current_ref_d;  ///< d-axis current reference
    double m_max_speed;      ///< speed reference for the maximum normalized input
};

}  // end namespace chrono

#endif
