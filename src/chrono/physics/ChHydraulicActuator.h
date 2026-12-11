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
// Hydraulic actuator model based on the paper:
//   Rahikainen, J., Gonzalez, F., Naya, M.A., Sopanen, J. and Mikkola, A.,
//   "On the cosimulation of multibody systems and hydraulic dynamics."
//   Multibody System Dynamics, 50(2), pp.143-167, 2020.
//
// and the lumped fluid approach from:
//   Watton, J., "Fluid Power Systems: Modeling, Simulation, Analog and
//   Microcomputer Control." Prentice-Hall, New York, 1989
// =============================================================================

#ifndef CH_HYDRAULIC_ACTUATOR_H
#define CH_HYDRAULIC_ACTUATOR_H

#include <array>

#include "chrono/physics/ChActuator.h"
#include "chrono/physics/ChHydraulicCircuit.h"

namespace chrono {

/// Base class for a hydraulic actuator.
///
/// All hydraulic actuators contain a cylinder and a directional valve. Derived classes may add additional components
/// and combine these in circuits with different numbers of fluid (oil) volumes.
///
/// Initial load:
///   If an initial load is provided (see SetInitialLoad), the actuator starts in equilibrium with it at rest: the
///   directional valve spool is closed, and the initial cylinder pressures are changed as little as possible (in the
///   least-squares sense) so that the cylinder force balances the load. A pressure that would fall below the tank
///   pressure is held at the tank pressure, and the other one is set from the force balance. If the actuator is moving
///   initially, the pressures still balance the load, but the valve flows do not match the piston motion. Without an
///   initial load, the actuator starts from the user-specified spool position and pressures, which may not balance the
///   load on the cylinder.
///
/// Input function:
///   This function should return the directional valve input, normalized to the interval [-1,1]. The extreme values
///   correspond to the maximum input voltage (providing full opening of the valve) to the proportional magnet
///   controlling the valve spool position.
class ChApi ChHydraulicActuatorBase : public ChLinearActuator {
  public:
    virtual ~ChHydraulicActuatorBase() {}

    /// Set the tank and pump pressures.
    void SetPressures(double pump_pressure, double tank_pressure);

    /// Access the hydraulic cylinder in this circuit.
    ChHydraulicCylinder& Cylinder() { return cyl; }

    /// Access the directional valve in this circuit.
    ChHydraulicDirectionalValve4x3& DirectionalValve() { return dvalve; }

    /// Get the actuator force at the specified time.
    /// Can be used in a co-simulation interface. If called before the system is initialized (i.e., before the first
    /// step), the actuator is initialized and the force corresponding to its initial conditions is returned.
    virtual double GetActuatorForce(double time) override;

    /// Get the current cylinder pressures.
    /// If called before the system is initialized, the initial pressures are returned.
    std::array<double, 2> GetCylinderPressures();

    /// Get the current directional valve position.
    /// If called before the system is initialized, the initial valve position is returned.
    double GetValvePosition();

  protected:
    ChHydraulicActuatorBase();

    /// Initialization phase 2: set the initial spool position and cylinder pressures, then load the initial conditions.
    /// With an initial load, these are in equilibrium with it (see the class description). They are passed to the
    /// derived class through OnInitialize.
    virtual void SetupInitialState() override;

    /// Set the initial cylinder pressures and spool position.
    /// The values are in equilibrium with the initial load, if one was provided (see SetupInitialState).
    virtual void OnInitialize(const Vec2& cyl_p0, const Vec2& cyl_L0, double dvalve_U0) = 0;

    /// Extract directional valve spool position from current state.
    virtual double ExtractValveSpoolPosition() const = 0;

    /// Extract cylinder pressures from current state.
    virtual Vec2 ExtractCylinderPressures() const = 0;

    /// Declare the EOM of this physics item as stiff or non-stiff.
    virtual bool IsStiff() const override { return true; }

    ChHydraulicCylinder cyl;                ///< hydraulic cylinder
    ChHydraulicDirectionalValve4x3 dvalve;  ///< directional valve

    double pP;  ///< pump pressure [Pa]
    double pT;  ///< tank pressure [Pa]
};

// -----------------------------------------------------------------------------

/// Hydraulic actuator using a circuit with 2 volumes.
/// Schematic:
/// <pre>
///
///                  piston      rod
///                   side      side
///                 ___________________
///                |   1     |     2   |
///  cylinder      |         |----------------
///                |___^_____|_____^___|
///                    |           |
///                    |           |
///                    | hose1     | hose2
///                    |           |
///                   _|___________|_
///  directional     |       X       |
///     valve        |___|____ __|___|
///                      |       |
///                    pump     tank
///
/// </pre>
/// Components:
///   - 1 pump and 1 tank, modeled as constant pressures
///   - 2 hoses
///   - 1 cylinder
///   - 1 directional valve 4x3
/// States:
///   - y(0): U -- dvalve spool position
///   - y(1): p1 -- cylinder pressure 1 (piston-side)
///   - y(2): p2 -- cylinder pressure 2 (rod-side)
class ChApi ChHydraulicActuator2 : public ChHydraulicActuatorBase {
  public:
    ChHydraulicActuator2();

    /// Set the bulk modulus for oil, hoses, and cylinder.
    void SetBulkModuli(double oil_bulk_modulus, double hose_bulk_modulus, double cyl_bulk_modulus);

    /// Set the volumes of the two hoses in this circuit.
    void SetHoseVolumes(double hose_dvalve_piston, double hose_dvalve_rod);

  private:
    // Interface to ChExternalDynamicsODE

    virtual unsigned int GetNumStates() const override { return 1 + 2; }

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

    /// Process initial cylinder pressures and initial valve displacement.
    virtual void OnInitialize(const Vec2& cyl_p0, const Vec2& cyl_L0, double dvalve_U0) override;

    /// Extract directional valve spool position from current state.
    virtual double ExtractValveSpoolPosition() const override;

    /// Extract cylinder pressures from current state.
    virtual Vec2 ExtractCylinderPressures() const override;

    /// Evaluate pressure rates at current state.
    Vec2 EvaluatePressureRates(double t, const Vec2& p, double U);

    Vec2 pc0;   ///< initial cylinder pressures
    double U0;  ///< initial dvalve spool displacement

    double hose1V;  ///< hose 1 volume [m^3]
    double hose2V;  ///< hose 2 volume [m^3]

    double Bo;  ///< oil bulk modulus [Pa]
    double Bh;  ///< hose bulk modulus [Pa]
    double Bc;  ///< cylinder bulk modulus [Pa]
};

// -----------------------------------------------------------------------------

/// Hydraulic actuator using a circuit with 3 volumes.
/// Schematic:
/// <pre>
///
///                   piston      rod
///                    side      side
///                 ___________________
///                |   1     |     2   |
///  cylinder      |         |----------------
///                |___^_____|_____^___|
///                    |           |
///                    | hose1     |
///                    |           | hose2
///  throttle         )|(          |
///   valve            |           |
///                    | hose3     |
///                   _|___________|_
///  directional     |       X       |
///     valve        |___|____ __|___|
///                      |       |
///                    pump     tank
///
/// </pre>
/// Components:
///   - 1 pump and 1 tank, modeled as constant pressures
///   - 3 hoses
///   - 1 cylinder
///   - 1 directional valve 4x3
///   - 1 throttle valve
/// States:
///   - y(0): U -- spool position
///   - y(1): p1 -- cylinder pressure 1
///   - y(2): p2 -- cylinder pressure 2
///   - y(3): p3 -- hose pressure
class ChApi ChHydraulicActuator3 : public ChHydraulicActuatorBase {
  public:
    ChHydraulicActuator3();

    /// Set the bulk modulus for oil, hoses, and cylinder.
    void SetBulkModuli(double oil_bulk_modulus, double hose_bulk_modulus, double cyl_bulk_modulus);

    /// Set the volumes of the three hoses in this circuit.
    void SetHoseVolumes(double hose_tvalve_piston, double hose_dvalve_rod, double hose_dvalve_tvalve);

    /// Access the throttle valve in this circuit.
    ChHydraulicThrottleValve& ThrottleValve() { return tvalve; }

  private:
    // Interface to ChExternalDynamicsODE

    virtual unsigned int GetNumStates() const override { return 1 + 3; }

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

    /// Process initial cylinder pressures and initial valve displacement.
    virtual void OnInitialize(const Vec2& cyl_p0, const Vec2& cyl_L0, double dvalve_U0) override;

    /// Extract directional valve spool position from current state.
    virtual double ExtractValveSpoolPosition() const override;

    /// Extract cylinder pressures from current state.
    virtual Vec2 ExtractCylinderPressures() const override;

    /// Evaluate pressure rates at current state.
    Vec3 EvaluatePressureRates(double t, const Vec3& p, double U);

    ChHydraulicThrottleValve tvalve;  ///< throttle valve

    Vec2 pc0;   ///< initial cylinder pressures
    double U0;  ///< initial dvalve spool displacement

    double hose1V;  ///< hose 1 volume [m^3]
    double hose2V;  ///< hose 2 volume [m^3]
    double hose3V;  ///< hose 3 volume [m^3]

    double Bo;  ///< oil bulk modulus [Pa]
    double Bh;  ///< hose bulk modulus [Pa]
    double Bc;  ///< cylinder bulk modulus [Pa]
};

}  // end namespace chrono

#endif
