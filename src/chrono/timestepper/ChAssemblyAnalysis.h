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
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================

#ifndef CHASSEMBLYANALYSIS_H
#define CHASSEMBLYANALYSIS_H

#include "chrono/core/ChApiCE.h"
#include "chrono/timestepper/ChState.h"
#include "chrono/timestepper/ChIntegrable.h"

namespace chrono {

/// Enumerations for assembly analysis types.
namespace AssemblyAnalysis {
enum Level {
    POSITION = 1 << 0,      ///< satisfy constraints at position level
    VELOCITY = 1 << 1,      ///< satisfy constraints at velocity level
    ACCELERATION = 1 << 2,  ///< satisfy constraints at acceleration level
    FULL = 0xFFFF           ///< full assembly (position + velocity + acceleration)
};

enum class ExitFlag {
    NOT_CONVERGED,            ///< iterations did not converge
    SUCCESS,                  ///< no iterations have been performed, no error during velocity and/or acceleration assembly
    ABSTOL_RESIDUAL,          ///< iterations stopped because residual norm below threshold
    RELTOL_UPDATE,            ///< iterations stopped because relative update (Dx/X) norm below threshold
    ABSTOL_UPDATE,            ///< iterations stopped because update norm below threshold
    ACCELERATION_INACCURATE,  ///< assembly done, but the acceleration-level solve was not accurate enough (see
                              ///< ChSystem::SetAssemblyAccelerationTolerance)
    UNSUPPORTED_CONTACTS,     ///< assembly not performed: the NSC system has contacts (see ChSystem::DoAssembly)
    UNSUPPORTED_UNILATERAL    ///< assembly not performed: acceleration level without velocity level, and the system
                              ///< has unilateral constraints (see ChSystem::DoAssembly)
};
}  // namespace AssemblyAnalysis

/// Class for assembly analysis.
/// Assembly is performed by satisfying constraints at a position, velocity, and acceleration levels.
/// Assembly at position level involves solving a non-linear problem. Assembly at velocity level projects the
/// velocities onto the velocity-level constraints, with the mass matrix as metric: a consistent velocity is kept,
/// position-level constraint violations are not turned into velocities, and the states that items keep at velocity
/// level without any constraint on them (e.g., the integrated angle of a speed motor or the states of an ODE item) are
/// not changed. A unilateral constraint stays inactive while it is open (unless it would close within the step dt
/// passed to AssemblyAnalysis()); a closed or violated one only stops the approach. With the velocity level,
/// consistent accelerations and reactions are obtained from a linearized step of size dt from the projected velocities,
/// whose constraint right-hand side carries the quadratic-velocity term, so that the acceleration-level constraint
/// equations, including that term, are satisfied while unilateral constraints and frictional contacts keep their
/// velocity-level (DVI) treatment. The
/// quadratic-velocity term, the bias b of the acceleration-level constraint equations Cq a + b = 0, is obtained by
/// finite differences of the velocity residual Cq v + Ct over a short time interval (see SetBiasInterval() and
/// ChIntegrableIIorder::LoadConstraint_Bias). They use only states ahead of the current one, so that the accelerations
/// are those with which the motion continues, also where a prescribed motion starts or its acceleration jumps.
/// Like the implicit integrators, the analysis scatters perturbed states to the system and expects the
/// update of every item to be a function of (position, velocity, time) only. With the velocity level, accelerations
/// and reactions are formed from a velocity increment over the step dt passed to AssemblyAnalysis() (1e-6 when called
/// through ChSystem::DoAssembly()), so the residual left by an iterative solver in the velocities is amplified by 1/dt
/// in them. ChSystem::DoAssembly() therefore uses this form only for systems with unilateral constraints; otherwise it
/// requests the acceleration level separately, after the other levels, so that the accelerations come directly from
/// the acceleration-level equations (see below). Accurate accelerations need an accurate solver: a direct solver
/// (SPARSE_LU, SPARSE_QR) or MINRES, or, if unilateral constraints require a VI solver,
/// BARZILAIBORWEIN with enough iterations. The default PSOR solver can leave large acceleration errors
/// near singular configurations (several m/s^2 for a slider-crank modeled in SI units, at a dead center), APGD
/// and PJACOBI even in regular ones. ChSystem::DoAssembly() checks the residual of the acceleration-level solve,
/// relative to the terms of each constraint equation, and returns ExitFlag::ACCELERATION_INACCURATE if it is too large
/// (see ChSystem::SetAssemblyAccelerationTolerance). This dt is distinct from the
/// interval of the differences for the quadratic-velocity term.
/// When the acceleration level is requested without the velocity level, the velocities are kept: accelerations and
/// reactions are computed at the current state (after the position-level assembly, if requested) from the
/// acceleration-level equations M a = f + Cq' l and Cq a + b = 0, with the same bias b. The accelerations come
/// directly from this solve, so the residual of an iterative solver is not amplified by 1/dt. An open unilateral constraint would act as closed at acceleration level,
/// so ChSystem::DoAssembly() does not perform this analysis without the velocity level on a system with unilateral
/// constraints and returns ExitFlag::UNSUPPORTED_UNILATERAL instead.
/// NSC contacts are not supported. The active set and the friction are decided at velocity level, where the
/// -C/dt stabilization with the tiny step dt admits an approach velocity of gap/dt, and the contact rows also
/// enter the position-level iterations. As a result, contacts present at the time of the analysis corrupt all
/// assembly levels (e.g., a resting body gets spurious position and velocity corrections and accelerations orders
/// of magnitude larger than gravity). ChSystem::DoAssembly() therefore does not perform the analysis on an NSC system with
/// contacts and returns ExitFlag::UNSUPPORTED_CONTACTS instead. Use an SMC system or a short settling run with
/// ChSystem::DoStepDynamics() to obtain consistent accelerations and reactions in the presence of contacts.
class ChApi ChAssemblyAnalysis {
  public:
    ChAssemblyAnalysis(ChIntegrableIIorder& mintegrable);

    ~ChAssemblyAnalysis() {}

    /// Perform the assembly analysis.
    /// Assembly is performed by satisfying constraints at position, velocity, and acceleration levels.
    /// Assembly at position level involves solving a non-linear problem.
    /// Assembly at velocity level projects the velocities onto the velocity-level constraints.
    /// With the velocity level, consistent accelerations and reactions are obtained from a linearized step of size dt
    /// that includes the quadratic-velocity term b, so that Cq a + b = 0 holds (see the class description).
    /// Without it, they are computed at the current state, and the velocities are kept.
    AssemblyAnalysis::ExitFlag AssemblyAnalysis(int action, double dt = 1e-7);

    /// Set the max number of Newton-Raphson iterations for the position assembly procedure.
    void SetMaxAssemblyIters(int mi) { m_max_assembly_iters = mi; }

    /// Get the max number of Newton-Raphson iterations for the position assembly procedure.
    int GetMaxAssemblyIters() { return m_max_assembly_iters; }

    /// Set the termination criterion on the infinity norm of the relative state update.
    void SetRelToleranceUpdate(double tol) { m_rel_tol_update = tol; }

    /// Get the termination criterion on the infinity norm of the relative state update.
    double GetRelToleranceUpdate() const { return m_rel_tol_update; }

    /// Set the termination criterion on the infinity norm of the (absolute) state update.
    void SetAbsToleranceUpdate(double tol) { m_abs_tol_update = tol; }

    /// Get the termination criterion on the infinity norm of the (absolute) state update.
    double GetAbsToleranceUpdate() const { return m_abs_tol_update; }

    /// Set the termination criterion on the infinity norm of the residual.
    void SetAbsToleranceResidual(double tol) { m_abs_tol_residual = tol; }

    /// Get the termination criterion on the infinity norm of the residual.
    double GetAbsToleranceResidual() const { return m_abs_tol_residual; }

    /// Set the time interval of the finite differences that give the quadratic-velocity term of the constraints.
    /// It must be short compared with the time scale of the motion, for example a small fraction of the time step of the
    /// simulation. The default, 0, stands for 1e-6 in the time unit of the model.
    void SetBiasInterval(double interval) { m_bias_interval = interval; }

    /// Get the time interval of the finite differences that give the quadratic-velocity term of the constraints.
    double GetBiasInterval() const { return m_bias_interval; }

    /// Get the infinity norm of the last computed residual.
    double GetLastResidualNorm() const { return m_last_residual; }

    /// Get the infinity norm of the last update.
    double GetLastUpdateNorm() const { return m_last_update_norm; }

    /// Get the number of iterations after last assembly.
    unsigned int GetLastIters() const { return m_last_num_iters; }

    /// Get the integrable object.
    ChIntegrable* GetIntegrable() { return integrable; }

    /// Access the Lagrange multipliers.
    const ChVectorDynamic<>& GetLagrangeMultipliers() const { return L; }

    /// Access the current position state vector.
    const ChState& GetStatePos() const { return X; }

    /// Access the current velocity state vector.
    const ChStateDelta& GetStateVel() const { return V; }

    /// Access the current acceleration state vector.
    const ChStateDelta& GetStateAcc() const { return A; }

  private:
    ChIntegrableIIorder* integrable;

    ChState X;
    ChStateDelta V;
    ChStateDelta A;
    ChVectorDynamic<> L;
    unsigned int m_max_assembly_iters = 10;
    double m_rel_tol_update = 1e-6;     ///< termination criterion about relative update infinity norm
    double m_abs_tol_update = 1e-6;     ///< termination criterion about absolute update infinity norm
    double m_abs_tol_residual = 1e-10;  ///< termination criterion about absolute residual infinity norm
    double m_bias_interval = 0;         ///< interval of the differences for the quadratic-velocity term (0: 1e-6)

    unsigned int m_last_num_iters = 0;
    double m_last_update_norm = 1e-6;  ///< infinity norm of the last computed update
    double m_last_residual = 1e-10;    ///< infinity norm of the residual
};

}  // end namespace chrono

#endif
