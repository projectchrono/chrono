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

#include "chrono/core/ChFrame.h"
#include "chrono/timestepper/ChAssemblyAnalysis.h"

namespace chrono {

// Load the constraint terms b of the velocity-level equations Cq v + b = 0 (sign later flipped in StateSolveCorrection),
// shared by the projection of the velocities and the acceleration-level step. They are the terms of a dynamics step of
// size dt with the recovery speed of position-level violations clamped to zero. Bilateral constraints clamp a violation
// on both sides, so it does not enter b; unilateral constraints clamp it on one side only, so an open gap g enters as
// g/dt (the constraint stays inactive unless it would close within dt), while a closed or violated one enters as zero.
// The residuals of constraints imposed at velocity level and the terms Ct enter as in a dynamics step.
static void LoadVelocityLevelConstraintTerms(ChIntegrableIIorder* integrable, ChVectorDynamic<>& Qc, double dt) {
    integrable->LoadConstraint_C(Qc, 1.0 / dt, 0.0, true, 0.0);  // position-level violations, recovery speed 0
    integrable->LoadConstraint_C(Qc, 0.0, 1.0, false);           // constraints imposed at velocity level
    integrable->LoadConstraint_Ct(Qc, 1.0, dt);
}

ChAssemblyAnalysis::ChAssemblyAnalysis(ChIntegrableIIorder& mintegrable) {
    integrable = &mintegrable;
    X.setZero(1, &mintegrable);
    V.setZero(1, &mintegrable);
    A.setZero(1, &mintegrable);
}

AssemblyAnalysis::ExitFlag ChAssemblyAnalysis::AssemblyAnalysis(int action, double dt) {
    ChVectorDynamic<> R;
    ChVectorDynamic<> Qc;
    double T;

    // Set up main vectors
    integrable->StateSetup(X, V, A);
    AssemblyAnalysis::ExitFlag exit_flag = AssemblyAnalysis::ExitFlag::NOT_CONVERGED;

    if (action & AssemblyAnalysis::Level::POSITION) {
        ChStateDelta Dx;

        for (m_last_num_iters = 0; m_last_num_iters < m_max_assembly_iters; m_last_num_iters++) {
            // Set up auxiliary vectors
            Dx.setZero(integrable->GetNumCoordsVelLevel(), GetIntegrable());
            R.setZero(integrable->GetNumCoordsVelLevel());
            Qc.setZero(integrable->GetNumConstraints());
            L.setZero(integrable->GetNumConstraints());

            integrable->StateGather(X, V, T);  // state <- system

            // Solve:
            //
            // [ M         Cq' ] [ dx  ] = [  0]
            // [ Cq        0   ] [ -l  ] = [ -C]

            integrable->LoadConstraint_C(Qc, 1.0, 0.0);  // sign flipped later in StateSolveCorrection

            if (Qc.lpNorm<Eigen::Infinity>() < m_abs_tol_residual) {
                exit_flag = AssemblyAnalysis::ExitFlag::ABSTOL_RESIDUAL;
                break;
            }

            integrable->StateSolveCorrection(Dx, L, R, Qc,
                                             1.0,      // factor for M
                                             0,        // factor for dF/dv
                                             0,        // factor for dF/dx (the stiffness matrix)
                                             X, V, T,  // not needed
                                             false,    // do not scatter Xnew Vnew T+dt before computing correction
                                             UpdateFlags::UPDATE_ALL_NO_VISUAL,    // no need for full update, since no scatter
                                             true,     // call the solver's Setup function
                                             true      // call the solver's Setup analyze phase
            );

            X += Dx;

            integrable->StateScatter(X, V, T, UpdateFlags::UPDATE_ALL);  // state -> system

            double last_update_norm = Dx.lpNorm<Eigen::Infinity>();

            if (last_update_norm < m_abs_tol_update) {
                exit_flag = AssemblyAnalysis::ExitFlag::ABSTOL_UPDATE;
                break;
            }

            if (Dx.size() == X.size()) {
                bool has_zero = (Dx.array() == 0.0).any(); // check against division by zero
                if (!has_zero) {
                    double rel_update_norm = Dx.cwiseQuotient(X).lpNorm<Eigen::Infinity>();

                    if (rel_update_norm == rel_update_norm && rel_update_norm < m_rel_tol_update) {
                        exit_flag = AssemblyAnalysis::ExitFlag::RELTOL_UPDATE;
                        break;
                    }
                }
            }
        }
    }

    if (action & AssemblyAnalysis::Level::VELOCITY) {
        if (!(action & AssemblyAnalysis::Level::POSITION)) {
            // no risk of not meeting any termination criteria, only position-level assembly can not converge
            exit_flag = AssemblyAnalysis::ExitFlag::SUCCESS;
        }

        // setup auxiliary vectors
        R.setZero(integrable->GetNumCoordsVelLevel());
        Qc.setZero(integrable->GetNumConstraints());
        L.setZero(integrable->GetNumConstraints());

        integrable->StateGather(X, V, T);  // state <- system

        // Project the velocities onto the velocity-level constraints, with the mass matrix as metric:
        //
        // [ M    Cq' ] [ v_new ] = [ M*(v_old) ]
        // [ Cq   0   ] [ -mu   ] = [ -b        ]
        //
        // with the constraint terms b of LoadVelocityLevelConstraintTerms(). The result is the smallest change of the
        // velocities, in the norm of the mass matrix, that satisfies the bilateral constraints (Cq v + b = 0) and stops
        // any approach at closed unilateral ones. Without applied forces and integration factors, a consistent velocity
        // is kept, and so are the states that items keep at velocity level without any constraint on them (for example,
        // the integrated angle of a speed motor and the states of an ODE item), which a dynamics step would advance.

        integrable->LoadResidual_Mv(R, V, 1.0);
        LoadVelocityLevelConstraintTerms(integrable, Qc, dt);  // sign later flipped in StateSolveCorrection

        integrable->StateSolveCorrection(V, L, R, Qc,
                                         1.0,                                // factor for  M
                                         0,                                  // factor for  dF/dv (none: a projection, not an integration step)
                                         0,                                  // factor for  dF/dx (none)
                                         X, V, T + dt,                       // not needed
                                         false,                              // do not scatter Xnew Vnew T+dt before computing correction
                                         UpdateFlags::UPDATE_ALL_NO_VISUAL,  // no need for full update, since no scatter
                                         true,                               // call the solver's Setup function
                                         true                                // call the solver's Setup analyze phase
        );

        integrable->StateScatter(X, V, T, UpdateFlags::UPDATE_ALL);  // state -> system

        if (action & AssemblyAnalysis::Level::ACCELERATION) {
            // Accelerations and reactions consistent with the constraints at the now consistent (X, V).
            //
            // Rather than solving the smooth acceleration-level problem [M Cq'; Cq 0][a; -l] = [f; Qc]
            // directly (what ChIntegrableIIorder::StateSolveA does), a linearized step of size dt in the
            // velocity-level (DVI) form is taken from (X, V), with the constraint terms b of the projection
            // and the quadratic-velocity term on its constraint right-hand side:
            //
            // [ M    Cq' ] [ v2     ] = [ M*V + dt*f ]
            // [ Cq   0   ] [ -dt*l  ] = [ -b - dt*Qc ]
            //
            // Since the projected V satisfies Cq V + b = 0 for the bilateral constraints, Cq (v2 - V)/dt = -Qc
            // holds for them and, with the solver's multiplier convention (the unknown is -dt*l and
            // StateSolveCorrection returns it with the sign flipped), M (v2 - V)/dt = f + Cq' L with L the
            // returned vector; a = (v2 - V)/dt and L/dt are the acceleration-level solution, scattered as a
            // dynamics step scatters its reactions (the reaction-vector unit test checks the resulting sign).
            // Only the mass matrix enters this solve: it evaluates the acceleration at the current state and
            // is not an integration step, so the dF/dv and dF/dx factors of a dynamics step must not be used
            // (with them, dF/dv*V would leak into the reported acceleration, e.g. doubling the deceleration of
            // a damped body). Keeping the DVI form matters for unilateral constraints and frictional contacts:
            // their active set and friction direction are decided from the velocity v2 (a separating contact
            // stays inactive, sliding friction opposes the sliding velocity), as in a dynamics step, which a
            // smooth acceleration-level complementarity cannot do. The quadratic-velocity term Qc, the bias of
            // the acceleration-level constraint equations Cq a + Qc = 0, comes from finite differences of the
            // velocity residual Cq v + Ct ahead of the current state along V (see
            // ChIntegrableIIorder::LoadConstraint_Bias); this costs three additional full (non-visual) state
            // updates. The acceleration a = (v2 - V)/dt amplifies the solver's residual
            // in v2 by 1/dt; an iterative solver that is not converged tightly gives poor accelerations here
            // (a direct solver does not).
            ChVectorDynamic<> Qcq;
            Qcq.setZero(integrable->GetNumConstraints());
            integrable->LoadConstraint_Bias(Qcq, X, V, T, 1.0, m_bias_interval, true, UpdateFlags::UPDATE_ALL_NO_VISUAL);  // ends at (X, V, T)

            R.setZero(integrable->GetNumCoordsVelLevel());
            Qc.setZero(integrable->GetNumConstraints());
            L.setZero(integrable->GetNumConstraints());

            integrable->LoadResidual_F(R, dt);
            integrable->LoadResidual_Mv(R, V, 1.0);
            LoadVelocityLevelConstraintTerms(integrable, Qc, dt);  // as in the projection, sign later flipped
            Qc += dt * Qcq;                                        // quadratic-velocity term, same sign convention

            ChStateDelta V2(V);

            bool success = integrable->StateSolveCorrection(V2, L, R, Qc,
                                                            1.0,           // factor for  M
                                                            0,             // factor for  dF/dv (none: not an integration step, see above)
                                                            0,             // factor for  dF/dx (none)
                                                            X, V, T + dt,  // not needed
                                                            false,         // do not scatter Xnew Vnew T+dt before computing correction
                                                            UpdateFlags::UPDATE_ALL_NO_VISUAL,  // no need for full update, since no scatter
                                                            true,          // call the solver's Setup function
                                                            true           // call the solver's Setup analyze phase
            );

            if (!success) {
                // Do not publish accelerations or reactions from a failed solve; the system keeps the
                // auxiliary data it had (the velocity-level assembly above was still applied).
                return AssemblyAnalysis::ExitFlag::NOT_CONVERGED;
            }

            A = (V2 - V) * (1.0 / dt);
            L *= (1.0 / dt);  // Note it is not -(1.0/dt) because we assume StateSolveCorrection already flips sign of L

            integrable->StateScatterAcceleration(A);  // -> system auxiliary data
            integrable->StateScatterReactions(L);     // -> system auxiliary data
        }
    } else if (action & AssemblyAnalysis::Level::ACCELERATION) {
        if (!(action & AssemblyAnalysis::Level::POSITION)) {
            // no risk of not meeting any termination criteria, only position-level assembly can not converge
            exit_flag = AssemblyAnalysis::ExitFlag::SUCCESS;
        }

        // Accelerations and reactions at the current state, without a velocity-level step, so that the velocities are
        // kept. The acceleration-level equations are solved directly:
        //
        // [ M    Cq' ] [ a  ] = [ f  ]
        // [ Cq   0   ] [ -l ] = [ -b ]
        //
        // with the bias b from finite differences of the velocity residual Cq v + Ct ahead of the current state (see
        // LoadConstraint_Bias).
        // StateSolveCorrection returns l (it flips the sign of the unknown -l), so that M a = f + Cq' l.
        R.setZero(integrable->GetNumCoordsVelLevel());
        Qc.setZero(integrable->GetNumConstraints());
        L.setZero(integrable->GetNumConstraints());
        A.setZero(integrable->GetNumCoordsVelLevel(), GetIntegrable());

        integrable->StateGather(X, V, T);  // state <- system

        integrable->LoadResidual_F(R, 1.0);
        integrable->LoadConstraint_Bias(Qc, X, V, T, 1.0, m_bias_interval, true, UpdateFlags::UPDATE_ALL_NO_VISUAL);  // ends at (X, V, T)

        bool success = integrable->StateSolveCorrection(A, L, R, Qc,
                                                        1.0,                                // factor for  M
                                                        0,                                  // factor for  dF/dv (none: not an integration step)
                                                        0,                                  // factor for  dF/dx (none)
                                                        X, V, T,                            // not needed
                                                        false,                              // do not scatter X, V, T before computing the solution
                                                        UpdateFlags::UPDATE_ALL_NO_VISUAL,  // no need for full update, since no scatter
                                                        true,                               // call the solver's Setup function
                                                        true                                // call the solver's Setup analyze phase
        );

        if (!success)
            return AssemblyAnalysis::ExitFlag::NOT_CONVERGED;

        integrable->StateScatterAcceleration(A);  // -> system auxiliary data
        integrable->StateScatterReactions(L);     // -> system auxiliary data
    }

    return exit_flag;
}

}  // end namespace chrono
