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

#include <algorithm>
#include <cmath>

#include "chrono/timestepper/ChIntegrable.h"

namespace chrono {

// -----------------------------------------------------------------------------
// Implementation of ChIntegrable methods
// -----------------------------------------------------------------------------

void ChIntegrable::StateIncrement(ChState& y_new, const ChState& y, const ChStateDelta& Dy) {
    //// RADU
    //// The next two lines don't make sense: we assert y and y_new are of the same size, then we resize y_new!!!

    assert(y_new.size() == y.size() && y.size() == Dy.size());

    //// RADU
    //// Fix this poor implementation!
    //// We cannot do the natural thing here (i.e, y_new = y + Dy) because this would lead to stack overflow!!!
    //// Indeed, see implementation of overloaded operator+()

    ////y_new = y + Dy;
    y_new.resize(y.size());
    for (int i = 0; i < y.size(); ++i) {
        y_new(i) = y(i) + Dy(i);
    }
}

// -----------------------------------------------------------------------------
// Implementation of ChIntegrableII methods
// -----------------------------------------------------------------------------

void ChIntegrableIIorder::StateSetup(ChState& x, ChStateDelta& v, ChStateDelta& a) {
    x.resize(GetNumCoordsPosLevel());
    v.resize(GetNumCoordsVelLevel());
    a.resize(GetNumCoordsVelLevel());
}

bool ChIntegrableIIorder::StateSolveA(ChStateDelta& Dvdt,        // result: computed a for a=dv/dt
                                      ChVectorDynamic<>& L,      // result: computed Lagrange multipliers
                                      const ChState& x,          // current state, x
                                      const ChStateDelta& v,     // current state, v
                                      const double T,            // current time T
                                      const double dt,           // timestep (if needed)
                                      bool force_state_scatter,  // if true, scatter x and v to the system
                                      UpdateFlags update_flags,  ///< if UpdateFlags::UPDATE_ALL, do a full update during scatter, otherwise switch off visual asset update, etc.
                                      ChConstrParms* c_penalty   // use penalty-based compliant constraints, e.g. to allow for diagonal lumped mass solvers  
) {
    if (force_state_scatter)
        StateScatter(x, v, T, update_flags);

    ChVectorDynamic<> R(GetNumCoordsVelLevel());

    if (!c_penalty) {
        ChVectorDynamic<> Qc(GetNumConstraints());

        R.setZero();
        Qc.setZero();

        LoadResidual_F(R, 1.0);
        // numerical differentiation over a small fraction of the time step; ends at the original state
        LoadConstraint_Bias(Qc, x, v, T, 1.0, std::abs(dt) / 100, false, update_flags);

        bool success = StateSolveCorrection(Dvdt, L, R, Qc, 1.0, 0, 0, x, v, T, false, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true);

        return success;
    } else {
        ChVectorDynamic<> Qc(GetNumConstraints());
        Qc.setZero();
        R.setZero(GetNumCoordsVelLevel());
        L.setZero(GetNumConstraints());
        ChVectorDynamic<> L_discarded(GetNumConstraints());

        // rhs, applied forces
        LoadResidual_F(R, 1.0);  

        // penalty terms from constraints
        if (GetNumConstraints()) {
            LoadConstraint_C(L, -c_penalty->Ck_penalty, -c_penalty->Ck_penalty);  // L  = -k*C     // to do: modulate  k  as constraint-dependent,
                                                        // k=c_penalty->Ck_penalty*Ck_i
            LoadResidual_CqL(R, L, 1.0);                // Fc =  Cq' * (-k*C)    = Cq' * L
            // to do: add c_penalty for speed proportional damping, as   Fc = - Cq' * (k*C + c*(dC/dt))
        }

        // Call the solver to solve the system of equations for Dvdt (here, the acceleration
        bool success = StateSolveCorrection(Dvdt, L_discarded, R, Qc, 1.0, 0, 0, x, v, T, false, UpdateFlags::UPDATE_ALL_NO_VISUAL, true, true);
		return success;
    }
}

void ChIntegrableIIorder::LoadConstraint_Bias(ChVectorDynamic<>& Qc,
                                              const ChState& x,
                                              const ChStateDelta& v,
                                              const double T,
                                              const double c,
                                              const double interval,
                                              bool look_ahead,
                                              UpdateFlags update_flags) {
    if (GetNumConstraints() == 0)
        return;

    // Use the interval between times that are represented exactly, so that its rounding does not enter the differences.
    double delta = std::max(interval > 0 ? interval : 1e-6, 1e-12 * std::abs(T));
    delta = (T + delta) - T;

    // Residual of the velocity-level constraint equations at the state reached after the time k * delta at fixed v. The
    // scaling factors select the rows: Ct only for the constraints at position level (c_vel = 0), C only for the
    // constraints at speed level (c = 0). The product Cq*v enters for all constraints, but it does not change along the
    // motion for those at speed level.
    auto residual = [&](double k) {
        ChState xk(x);
        if (k != 0) {
            ChStateDelta dx(v);
            dx *= k * delta;
            StateIncrement(xk, x, dx);
        }
        StateScatter(xk, v, T + k * delta, update_flags);
        ChVectorDynamic<> g;
        g.setZero(GetNumConstraints());
        LoadConstraint_Cqv(g, v, 1);
        LoadConstraint_Ct(g, 1, 0);
        LoadConstraint_C(g, 0, 1);
        return g;
    };

    // Go back from the latest time to the current one. Functions that compute their derivatives from the time of their
    // previous evaluation (such as ChFunctionSetpointCallback) update them only when the time increases, so they keep them
    // constant here and add nothing to the differences.
    if (look_ahead) {
        const ChVectorDynamic<> g2 = residual(2);
        const ChVectorDynamic<> g1 = residual(1);
        const ChVectorDynamic<> g0 = residual(0);  // ends at the current state
        Qc += (c / (2 * delta)) * (4 * (g1 - g0) - (g2 - g0));
    } else {
        const ChVectorDynamic<> g_plus = residual(1);
        const ChVectorDynamic<> g_minus = residual(-1);
        Qc += (c / (2 * delta)) * (g_plus - g_minus);
        StateScatter(x, v, T, update_flags);  // back to the current state
    }
}

void ChIntegrableIIorder::StateIncrementX(ChState& x_new, const ChState& x, const ChStateDelta& Dx) {
    //// RADU
    //// Fix this poor implementation!
    //// We cannot do the natural thing here (y_new = y + Dy) because this would lead to stack overflow!!!
    //// Indeed, see implementation of overloaded operator+()

    ////x_new = x + Dx;
    x_new.resize(x.size());
    for (int i = 0; i < x.size(); ++i) {
        x_new(i) = x(i) + Dx(i);
    }
}

void ChIntegrableIIorder::StateGather(ChState& y, double& T) {
    ChState mx(GetNumCoordsPosLevel(), y.GetIntegrable());
    ChStateDelta mv(GetNumCoordsVelLevel(), y.GetIntegrable());
    StateGather(mx, mv, T);
    y.segment(0, mx.size()) = mx;
    y.segment(GetNumCoordsPosLevel(), mv.size()) = mv;
}

void ChIntegrableIIorder::StateScatter(const ChState& y, const double T, UpdateFlags update_flags) {
    ChState mx(GetNumCoordsPosLevel(), y.GetIntegrable());
    ChStateDelta mv(GetNumCoordsVelLevel(), y.GetIntegrable());
    mx = y.segment(0, GetNumCoordsPosLevel());
    mv = y.segment(GetNumCoordsPosLevel(), GetNumCoordsVelLevel());
    StateScatter(mx, mv, T, update_flags);
}

void ChIntegrableIIorder::StateGatherDerivative(ChStateDelta& Dydt) {
    ChStateDelta mv(GetNumCoordsVelLevel(), Dydt.GetIntegrable());
    ChStateDelta ma(GetNumCoordsVelLevel(), Dydt.GetIntegrable());
    StateGatherAcceleration(ma);
    Dydt.segment(0, GetNumCoordsVelLevel()) = mv;
    Dydt.segment(GetNumCoordsVelLevel(), GetNumCoordsVelLevel()) = ma;
}

void ChIntegrableIIorder::StateScatterDerivative(const ChStateDelta& Dydt) {
    ChStateDelta ma(GetNumCoordsVelLevel(), Dydt.GetIntegrable());
    ma = Dydt.segment(GetNumCoordsVelLevel(), GetNumCoordsVelLevel());
    StateScatterAcceleration(ma);
}

void ChIntegrableIIorder::StateIncrement(ChState& y_new,         // resulting y_new = y + Dy
                                         const ChState& y,       // initial state y
                                         const ChStateDelta& Dy  // state increment Dy
) {
    if (y.size() == GetNumCoordsPosLevel()) {
        // Incrementing the x part only, user provided only x  in y={x, dx/dt}
        StateIncrementX(y_new, y, Dy);

        return;
    }

    if (y.size() == (GetNumCoordsPosLevel() + GetNumCoordsVelLevel())) {
        // Incrementing y in y={x, dx/dt}.
        // PERFORMANCE WARNING! temporary vectors allocated on heap.
        // This is only to support compatibility with 1st order integrators.
        ChState mx(GetNumCoordsPosLevel(), y.GetIntegrable());
        ChStateDelta mv(GetNumCoordsVelLevel(), y.GetIntegrable());
        mx = y.segment(0, GetNumCoordsPosLevel());
        mv = y.segment(GetNumCoordsPosLevel(), GetNumCoordsVelLevel());

        ChStateDelta mDx(GetNumCoordsVelLevel(), y.GetIntegrable());
        ChStateDelta mDv(GetNumCoordsVelLevel(), y.GetIntegrable());
        mDx = Dy.segment(0, GetNumCoordsVelLevel());
        mDv = Dy.segment(GetNumCoordsVelLevel(), GetNumCoordsVelLevel());

        ChState mx_new(GetNumCoordsPosLevel(), y.GetIntegrable());
        ChStateDelta mv_new(GetNumCoordsVelLevel(), y.GetIntegrable());
        StateIncrementX(mx_new, mx, mDx);  // increment positions
        mv_new = mv + mDv;                 // increment speeds

        y_new.segment(0, GetNumCoordsPosLevel()) = mx_new;
        y_new.segment(GetNumCoordsPosLevel(), GetNumCoordsVelLevel()) = mv_new;

        return;
    }

    throw std::runtime_error("StateIncrement() called with a wrong number of elements");
}

bool ChIntegrableIIorder::StateSolve(ChStateDelta& dydt,        // result: computed dydt
                                     ChVectorDynamic<>& L,      // result: computed Lagrange multipliers
                                     const ChState& y,          // current state y
                                     const double T,            // current time T
                                     const double dt,           // timestep (if needed, e.g. in NSC)
                                     bool force_state_scatter,  // if false, y and T are not scattered to the system
                                     UpdateFlags update_flags,   // if UpdateFlags::UPDATE_ALL, do a full update during scatter, otherwise switch off visual asset update, etc.
                                     ChConstrParms* c_penalty   // if not null, uses penalty-based compliant constraints, e.g. to allow for diagonal lumped mass solvers
) {
    ChState mx(GetNumCoordsPosLevel(), y.GetIntegrable());
    ChStateDelta mv(GetNumCoordsVelLevel(), y.GetIntegrable());
    mx = y.segment(0, GetNumCoordsPosLevel());
    mv = y.segment(GetNumCoordsPosLevel(), GetNumCoordsVelLevel());

    // Solve with custom II order solver
    ChStateDelta ma(GetNumCoordsVelLevel(), y.GetIntegrable());
    if (!StateSolveA(ma, L, mx, mv, T, dt, force_state_scatter, update_flags, c_penalty)) {
        return false;
    }

    dydt.segment(0, GetNumCoordsVelLevel()) = mv;
    dydt.segment(GetNumCoordsVelLevel(), GetNumCoordsVelLevel()) = ma;

    return true;
}

}  // end namespace chrono
