// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================

#include <cmath>

#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/solver/ChIterativeSolverVI.h"

namespace chrono {

// -----------------------------------------------------------------------------

CH_UPCASTING(ChTimestepperExplicit, ChTimestepper)

void ChTimestepperExplicit::SetConstraintsAsPenaltyON(double Ck, double Cr) {
    c_penalty = chrono_types::make_shared<ChConstrParms>(Ck, Cr);
}

void ChTimestepperExplicit::SetConstraintsAsPenaltyOFF() {
    c_penalty = nullptr;
}

double ChTimestepperExplicit::GetLumpingError() {
    if (this->c_penalty)
        return c_penalty->error;
    else
        return 0;
}

void ChTimestepperExplicit::ResetLumpingError() {
    if (this->c_penalty)
        c_penalty->error = 0;
}

void ChTimestepperExplicit::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite(1);
    // serialize all member data:
    archive << CHNVP(c_penalty);
}

void ChTimestepperExplicit::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead();
    // stream in all member data:
    archive >> CHNVP(c_penalty);
}

// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperEulerExplicitIorder)
CH_UPCASTING(ChTimestepperEulerExplicitIorder, ChTimestepperIorder)
CH_UPCASTING(ChTimestepperEulerExplicitIorder, ChTimestepperExplicit)

ChTimestepperEulerExplicitIorder::ChTimestepperEulerExplicitIorder(ChIntegrable* intgr) : ChTimestepperIorder(intgr) {}

void ChTimestepperEulerExplicitIorder::Advance(double dt) {
    // setup main vectors
    integrable->StateSetup(Y, dYdt);

    // setup auxiliary vectors
    L.setZero(integrable->GetNumConstraints());

    integrable->StateGather(Y, T);  // state <- system

    integrable->StateSolve(dYdt, L, Y, T, dt, false, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());  // dY/dt = f(Y,T)

    // Euler formula
    //   y_new= y + dy/dt * dt

    Y = Y + dYdt * dt;  //  also: integrable.StateIncrement(y_new, y, Dy);

    T += dt;

    integrable->StateScatter(Y, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterDerivative(dYdt);  // -> system auxiliary data
    integrable->StateScatterReactions(L);      // -> system auxiliary data
    integrable->StateOnEndStep(T);             // finalize step, ex. for plasticity etc.
}

void ChTimestepperEulerExplicitIorder::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperEulerExplicitIorder>();

    ChTimestepperExplicit::ArchiveOut(archive);
}
void ChTimestepperEulerExplicitIorder::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperEulerExplicitIorder>();

    ChTimestepperExplicit::ArchiveIn(archive);
}

// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperEulerExplicitIIorder)
CH_UPCASTING(ChTimestepperEulerExplicitIIorder, ChTimestepperIIorder)
CH_UPCASTING(ChTimestepperEulerExplicitIIorder, ChTimestepperExplicit)

ChTimestepperEulerExplicitIIorder::ChTimestepperEulerExplicitIIorder(ChIntegrableIIorder* intgr)
    : ChTimestepperIIorder(intgr) {}

// Euler explicit timestepper customized for II order.
// (It gives the same results of ChTimestepperEulerExplicitIorder,
// but this performs a bit faster because it can exploit
// the special structure of ChIntegrableIIorder)
// This performs the typical
//    x_new = x + v * dt
//    v_new = v + a * dt
// integration with Euler formula.
void ChTimestepperEulerExplicitIIorder::Advance(double dt) {
    // setup main vectors
    integrable->StateSetup(X, V, A);

    // setup auxiliary vectors
    Dv.setZero(integrable->GetNumCoordsVelLevel(), integrable);
    L.setZero(integrable->GetNumConstraints());

    integrable->StateGather(X, V, T);  // state <- system

    integrable->StateSolveA(A, L, X, V, T, dt, false, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());  // Dv/dt = f(x,v,T)

    // Euler formula!

    X = X + V * dt;  // x_new= x + v * dt

    V = V + A * dt;  // v_new= v + a * dt

    T += dt;

    integrable->StateScatter(X, V, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterAcceleration(A);  // -> system auxiliary data
    integrable->StateScatterReactions(L);     // -> system auxiliary data
    integrable->StateOnEndStep(T);            // finalize step, ex. for plasticity etc.
}

void ChTimestepperEulerExplicitIIorder::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperEulerExplicitIIorder>();

    ChTimestepperExplicit::ArchiveOut(archive);
}
void ChTimestepperEulerExplicitIIorder::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperEulerExplicitIIorder>();

    ChTimestepperExplicit::ArchiveIn(archive);
}

// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperEulerSemiImplicit)
CH_UPCASTING(ChTimestepperEulerSemiImplicit, ChTimestepperIIorder)
CH_UPCASTING(ChTimestepperEulerSemiImplicit, ChTimestepperExplicit)

ChTimestepperEulerSemiImplicit::ChTimestepperEulerSemiImplicit(ChIntegrableIIorder* intgr)
    : ChTimestepperIIorder(intgr) {}

// Euler semi-implicit timestepper
// This performs the typical
//    v_new = v + a * dt
//    x_new = x + v_new * dt
// integration with Euler semi-implicit formula.
void ChTimestepperEulerSemiImplicit::Advance(double dt) {
    // setup main vectors
    integrable->StateSetup(X, V, A);

    // setup auxiliary vectors
    L.setZero(integrable->GetNumConstraints());

    integrable->StateGather(X, V, T);  // state <- system

    integrable->StateSolveA(A, L, X, V, T, dt, false, UpdateFlags::UPDATE_ALL_NO_VISUAL,
                            c_penalty.get());  // Dv/dt = f(x,v,T)   Dv = f(x,v,T)*dt

    // Semi-implicit Euler formula!   (note the order of update of x and v, respect to original Euler II order explicit)

    V = V + A * dt;  // v_new= v + a * dt

    X = X + V * dt;  // x_new= x + v_new * dt

    T += dt;

    integrable->StateScatter(X, V, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterAcceleration(A);  // -> system auxiliary data
    integrable->StateScatterReactions(L);     // -> system auxiliary data
    integrable->StateOnEndStep(T);            // finalize step, ex. for plasticity etc.
}

void ChTimestepperEulerSemiImplicit::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperEulerSemiImplicit>();

    ChTimestepperExplicit::ArchiveOut(archive);
}
void ChTimestepperEulerSemiImplicit::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperEulerSemiImplicit>();

    ChTimestepperExplicit::ArchiveIn(archive);
}

// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperRungeKutta)
CH_UPCASTING(ChTimestepperRungeKutta, ChTimestepperIorder)
CH_UPCASTING(ChTimestepperRungeKutta, ChTimestepperExplicit)

ChTimestepperRungeKutta::ChTimestepperRungeKutta(ChIntegrable* intgr) : ChTimestepperIorder(intgr) {}

void ChTimestepperRungeKutta::Advance(double dt) {
    // setup main vectors
    integrable->StateSetup(Y, dYdt);

    // setup auxiliary vectors
    int n_y = (integrable->GetNumCoordsPosLevel() + integrable->GetNumCoordsVelLevel());
    int n_dy = (integrable->GetNumCoordsVelLevel() + integrable->GetNumCoordsAccLevel());
    int n_c = integrable->GetNumConstraints();
    y_new.setZero(n_y, integrable);
    Dydt1.setZero(n_dy, integrable);
    Dydt2.setZero(n_dy, integrable);
    Dydt3.setZero(n_dy, integrable);
    Dydt4.setZero(n_dy, integrable);
    L.setZero(n_c);

    integrable->StateGather(Y, T);  // state <- system

    integrable->StateSolve(Dydt1, L, Y, T, dt,
                           false,                              // no need to scatter state before computation
                           UpdateFlags::UPDATE_ALL_NO_VISUAL,  // full update? (not used since no scatter)
                           c_penalty.get()                     // optional: handle constraints via penalty?
    );

    y_new = Y + Dydt1 * 0.5 * dt;  // integrable.StateIncrement(y_new, Y, Dydt1*0.5*dt);
    integrable->StateSolve(Dydt2, L, y_new, T + dt * 0.5, dt, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());

    y_new = Y + Dydt2 * 0.5 * dt;  // integrable.StateIncrement(y_new, Y, Dydt2*0.5*dt);
    integrable->StateSolve(Dydt3, L, y_new, T + dt * 0.5, dt, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());

    y_new = Y + Dydt3 * dt;  // integrable.StateIncrement(y_new, Y, Dydt3*dt);
    integrable->StateSolve(Dydt4, L, y_new, T + dt, dt, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());

    Y = Y + (Dydt1 + Dydt2 * 2.0 + Dydt3 * 2.0 + Dydt4) * CH_1_6 * dt;  // integrable.StateIncrement(...);
    dYdt = Dydt4;                                                       // to check
    T += dt;

    integrable->StateScatter(Y, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterDerivative(dYdt);  // -> system auxiliary data
    integrable->StateScatterReactions(L);      // -> system auxiliary data
    integrable->StateOnEndStep(T);             // finalize step, ex. for plasticity etc.
}

void ChTimestepperRungeKutta::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperRungeKutta>();

    ChTimestepperExplicit::ArchiveOut(archive);
}
void ChTimestepperRungeKutta::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperRungeKutta>();

    ChTimestepperExplicit::ArchiveIn(archive);
}

// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperHeun)
CH_UPCASTING(ChTimestepperHeun, ChTimestepperIorder)
CH_UPCASTING(ChTimestepperHeun, ChTimestepperExplicit)

ChTimestepperHeun::ChTimestepperHeun(ChIntegrable* intgr) : ChTimestepperIorder(intgr) {}

// Performs a step of a Heun explicit integrator. It is like a 2nd Runge Kutta.
void ChTimestepperHeun::Advance(double dt) {
    // setup main vectors
    integrable->StateSetup(Y, dYdt);

    // setup auxiliary vectors
    int n_y = (integrable->GetNumCoordsPosLevel() + integrable->GetNumCoordsVelLevel());
    int n_dy = (integrable->GetNumCoordsVelLevel() + integrable->GetNumCoordsAccLevel());
    int n_c = integrable->GetNumConstraints();
    y_new.setZero(n_y, integrable);
    Dydt1.setZero(n_dy, integrable);
    Dydt2.setZero(n_dy, integrable);
    L.setZero(n_c);

    integrable->StateGather(Y, T);  // state <- system

    integrable->StateSolve(Dydt1, L, Y, T, dt,
                           false,                              // no need to scatter state before computation
                           UpdateFlags::UPDATE_ALL_NO_VISUAL,  // full update? ( not used, since no scatter)
                           c_penalty.get()                     // optional: handle constraints via penalty?
    );
    y_new = Y + Dydt1 * dt;
    integrable->StateSolve(Dydt2, L, y_new, T + dt, dt, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());

    Y = Y + (Dydt1 + Dydt2) * (dt / 2.);
    dYdt = Dydt2;
    T += dt;

    integrable->StateScatter(Y, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterDerivative(dYdt);  // -> system auxiliary data
    integrable->StateScatterReactions(L);      // -> system auxiliary data
    integrable->StateOnEndStep(T);             // finalize step, ex. for plasticity etc.
}

void ChTimestepperHeun::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperHeun>();

    ChTimestepperExplicit::ArchiveOut(archive);
}
void ChTimestepperHeun::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperHeun>();

    ChTimestepperExplicit::ArchiveIn(archive);
}

// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperLeapfrog)
CH_UPCASTING(ChTimestepperLeapfrog, ChTimestepperIIorder)
CH_UPCASTING(ChTimestepperLeapfrog, ChTimestepperExplicit)

ChTimestepperLeapfrog::ChTimestepperLeapfrog(ChIntegrableIIorder* intgr) : ChTimestepperIIorder(intgr) {}

// Performs a step of a Leapfrog explicit integrator.
// It is a symplectic method, with 2nd order accuracy, at least when F depends on positions only.
// Note: uses last step acceleration: changing or resorting the numbering of DOFs will invalidate it.
// Suggestion: use the ChTimestepperEulerSemiImplicit, it gives the same accuracy with a bit of faster performance.
void ChTimestepperLeapfrog::Advance(double dt) {
    // setup main vectors
    integrable->StateSetup(X, V, A);

    // setup auxiliary vectors
    L.setZero(integrable->GetNumConstraints());
    Aold.setZero(integrable->GetNumCoordsVelLevel(), integrable);

    integrable->StateGather(X, V, T);  // state <- system
    integrable->StateGatherAcceleration(Aold);

    // advance X (uses last A)
    X = X + V * dt + Aold * (0.5 * dt * dt);

    // computes new A  (NOTE!!true for imposing a state-> system scatter update,because X changed..)
    integrable->StateSolveA(A, L, X, V, T, dt, true, UpdateFlags::UPDATE_ALL_NO_VISUAL, c_penalty.get());  // Dv/dt = f(x,v,T)   Dv = f(x,v,T)*dt

    // advance V

    V = V + (Aold + A) * (0.5 * dt);

    T += dt;

    integrable->StateScatter(X, V, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterAcceleration(A);  // -> system auxiliary data
    integrable->StateScatterReactions(L);     // -> system auxiliary data
    integrable->StateOnEndStep(T);            // finalize step, ex. for plasticity etc.
}

void ChTimestepperLeapfrog::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperLeapfrog>();

    ChTimestepperExplicit::ArchiveOut(archive);
}
void ChTimestepperLeapfrog::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperLeapfrog>();

    ChTimestepperExplicit::ArchiveIn(archive);
}


// -----------------------------------------------------------------------------

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChTimestepperExplicitProjected)
CH_UPCASTING(ChTimestepperExplicitProjected, ChTimestepperIIorder)
CH_UPCASTING(ChTimestepperExplicitProjected, ChTimestepperExplicit)


/// Performs an integration timestep.
void ChTimestepperExplicitProjected::Advance(double dt) {
    integrable->StateSetup(X, V, A);

    auto msys = dynamic_cast<ChSystem*>(integrable);
    std::shared_ptr<ChIterativeSolverVI> mprojsolver;
    if (msys) {
        mprojsolver = std::dynamic_pointer_cast<ChIterativeSolverVI>(msys->GetSolver());
        if (!mprojsolver)
            throw std::invalid_argument("ChTimestepperExplicitProjected requires a ChIterativeSolverVI solver, e.g. ChSolverLumpedPSOR, ChSolverPSOR, etc.");
    }

    // L may be needed for warm starting StateSolveCorrection.
    // Call it here before explicit_stepper->Advance(dt) may change L
    L.setZero(integrable->GetNumConstraints());
    integrable->StateGatherReactions(L);

    // A) advance time step with explicit integrator,
    //    constraints not necessarily satisfied at acc. level,
    //    and not satisfied at all on position or velocity level

    int old_max_iters = mprojsolver->GetMaxIterations();
    mprojsolver->SetMaxIterations(0);  // disable projection in the solver, so that the explicit stepper does not do any projection

    // perform explicit time step (e.g. Euler, RK, Leapfrog, etc.)
    this->explicit_stepper->Advance(dt);
    
    mprojsolver->SetMaxIterations(old_max_iters);  // re-enable projection in the solver, so that the explicit stepper does not do any projection

    L_expl.setZero(integrable->GetNumConstraints());  // reactions, if any, computed by the explicit stepper
    integrable->StateGatherReactions(L_expl);

    // B)  do a projection to satisfy constraints at the end of time step (as in Rattle/Shake, but
    //     simplified as a correction only on velocity with stabilization, to save cpu time.)

    // [ M      Cq' ] [ Vend-V ] = [ 0         ]
    // [ Cq     0   ] [ -dt*l  ] = [ -C/dt - Ct]

    Qc.setZero(integrable->GetNumConstraints());
    R.setZero(integrable->GetNumCoordsVelLevel());
    Vend.setZero(integrable->GetNumCoordsVelLevel(), integrable);
    /*
    if (auto stepper_II = std::dynamic_pointer_cast<ChTimestepperIIorder>(explicit_stepper)) {
        X = stepper_II->GetStatePos();  // to speedup recycle last X of the explicit stepper
        V = stepper_II->GetStateVel();
        A = stepper_II->GetStateAcc();
        T = integrable->GetTime();  // not yet implemented! we need T.. for the moment use the StateGather, and no speedup
    } else {
    */
    // RK and similar 1st order steppers do not have X and V, so do this:
    integrable->StateGather(X, V, T);  // state <- system>
    integrable->StateGatherAcceleration(A);
    //}

    L = L_expl;  // warm start (partial): contribution if any of reactions from explicit stepper

    L *= dt;  // because L reactions = forces, but here we use L = impulses

    this->Qc_do_clamp = true;
    // integrable->LoadResidual_F(R, dt);        // R  = dt*f  NO! effect of forces F already taken into account by the explicit stepper
    integrable->LoadResidual_Mv(R, V, 1.0);      // R += M*(v_old)
    // The unknowns are the new velocities: the constraints imposed at velocity level only enter with their Ct
    integrable->LoadConstraint_C(Qc, stab_factor * 1.0 / dt, 0.0, true,
                                 Qc_clamping);    // Qc = C/dt   (true = clamping enabled, super handy for very small dt as often in explicit stepping)
    integrable->LoadConstraint_Ct(Qc, 1.0, 1.0);  // Qc += Ct    (sign will be flipped later by StateSolveCorrection)

    integrable->StateSolveCorrection(       //
        Vend, L, R, Qc,                     // note, L as impulses, for warm starting
        1.0,                                // factor for M
        0,                                  // factor for dF/dv
        0,                                  // factor for dF/dx
        X, V, T,                            // not needed
        false,                              // do not scatter update to Xnew Vnew T+dt before computing correction
        UpdateFlags::UPDATE_ALL_NO_VISUAL,  // no need for full update, since no scatter
        true,                               // always call the solver's Setup
        true                                // always call the solver's Setup analyze phase
    );

    L *= (1.0 / dt);  // Back from impulses to forces. Note it is not -(1.0/dt) because we assume StateSolveCorrection already flips sign of Dl

    X += (Vend - V) * dt;        // correct position after projection
    A += (Vend - V) * (1 / dt);  // correct acceleration after projection
    V = Vend;                    // correct velocity after projection
    L += L_expl;                 // correct reaction forces after projection

    // -------

    // Scatter states to the system
    integrable->StateScatter(X, V, T, UpdateFlags::UPDATE_ALL);  // state -> system
    integrable->StateScatterAcceleration(A);                     // state -> system auxiliary data
    integrable->StateScatterReactions(L);
}


/// Method to allow serialization of transient data to archives.
void ChTimestepperExplicitProjected::ArchiveOut(ChArchiveOut& archive) {
    // version number
    archive.VersionWrite<ChTimestepperExplicitProjected>();

    ChTimestepperExplicit::ArchiveOut(archive);
}

/// Method to allow de-serialization of transient data from archives.
inline void ChTimestepperExplicitProjected::ArchiveIn(ChArchiveIn& archive) {
    // version number
    /*int version =*/archive.VersionRead<ChTimestepperExplicitProjected>();

    ChTimestepperExplicit::ArchiveIn(archive);
}




}  // end namespace chrono
