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
// Authors: Alessandro Tasora
// =============================================================================

#ifndef CHSHAFTSFREEWHEEL_H
#define CHSHAFTSFREEWHEEL_H

#include "chrono/physics/ChShaftsCouple.h"
#include "chrono/solver/ChConstraintTwoGenericBoxed.h"

namespace chrono {

/// Class for defining a 'freewheel' (a 1D model of a ratchet wheel) between two one-degree-of-freedom parts.
/// The freewheel lets shaft 1 turn freely forward relative to shaft 2 (backward, after SetFreeBackward()) and transmits
/// any torque that keeps it from turning the other way. In ratcheting mode it engages only at its teeth, so that shaft
/// 1 can turn back by up to one tooth (the backlash); in jamming mode it engages at once. The VI solvers (ChSolverVI:
/// PSOR, APGD, BB, ADMM and the others) solve the freewheel as a constraint with a one-sided reaction, within each
/// step. The linear solvers (ChSolverLS: the direct and the Krylov solvers) solve equalities only. With them, the
/// freewheel is either engaged (the relative rotation of the two shafts is held, at the last tooth passed in ratcheting
/// mode) or free for a whole step, as decided at the start of the step: it engages when the backlash closes within the
/// step (in jamming mode, when shaft 1 stops turning in its free direction), and it is released when its reaction
/// pulled in the last two steps. A change then lags by one or two steps. With a direct solver, an engaged freewheel is
/// slightly compliant (relative to the inertias of its shafts), so that engaged couplings that over-constrain their
/// shafts can still be solved. With HHT, the shaft speeds oscillate for some tens of steps after the freewheel engages,
/// strongly so at a tooth (an impact) or when an imposed motion acts through it; the implicit Euler integrators show no
/// such oscillation.
class ChApi ChShaftsFreewheel : public ChShaftsCouple {
  public:
    // By default this is a ratcheting clutch with 24 teeth: use SetRatchetingModeTeeth()
    // or SetRatchetingModeStep() or SetJammingMode() to change this.

    ChShaftsFreewheel();
    ChShaftsFreewheel(const ChShaftsFreewheel& other);
    ~ChShaftsFreewheel() {}

    /// "Virtual" copy constructor (covariant return type).
    virtual ChShaftsFreewheel* Clone() const override { return new ChShaftsFreewheel(*this); }

    /// Number of scalar constraints
    virtual unsigned int GetNumConstraintsBilateral() override { return 1; }

    /// Set if you want the clutch to work in "ratcheting mode", here defined via an
    /// angular step in [rad].
    /// When in ratcheting mode, there is a periodic "backward backlash", like in bicycle
    /// freewheels.
    void SetRatchetingModeStep(double mt);

    /// Set if you want the clutch to work in "ratcheting mode", here defined via a
    /// number of teeth.
    /// When in ratcheting mode, there is a periodic "backward backlash", like in bicycle
    /// freewheels.
    void SetRatchetingModeTeeth(int n_teeth);

    /// Set if you want the clutch to work in "jamming mode" like a sprag clutch,
    /// based on friction with pawls and jamming. This is like a ratcheting clutch with infinite teeth,
    /// hence a perfect unidirectional clutch without backward backlash, but
    /// instead of using SetRatchetingModeStep(0), that can't work well because of bad
    /// conditioning, just use this.
    void SetJammingMode();

    /// Get the angular step [rad], if a "ratcheting mode" freewheel (it is zero if in "jamming mode").
    double GetRatchetingStep() const { return step; }

    /// True if the clutch is working in "jamming mode" like a sprag clutch.
    /// This represents a perfect unidirectional clutch without backward backlash.
    bool IsModeJamming() const { return jamming_mode; }

    /// True if the clutch is working in "ratcheting mode".
    /// This implies some periodic backward backlash.
    bool IsModeRatcheting() { return !jamming_mode; }

    /// Shaft 1 free to rotate forward respect to shaft 2.
    /// vice-versa, backward rotation of 1 respect to 2 is prevented and will generate a torque.
    void SetFreeForward();

    /// Shaft 1 free to rotate backward respect to shaft 2.
    /// vice-versa, forward rotation of 1 respect to 2 is prevented and will generate a torque.
    void SetFreeBackward();

    /// If true, shaft 1 is free to rotate forward respect to shaft 2 (default). vice-versa, if false.
    /// Use SetFreeForward() or SetFreeBackward() to change this mode.
    bool IsFreeForward() const { return free_forward; }

    /// If in "ratcheting mode", this is the phase of the first tooth respect to zero rotation of shaft 1. Default 0.
    void SetPhase(double p) { phase = p; }

    /// If in "ratcheting mode", this is the phase of the first tooth respect to zero rotation of shaft 1.
    double GetPhase() const { return this->phase; }

    /// Get the reaction torque exchanged between the two shafts,
    /// considered as applied to the 1st axis.
    double GetReaction1() const override { return torque_react; }

    /// Get the reaction torque exchanged between the two shafts,
    /// considered as applied to the 2nd axis.
    double GetReaction2() const override { return -torque_react; }

    /// Return true if the freewheel is engaged in the current step, as decided at its start.
    /// This state exists only with a linear solver (see the class description); with a VI solver, this returns false.
    bool IsEngaged() const { return m_linear && m_engaged; }

    /// Return the constraint violation: the relative rotation past the last tooth passed (0 in jamming mode).
    double GetConstraintViolation() const;

    /// Return the largest relative rotation reached (the smallest, if free backward).
    double GetMaxReachedRelativeRotation() const;

    /// Return the current teeth vane in ratcheting freewheel (returns zero if in jamming mode).
    double GetCurrentTeethVane() const;

    /// Use this function after gear creation, to initialize it, given
    /// two shafts to join.
    /// Each shaft must belong to the same ChSystem.
    /// By default this is a ratcheting clutch with 24 teeth: use SetRatchetingModeTeeth()
    /// or SetRatchetingModeStep() or SetJammingMode() to change this.
    bool Initialize(std::shared_ptr<ChShaft> shaft_1,  ///< first  shaft to join
                    std::shared_ptr<ChShaft> shaft_2   ///< second shaft to join
                    ) override;

    /// Method to allow serialization of transient data to archives.
    virtual void ArchiveOut(ChArchiveOut& archive_out) override;

    /// Method to allow deserialization of transient data from archives.
    virtual void ArchiveIn(ChArchiveIn& archive_in) override;

    /// Save the ratchet state, and the engaged or free state used with linear solvers.
    virtual void SaveInternalState(ChCheckpointWriter& writer) const override;

    /// Load the ratchet state, and the engaged or free state used with linear solvers.
    virtual void LoadInternalState(ChCheckpointReader& reader) override;

  private:
    double step;                             ///< angular step, for ratcheting
    double alpha_max;                        ///< record max rotation, must be monotone
    double torque_react;                     ///< reaction torque
    ChConstraintTwoGenericBoxed constraint;  ///< used as an interface to the solver
    bool jamming_mode;
    double phase;

    /// default true: shaft 1 free to rotate forward respect to shaft 2. False: 1 free backward respect to 2
    bool free_forward;

    bool m_alpha_max_set;  ///< alpha_max was set, from the relative rotation when the simulation starts or a checkpoint

    // Engaged or free state, used with linear solvers only (decided in Setup, at the start of each step)
    bool m_linear;           ///< the solver of the system is a linear solver
    bool m_engaged;          ///< engaged in the current step
    bool m_pulled;           ///< the reaction pulled in the last engaged step
    double m_hold;           ///< relative rotation held while engaged
    double m_decision_time;  ///< time of the last decision

    /// Update the ratchet and decide whether the freewheel is engaged in the step that starts (linear solvers only).
    virtual void Setup() override;

    /// Set the bounds of the reaction: it can only push shaft 1 in its free direction relative to shaft 2.
    void SetBounds();

    /// Return the position of the last tooth passed, given the largest relative rotation reached (ratcheting mode).
    double GetLastTooth(double rotation_max) const;

    /// Return true if the freewheel is free with a linear solver, its constraint row then being inert.
    bool IsFree() const { return m_linear && !m_engaged; }

    virtual void IntStateGatherReactions(const unsigned int off_L, ChVectorDynamic<>& L) override;
    virtual void IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) override;
    virtual void IntLoadResidual_CqL(const unsigned int off_L,
                                     ChVectorDynamic<>& R,
                                     const ChVectorDynamic<>& L,
                                     const double c) override;
    virtual void IntLoadConstraint_C(const unsigned int off,
                                     ChVectorDynamic<>& Qc,
                                     const double c,
                                     const double c_vel, 
                                     bool do_clamp,
                                     double recovery_clamp) override;
    virtual void IntToDescriptor(const unsigned int off_v,
                                 const ChStateDelta& v,
                                 const ChVectorDynamic<>& R,
                                 const unsigned int off_L,
                                 const ChVectorDynamic<>& L,
                                 const ChVectorDynamic<>& Qc) override;
    virtual void IntFromDescriptor(const unsigned int off_v,
                                   ChStateDelta& v,
                                   const unsigned int off_L,
                                   ChVectorDynamic<>& L) override;

    virtual void InjectConstraints(ChSystemDescriptor& descriptor) override;
    virtual void LoadConstraintJacobians() override;

    virtual void ConstraintsBiReset() override;
    virtual void ConstraintsBiLoad_C(double factor = 1, double recovery_clamp = 0.1, bool do_clamp = false) override;
    virtual void ConstraintsFetch_react(double factor = 1) override;
};

CH_CLASS_VERSION(ChShaftsFreewheel, 0)

}  // end namespace chrono

#endif
