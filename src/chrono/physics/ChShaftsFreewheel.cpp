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

#include <algorithm>
#include <cmath>
#include <limits>

#include "chrono/input_output/ChCheckpointBlock.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsFreewheel.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverLS.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChShaftsFreewheel)

// Compliance of an engaged freewheel with a direct solver, relative to the sum of the inverse inertias of its shafts.
// It keeps the system matrix regular when engaged couplings over-constrain the shafts (for example a freewheel and a
// stuck clutch that hold the same shaft), and it changes the motion of the shafts by a negligible amount.
static const double engaged_compliance = 1e-8;

// Sum of the inverse inertias of the active shafts
static double InverseInertia(const ChShaft* shaft_1, const ChShaft* shaft_2) {
    double w = 0;
    if (shaft_1->IsActive())
        w += 1 / shaft_1->GetInertia();
    if (shaft_2->IsActive())
        w += 1 / shaft_2->GetInertia();
    return w;
}

ChShaftsFreewheel::ChShaftsFreewheel()
    : step(CH_2PI / 24.0),
      alpha_max(0),
      torque_react(0),
      jamming_mode(false),
      phase(0),
      free_forward(true),
      m_alpha_max_set(false),
      m_linear(false),
      m_engaged(false),
      m_pulled(false),
      m_hold(0),
      m_decision_time(std::numeric_limits<double>::lowest()) {
    SetBounds();
}

ChShaftsFreewheel::ChShaftsFreewheel(const ChShaftsFreewheel& other) : ChShaftsCouple(other) {
    step = other.step;
    alpha_max = other.alpha_max;
    torque_react = other.torque_react;
    jamming_mode = other.jamming_mode;
    phase = other.phase;
    free_forward = other.free_forward;
    m_alpha_max_set = other.m_alpha_max_set;
    m_linear = other.m_linear;
    m_engaged = other.m_engaged;
    m_pulled = other.m_pulled;
    m_hold = other.m_hold;
    m_decision_time = other.m_decision_time;
    SetBounds();
}

void ChShaftsFreewheel::SetRatchetingModeStep(double mt) {
    step = mt;
    jamming_mode = false;
}

void ChShaftsFreewheel::SetRatchetingModeTeeth(int n_teeth) {
    step = (CH_2PI) / n_teeth;
    jamming_mode = false;
}

void ChShaftsFreewheel::SetJammingMode() {
    jamming_mode = true;
    step = 0;
}

void ChShaftsFreewheel::SetFreeForward() {
    free_forward = true;
    SetBounds();
}

void ChShaftsFreewheel::SetFreeBackward() {
    free_forward = false;
    SetBounds();
}

void ChShaftsFreewheel::SetBounds() {
    constraint.SetBoxedMinMax(free_forward ? 0 : -1e20, free_forward ? 1e20 : 0);
}

bool ChShaftsFreewheel::Initialize(std::shared_ptr<ChShaft> shaft_1, std::shared_ptr<ChShaft> shaft_2) {
    // Parent initialization
    if (!ChShaftsCouple::Initialize(shaft_1, shaft_2))
        return false;

    constraint.SetVariables(&shaft_1->Variables(), &shaft_2->Variables());
    SetBounds();

    // The ratchet starts from the relative rotation of the shafts when the simulation starts
    m_alpha_max_set = false;

    SetSystem(shaft1->GetSystem());
    return true;
}

double ChShaftsFreewheel::GetLastTooth(double rotation_max) const {
    return free_forward ? phase + step * std::floor((rotation_max - phase) / step) : phase - step * std::floor((phase - rotation_max) / step);
}

double ChShaftsFreewheel::GetMaxReachedRelativeRotation() const {
    // alpha_max is the record at the start of the step; the current relative rotation may go beyond it
    if (!shaft1 || !shaft2)
        return alpha_max;
    const double relrot = GetRelativePos();
    if (!m_alpha_max_set)
        return relrot;
    return free_forward ? std::max(alpha_max, relrot) : std::min(alpha_max, relrot);
}

double ChShaftsFreewheel::GetCurrentTeethVane() const {
    if (jamming_mode)
        return 0;
    const double rotation_max = GetMaxReachedRelativeRotation();
    return free_forward ? std::floor((rotation_max - phase) / step) : -std::floor((phase - rotation_max) / step);
}

double ChShaftsFreewheel::GetConstraintViolation() const {
    if (jamming_mode || !shaft1 || !shaft2)
        return 0;
    const double res = GetRelativePos() - GetLastTooth(GetMaxReachedRelativeRotation());
    return free_forward ? std::min(res, 0.0) : std::max(res, 0.0);
}

void ChShaftsFreewheel::Setup() {
    ChShaftsCouple::Setup();

    // The ratchet record, from the state at the start of the step (not from the Newton iterates within the step). It
    // starts from the relative rotation of the shafts when the simulation starts.
    const double relrot = GetRelativePos();
    if (!m_alpha_max_set) {
        alpha_max = relrot;
        m_alpha_max_set = true;
    } else {
        alpha_max = free_forward ? std::max(alpha_max, relrot) : std::min(alpha_max, relrot);
    }

    // Decide once per step, at its start: Setup can be called again before the step (for example by DoAssembly)
    const double time = system->GetChTime();
    if (time == m_decision_time)
        return;
    m_decision_time = time;

    // The VI solvers bound the reaction within the step; the linear solvers solve equalities only
    const bool was_free = IsFree();
    const bool was_linear = m_linear;
    m_linear = std::dynamic_pointer_cast<ChSolverLS>(system->GetSolver()) != nullptr;
    if (!m_linear) {
        m_engaged = false;
        m_pulled = false;
        if (was_free)
            system->ForceUpdate();  // the constraint gets its Jacobian back (see the end of this function)
        return;
    }

    // Free direction of shaft 1 relative to shaft 2, and the relative rotation held if the freewheel engages now: the
    // last tooth passed, or the current relative rotation in jamming mode
    const double dir = free_forward ? 1 : -1;
    const double hold = jamming_mode ? relrot : GetLastTooth(alpha_max);
    if (!was_linear || !m_engaged) {
        // First decision, or free in the last step: engage if the backlash closes within the step at the current
        // relative speed (in jamming mode, if shaft 1 stopped turning in its free direction)
        const double backlash = dir * (relrot - hold);
        const double closing = -dir * GetRelativePosDt() * system->GetStep();
        m_engaged = backlash <= closing;
        m_pulled = false;
        if (m_engaged)
            m_hold = hold;
    } else {
        // Engaged in the last step: release if the reaction pulled in the last two steps. One step is not enough:
        // after the freewheel engages, its reaction can alternate in sign for a few steps (with HHT).
        const bool pulled = dir * torque_react < 0;
        if (pulled && m_pulled)
            m_engaged = false;
        m_pulled = pulled;
    }

    if (!m_engaged) {
        torque_react = 0;
        m_pulled = false;
    }

    // A change of state changes the constraint Jacobian: have the integrator set up the solver again
    if (IsFree() != was_free)
        system->ForceUpdate();
}

// A free freewheel (linear solvers) keeps its constraint row, but the row is decoupled from the shafts and its
// multiplier is zero.
void ChShaftsFreewheel::IntStateGatherReactions(const unsigned int off_L, ChVectorDynamic<>& L) {
    L(off_L) = torque_react;
}

void ChShaftsFreewheel::IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) {
    torque_react = IsFree() ? 0 : L(off_L);
}

void ChShaftsFreewheel::IntLoadResidual_CqL(const unsigned int off_L,    // offset in L multipliers
                                            ChVectorDynamic<>& R,        // result: the R residual, R += c*Cq'*L
                                            const ChVectorDynamic<>& L,  // the L vector
                                            const double c               // a scaling factor
) {
    if (IsFree())
        return;

    constraint.AddJacobianTransposedTimesScalarInto(R, L(off_L) * c);
}

void ChShaftsFreewheel::IntLoadConstraint_C(const unsigned int off_L,  // offset in Qc residual
                                            ChVectorDynamic<>& Qc,     // result: the Qc residual, Qc += c*C
                                            const double c,            // a scaling factor
                                            const double c_vel,        // the scaling factor if the constraint is at speed level
                                            bool do_clamp,             // apply clamping to c*C?
                                            double recovery_clamp      // value for min/max clamping of c*C
) {
    // With a linear solver, an engaged freewheel holds the relative rotation, and a free one has no condition. With a
    // VI solver, the relative rotation is kept from going back past the last tooth passed (ratcheting mode), and there
    // is no position condition in jamming mode, where the VI solvers bound the reaction of a velocity-level constraint.
    double res;
    if (m_linear)
        res = m_engaged ? GetRelativePos() - m_hold : 0;
    else
        res = jamming_mode ? 0 : GetRelativePos() - GetLastTooth(alpha_max);

    double cnstr_violation = c * res;

    if (do_clamp) {
        if (this->free_forward)
            cnstr_violation = std::max(cnstr_violation, -recovery_clamp);
        else
            cnstr_violation = std::min(cnstr_violation, recovery_clamp);
    }

    Qc(off_L) += cnstr_violation;
}

void ChShaftsFreewheel::IntToDescriptor(const unsigned int off_v,  // offset in v, R
                                        const ChStateDelta& v,
                                        const ChVectorDynamic<>& R,
                                        const unsigned int off_L,  // offset in L, Qc
                                        const ChVectorDynamic<>& L,
                                        const ChVectorDynamic<>& Qc) {
    constraint.SetLagrangeMultiplier(L(off_L));

    constraint.SetRightHandSide(Qc(off_L));
}

void ChShaftsFreewheel::IntFromDescriptor(const unsigned int off_v,  // offset in v
                                          ChStateDelta& v,
                                          const unsigned int off_L,  // offset in L
                                          ChVectorDynamic<>& L) {
    L(off_L) = constraint.GetLagrangeMultiplier();
}

void ChShaftsFreewheel::InjectConstraints(ChSystemDescriptor& descriptor) {
    // if (!IsActive())
    //	return;

    descriptor.InsertConstraint(&constraint);
}

void ChShaftsFreewheel::ConstraintsBiReset() {
    constraint.SetRightHandSide(0.);
}

void ChShaftsFreewheel::ConstraintsBiLoad_C(double factor, double recovery_clamp, bool do_clamp) {
    // if (!IsActive())
    //	return;

    double res = 0;  // no residual

    constraint.SetRightHandSide(constraint.GetRightHandSide() + factor * res);
}

void ChShaftsFreewheel::LoadConstraintJacobians() {
    // A free freewheel (linear solvers): no Jacobian, and a compliance so that the multiplier is zero. The number of
    // constraints, and the sparsity pattern of the system matrix, do not change. An engaged freewheel with a direct
    // solver: a small compliance (see engaged_compliance).
    const bool free = IsFree();
    const bool direct = m_linear && std::dynamic_pointer_cast<ChDirectSolverLS>(system->GetSolver());
    constraint.Get_Cq_a()(0) = free ? 0.0 : 1.0;
    constraint.Get_Cq_b()(0) = free ? 0.0 : -1.0;
    constraint.SetComplianceTerm(free ? 1.0 : (direct ? engaged_compliance * InverseInertia(shaft1, shaft2) : 0.0));
}

void ChShaftsFreewheel::ConstraintsFetch_react(double factor) {
    // From constraints to react vector:
    torque_react = constraint.GetLagrangeMultiplier() * factor;
}

void ChShaftsFreewheel::SaveInternalState(ChCheckpointWriter& writer) const {
    ChShaftsCouple::SaveInternalState(writer);

    writer.Write(alpha_max);
    writer.Write(m_alpha_max_set);
    writer.Write(torque_react);
    writer.Write(m_linear);
    writer.Write(m_engaged);
    writer.Write(m_pulled);
    writer.Write(m_hold);
    writer.Write(m_decision_time);
}

void ChShaftsFreewheel::LoadInternalState(ChCheckpointReader& reader) {
    ChShaftsCouple::LoadInternalState(reader);

    reader.Read(alpha_max);
    reader.Read(m_alpha_max_set);
    reader.Read(torque_react);
    reader.Read(m_linear);
    reader.Read(m_engaged);
    reader.Read(m_pulled);
    reader.Read(m_hold);
    reader.Read(m_decision_time);
}

void ChShaftsFreewheel::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChShaftsFreewheel>();

    // serialize parent class
    ChShaftsCouple::ArchiveOut(archive_out);

    // serialize all member data:
    archive_out << CHNVP(step);
    archive_out << CHNVP(jamming_mode);
    archive_out << CHNVP(phase);
    archive_out << CHNVP(alpha_max);
    archive_out << CHNVP(free_forward);
}

void ChShaftsFreewheel::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChShaftsFreewheel>();

    // deserialize parent class:
    ChShaftsCouple::ArchiveIn(archive_in);

    // deserialize all member data:
    archive_in >> CHNVP(step);
    archive_in >> CHNVP(jamming_mode);
    archive_in >> CHNVP(phase);
    archive_in >> CHNVP(alpha_max);
    archive_in >> CHNVP(free_forward);
    constraint.SetVariables(&shaft1->Variables(), &shaft2->Variables());
    SetBounds();
}

}  // end namespace chrono
