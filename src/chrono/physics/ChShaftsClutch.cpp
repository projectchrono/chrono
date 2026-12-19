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

#include <limits>

#include "chrono/input_output/ChCheckpointBlock.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverLS.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChShaftsClutch)

// Compliance of a stuck clutch with a direct solver, relative to the sum of the inverse inertias of its shafts. It
// keeps the system matrix regular when stuck couplings over-constrain the shafts (for example a locked differential
// with both brakes of its axle), and it changes the motion of the shafts by a negligible amount.
static const double stuck_compliance = 1e-8;

// Sum of the inverse inertias of the active shafts
static double InverseInertia(const ChShaft* shaft_1, const ChShaft* shaft_2) {
    double w = 0;
    if (shaft_1->IsActive())
        w += 1 / shaft_1->GetInertia();
    if (shaft_2->IsActive())
        w += 1 / shaft_2->GetInertia();
    return w;
}

ChShaftsClutch::ChShaftsClutch()
    : active(true),
      maxT(1),
      minT(-1),
      modulation(1),
      torque_react(0),
      m_linear(false),
      m_slipping(false),
      m_slip_direction(1),
      m_stuck_twice(false),
      m_stuck_react(0),
      m_stick_angle(0),
      m_decision_time(std::numeric_limits<double>::lowest()),
      m_decision_slip(0) {}

ChShaftsClutch::ChShaftsClutch(const ChShaftsClutch& other) : ChShaftsCouple(other), active(true) {
    maxT = other.maxT;
    minT = other.minT;
    modulation = other.modulation;
    torque_react = other.torque_react;
    m_linear = other.m_linear;
    m_slipping = other.m_slipping;
    m_slip_direction = other.m_slip_direction;
    m_stuck_twice = other.m_stuck_twice;
    m_stuck_react = other.m_stuck_react;
    m_stick_angle = other.m_stick_angle;
    m_decision_time = other.m_decision_time;
    m_decision_slip = other.m_decision_slip;
}

bool ChShaftsClutch::Initialize(std::shared_ptr<ChShaft> shaft_1, std::shared_ptr<ChShaft> shaft_2) {
    // parent class initialization
    if (!ChShaftsCouple::Initialize(shaft_1, shaft_2))
        return false;

    constraint.SetVariables(&shaft_1->Variables(), &shaft_2->Variables());

    SetSystem(shaft1->GetSystem());

    return true;
}

void ChShaftsClutch::Setup() {
    ChShaftsCouple::Setup();

    // Decide once per step, at its start: Setup can be called again before the step (for example by DoAssembly)
    const double time = system->GetChTime();
    if (time == m_decision_time)
        return;
    const double interval = time - m_decision_time;  // duration of the last step
    m_decision_time = time;

    const double slip = GetRelativePosDt();
    const double last_slip = m_decision_slip;
    m_decision_slip = slip;

    // The VI solvers bound the reaction within the step; the linear solvers solve equalities only
    const bool was_slipping = IsSlipping();
    const bool was_linear = m_linear;
    m_linear = active && std::dynamic_pointer_cast<ChSolverLS>(system->GetSolver());
    if (!m_linear) {
        m_slipping = false;
        m_stuck_twice = false;
        if (was_slipping)
            system->ForceUpdate();  // the constraint gets its Jacobian back (see the end of this function)
        return;
    }

    const double low = minT * modulation;
    const double high = maxT * modulation;
    if (low == 0 && high == 0) {
        // Released: no torque, whatever the slip
        m_slipping = true;
        m_slip_direction = slip < 0 ? -1 : 1;
    } else if (!was_linear) {
        // First decision, with no reaction yet: slip if the shafts turn at different speeds
        m_slipping = slip != 0;
        m_slip_direction = slip < 0 ? -1 : 1;
    } else if (!m_slipping) {
        // Stuck in the last step: slip if the mean reaction of the last two steps exceeded a limit. Neither the reaction
        // of one step nor its sign in two steps is enough: the reaction of a stuck clutch can alternate beyond both
        // limits, for a few steps after the clutch sticks (with HHT), or while the parts it holds oscillate.
        if (m_stuck_twice) {
            const double mean = 0.5 * (torque_react + m_stuck_react);
            if (mean > high || mean < low) {
                m_slipping = true;
                m_slip_direction = mean > high ? -1 : 1;  // above the upper limit, shaft 1 falls behind shaft 2
            }
        }
    } else if (slip * m_slip_direction <= 0) {
        // Slipping in the last step, and the slip stopped or reversed: stick again if the clutch can hold the shafts.
        // The torque that holds them is estimated from the change of the slip speed in the last step, in which the
        // clutch transmitted torque_react, and from the inertias of the two shafts. If other torques reversed the slip,
        // this estimate exceeds a limit, and the clutch slips on against the new slip.
        const double inv_inertia = InverseInertia(shaft1, shaft2);
        double hold = torque_react;
        if (inv_inertia > 0 && interval > 0)
            hold -= (slip - last_slip) / (interval * inv_inertia);
        if (hold >= low && hold <= high)
            m_slipping = false;
        else
            m_slip_direction = slip < 0 ? -1 : 1;
    }

    if (m_slipping) {
        torque_react = m_slip_direction > 0 ? low : high;  // the limit torque on shaft 1, against the slip
        m_stuck_twice = false;
    } else if (was_slipping || !was_linear) {
        // Stuck from this step on: hold the current relative rotation
        m_stick_angle = GetRelativePos();
        m_stuck_twice = false;
    } else {
        // Stuck in the last step and in this one: keep the reaction of the last step for the next decision
        m_stuck_twice = true;
        m_stuck_react = torque_react;
    }

    // A change of state changes the constraint Jacobian: have the integrator set up the solver again
    if (m_slipping != was_slipping)
        system->ForceUpdate();
}

void ChShaftsClutch::Update(double time, UpdateFlags update_flags) {
    // Inherit time changes of parent class
    ChShaftsCouple::Update(time, update_flags);

    // update class data
    // ...
}

void ChShaftsClutch::SetTorqueLimit(double ml, double mu) {
    minT = ml;
    maxT = mu;
}

// A slipping clutch (linear solvers) keeps its constraint row, but the row is decoupled from the shafts and its
// multiplier is zero; its torque is the limit torque, applied as a load.
void ChShaftsClutch::IntStateGatherReactions(const unsigned int off_L, ChVectorDynamic<>& L) {
    L(off_L) = IsSlipping() ? 0 : torque_react;
}

void ChShaftsClutch::IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) {
    if (!IsSlipping())
        torque_react = L(off_L);
}

void ChShaftsClutch::IntLoadResidual_CqL(const unsigned int off_L,    // offset in L multipliers
                                         ChVectorDynamic<>& R,        // result: the R residual, R += c*Cq'*L
                                         const ChVectorDynamic<>& L,  // the L vector
                                         const double c               // a scaling factor
) {
    if (!active || IsSlipping())
        return;

    constraint.AddJacobianTransposedTimesScalarInto(R, L(off_L) * c);
}

void ChShaftsClutch::IntLoadConstraint_C(const unsigned int off_L,  // offset in Qc residual
                                         ChVectorDynamic<>& Qc,     // result: the Qc residual, Qc += c*C
                                         const double c,            // a scaling factor
                                         const double c_vel,        // the scaling factor if the constraint is at speed level
                                         bool do_clamp,             // apply clamping to c*C?
                                         double recovery_clamp      // value for min/max clamping of c*C
) {
    if (!active)
        return;

    // Stuck with a linear solver: the relative rotation is held. Otherwise, no position condition: the VI solvers bound
    // the reaction of a velocity-level constraint, and a slipping clutch has none.
    double res = m_linear && !m_slipping ? GetRelativePos() - m_stick_angle : 0;

    double cnstr_violation = c * res;

    if (do_clamp) {
        cnstr_violation = std::min(std::max(cnstr_violation, -recovery_clamp), recovery_clamp);
    }

    Qc(off_L) += cnstr_violation;
}

void ChShaftsClutch::IntLoadResidual_F(const unsigned int off, ChVectorDynamic<>& R, const double c) {
    if (!active)
        return;

    if (m_linear) {
        // A slipping clutch transmits the limit torque
        if (m_slipping) {
            if (shaft1->IsActive())
                R(shaft1->GetOffset_w()) += torque_react * c;
            if (shaft2->IsActive())
                R(shaft2->GetOffset_w()) -= torque_react * c;
        }
        return;
    }

    double dt = system->GetStep();  //// TODO: check this if ever using variable-step integrators
    constraint.SetBoxedMinMax(dt * minT * modulation, dt * maxT * modulation);
}

void ChShaftsClutch::IntToDescriptor(const unsigned int off_v,  // offset in v, R
                                     const ChStateDelta& v,
                                     const ChVectorDynamic<>& R,
                                     const unsigned int off_L,  // offset in L, Qc
                                     const ChVectorDynamic<>& L,
                                     const ChVectorDynamic<>& Qc) {
    if (!active)
        return;

    constraint.SetLagrangeMultiplier(L(off_L));
    constraint.SetRightHandSide(Qc(off_L));
}

void ChShaftsClutch::IntFromDescriptor(const unsigned int off_v,  // offset in v
                                       ChStateDelta& v,
                                       const unsigned int off_L,  // offset in L
                                       ChVectorDynamic<>& L) {
    if (!active)
        return;

    L(off_L) = constraint.GetLagrangeMultiplier();
}

void ChShaftsClutch::InjectConstraints(ChSystemDescriptor& descriptor) {
    if (!active)
        return;

    descriptor.InsertConstraint(&constraint);
}

void ChShaftsClutch::ConstraintsBiReset() {
    constraint.SetRightHandSide(0.);
}

void ChShaftsClutch::ConstraintsBiLoad_C(double factor, double recovery_clamp, bool do_clamp) {
    if (!active)
        return;

    double res = 0;  // no residual

    constraint.SetRightHandSide(constraint.GetRightHandSide() + factor * res);
}

void ChShaftsClutch::ConstraintsBiLoad_Ct(double factor) {
    // nothing
}

void ChShaftsClutch::ConstraintsFbLoadForces(double factor) {
    // no forces

    // compute jacobians
    double m_dt = factor;

    constraint.SetBoxedMinMax(m_dt * minT * modulation, m_dt * maxT * modulation);
}

void ChShaftsClutch::LoadConstraintJacobians() {
    // A slipping clutch (linear solvers): no Jacobian, and a compliance so that the multiplier is zero. The number of
    // constraints, and the sparsity pattern of the system matrix, do not change. A stuck clutch with a direct solver: a
    // small compliance (see stuck_compliance).
    const bool slipping = IsSlipping();
    const bool direct = m_linear && std::dynamic_pointer_cast<ChDirectSolverLS>(system->GetSolver());
    constraint.Get_Cq_a()(0) = slipping ? 0.0 : 1.0;
    constraint.Get_Cq_b()(0) = slipping ? 0.0 : -1.0;
    constraint.SetComplianceTerm(slipping ? 1.0 : (direct ? stuck_compliance * InverseInertia(shaft1, shaft2) : 0.0));
}

void ChShaftsClutch::ConstraintsFetch_react(double factor) {
    // From constraints to react vector:
    torque_react = constraint.GetLagrangeMultiplier() * factor;
}

void ChShaftsClutch::SaveInternalState(ChCheckpointWriter& writer) const {
    ChShaftsCouple::SaveInternalState(writer);

    writer.Write(torque_react);
    writer.Write(m_linear);
    writer.Write(m_slipping);
    writer.Write(m_slip_direction);
    writer.Write(m_stuck_twice);
    writer.Write(m_stuck_react);
    writer.Write(m_stick_angle);
    writer.Write(m_decision_time);
    writer.Write(m_decision_slip);
}

void ChShaftsClutch::LoadInternalState(ChCheckpointReader& reader) {
    ChShaftsCouple::LoadInternalState(reader);

    reader.Read(torque_react);
    reader.Read(m_linear);
    reader.Read(m_slipping);
    reader.Read(m_slip_direction);
    reader.Read(m_stuck_twice);
    reader.Read(m_stuck_react);
    reader.Read(m_stick_angle);
    reader.Read(m_decision_time);
    reader.Read(m_decision_slip);
}

void ChShaftsClutch::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChShaftsClutch>();

    // serialize parent class
    ChShaftsCouple::ArchiveOut(archive_out);

    // serialize all member data:
    archive_out << CHNVP(maxT);
    archive_out << CHNVP(minT);
    archive_out << CHNVP(modulation);
}

void ChShaftsClutch::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChShaftsClutch>();

    // deserialize parent class:
    ChShaftsCouple::ArchiveIn(archive_in);

    // deserialize all member data:
    archive_in >> CHNVP(maxT);
    archive_in >> CHNVP(minT);
    archive_in >> CHNVP(modulation);
    constraint.SetVariables(&shaft1->Variables(), &shaft2->Variables());
}

}  // end namespace chrono
