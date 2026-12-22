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
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverLS.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChLinkDistance)

// Compliance of a closed unilateral link with a direct solver, relative to its inverse effective mass.
// It keeps the system matrix regular when a closed link over-constrains the bodies, and it changes their motion by a
// negligible amount.
static const double closed_compliance = 1e-8;

ChLinkDistance::ChLinkDistance() : m_pos1(VNULL), m_pos2(VNULL), distance(0), curr_dist(0), m_linear(false), m_decision_time(std::numeric_limits<double>::lowest()) {
    SetMode(Mode::BILATERAL);
}

ChLinkDistance::ChLinkDistance(const ChLinkDistance& other) : ChLink(other) {
    SetMode(other.mode);
    m_body1 = other.m_body1;
    m_body2 = other.m_body2;
    system = other.system;
    if (other.m_body1 && other.m_body2)
        Cx.SetVariables(&other.m_body1->Variables(), &other.m_body2->Variables());
    m_pos1 = other.m_pos1;
    m_pos2 = other.m_pos2;
    distance = other.distance;
    curr_dist = other.curr_dist;
    m_stop = other.m_stop;
    m_linear = other.m_linear;
    m_decision_time = other.m_decision_time;
}

int ChLinkDistance::Initialize(std::shared_ptr<ChBodyFrame> body1,
                               std::shared_ptr<ChBodyFrame> body2,
                               bool pos_are_relative,
                               ChVector3d pos1,
                               ChVector3d pos2,
                               bool auto_distance,
                               double mdistance,
                               Mode new_mode) {
    SetMode(new_mode);

    m_body1 = body1.get();
    m_body2 = body2.get();
    Cx.SetVariables(&m_body1->Variables(), &m_body2->Variables());

    if (pos_are_relative) {
        m_pos1 = pos1;
        m_pos2 = pos2;
    } else {
        m_pos1 = m_body1->TransformPointParentToLocal(pos1);
        m_pos2 = m_body2->TransformPointParentToLocal(pos2);
    }

    ChVector3d delta_pos = m_body1->TransformPointLocalToParent(m_pos1) - m_body2->TransformPointLocalToParent(m_pos2);
    curr_dist = delta_pos.Length();

    if (auto_distance) {
        distance = curr_dist;
    } else {
        distance = mdistance;
    }

    C[0] = mode_sign * (curr_dist - distance);

    return true;
}

ChFramed ChLinkDistance::GetFrame1Rel() const {
    // unit vector from pos1 to pos2 in absolute coordinates
    ChVector3d dir_12_abs =
        Vnorm(m_body2->TransformPointLocalToParent(m_pos2) - m_body1->TransformPointLocalToParent(m_pos1));
    ChVector3d dir_12_loc1 = m_body1->TransformDirectionParentToLocal(dir_12_abs);
    ChMatrix33<> rel_matrix;
    rel_matrix.SetFromAxisX(dir_12_loc1, VECT_Y);

    ChQuaterniond Q_loc1 = rel_matrix.GetQuaternion();
    return ChFrame<>(m_pos1, Q_loc1);
}

ChFramed ChLinkDistance::GetFrame2Rel() const {
    // unit vector from pos2 to pos1 in absolute coordinates
    ChVector3d dir_21_abs =
        Vnorm(m_body1->TransformPointLocalToParent(m_pos1) - m_body2->TransformPointLocalToParent(m_pos2));
    ChVector3d dir_21_loc2 = m_body2->TransformDirectionParentToLocal(dir_21_abs);
    ChMatrix33<> rel_matrix;
    rel_matrix.SetFromAxisX(dir_21_loc2, VECT_Y);

    ChQuaterniond Q_loc2 = rel_matrix.GetQuaternion();
    return ChFrame<>(m_pos2, Q_loc2);
}

void ChLinkDistance::SetImposedDistance(const double mset) {
    // After a change, the next decision on a unilateral constraint ignores its previous state
    if (mset != distance)
        m_stop.restart = true;
    distance = mset;
}

void ChLinkDistance::SetMode(Mode new_mode) {
    if (new_mode != mode) {
        m_stop.restart = true;
        Cx.SetComplianceTerm(0);  // set for the unilateral modes only (see LoadConstraintJacobians)
        if (system)
            system->ForceUpdate();  // the constraint of an open link has no Jacobian
    }
    mode = new_mode;
    mode_sign = (mode == Mode::UNILATERAL_MAXDISTANCE ? -1.0 : +1.0);
    Cx.SetMode(mode == Mode::BILATERAL ? ChConstraint::Mode::LOCK : ChConstraint::Mode::UNILATERAL);
}

void ChLinkDistance::Setup() {
    ChLink::Setup();

    if (mode == Mode::BILATERAL)
        return;

    // Setup can be called again before the step (for example by DoAssembly): the decision is then made again, from the
    // current state and from the decision in the previous step
    const double time = system->GetChTime();
    const bool new_step = time != m_decision_time;
    m_decision_time = time;

    const bool was_open = IsOpen();
    m_linear = std::dynamic_pointer_cast<ChSolverLS>(system->GetSolver()) != nullptr;
    if (m_linear) {
        const ChVector3d delta_pos = m_body1->TransformPointLocalToParent(m_pos1) - m_body2->TransformPointLocalToParent(m_pos2);
        const ChVector3d delta_vel = m_body1->PointSpeedLocalToParent(m_pos1) - m_body2->PointSpeedLocalToParent(m_pos2);
        const double gap = mode_sign * (delta_pos.Length() - distance);
        const double gap_dt = mode_sign * Vdot(Vnorm(delta_pos), delta_vel);
        m_stop.Decide(new_step, gap, gap_dt, system->GetStep());
    } else {
        m_stop.closed = false;
    }

    // A change of state changes the constraint Jacobian: have the integrator set up the solver again
    if (IsOpen() != was_open)
        system->ForceUpdate();
}

void ChLinkDistance::Update(double time, UpdateFlags update_flags) {
    // Inherit time changes of parent class (ChLink), basically doing nothing :)
    ChLink::Update(time, update_flags);

    // compute jacobians
    ChVector3d delta_pos = m_body1->TransformPointLocalToParent(m_pos1) - m_body2->TransformPointLocalToParent(m_pos2);
    curr_dist = delta_pos.Length();
    ChVector3d dir_F1_F2_W = Vnorm(delta_pos);
    ChVector3d dir_F1_F2_B2 = m_body2->TransformDirectionParentToLocal(dir_F1_F2_W);
    ChVector3d dir_F1_F2_B1 = m_body1->TransformDirectionParentToLocal(dir_F1_F2_W);

    ChVector3d Cq_B1_pos = dir_F1_F2_W;
    ChVector3d Cq_B2_pos = -dir_F1_F2_W;

    ChVector3d Cq_B1_rot = -Vcross(dir_F1_F2_B1, m_pos1);
    ChVector3d Cq_B2_rot = Vcross(dir_F1_F2_B2, m_pos2);

    Cx.Get_Cq_a()(0) = mode_sign * Cq_B1_pos.x();
    Cx.Get_Cq_a()(1) = mode_sign * Cq_B1_pos.y();
    Cx.Get_Cq_a()(2) = mode_sign * Cq_B1_pos.z();
    Cx.Get_Cq_a()(3) = mode_sign * Cq_B1_rot.x();
    Cx.Get_Cq_a()(4) = mode_sign * Cq_B1_rot.y();
    Cx.Get_Cq_a()(5) = mode_sign * Cq_B1_rot.z();

    Cx.Get_Cq_b()(0) = mode_sign * Cq_B2_pos.x();
    Cx.Get_Cq_b()(1) = mode_sign * Cq_B2_pos.y();
    Cx.Get_Cq_b()(2) = mode_sign * Cq_B2_pos.z();
    Cx.Get_Cq_b()(3) = mode_sign * Cq_B2_rot.x();
    Cx.Get_Cq_b()(4) = mode_sign * Cq_B2_rot.y();
    Cx.Get_Cq_b()(5) = mode_sign * Cq_B2_rot.z();

    // An open constraint with a linear solver has no Jacobian (see LoadConstraintJacobians)
    if (IsOpen()) {
        Cx.Get_Cq_a().setZero();
        Cx.Get_Cq_b().setZero();
    }

    C[0] = mode_sign * (curr_dist - distance);

    //// TODO  C_dt? C_dtdt? (may be never used..)
}

//// STATE BOOKKEEPING FUNCTIONS

// The constraint and its Jacobian carry the sign of the mode (see Update), and so does the multiplier.
void ChLinkDistance::IntStateGatherReactions(const unsigned int off_L, ChVectorDynamic<>& L) {
    L(off_L) = -mode_sign * react_force.x();
}

void ChLinkDistance::IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) {
    m_stop.reaction = L(off_L);
    react_force.x() = -mode_sign * L(off_L);
    react_force.y() = 0;
    react_force.z() = 0;

    react_torque = VNULL;
}

void ChLinkDistance::IntLoadResidual_CqL(const unsigned int off_L,    ///< offset in L multipliers
                                         ChVectorDynamic<>& R,        ///< result: the R residual, R += c*Cq'*L
                                         const ChVectorDynamic<>& L,  ///< the L vector
                                         const double c               ///< a scaling factor
) {
    if (!IsActive())
        return;

    Cx.AddJacobianTransposedTimesScalarInto(R, L(off_L) * c);
}

void ChLinkDistance::IntLoadConstraint_C(const unsigned int off_L,  ///< offset in Qc residual
                                         ChVectorDynamic<>& Qc,     ///< result: the Qc residual, Qc += c*C
                                         const double c,            ///< a scaling factor
                                         const double c_vel,        ///< the scaling factor if the constraint is at speed level
                                         bool do_clamp,             ///< apply clamping to c*C?
                                         double recovery_clamp      ///< value for min/max clamping of c*C
) {
    if (!IsActive() || IsOpen())
        return;

    if (do_clamp)
        if (mode == Mode::BILATERAL)
            Qc(off_L) += std::min(std::max(c * C[0], -recovery_clamp), recovery_clamp);
        else
            Qc(off_L) += std::max(c * C[0], -recovery_clamp);
    else
        Qc(off_L) += c * C[0];
}

void ChLinkDistance::IntToDescriptor(const unsigned int off_v,
                                     const ChStateDelta& v,
                                     const ChVectorDynamic<>& R,
                                     const unsigned int off_L,
                                     const ChVectorDynamic<>& L,
                                     const ChVectorDynamic<>& Qc) {
    if (!IsActive())
        return;

    Cx.SetLagrangeMultiplier(L(off_L));

    Cx.SetRightHandSide(Qc(off_L));
}

void ChLinkDistance::IntFromDescriptor(const unsigned int off_v,
                                       ChStateDelta& v,
                                       const unsigned int off_L,
                                       ChVectorDynamic<>& L) {
    if (!IsActive())
        return;

    L(off_L) = Cx.GetLagrangeMultiplier();
}

// SOLVER INTERFACES

void ChLinkDistance::InjectConstraints(ChSystemDescriptor& descriptor) {
    if (!IsActive())
        return;

    descriptor.InsertConstraint(&Cx);
}

void ChLinkDistance::ConstraintsBiReset() {
    Cx.SetRightHandSide(0.);
}

void ChLinkDistance::ConstraintsBiLoad_C(double factor, double recovery_clamp, bool do_clamp) {
    if (!IsActive())
        return;

    if (do_clamp)
        Cx.SetRightHandSide(Cx.GetRightHandSide() + std::min(std::max(factor * C[0], -recovery_clamp), recovery_clamp));
    else
        Cx.SetRightHandSide(Cx.GetRightHandSide() + factor * C[0]);
}

void ChLinkDistance::LoadConstraintJacobians() {
    // The Jacobian of a closed constraint is already loaded when doing Update
    if (mode == Mode::BILATERAL)
        return;

    // With a linear solver, an open link has no Jacobian and a compliance so that its multiplier is zero: the number of
    // constraints, and the sparsity pattern of the system matrix, do not change. A closed link with a direct solver has
    // a small compliance (see closed_compliance).
    double compliance = 0;
    if (IsOpen()) {
        Cx.Get_Cq_a().setZero();
        Cx.Get_Cq_b().setZero();
        compliance = 1;
    } else if (m_linear && std::dynamic_pointer_cast<ChDirectSolverLS>(system->GetSolver())) {
        Cx.SetComplianceTerm(0);
        Cx.UpdateAuxiliary();
        compliance = closed_compliance * Cx.GetSchurComplement();
    }
    Cx.SetComplianceTerm(compliance);
}

void ChLinkDistance::ConstraintsFetch_react(double factor) {
    // From constraints to react vector:
    react_force.x() = -mode_sign * Cx.GetLagrangeMultiplier() * factor;
    react_force.y() = 0;
    react_force.z() = 0;

    react_torque = VNULL;
}

void ChLinkDistance::SaveInternalState(ChCheckpointWriter& writer) const {
    ChLink::SaveInternalState(writer);

    if (mode == Mode::BILATERAL)
        return;

    writer.Write(m_linear);
    writer.Write(m_decision_time);
    m_stop.Save(writer);
}

void ChLinkDistance::LoadInternalState(ChCheckpointReader& reader) {
    ChLink::LoadInternalState(reader);

    if (mode == Mode::BILATERAL)
        return;

    reader.Read(m_linear);
    reader.Read(m_decision_time);
    m_stop.Load(reader);
}

CH_ENUM_MAPPER_BEGIN(ChLinkDistance_Mode_mapper, ChLinkDistance::Mode)
CH_ENUM_VAL(BILATERAL)
CH_ENUM_VAL(UNILATERAL_MAXDISTANCE)
CH_ENUM_VAL(UNILATERAL_MINDISTANCE)
CH_ENUM_MAPPER_END(ChLinkDistance_Mode_mapper)

void ChLinkDistance::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChLinkDistance>();

    // serialize parent class
    ChLink::ArchiveOut(archive_out);

    // serialize all member data:
    archive_out << CHNVP(distance);
    archive_out << CHNVP(m_pos1);
    archive_out << CHNVP(m_pos2);
    archive_out << CHNVP(ChLinkDistance_Mode_mapper(mode), "ChLinkDistance__Mode");
}

/// Method to allow de serialization of transient data from archives.
void ChLinkDistance::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChLinkDistance>();

    // deserialize parent class
    ChLink::ArchiveIn(archive_in);

    // deserialize all member data:
    archive_in >> CHNVP(distance);
    archive_in >> CHNVP(m_pos1);
    archive_in >> CHNVP(m_pos2);

    Cx.SetVariables(&m_body1->Variables(), &m_body2->Variables());

    Mode mode_temp;
    archive_in >> CHNVP(ChLinkDistance_Mode_mapper(mode_temp), "ChLinkDistance__Mode");
    SetMode(mode_temp);
}

}  // namespace chrono
