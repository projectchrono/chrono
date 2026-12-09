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

#include <cmath>

#include "chrono/utils/ChUtils.h"
#include "chrono/physics/ChActuator.h"

namespace chrono {

ChActuator::ChActuator() : is_attached(false), m_body1(nullptr), m_body2(nullptr), calculate_consistent_IC(false) {}

double ChActuator::GetInput(double t) const {
    if (!ref_fun)
        return 0;
    return ChClamp(ref_fun->GetVal(t), -1.0, +1.0);
}

void ChActuator::SetupInitial() {
    // Size the internal states and allocate their solver variables
    ChExternalDynamicsODE::SetupInitial();

    // If used, set up the coupling KRM block over the variables of the two connected bodies
    if (is_attached && EnableCouplingKRM()) {
        std::vector<ChVariables*> vars;
        vars.push_back(&m_body1->Variables());
        vars.push_back(&m_body2->Variables());
        m_KRM_coupling.SetVariables(vars);
    }
}

void ChActuator::IntLoadResidual_F(const unsigned int off, ChVectorDynamic<>& R, const double c) {
    if (!IsActive())
        return;

    // Load dynamics of the actuator (if any)
    ChExternalDynamicsODE::IntLoadResidual_F(off, R, c);

    if (is_attached) {
        // Add forces to connected bodies (calculated in Update)
        if (m_body1->Variables().IsActive()) {
            R.segment(m_body1->Variables().GetOffset() + 0, 3) += c * m_Qforce.segment(0, 3);
            R.segment(m_body1->Variables().GetOffset() + 3, 3) += c * m_Qforce.segment(3, 3);
        }
        if (m_body2->Variables().IsActive()) {
            R.segment(m_body2->Variables().GetOffset() + 0, 3) += c * m_Qforce.segment(6, 3);
            R.segment(m_body2->Variables().GetOffset() + 3, 3) += c * m_Qforce.segment(9, 3);
        }
    }
}

void ChActuator::InjectKRMMatrices(ChSystemDescriptor& descriptor) {
    // Insert the optional coupling KRM block (if used)
    if (m_KRM_coupling.GetNumVariables() > 0)
        descriptor.InsertKRMBlock(&m_KRM_coupling);

    // Let the base class insert its own KRM block for actuator dynamics (if any)
    ChExternalDynamicsODE::InjectKRMMatrices(descriptor);
}

void ChActuator::LoadKRMMatrices(double Kfactor, double Rfactor, double Mfactor) {
    // Let derived classes load the coupling KRM block (if used)
    if (m_KRM_coupling.GetNumVariables() > 0)
        ComputeCouplingKRM(m_KRM_coupling.GetMatrix(), Kfactor, Rfactor, Mfactor);

    // Let the base class load its own KRM block for actuator dynamics (if any)
    ChExternalDynamicsODE::LoadKRMMatrices(Kfactor, Rfactor, Mfactor);
}

// -----------------------------------------------------------------------------

ChLinearActuator::ChLinearActuator()
    : ChActuator(),
      s_0(0),
      s(0),
      sd(0),
      F0(0),
      m_quad_accel(0),
      m_carrier1(chrono_types::make_shared<VisualCarrier>()),
      m_carrier2(chrono_types::make_shared<VisualCarrier>()),
      m_carrier_dir(0, 0, 1),
      m_carrier_dir_set(false) {
    m_length_jac.setZero();
}

void ChLinearActuator::SetActuatorInitialLength(double len) {
    s_0 = len;
    s = len;
    sd = 0;
}

void ChLinearActuator::SetActuatorLength(double len, double vel) {
    // Do nothing if attached to bodies
    if (is_attached)
        return;

    s = len;
    sd = vel;
}

void ChLinearActuator::SetInitialLoad(double initial_load) {
    calculate_consistent_IC = true;
    F0 = initial_load;
}

void ChLinearActuator::Connect(std::shared_ptr<ChBody> body1, std::shared_ptr<ChBody> body2, bool local, ChVector3d loc1, ChVector3d loc2) {
    is_attached = true;

    // Cache connected bodies and body local connection points
    m_body1 = body1.get();
    m_body2 = body2.get();

    if (local) {
        m_loc1 = loc1;
        m_loc2 = loc2;
    } else {
        m_loc1 = body1->TransformPointParentToLocal(loc1);
        m_loc2 = body2->TransformPointParentToLocal(loc2);
    }

    // Resize temporary vector of generalized body forces
    m_Qforce.resize(12);

    // Initialize the actuator length and its rate from the current body states
    UpdateKinematics();
    s_0 = s;

    // Unless set by the user, the reference direction of the visual carriers is the axis of body 1 most nearly
    // perpendicular to the actuator
    if (!m_carrier_dir_set) {
        ChVector3d axis = m_body1->TransformDirectionParentToLocal(m_aloc2 - m_aloc1);
        int i = 0;
        for (int j = 1; j < 3; j++) {
            if (std::abs(axis[j]) < std::abs(axis[i]))
                i = j;
        }
        m_carrier_dir = VNULL;
        m_carrier_dir[i] = 1;
    }
    UpdateVisualCarriers(GetChTime(), UpdateFlags::NONE);
}

void ChLinearActuator::SetVisualCarrierDirection(const ChVector3d& dir) {
    m_carrier_dir = dir;
    m_carrier_dir_set = true;
    UpdateVisualCarriers(GetChTime(), UpdateFlags::NONE);
}

void ChLinearActuator::UpdateVisualCarriers(double time, UpdateFlags update_flags) {
    if (is_attached) {
        // X axis from end point 1 toward end point 2, Z axis along the component of the reference direction
        // perpendicular to it
        ChVector3d axis = m_aloc2 - m_aloc1;
        ChVector3d ref = m_body1->TransformDirectionLocalToParent(m_carrier_dir);
        ChMatrix33<> rot;
        rot.SetFromAxisX(axis, Vcross(ref, axis));
        m_carrier1->m_frame = ChFrame<>(m_aloc1, rot);
        m_carrier2->m_frame = ChFrame<>(m_aloc2, rot);
    } else {
        m_carrier1->m_frame = ChFrame<>();
        m_carrier2->m_frame = ChFrame<>(ChVector3d(s, 0, 0), QUNIT);
    }

    // Update the visual models of the carriers (if requested)
    m_carrier1->Update(time, update_flags);
    m_carrier2->Update(time, update_flags);
}

void ChLinearActuator::UpdateKinematics() {
    m_aloc1 = m_body1->TransformPointLocalToParent(m_loc1);
    m_aloc2 = m_body2->TransformPointLocalToParent(m_loc2);
    ChVector3d avel1 = m_body1->PointSpeedLocalToParent(m_loc1);
    ChVector3d avel2 = m_body2->PointSpeedLocalToParent(m_loc2);

    // Actuator length and its rate of change
    ChVector3d d = m_aloc1 - m_aloc2;  // from point 2 to point 1
    ChVector3d d_dt = avel1 - avel2;   // rate of change of d
    s = d.Length();
    ChVector3d dir = d / s;
    sd = Vdot(dir, d_dt);

    // Jacobian of the length rate with respect to the body velocities (sd = J * v), where the velocities of each body
    // are the linear velocity of its center of mass (absolute frame) and its angular velocity (local frame).
    // J also gives the generalized forces on the two bodies for a unit actuator force.
    ChVector3d r1 = m_aloc1 - m_body1->GetPos();
    ChVector3d r2 = m_aloc2 - m_body2->GetPos();
    m_length_jac.segment(0, 3) = dir.eigen();
    m_length_jac.segment(3, 3) = m_body1->TransformDirectionParentToLocal(Vcross(r1, dir)).eigen();
    m_length_jac.segment(6, 3) = -dir.eigen();
    m_length_jac.segment(9, 3) = -m_body2->TransformDirectionParentToLocal(Vcross(r2, dir)).eigen();

    // Part of the length acceleration that depends on velocities only (sdd = J * a + quad_accel)
    ChVector3d w1 = m_body1->GetAngVelParent();
    ChVector3d w2 = m_body2->GetAngVelParent();
    m_quad_accel = Vdot(dir, Vcross(w1, Vcross(w1, r1)) - Vcross(w2, Vcross(w2, r2))) + (d_dt.Length2() - sd * sd) / s;
}

double ChLinearActuator::GetActuatorAcceleration() const {
    if (!is_attached)
        return 0;

    ChVectorN<double, 12> acc;
    acc.segment(0, 3) = m_body1->GetPosDt2().eigen();
    acc.segment(3, 3) = m_body1->GetAngAccLocal().eigen();
    acc.segment(6, 3) = m_body2->GetPosDt2().eigen();
    acc.segment(9, 3) = m_body2->GetAngAccLocal().eigen();

    return m_length_jac.dot(acc) + m_quad_accel;
}

void ChLinearActuator::Update(double time, UpdateFlags update_flags) {
    // If the actuator is attached to bodies, update its length and rate from the body states.
    // This must precede the update of the actuator dynamics, which may depend on them.
    if (is_attached)
        UpdateKinematics();

    // Update the dynamics of this actuator (if any)
    ChExternalDynamicsODE::Update(time, update_flags);

    // If the actuator is attached to bodies, apply the generated force to the two bodies.
    // The inertia force of a reflected mass enters through the mass matrix, except for its quadratic velocity term.
    if (is_attached) {
        double force = GetActuatorForce(time) - GetReflectedMass() * m_quad_accel;
        m_Qforce = force * m_length_jac;
    }

    // Move the visual carriers with the actuator
    UpdateVisualCarriers(time, update_flags);
}

void ChLinearActuator::ComputeCouplingKRM(ChMatrixRef H, double Kfactor, double Rfactor, double Mfactor) {
    // Mass matrix of the reflected mass, m * J^T * J.
    // The stiffness and damping terms of its quadratic velocity force are small compared to the mass term and omitted.
    H.noalias() = (Mfactor * GetReflectedMass()) * (m_length_jac * m_length_jac.transpose());
}

void ChLinearActuator::IntLoadResidual_Mv(const unsigned int off, ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) {
    if (!IsActive())
        return;

    // Internal actuator states (unit mass)
    ChExternalDynamicsODE::IntLoadResidual_Mv(off, R, w, c);

    // Reflected mass, with mass matrix m * J^T * J
    double mass = GetReflectedMass();
    if (!is_attached || mass == 0)
        return;

    ChBody* bodies[2] = {m_body1, m_body2};

    double Jw = 0;
    for (int i = 0; i < 2; i++) {
        if (bodies[i]->Variables().IsActive())
            Jw += m_length_jac.segment(6 * i, 6).dot(w.segment(bodies[i]->Variables().GetOffset(), 6));
    }
    for (int i = 0; i < 2; i++) {
        if (bodies[i]->Variables().IsActive())
            R.segment(bodies[i]->Variables().GetOffset(), 6) += (c * mass * Jw) * m_length_jac.segment(6 * i, 6);
    }
}

void ChLinearActuator::IntLoadLumpedMass_Md(const unsigned int off, ChVectorDynamic<>& Md, double& err, const double c) {
    if (!IsActive())
        return;

    // Internal actuator states (unit mass)
    ChExternalDynamicsODE::IntLoadLumpedMass_Md(off, Md, err, c);

    // Diagonal of the reflected mass matrix m * J^T * J; its off-diagonal terms are a lumping error
    double mass = GetReflectedMass();
    if (!is_attached || mass == 0)
        return;

    ChBody* bodies[2] = {m_body1, m_body2};

    double sum_abs = 0;
    double sum_sq = 0;
    for (int i = 0; i < 2; i++) {
        if (!bodies[i]->Variables().IsActive())
            continue;
        auto jac = m_length_jac.segment(6 * i, 6);
        Md.segment(bodies[i]->Variables().GetOffset(), 6) += (c * mass) * jac.cwiseAbs2();
        sum_abs += jac.cwiseAbs().sum();
        sum_sq += jac.squaredNorm();
    }
    err += 0.5 * mass * (sum_abs * sum_abs - sum_sq);
}

// -----------------------------------------------------------------------------

ChRotationalActuator::ChRotationalActuator() : ChActuator(), a_0(0), a(0), ad(0), T0(0), m_turns(0), m_last_angle(0) {}

void ChRotationalActuator::SetActuatorInitialAngle(double angle) {
    a_0 = angle;
    a = angle;
    ad = 0;
}

void ChRotationalActuator::SetActuatorAngle(double angle, double ang_vel) {
    // Do nothing if attached to bodies
    if (is_attached)
        return;

    a = angle;
    ad = ang_vel;
}

void ChRotationalActuator::SetInitialLoad(double initial_load) {
    calculate_consistent_IC = true;
    T0 = initial_load;
}

void ChRotationalActuator::CalcAngle() {
    // Express the RSDA frames in absolute frame
    ChQuaternion<> rot1 = m_body1->GetRot() * m_csys1.rot;
    ChQuaternion<> rot2 = m_body2->GetRot() * m_csys2.rot;

    // Extract unit vectors
    auto f1 = rot1.GetAxisX();
    auto g1 = rot1.GetAxisY();
    auto f2 = rot2.GetAxisX();

    // Calculate sine and cosine of rotation angle
    double s = Vdot(g1, f2);
    double c = Vdot(f1, f2);

    // Get angle (in [-pi , +pi])
    a = std::asin(s);
    if (c < 0) {
        a = (s >= 0) ? CH_PI - a : -CH_PI - a;
    }

    // Get angle rate of change
    m_axis = rot1.GetAxisZ();
    ad = Vdot(m_axis, m_body2->GetAngVelParent() - m_body1->GetAngVelParent());
}

void ChRotationalActuator::AdjustAngle() {
    // Check cross at +- pi
    if (m_last_angle > CH_PI_2 && a < 0)
        a += CH_2PI;
    if (m_last_angle < -CH_PI_2 && a > 0)
        a -= CH_2PI;

    // Accumulate full turns
    if (m_last_angle - a > CH_PI)
        m_turns++;
    if (m_last_angle - a < -CH_PI)
        m_turns--;

    if (a < 0) {
        while (m_turns > 0) {
            a += CH_2PI;
            m_turns--;
        }
    }
    if (a > 0) {
        while (m_turns < 0) {
            a -= CH_2PI;
            m_turns++;
        }
    }

    // Update last angle
    m_last_angle = a;
}

void ChRotationalActuator::Connect(std::shared_ptr<ChBody> body1, std::shared_ptr<ChBody> body2, const ChFrame<>& frame) {
    is_attached = true;

    // Cache connected bodies
    m_body1 = body1.get();
    m_body2 = body2.get();

    // Coordinate frames on the two bodies
    m_csys1 = m_body1->GetCoordsys().TransformParentToLocal(frame.GetCoordsys());
    m_csys2 = m_body2->GetCoordsys().TransformParentToLocal(frame.GetCoordsys());

    // Calculate initial angle and restart the count of full turns
    CalcAngle();
    a_0 = a;
    m_last_angle = a;
    m_turns = 0;

    // Resize temporary vector of generalized body forces
    m_Qforce.resize(12);
}

void ChRotationalActuator::Update(double time, UpdateFlags update_flags) {
    // If the actuator is attached to bodies, update its angle and rate from the body states.
    // This must precede the update of the actuator dynamics, which may depend on them.
    if (is_attached) {
        CalcAngle();
        AdjustAngle();
    }

    // Update the dynamics of this actuator (if any)
    ChExternalDynamicsODE::Update(time, update_flags);

    // If the actuator is attached to bodies, apply the generated torque to the two bodies
    if (is_attached) {
        // Calculate torque along actuator axis
        auto t = GetActuatorTorque(time);
        ChVector3d torque = t * m_axis;

        // Reaction moment acting on body 1 (no force)
        auto ltorque1 = m_body1->TransformDirectionParentToLocal(-torque);
        m_Qforce.segment(0, 3).setZero();
        m_Qforce.segment(3, 3) = ltorque1.eigen();

        // Moment acting on body 2 (no force)
        auto ltorque2 = m_body2->TransformDirectionParentToLocal(torque);
        m_Qforce.segment(6, 3).setZero();
        m_Qforce.segment(9, 3) = ltorque2.eigen();
    }
}

}  // end namespace chrono
