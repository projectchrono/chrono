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

#include <cmath>
#include <limits>

#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/physics/ChSystem.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChLinkLockBrake)

ChLinkLockBrake::ChLinkLockBrake() : brake_torque(0), brake_mode(Mode::ROTATION), m_direction(0), m_step_time(std::numeric_limits<double>::quiet_NaN()), m_applied_torque(0) {
    // Mask: initialize our LinkMaskLF (lock formulation mask)
    mask.SetLockMask(false, false, false, false, false, false, false);
    BuildLink();
}

ChLinkLockBrake::ChLinkLockBrake(const ChLinkLockBrake& other) : ChLinkLock(other) {
    brake_torque = other.brake_torque;
    brake_mode = other.brake_mode;
    m_direction = other.m_direction;
    m_step_time = other.m_step_time;
    m_applied_torque = other.m_applied_torque;
}

void ChLinkLockBrake::SetBrakeMode(Mode mmode) {
    if (mmode != brake_mode) {
        brake_mode = mmode;

        // reset mask for default free brake
        mask.Constr_E3().SetMode(ChConstraint::Mode::FREE);
        mask.Constr_X().SetMode(ChConstraint::Mode::FREE);
        BuildLink();
    }
}

void ChLinkLockBrake::SetDisabled(bool mdis) {
    ChLinkLock::SetDisabled(mdis);

    mask.Constr_E3().SetMode(ChConstraint::Mode::FREE);
    mask.Constr_X().SetMode(ChConstraint::Mode::FREE);
    BuildLink();
}

int ChLinkLockBrake::ComputeDirection() const {
    const double speed = brake_mode == Mode::ROTATION ? relWvel.z() : relM_dt.pos.x();
    return speed > 0 ? -1 : (speed < 0 ? 1 : 0);
}

void ChLinkLockBrake::Setup() {
    ChLinkLock::Setup();

    // Direction of the brake torque in the step about to start, against the relative velocity at the last update (the
    // state at the start of the step). The later updates of the step keep it (see UpdateForces).
    m_step_time = system->GetChTime();
    const int direction = ComputeDirection();
    if (direction == m_direction)
        return;

    // Integrators that take the forces of the last update without updating the state first (such as the linearized
    // Euler) must see the brake torque in the new direction
    const double change = (direction - m_direction) * m_applied_torque;
    if (brake_mode == Mode::ROTATION)
        C_torque.z() += change;
    else
        C_force.x() += change;
    m_direction = direction;
}

void ChLinkLockBrake::UpdateForces(double time) {
    // First, inherit to parent class
    ChLinkLock::UpdateForces(time);

    m_applied_torque = 0;
    if (IsDisabled())
        return;

    // The updates at the start of a step (at the time of the last Setup) take the direction of the brake torque from the
    // current relative velocity. The later updates of the step (Newton iterations, stages of an integrator, end of the
    // step) keep it, so that all of them see the same brake torque. A system that does not set up its links at each
    // step (Chrono::Multicore, which updates them once per step) decides the direction at each update.
    if (std::isnan(m_step_time) || time == m_step_time)
        m_direction = ComputeDirection();

    // A locked brake DOF (a mask with an active constraint) holds the relative motion: no brake torque then
    if (brake_mode == Mode::ROTATION && !mask.Constr_E3().IsActive()) {
        C_torque.z() += m_direction * brake_torque;
        m_applied_torque = brake_torque;
    }
    if (brake_mode == Mode::TRANSLATEX && !mask.Constr_X().IsActive()) {
        C_force.x() += m_direction * brake_torque;
        m_applied_torque = brake_torque;
    }
}


CH_ENUM_MAPPER_BEGIN(ChLinkLockBrake_Mode_mapper, ChLinkLockBrake::Mode)
CH_ENUM_VAL(ROTATION)
CH_ENUM_VAL(TRANSLATEX)
CH_ENUM_MAPPER_END(ChLinkLockBrake_Mode_mapper)

void ChLinkLockBrake::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChLinkLockBrake>();

    // serialize parent class
    ChLinkLock::ArchiveOut(archive_out);

    // serialize all member data:
    archive_out << CHNVP(brake_torque);
    archive_out << CHNVP(ChLinkLockBrake_Mode_mapper(brake_mode), "ChLinkLockBrake__Mode");
}

/// Method to allow de serialization of transient data from archives.
void ChLinkLockBrake::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChLinkLockBrake>();

    // deserialize parent class
    ChLinkLock::ArchiveIn(archive_in);

    // deserialize all member data:
    archive_in >> CHNVP(brake_torque);
    archive_in >> CHNVP(ChLinkLockBrake_Mode_mapper(brake_mode), "ChLinkLockBrake__Mode");
}

}  // end namespace chrono
