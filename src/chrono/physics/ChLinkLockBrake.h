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

#ifndef CHLINKBRAKE_H
#define CHLINKBRAKE_H

#include "chrono/physics/ChLinkLock.h"

namespace chrono {

/// Brake between two rigid bodies, with a torque of set magnitude against their relative rotation about Z.
/// In mode TRANSLATEX, the brake applies instead a force of that magnitude against the relative translation along X.
/// The direction of the torque is decided at the start of each step, against the relative velocity at that time, and
/// kept for the whole step, so that the Newton iterations of the implicit integrators all see the same brake torque.
/// The brake applies no torque at zero relative velocity and does not stick: near rest, its torque changes direction
/// from step to step, and the relative velocity stays within the change that the brake torque makes in one step.
///
///  ***OBSOLETE***: consider using a ChLinkMotorRotation and add a ChShaftsClutch between shafts
class ChApi ChLinkLockBrake : public ChLinkLock {
  public:
    enum class Mode { ROTATION, TRANSLATEX };

    ChLinkLockBrake();
    ChLinkLockBrake(const ChLinkLockBrake& other);
    virtual ~ChLinkLockBrake() {}

    /// "Virtual" copy constructor (covariant return type).
    virtual ChLinkLockBrake* Clone() const override { return new ChLinkLockBrake(*this); }

    /// Decide the direction of the brake torque for the step about to start.
    virtual void Setup() override;

    virtual void UpdateForces(double time) override;

    virtual void SetDisabled(bool mdis) override;

    double GetBrakeTorque() const { return brake_torque; }

    /// Set the magnitude of the brake torque (or of the brake force, in mode TRANSLATEX).
    void SetBrakeTorque(double mset) { brake_torque = mset; }

    Mode GetBrakeMode() const { return brake_mode; }

    void SetBrakeMode(Mode mmode);

    /// Method to allow serialization of transient data to archives.
    virtual void ArchiveOut(ChArchiveOut& archive_out) override;

    /// Method to allow deserialization of transient data from archives.
    virtual void ArchiveIn(ChArchiveIn& archive_in) override;

  protected:
    /// Direction of the brake torque against the current relative velocity: -1, 1, or 0 at zero relative velocity.
    int ComputeDirection() const;

    double brake_torque;  ///< applied torque.

    Mode brake_mode;  ///< default works as traditional rotating brake, but can also be linear, on x

    int m_direction;          ///< direction of the brake torque in the current step: -1, 1, or 0 (no torque)
    double m_step_time;       ///< time at the start of the current step (NaN if the system does not call Setup)
    double m_applied_torque;  ///< magnitude of the brake torque included in the forces of the last update
};

CH_CLASS_VERSION(ChLinkLockBrake, 0)

}  // end namespace chrono

#endif
