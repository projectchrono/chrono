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
// Authors: Radu Serban
// =============================================================================
//
// Base class for a steering subsystem.
//
// =============================================================================

#ifndef CH_STEERING_H
#define CH_STEERING_H

#include "chrono_vehicle/ChApiVehicle.h"
#include "chrono_vehicle/ChChassis.h"

namespace chrono {
namespace vehicle {

/// @addtogroup vehicle_wheeled_steering
/// @{

/// Base class for a steering subsystem.
class CH_VEHICLE_API ChSteering : public ChPart {
  public:
    virtual ~ChSteering();

    /// Get the frame of the steering subsystem relative to the associated chassis reference frame.
    const ChFrame<>& GetRelTransform() const { return m_rel_xform; }

    /// Get a handle to the main link of the steering subsystems.
    /// Return a handle to the body to which the tierods of a steerable
    /// suspension subsystem are attached.
    std::shared_ptr<ChBody> GetSteeringLink() const { return m_link; }

    /// Initialize this steering subsystem.
    /// The steering subsystem is initialized by attaching it to the specified chassis at the specified location (with
    /// respect to and expressed in the reference frame of the chassis) and with specified orientation (with respect to
    /// the chassis reference frame).
    void Initialize(std::shared_ptr<ChChassis> chassis,  ///< [in] associated chassis subsystem
                    const ChVector3d& location,          ///< [in] location relative to the chassis frame
                    const ChQuaternion<>& rotation       ///< [in] orientation relative to the chassis frame
    );

    /// Update the state of this steering subsystem at the current time.
    /// The steering subsystem is provided the current steering driver input (a value between -1 and +1).  Positive
    /// steering input indicates steering to the left. This function is called during the vehicle update.
    virtual void Synchronize(double time,                       ///< [in] current time
                             const DriverInputs& driver_inputs  ///< [in] current driver inputs
                             ) = 0;

    /// Set the maximum rate of change of the steering input applied to the mechanism (default: 10 per second).
    /// The mechanism follows the driver steering input, but the input it applies changes by no more than this rate
    /// times the time since the last synchronization, so that a step of the driver input becomes a ramp. The default,
    /// full steering in 0.1 s, is several times faster than human or robot steering. The HHT and Newmark integrators
    /// need such a limit: a step of the driver input moves the steering motor, a position-level constraint, by a finite
    /// angle within one step, and their Newton iterations then diverge. Pass infinity to apply the driver input as is.
    void SetMaxInputRate(double rate) { m_max_input_rate = rate; }

    /// Get the maximum rate of change of the steering input applied to the mechanism.
    double GetMaxInputRate() const { return m_max_input_rate; }

    /// Save the states of this steering subsystem to the specified checkpoint database.
    /// Besides the states of the mechanism components, this saves the applied steering input, its rate of change and the
    /// time of its last update, so that a restart continues a change of the applied input that was in progress.
    virtual void SaveCheckpoint(ChCheckpoint& database) const override;

    /// Load the states of this steering subsystem from the specified checkpoint database.
    virtual void LoadCheckpoint(ChCheckpoint& database) override;

    /// Log current constraint violations.
    virtual void LogConstraintViolations() {}

  protected:
    /// Construct a steering subsystem with given name.
    ChSteering(const std::string& name);

    /// Construct the concrete steering subsystem.
    /// The steering subsystem is initialized by attaching it to the specified chassis at the specified location (with
    /// respect to and expressed in the reference frame of the chassis) and with specified orientation (with respect to
    /// the chassis reference frame).
    virtual void Construct(std::shared_ptr<ChChassis> chassis,  ///< [in] associated chassis subsystem
                           const ChVector3d& location,          ///< [in] location relative to the chassis frame
                           const ChQuaternion<>& rotation       ///< [in] orientation relative to the chassis frame
                           ) = 0;

    /// Update the steering input applied to the mechanism from the driver steering input at the given time.
    /// The applied input moves toward the driver input by no more than the maximum input rate times the time since the
    /// last update. It starts at zero, the input of the assembled mechanism, at the time of initialization. Return the
    /// applied steering input.
    double UpdateInput(double time, double steering);

    /// Get the rate of change of the applied steering input over the interval of its last update.
    /// A mechanism driven through a ChFunctionSetpoint passes it as the derivative of the setpoint. Checkpoints save it,
    /// but not the previous setpoint, from which ChFunctionSetpoint::SetSetpoint would compute the derivative.
    double GetInputRate() const { return m_input_rate; }

    ChFrame<> m_rel_xform;           ///< location and orientation relative to associated chassis
    std::shared_ptr<ChBody> m_link;  ///< handle to the main steering link

  private:
    double m_max_input_rate;  ///< maximum rate of change of the applied steering input
    double m_input;           ///< steering input applied to the mechanism
    double m_input_rate;      ///< rate of change of the applied steering input over the last update interval
    double m_input_time;      ///< time of the last update of the applied steering input
};

/// Vector of handles to steering subsystems
typedef std::vector<std::shared_ptr<ChSteering> > ChSteeringList;

/// @} vehicle_wheeled_steering

}  // end namespace vehicle
}  // end namespace chrono

#endif
