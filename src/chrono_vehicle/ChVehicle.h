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
// Base class for a vehicle system.
//
// The reference frame for a vehicle follows the ISO standard: Z-axis up, X-axis
// pointing forward, and Y-axis towards the left of the vehicle.
//
// =============================================================================

#ifndef CH_VEHICLE_H
#define CH_VEHICLE_H

#include <numeric>
#include <cstdint>

#include "chrono/core/ChRealtimeStep.h"
#include "chrono/core/ChVector2.h"
#include "chrono/input_output/ChCheckpoint.h"

#include "chrono_vehicle/ChApiVehicle.h"
#include "chrono_vehicle/ChSubsysDefs.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/ChVehicleOutput.h"

namespace chrono {
namespace vehicle {

// Forward reference
class ChVehicleVisualSystem;

/// @addtogroup vehicle
/// @{

/// Base class for chrono vehicle systems.
/// The reference frame for a vehicle follows the ISO standard: Z-axis up, X-axis
/// pointing forward, and Y-axis towards the left of the vehicle.
class CH_VEHICLE_API ChVehicle {
  public:
    /// Destructor.
    virtual ~ChVehicle();

    /// Get the name identifier for this vehicle.
    const std::string& GetName() const { return m_name; }

    /// Set the name identifier for this vehicle.
    void SetName(const std::string& name) { m_name = name; }

    /// Get vehicle tag.
    /// This is a unique integral identifier of a vehicle in a Chrono simulation, automatically assigned at
    /// construction.
    uint16_t GetVehicleTag() const { return m_tag; }

    /// Get the name of the vehicle system template.
    virtual std::string GetTemplateName() const = 0;

    /// Get a pointer to the Chrono ChSystem.
    ChSystem* GetSystem() { return m_system; }

    /// Get the current simulation time of the underlying ChSystem.
    double GetChTime() const { return m_system->GetChTime(); }

    /// Get a handle to the vehicle's main chassis subsystem.
    std::shared_ptr<ChChassis> GetChassis() const { return m_chassis; }

    /// Get the specified rear chassis subsystem.
    std::shared_ptr<ChChassisRear> GetChassisRear(int id) const { return m_chassis_rear[id]; }

    /// Get a handle to the specified chassis connector.
    std::shared_ptr<ChChassisConnector> GetChassisConnector(int id) const { return m_chassis_connectors[id]; }

    /// Get a handle to the vehicle's chassis body.
    std::shared_ptr<ChBodyAuxRef> GetChassisBody() const { return m_chassis->GetBody(); }

    /// Get a handle to the specified rear chassis body.
    std::shared_ptr<ChBodyAuxRef> GetChassisRearBody(int id) const { return m_chassis_rear[id]->GetBody(); }

    /// Get the powertrain attached to this vehicle.
    std::shared_ptr<ChPowertrainAssembly> GetPowertrainAssembly() const { return m_powertrain_assembly; }

    /// Get the engine in the powertrain assembly (if a powertrain is attached).
    std::shared_ptr<ChEngine> GetEngine() const;

    /// Get the transmission in the powertrain assembly (if a powertrain is attached).
    std::shared_ptr<ChTransmission> GetTransmission() const;

    /// Get the vehicle total mass.
    /// This includes the mass of the chassis and all vehicle subsystems.
    double GetMass() const { return m_mass; }

    /// Get the current vehicle COM frame (relative to and expressed in the vehicle reference frame).
    /// This is a frame aligned with the vehicle reference frame and origin at the current vehicle COM.
    const ChFrame<>& GetCOMFrame() const { return m_com; }

    /// Get the current vehicle inertia (relative to the vehicle COM frame).
    const ChMatrix33<>& GetInertia() const { return m_inertia; }

    /// Get the current vehicle reference frame.
    /// This is the same as the reference frame of the chassis.
    const ChFrameMoving<>& GetRefFrame() const { return GetChassisBody()->GetFrameRefToAbs(); }

    /// Get the current vehicle transform relative to the global frame.
    /// This is the same as the global transform of the main chassis.
    const ChFrame<>& GetTransform() const { return m_chassis->GetTransform(); }

    /// Get the vehicle global location.
    /// This is the global location of the main chassis reference frame origin.
    const ChVector3d& GetPos() const { return m_chassis->GetPos(); }

    /// Get the vehicle orientation.
    /// This is the main chassis orientation, returned as a quaternion representing a rotation with respect to the
    /// global reference frame.
    ChQuaternion<> GetRot() const { return m_chassis->GetRot(); }

    /// Get vehicle roll angle.
    /// This version returns the roll angle with respect to the absolute frame; as such, this is a proper representation
    /// of vehicle roll only on flat horizontal terrain. In the ISO frame convention, a positive roll angle corresponds
    /// to the vehicle left side lifting (e.g., in a turn to the left).
    double GetRoll() const;

    /// Get vehicle pitch angle.
    /// This version returns the pitch angle with respect to the absolute frame; as such, this is a proper
    /// representation of vehicle pitch only on flat horizontal terrain. In the ISO frame convention, a positive pitch
    /// angle corresponds to the vehicle front dipping (e.g., during braking).
    double GetPitch() const;

    /// Get vehicle roll angle (relative to local terrain).
    /// This version returns the roll angle relative to the terrain normal at a point below the vehicle position; as
    /// such, this is a reasonable approximation of local vehicle roll only on relatively flat (but not necessarily
    /// horizontal) terrains. In the ISO frame convention, a positive roll angle corresponds to the vehicle left side
    /// lifting above the terrain plane.
    double GetRoll(const ChTerrain& terrain) const;

    /// Get vehicle pitch angle (relative to local terrain).
    /// This version returns the pitch angle relative to the terrain normal at a point below the vehicle position; as
    /// such, this is a reasonable approximation of local vehicle pitch only on relatively flat (but not necessarily
    /// horizontal) terrains. In the ISO frame convention, a positive pitch angle corresponds to the vehicle front
    /// dipping below the terrain plane.
    double GetPitch(const ChTerrain& terrain) const;

    /// Get the vehicle linear velocity.
    /// This is the velocity of the origin of chassis reference frame, expressed in the global frame.
    const ChVector3d& GetLinearVelocity() const { return m_chassis->GetLinearVelocity(); }

    /// Get the vehicle angular velocity.
    /// This is the angular velocity of the chassis reference frame, expressed in the chassis reference frame.
    ChVector3d GetAngularVelocity() const { return m_chassis->GetAngularVelocity(); }

    /// Get the vehicle speed (velocity component in the vehicle forward direction).
    /// Return the speed measured at the origin of the main chassis reference frame.
    double GetSpeed() const { return m_chassis->GetSpeed(); }

    /// Get the vehicle slip angle.
    /// This represents the angle between the forward vehicle X axis and the vehicle velocity vector (calculated at the
    /// origin of the vehicle frame). The return value is in radians with a positive sign for a left turn and a negative
    /// sign for a right turn.
    double GetSlipAngle() const;

    /// Get the vehicle roll rate.
    /// The roll rate is referenced to the chassis frame.
    double GetRollRate() const { return m_chassis->GetRollRate(); }

    /// Get the vehicle pitch rate.
    /// The pitch rate is referenced to the chassis frame.
    double GetPitchRate() const { return m_chassis->GetPitchRate(); }

    /// Get the vehicle yaw rate.
    /// The yaw rate is referenced to the chassis frame.
    double GetYawRate() const { return m_chassis->GetYawRate(); }

    /// Get the vehicle turn rate.
    /// Unlike the yaw rate (referenced to the chassis frame), the turn rate is referenced to the global frame.
    double GetTurnRate() const { return m_chassis->GetTurnRate(); }

    /// Get the global position of the specified point.
    /// The point is assumed to be given relative to the main chassis reference frame.
    /// The returned location is expressed in the global reference frame.
    ChVector3d GetPointLocation(const ChVector3d& locpos) const { return m_chassis->GetPointLocation(locpos); }

    /// Get the global velocity of the specified point.
    /// The point is assumed to be given relative to the main chassis reference frame.
    /// The returned velocity is expressed in the global reference frame.
    ChVector3d GetPointVelocity(const ChVector3d& locpos) const { return m_chassis->GetPointVelocity(locpos); }

    /// Get the acceleration at the specified point.
    /// The point is assumed to be given relative to the main chassis reference frame.
    /// The returned acceleration is expressed in the chassis reference frame.
    ChVector3d GetPointAcceleration(const ChVector3d& locpos) const { return m_chassis->GetPointAcceleration(locpos); }

    /// Get the global location of the driver.
    ChVector3d GetDriverPos() const { return m_chassis->GetDriverPos(); }

    /// Enable/disable soft real-time (default: false).
    /// If enabled, a spinning timer is used to maintain simulation time in sync with real time. This function should be
    /// called right before the main simulation loop, since it starts the embedded ChTimer.
    void EnableRealtime(bool val);

    /// Get current estimated RTF (real time factor).
    /// Note that the "true" RTF is returned, even if soft real-time is enforced.
    /// This represents the real time factor for advancing the dynamic state of the system only and as such does not
    /// take into account any other operations performed during a step (e.g., run-time visualization). During each call
    /// to Advance(), this value is calculated as T/step_size, where T includes the time spent in system setup,
    /// collision detection, and integration.
    double GetRTF() const { return m_system->GetRTF(); }

    /// Get current estimated step RTF (real time factor).
    /// Unlike the value returned by GetRTF(), this represents the real time factor for all calculations performed
    /// during a simulation step, including any other operations in addition to advancing the dynamic state of the
    /// system (run-time visualization, I/O, etc.). This RTF value is calculated as T/step_size, where T represents the
    /// time from the previous call to Advance().
    double GetStepRTF() const { return m_RTF; }

    /// Change the default collision detection system.
    /// Note that this function should be called *before* initialization of the vehicle system in order to create
    /// consistent collision models.
    void SetCollisionSystemType(ChCollisionSystem::Type collsys_type);

    /// Enable output for this vehicle system.
    void SetOutput(ChOutput::Format format,      ///< [in] format of output DB
                   ChOutput::Mode mode,          ///< [in] output mode
                   const std::string& out_dir,   ///< [in] output directory name
                   const std::string& out_name,  ///< [in] rootname of output files
                   double output_step            ///< [in] interval between output times
    );

    /// Initialize this vehicle at the specified global location and orientation.
    /// Derived classes must invoke this base class implementation after they initialize all their subsystem.
    virtual void Initialize(const ChCoordsys<>& chassisPos,  ///< [in] initial global position and orientation
                            double chassisFwdVel = 0         ///< [in] initial chassis forward velocity
    );

    /// Initialize the given powertrain assembly and associate it to this vehicle.
    /// The powertrain is initialized by connecting it to this vehicle's chassis and driveline shaft.
    void InitializePowertrain(std::shared_ptr<ChPowertrainAssembly> powertrain);

    /// Calculate total vehicle mass from subsystems.
    /// This function is called at the end of the vehicle initialization, but can also be called explicitly.
    virtual void InitializeInertiaProperties() = 0;

    /// Set visualization mode for the chassis subsystem.
    void SetChassisVisualizationType(VisualizationType vis);

    /// Set visualization mode for the rear chassis subsystems.
    void SetChassisRearVisualizationType(VisualizationType vis);

    /// Enable/disable collision for the chassis subsystem.
    /// This function controls contact of the chassis with all other collision shapes in the simulation.
    void SetChassisCollide(bool state);

    /// Enable/disable collision between the chassis and all other vehicle subsystems.
    /// Note that some of these collisions may be always disabled, as set by the particular derived vehicle class.
    virtual void SetChassisVehicleCollide(bool state) {}

    /// Enable/disable output from the chassis subsystem.
    void SetChassisOutput(bool state);

    /// Relocate vehicle at given x-y location and reorient with given yaw angle.
    /// This function can only be used if the world reference frame is ISO (Z up, X forward, Y to the left).
    /// Note that this function is unaware of the terrain below the current and new locations.
    /// It is the caller's responsibility to ensure that a vehicle relocation is possible.
    void Relocate(const ChVector2d& xy_pos, double yaw_angle);

    /// Return true if the vehicle model contains bushings.
    bool HasBushings() const { return m_chassis->HasBushings(); }

    /// Update the state of this vehicle at the current time.
    /// The vehicle system is provided the current driver inputs (throttle between 0 and 1, steering between -1 and +1,
    /// braking between 0 and 1).
    virtual void Synchronize(double time,                       ///< [in] current time
                             const DriverInputs& driver_inputs  ///< [in] current driver inputs
    ) {}

    /// Update the state of this vehicle at the current time.
    /// The vehicle system is provided the current driver inputs (throttle between 0 and 1, steering between -1 and +1,
    /// braking between 0 and 1), and a reference to the terrain system.
    virtual void Synchronize(double time,                        ///< [in] current time
                             const DriverInputs& driver_inputs,  ///< [in] current driver inputs
                             const ChTerrain& terrain            ///< [in] reference to the terrain system
    ) {}

    /// Advance the state of this vehicle by the specified time step.
    /// A call to ChSystem::DoStepDynamics() is done only if the vehicle owns the underlying Chrono system. In this case, the Chrono collision detection phase can optionally be
    /// skipped for this step (if do_collision=false). Otherwise, the caller is responsible for advancing the state of the entire system.
    virtual void Advance(double step, bool do_collision = true);

    /// Log current constraint violations.
    virtual void LogConstraintViolations() {}

    /// Return a list with all bodies in the vehicle system.
    virtual std::vector<std::shared_ptr<ChBody>> GetBodyList() const { return std::vector<std::shared_ptr<ChBody>>(); }

    /// Return a JSON string with information on all modeling components in the vehicle system.
    /// These include bodies, shafts, joints, spring-damper elements, markers, etc.
    virtual std::string ExportComponentList() const { return ""; }

    /// Write a JSON-format file with information on all modeling components in the vehicle system.
    /// These include bodies, shafts, joints, spring-damper elements, markers, etc.
    virtual void ExportComponentList(const std::string& filename) const {}

    /// Checkpoint states of all modeling components in the vehicle system.
    /// A vehicle checkpoint is always of type ChCheckpoint::Type::COMPONENT.
    void WriteCheckpoint(ChCheckpoint::Format format, const std::string& filename) const;

    /// Initialize the vehicle system from the given checkpoint file.
    /// A vehicle checkpoint is always of type ChCheckpoint::Type::COMPONENT.
    void ReadCheckpoint(ChCheckpoint::Format format, const std::string& filename);

  protected:
    /// Construct a vehicle system with an underlying ChSystem.
    ChVehicle(const std::string& name,                               ///< [in] vehicle name
              ChContactMethod contact_method = ChContactMethod::NSC  ///< [in] contact method
    );

    /// Construct a vehicle system using the specified ChSystem.
    /// All physical components of the vehicle will be added to that system.
    ChVehicle(const std::string& name,  ///< [in] vehicle name
              ChSystem* system          ///< [in] containing mechanical system
    );

    /// Set the associated Chrono system.
    void SetSystem(ChSystem* sys) { m_system = sys; }

    /// Calculate current vehicle inertia properties from subsystems.
    /// This function is called at the end of each vehicle state advance.
    virtual void UpdateInertiaProperties() = 0;

    /// Return the driveline shaft that receives the transmission torque, if the driveline is modeled with shafts.
    /// InitializePowertrain connects a transmission with an output shaft to it.
    virtual std::shared_ptr<ChShaft> GetDrivelineShaft() const { return nullptr; }

    /// Utility function for testing if any subsystem in a list generates output.
    template <typename T>
    static bool AnyOutput(const std::vector<std::shared_ptr<T>>& list) {
        bool val = std::accumulate(list.begin(), list.end(), false, [](bool a, std::shared_ptr<T> b) { return a || b->OutputEnabled(); });
        return val;
    }

    /// Initialize output for the vehicle subsystems.
    virtual void InitializeOutput() {}

    /// Write output data for all modeling components in the vehicle system to the specified output database.
    virtual void WriteOutput(int frame, double time) const {}

    /// Checkpoint states of all modeling components in the vehicle system to the specified checkpoint database.
    virtual void SaveCheckpoint(ChCheckpoint& database) const {}

    /// Import states of all modeling components in the vehicle system from the specified checkpoint database.
    virtual void LoadCheckpoint(ChCheckpoint& database) {}

    std::string m_name;  ///< vehicle name
    ChSystem* m_system;  ///< pointer to the Chrono system
    bool m_ownsSystem;   ///< true if system created at construction

    double m_mass;           ///< total vehicle mass
    ChFrame<> m_com;         ///< current vehicle COM (relative to the vehicle reference frame)
    ChMatrix33<> m_inertia;  ///< current total vehicle inertia (Relative to the vehicle COM frame)

    bool m_output;                  ///< write output from vehicle subsystems
    bool m_output_initialized;      ///< output initialization flag
    ChOutput::Format m_out_format;  ///< output format
    ChOutput::Mode m_out_mode;      ///< output mode
    std::string m_out_dir;          ///< output directory name
    std::string m_out_name;         ///< rootname of output files
    double m_out_step;              ///< output time step
    double m_next_out_time;         ///< time for next output
    int m_out_frame;                ///< current output frame

    std::shared_ptr<ChChassis> m_chassis;         ///< handle to the main chassis subsystem
    ChChassisRearList m_chassis_rear;             ///< list of rear chassis subsystems (can be empty)
    ChChassisConnectorList m_chassis_connectors;  ///< list of chassis connector (must match m_chassis_rear)

    std::shared_ptr<ChPowertrainAssembly> m_powertrain_assembly;  ///< associated powertrain system

  private:
    uint16_t m_tag;                        ///< unique identifier of a vehicle in a simulation
    bool m_initialized;                    ///< initialization flag
    bool m_realtime_force;                 ///< enforce real-time (using a spinner)
    ChRealtimeStepTimer m_realtime_timer;  ///< real-time spinner
    ChTimer m_sim_timer;                   ///< timer for vehicle simulation
    double m_RTF;                          ///< current RTF value

    void SetVehicleTag();

    friend class ChVehicleCosimWheeledVehicleNode;
    friend class ChVehicleCosimTrackedVehicleNode;
};

/// @} vehicle

}  // end namespace vehicle
}  // end namespace chrono

#endif
