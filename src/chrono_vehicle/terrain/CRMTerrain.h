// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2023 projectchrono.org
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
// Continuum representation (SPH-based) deformable terrain model.
//
// Reference frame is ISO (X forward, Y left, Z up).
// All units SI.
//
// =============================================================================

#ifndef CRM_TERRAIN_H
#define CRM_TERRAIN_H

#include "chrono_fsi/sph/ChFsiProblemSPH.h"

#include "chrono_vehicle/ChApiVehicle.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/ChWorldFrame.h"

namespace chrono {
namespace vehicle {

/// @addtogroup vehicle_terrain
/// @{

/// Continuum representation (CRM) deformable terrain model using SPH.
/// Interaction with the vehicle is through FSI (BCE markers attached to rigid bodies or FEA meshes); as such, only rigid
/// tires, FEA tires, and tracked vehicles are supported. Handling tires (ChForceElementTire), which carry no collision
/// geometry, cannot be used. The ChTerrain query functions return placeholder values (zero height, vertical normal, and
/// zero coefficient of friction).
class CH_VEHICLE_API CRMTerrain : public ChTerrain, public fsi::sph::ChFsiProblemCartesian {
  public:
    /// Create a CRM terrain object.
    CRMTerrain(ChSystem& sys, double spacing);

    /// Set dimensions of the active domain AABB.
    /// This value activates only those SPH particles that are within an AABB of the specified size from an object
    /// interacting with the "fluid" phase.
    void SetActiveDomain(const ChVector3d& box_dim);

    /// Specify initial duration of CRM free flow (default: 0).
    /// During this interval, use of FSI solid active domains is disabled unconditionally so that all SPH particles are active
    /// regardless of their position relative to FSI solids. This setting can be used for simulations where the CRM "fluid" is
    /// flowing; e.g., in a dam-break or avalanche simulation, or during an initial settling phase for terramechanics simulations.
    /// If no valid (not inverted) active domain AABB is defined, this setting has no effect (as all particles will be always active).
    void SetFreeFlowDuration(double delay);

    /// Enable an initial phase in which the soil settles under its own weight (default: disabled).
    /// The phase starts at initialization and ends when the soil is at rest, but no later than the maximum settling time:
    /// - max_time < 0:  the limit is set at initialization to 20 ringing periods of the soil (default)
    /// - max_time = 0:  no settling phase
    /// - max_time > 0:  the limit is the specified time
    ///
    /// Soil that settles rings like an elastic column, with period T = 4H/c and speeds of the order of gH/c, where H is the
    /// soil depth and c the speed of compression waves in the soil. The soil is considered at rest when the root mean
    /// square speed of the SPH particles stays below 3% of gH/c for two ringing periods. If the maximum settling time is
    /// reached first, a warning reports the remaining motion and the simulation continues.
    ///
    /// FSI solid active domains are not used during the settling phase, so that all SPH particles settle. The caller must
    /// keep all moving solids (e.g., a vehicle) away from the soil for as long as IsSettling() returns true.
    /// This function must be called before Initialize().
    void EnableSettling(double max_time = -1);

    /// Return true during the initial soil settling phase (see EnableSettling).
    bool IsSettling() const { return m_settling; }

    /// Get the duration of the initial soil settling phase.
    /// During the settling phase, this is the time elapsed since its start.
    double GetSettlingTime() const { return m_settling_time; }

    /// Register callback to control dynamics of an associated vehicle.
    /// If using this function, the calling program should not explicitly call ChVehicle::Advance. This function will be
    /// called, in the appropriate sequence, when advancing the dynamics of the coupled FSI problem through
    /// CRMTerrain::Advance.
    void RegisterVehicle(ChVehicle* vehicle);

    /// Construct a rectangular terrain with moving patch capabilities.
    /// The terrain patch is rectangular (of the specified dimensions,), and positioned so that the "lowest" point of
    /// the terrain box is at the global origin. The moving boundary is always assumed to be in the positive x
    /// direction. The algorithm monitors the distance from a sentinel body (see SetMovingPatchSentinel) to the current
    /// front boundary. When the sentinel nears the front boundary, the rear and front boundary BCE markers are shifted
    /// by the specified shift distance and SPH particles relocated from rear to front.
    void ConstructMovingPatch(const ChVector3d& box_size,    ///< box dimensions
                              std::shared_ptr<ChBody> body,  ///< tracked body
                              double buffer_distance,        ///< look-ahead distance
                              double shift_distance          ///< chunk size of relocated particles
    );

    /// Return true after a call to Synchronize during which the moving patch was relocated.
    bool PatchMoved() const { return m_moved; }

    /// Complete construction of the CRM terrain and initialize the underlying FSI system.
    /// Unless a callback for the initial particle properties was registered (see RegisterParticlePropertiesCallback), the
    /// initial soil pressure is set from self-weight, with the depth measured from the local soil surface. To start from
    /// zero pressure, register a ChFsiFluidSystemSPH::ParticlePropertiesCallback.
    virtual void Initialize() override;

    /// Advance the dynamics of the underlying FSI system by the specified step.
    /// During the initial soil settling phase, this function also checks if the soil is at rest.
    virtual void DoStepDynamics(double step) override;

    virtual void Synchronize(double time) override;
    virtual void Advance(double step) override;
    virtual double GetHeight(const ChVector3d& loc) const override { return 0.0; }
    virtual ChVector3d GetPoint(const ChVector3d& loc) const override {
        ChVector3d point = loc;
        ChWorldFrame::Project(point);
        return point;
    }
    virtual chrono::ChVector3d GetNormal(const ChVector3d& loc) const override { return ChWorldFrame::Vertical(); }
    virtual float GetCoefficientFriction(const ChVector3d& loc) const override { return 0.0f; }

  private:
    void UpdateAABBs();

    /// Calculate the speed of compression waves in the soil at rest.
    double CalcSoilWaveSpeed() const;

    /// Set up the soil settling phase.
    void InitializeSettling();

    /// Check if the soil settling phase is complete.
    void CheckSettling(double step);

    std::shared_ptr<ChBody> m_sentinel;  ///< tracked sentinel body
    bool m_moving_patch;                 ///< moving patch feature enabled?
    bool m_moved;                        ///< was the patch moved?
    double m_buffer;                     ///< minimum distance to front boundary

    int m_Ishift;  ///< number of grid cells in X direction of relocated volume
    int m_Irear;   ///< current X grid coordinate of rear-most SPH particles
    int m_Ifront;  ///< current X grid coordinate of front-most SPH particles

    ChAABB m_rearAABB;       ///< AABB containing the particles to be moved
    ChAABB m_frontAABB;      ///< AABB destination for moved particles
    ChIntAABB m_IfrontAABB;  ///< grid AABB destination for moved particles

    bool m_settling_enabled;      ///< use an initial soil settling phase?
    double m_settling_max_time;   ///< maximum settling time (negative: set from the ringing period at initialization)
    bool m_settling_auto_limit;   ///< was the maximum settling time set from the ringing period?
    bool m_settling;              ///< is the soil currently settling?
    double m_settling_time;       ///< duration of the settling phase (elapsed time while settling)
    double m_settling_period;     ///< ringing period of the soil column
    double m_settling_speed;      ///< reference speed for the settling criterion
    double m_settling_next;       ///< time of the next check of the settling criterion
    double m_settling_last_fast;  ///< last time at which the soil speed was found above the threshold
};

/// @} vehicle_terrain

}  // namespace vehicle
}  // namespace chrono

#endif
