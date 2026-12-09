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
//
// Model of the PATU 655 log crane, as described in:
//   A.G. Agundez, A. Mikkola, D. Garcia-Vallejo, R. Serban, A. Mattsson,
//   P. Peltoniemi, "Dynamic simulation of constrained multibody systems with
//   electromechanical actuators using a monolithic approach," Multibody System
//   Dynamics, 68:141-168, 2026. DOI: 10.1007/s11044-025-10130-9
// with the dimensions of the MATLAB model of that paper (its Table 1 rounds them
// to the millimeter).
//
// The crane moves in the YZ plane of the pillar, with Z vertical. Bodies:
//   pillar (body 2): turns freely about the vertical axis
//   lift boom (body 3)
//   links 4 and 5: links of the four-bar mechanism that drives the tilt boom
//   tilt boom (body 6)
//   extension arm (body 7): welded to the tilt boom
// The lift actuator acts between the pillar and the lift boom, the tilt actuator
// between the lift boom and link 4.
//
// The crane is drawn with simple shapes or with meshes of the actual crane
// (data/models/patu_crane, converted from the parts of a URDF model of the PATU
// crane), the actuators with segments or with meshes of their cylinders and rods.
//
// =============================================================================

#ifndef PATU_CRANE_H
#define PATU_CRANE_H

#include <array>
#include <memory>

#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChActuator.h"

/// Model of the PATU 655 log crane, without its actuators.
class PatuCrane {
  public:
    /// Visualization of the crane and its actuators.
    enum class VisualizationType {
        PRIMITIVES,  ///< simple shapes; actuators drawn as segments between their end points
        MESH         ///< meshes of the actual crane; actuators drawn with meshes of their cylinders and rods
    };

    /// Construct the crane in the given system, at rest.
    /// The lift boom is at angle phi32 to the pillar and the tilt boom at angle phi63 to the lift boom (in radians).
    PatuCrane(chrono::ChSystem& sys, double phi32, double phi63, VisualizationType vis_type = VisualizationType::MESH);

    /// Calculate the actuator forces that hold the crane at rest in its current configuration.
    /// The forces are positive when they extend the actuators. They are the reactions of temporary distance constraints
    /// between the actuator end points, so the system solver must support an assembly analysis.
    std::array<double, 2> CalcStaticActuatorForces();

    /// Connect the lift and tilt actuators between their end points, and add them to the system.
    /// The actuators are drawn as set by the visualization type of the crane.
    void ConnectActuators(std::shared_ptr<chrono::ChLinearActuator> lift, std::shared_ptr<chrono::ChLinearActuator> tilt);

    /// Get the angle of the lift boom relative to the pillar (phi32, in radians).
    double GetLiftBoomAngle() const;

    /// Get the angle of the tilt boom relative to the lift boom (phi63, in radians, in [0, 2*pi)).
    double GetTiltBoomAngle() const;

    /// Get the angle of the pillar about the vertical axis (psi2, in radians).
    double GetPillarAngle() const;

    std::shared_ptr<chrono::ChBody> GetPillar() const { return m_pillar; }
    std::shared_ptr<chrono::ChBody> GetLiftBoom() const { return m_lift_boom; }
    std::shared_ptr<chrono::ChBody> GetLink4() const { return m_link4; }
    std::shared_ptr<chrono::ChBody> GetLink5() const { return m_link5; }
    std::shared_ptr<chrono::ChBody> GetTiltBoom() const { return m_tilt_boom; }
    std::shared_ptr<chrono::ChBody> GetExtensionArm() const { return m_extension; }

  private:
    chrono::ChSystem& m_sys;
    VisualizationType m_vis_type;

    std::shared_ptr<chrono::ChBody> m_ground;
    std::shared_ptr<chrono::ChBody> m_pillar;
    std::shared_ptr<chrono::ChBody> m_lift_boom;
    std::shared_ptr<chrono::ChBody> m_link4;
    std::shared_ptr<chrono::ChBody> m_link5;
    std::shared_ptr<chrono::ChBody> m_tilt_boom;
    std::shared_ptr<chrono::ChBody> m_extension;

    // Actuator end points, in the frames of their bodies: lift actuator from A (pillar) to B (lift boom), tilt actuator
    // from C (lift boom) to J4 (link 4)
    chrono::ChVector3d m_loc_A;
    chrono::ChVector3d m_loc_B;
    chrono::ChVector3d m_loc_C;
    chrono::ChVector3d m_loc_J4;
};

#endif
