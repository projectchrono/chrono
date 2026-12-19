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

#ifndef CH_ELEMENT_BEAM_H
#define CH_ELEMENT_BEAM_H

#include "chrono/fea/ChElementGeneric.h"

namespace chrono {
namespace fea {

/// @addtogroup fea_elements
/// @{

/// Base class for beam structural elements.
class ChApi ChElementBeam : public ChElementGeneric {
  public:
    ChElementBeam() : length(1), mass(1) {}

    virtual ~ChElementBeam() {}

    /// Evaluate the displacement of a point on the beam line and the rotation of section plane.
    /// Note, eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionDisplacement(const double eta, ChVector3d& displ, ChVector3d& rot) = 0;

    /// Evaluate the linear and angular velocity of a point on the beam line.
    /// Note, eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionVelocity(const double eta, ChVector3d& lin_vel, ChVector3d& ang_vel) {
        lin_vel = VNULL;
        ang_vel = VNULL;
    }

    /// Evaluate the absolute position of a point on the beam line and the absolute rotation of the section plane.
    /// Note, eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionFrame(const double eta, ChVector3d& point, ChQuaternion<>& rot) = 0;

    /// Evaluate the force (traction x, shear y, shear z) and the torque (torsion on x, bending on y, on bending on z) at a section along the beam line.
    /// Note, eta=-1 at node1, eta=+1 at node2.
    /// Results are not corotated, and are expressed in the reference system of beam.
    virtual void EvaluateSectionForceTorque(const double eta, ChVector3d& force, ChVector3d& torque) = 0;

    /// Evaluate the axial and bending strain of the beam element.
    virtual void EvaluateSectionStrain(const double eta, ChVector3d& strain) = 0;

    /// Return the full mass of the beam element.
    double GetMass() const { return mass; }

    /// Return the rest length of the beam element.
    double GetRestLength() const { return length; }

    /// Set the rest length of the bar.
    /// This is automatically done when SetupInitial is called on beams element, given the current state.
    /// This function allows overriding the calculated value, e.g., for pre-compressed beams.
    void SetRestLength(double l) { length = l; }

    /// Impose the rotation of the element axes, instead of computing it from the nodes.
    /// The rotation is measured from the orientation of the axes at the last update before it was imposed. The element
    /// then responds linearly to the displacements of its nodes, assumed to be small, relative to the element turned by
    /// this rotation. A reduced modal::ChCmsAssembly, whose deformation is linear in its floating frame, imposes the
    /// rotation of that frame on its internal elements. The section forces are still expressed in the axes computed from
    /// the nodes.
    /// This setting takes effect at the next update of the element. It is used by ChElementBeamEuler,
    /// ChElementBeamTaperedTimoshenko, and the classes derived from them; other beam elements ignore it.
    void SetImposedRotation(const ChQuaternion<>& rotation) {
        m_imposed_rotation = rotation;
        m_is_rotation_imposed = true;
    }

    /// Compute the rotation of the element axes from the nodes again (default), from the next update of the element on.
    void ClearImposedRotation() { m_is_rotation_imposed = false; }

  protected:
    double mass;
    double length;

    bool m_is_rotation_imposed = false;         ///< true if the rotation of the element axes is imposed
    ChQuaternion<> m_imposed_rotation = QUNIT;  ///< imposed rotation, from the orientation before it was imposed
};

/// @} fea_elements

}  // end namespace fea
}  // end namespace chrono

#endif
