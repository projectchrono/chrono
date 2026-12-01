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

#ifndef CH_COLLISION_SHAPE_ARC2D_H
#define CH_COLLISION_SHAPE_ARC2D_H

#include "chrono/collision/ChCollisionShape.h"
#include "chrono/geometry/ChLineArc.h"

namespace chrono {

/// @addtogroup chrono_collision
/// @{

/// Collision 2D arc shape.
/// This is a low-level collision shape that is automatically generated when adding a ChCollisionShapePath2D.
class ChApi ChCollisionShapeArc2D : public ChCollisionShape {
  public:
    ChCollisionShapeArc2D();
    ChCollisionShapeArc2D(std::shared_ptr<ChContactMaterial> material, const ChLineArc& arc, double sweep_radius);

    ~ChCollisionShapeArc2D() {}

    /// Access the arc geometry.
    ChLineArc& GetGeometry() { return m_arc; }

    /// Get the arc thickness (the radius of a sweeping sphere).
    double GetSweepRadius() const { return m_sweep_radius; }

    /// Method to allow serialization of transient data to archives.
    virtual void ArchiveOut(ChArchiveOut& archive_out) override;

    /// Method to allow de-serialization of transient data from archives.
    virtual void ArchiveIn(ChArchiveIn& archive_in) override;

  private:
    ChLineArc m_arc;
    double m_sweep_radius;
};

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChCollisionShapeArc2D)
CH_UPCASTING(ChCollisionShapeArc2D, ChCollisionShape)

/// @} chrono_collision

}  // end namespace chrono

#endif
