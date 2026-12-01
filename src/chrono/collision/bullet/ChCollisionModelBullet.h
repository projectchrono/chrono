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

#ifndef CH_COLLISION_MODEL_BULLET_H
#define CH_COLLISION_MODEL_BULLET_H

#include <memory>
#include <vector>

#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtCompoundShape.h"

// forward references
class cbtCollisionObject;
class cbtTriangleMesh;

namespace chrono {

// forward references
class ChBody;
namespace fea {
class ChContactSurfaceMesh;
}

class ChConvexDecomposition;

/// @addtogroup collision_bullet
/// @{

/// Class defining the Bullet geometric model for collision detection.
class ChApi ChCollisionModelBullet : public ChCollisionModelImpl {
  public:
    ChCollisionModelBullet(ChCollisionModel* collision_model);
    virtual ~ChCollisionModelBullet();

    /// Returns the axis aligned bounding box (AABB) of the collision model.
    /// Note that SyncPosition() should be invoked before calling this.
    virtual ChAABB GetBoundingBox() const override;

    /// Return the outward safe margin.
    float GetEnvelope() const { return model->GetEnvelope(); }

    /// Return the inward safe margin.
    float GetSafeMargin() const { return model->GetSafeMargin(); }

    /// Sets the position and orientation of the collision model as the current position of the corresponding ChContactable.
    virtual void SyncPosition() override;

    /// If the collision shape is a sphere, resize it and return true (if no
    /// sphere is found in this collision shape, return false).
    /// It can also change the outward envelope; the inward margin is automatically the radius of the sphere.
    bool SetSphereRadius(double coll_radius, double out_envelope);

    /// Data for each collision shape.
    struct ShapeData {
        std::shared_ptr<ChCollisionShape> ch_shape;   ///< Chrono collision shape
        std::shared_ptr<cbtCollisionShape> bt_shape;  ///< associated Bullet collision shape
        ChCollisionModelBullet* bt_model;             ///< containing Bullet collision model
    };

  protected:
    /// Populate the collision system with the collision shapes defined in this model.
    void Populate();

    /// Additional operations to be performed on a change in collision family.
    virtual void OnFamilyChange(short int family_group, short int family_mask) override;

    void InjectShape(std::shared_ptr<ChCollisionShape> shape, std::shared_ptr<cbtCollisionShape> bt_shape, const ChFrame<>& frame);

    void InjectPath2D(std::shared_ptr<ChCollisionShapePath2D> shape_path, const ChFrame<>& frame);
    void InjectConvexHull(std::shared_ptr<ChCollisionShapeConvexHull> shape_hull, const ChFrame<>& frame);
    void InjectTriangleMesh(std::shared_ptr<ChCollisionShapeTriangleMesh> shape_trimesh, const ChFrame<>& frame);
    void InjectTriangleProxy(std::shared_ptr<ChCollisionShapeConnectedTriangle> shape_triangle);
    void InjectSegmentProxy(std::shared_ptr<ChCollisionShapeSegment> shape_seg);

    cbtCollisionObject* GetBulletObject() { return bt_collision_object.get(); }

    cbtScalar GetSuggestedFullMargin();

    std::unique_ptr<cbtCollisionObject> bt_collision_object;  ///< Bullet collision object containing Bullet geometries
    std::shared_ptr<cbtCompoundShape> bt_compound_shape;      ///< compound for models with more than one shape

    std::vector<std::shared_ptr<ShapeData>> m_shapes;  ///<  list of collision shapes

    friend class ChCollisionSystemBullet;
    friend class ChCollisionSystemBulletMulticore;
    friend class chrono::fea::ChContactSurfaceMesh;
};

/// @} collision_bullet

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChCollisionModelBullet)
CH_UPCASTING(ChCollisionModelBullet, ChCollisionModelImpl)
CH_CLASS_VERSION(ChCollisionModelBullet, 0)

}  // end namespace chrono

#endif
