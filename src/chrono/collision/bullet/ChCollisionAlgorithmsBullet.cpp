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

#include "chrono/collision/bullet/ChCollisionAlgorithmsBullet.h"
#include "chrono/collision/bullet/ChCollisionModelBullet.h"
#include "chrono/collision/bullet/ChCollisionUtilsBullet.h"
#include "chrono/utils/ChUtilsGeometry.h"
#include "chrono/utils/ChUtils.h"

#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtSphereShape.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtCylinderShape.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtBoxShape.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtCapsuleShape.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbt2DShape.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtChTriangleShape.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtSegmentShape.h"

namespace chrono {

// ================================================================================================

cbtCapsuleBoxCollisionAlgorithm::cbtCapsuleBoxCollisionAlgorithm(cbtPersistentManifold* mf,
                                                                 const cbtCollisionAlgorithmConstructionInfo& ci,
                                                                 const cbtCollisionObjectWrapper* col0,
                                                                 const cbtCollisionObjectWrapper* col1,
                                                                 bool isSwapped)
    : cbtActivatingCollisionAlgorithm(ci, col0, col1), m_ownManifold(false), m_manifoldPtr(mf), m_isSwapped(isSwapped) {
    const cbtCollisionObjectWrapper* capsuleObjWrap = m_isSwapped ? col1 : col0;
    const cbtCollisionObjectWrapper* boxObjWrap = m_isSwapped ? col0 : col1;

    if (!m_manifoldPtr && m_dispatcher->needsCollision(capsuleObjWrap->getCollisionObject(), boxObjWrap->getCollisionObject())) {
        m_manifoldPtr = m_dispatcher->getNewManifold(capsuleObjWrap->getCollisionObject(), boxObjWrap->getCollisionObject());
        m_ownManifold = true;
    }
}

cbtCapsuleBoxCollisionAlgorithm::cbtCapsuleBoxCollisionAlgorithm(const cbtCollisionAlgorithmConstructionInfo& ci) : cbtActivatingCollisionAlgorithm(ci) {}

cbtCapsuleBoxCollisionAlgorithm ::~cbtCapsuleBoxCollisionAlgorithm() {
    if (m_ownManifold) {
        if (m_manifoldPtr)
            m_dispatcher->releaseManifold(m_manifoldPtr);
    }
}

// Capsule-box intersection test.
void cbtCapsuleBoxCollisionAlgorithm::processCollision(const cbtCollisionObjectWrapper* body0,
                                                       const cbtCollisionObjectWrapper* body1,
                                                       const cbtDispatcherInfo& dispatchInfo,
                                                       cbtManifoldResult* resultOut) {
    (void)dispatchInfo;
    (void)resultOut;
    if (!m_manifoldPtr)
        return;

    const cbtCollisionObjectWrapper* capObjWrap = m_isSwapped ? body1 : body0;
    const cbtCollisionObjectWrapper* boxObjWrap = m_isSwapped ? body0 : body1;

    resultOut->setPersistentManifold(m_manifoldPtr);

    const cbtCapsuleShape* cap = (cbtCapsuleShape*)capObjWrap->getCollisionShape();
    const cbtBoxShape* box = (cbtBoxShape*)boxObjWrap->getCollisionShape();

    // Express capsule in the box frame
    const cbtTransform& abs_X_cap = capObjWrap->getWorldTransform();
    const cbtTransform& abs_X_box = boxObjWrap->getWorldTransform();
    cbtTransform box_X_cap = abs_X_box.inverseTimes(abs_X_cap);

    cbtVector3 a = box_X_cap.getBasis().getColumn(cap->getUpAxis());  // capsule axis (expressed in box frame)
    cbtVector3 c = box_X_cap.getOrigin();                             // capsule center (expressed in box frame)

    // Box dimensions
    cbtVector3 hdims = box->getHalfExtentsWithMargin();

    // Cylinder dimensions
    cbtScalar radius = cap->getRadius();    // capsule radius
    cbtScalar hlen = cap->getHalfHeight();  // capsule half-length

    // Loop over each direction of the box frame (i.e., each of the 3 face normals).
    // In each case, consider two segments on the cylindrical surface that are on a plane defined by the axis and the
    // face normal. (Note that, in principle, we could only consider the segment "closest" to the box, but that is not
    // trivial to define in all configurations). Such segments are parameterized by t in [-H,H].
    //
    // Consider (at most) 4 candidate points on each segment: the 2 ends of the segment and the intersections of the
    // segment with the box (if such an intersection exists).
    //
    // For a capsule, projects these points back onto the capsule axis and check intersection between spheres centered
    // at the points on the axis and the box.  In this case, the projection is done orthogonal to the capsule axis.

    const cbtScalar parallel_tol = cbtScalar(1e-5);           // tolerance for parallelism tests
    const cbtScalar near_tol = cbtScalar(1e-4) * (2 * hlen);  // tolerance for line parameters of near duplicate points

    std::vector<cbtScalar> t_points = {-hlen, +hlen};  // initialize list of candidates with segment ends

    for (int i = 0; i < 3; i++) {
        // "positive" face normal
        cbtVector3 n(0, 0, 0);
        n[i] = 1;

        // If the axis is parallel to the face normal, no additional candidate point.
        cbtVector3 v = n.cross(a);
        if (std::abs(a[i] - 1) < parallel_tol)
            continue;

        // Direction perpendicular to axis
        cbtVector3 r = v.cross(a);

        // Construct center points of the two segments on cylindrical surface
        cbtVector3 c1 = c + radius * r;
        cbtVector3 c2 = c - radius * r;

        // Check if either segment intersects box.
        // If it does, append line parameters for intersection points (clamped to segment limits).
        cbtScalar tMin;
        cbtScalar tMax;
        if (bt_utils::IntersectSegmentBox(hdims, c1, a, hlen, parallel_tol, tMin, tMax)) {
            t_points.push_back(ChClamp(tMin, -hlen, +hlen));
            t_points.push_back(ChClamp(tMax, -hlen, +hlen));
        }
        if (bt_utils::IntersectSegmentBox(hdims, c2, a, hlen, parallel_tol, tMin, tMax)) {
            t_points.push_back(ChClamp(tMin, -hlen, +hlen));
            t_points.push_back(ChClamp(tMax, -hlen, +hlen));
        }
    }

    // Contact distance
    cbtScalar contactDist = radius;
    ////cbtScalar contactDist = radius + m_manifoldPtr->getContactBreakingThreshold();

    // Loop over all candidate points (points on the capsule axis) and perform a sphere-box collision test.
    // In order to eliminate near duplicate points, use a sorted list and keep track of last processed point.
    std::sort(t_points.begin(), t_points.end());
    cbtScalar t_last = -2 * hlen;
    int n_contacts = 0;
    for (auto t : t_points) {
        if (t - t_last < near_tol)
            continue;

        // Update last processed point
        t_last = t;

        // Calculate sphere center (point on axis, expressed in box frame) and snap it to the surface of the box
        cbtVector3 sphPos = c + a * t;
        cbtVector3 boxPos = sphPos;
        bt_utils::SnapPointToBox(hdims, boxPos);

        // If the distance from the sphere center to the closest point is larger than the radius plus the separation
        // value, then there is no contact. Also, ignore contact if the sphere center (almost) coincides with the
        // closest point, in which case we couldn't decide on the proper contact direction.
        cbtVector3 delta = sphPos - boxPos;
        cbtScalar dist2 = delta.length2();
        if (dist2 >= contactDist * contactDist || dist2 <= 1e-12)
            continue;

        // Generate contact information (transform to absolute frame)
        cbtScalar dist = cbtSqrt(dist2);
        cbtScalar penetration = dist - radius;
        cbtVector3 normal = abs_X_box.getBasis() * (delta / dist);
        cbtVector3 point = abs_X_box(boxPos);

        // A new contact point must specify:
        //   normal, pointing from B towards A
        //   point, located on surface of B
        //   distance, negative for penetration
        resultOut->addContactPoint(normal, point, penetration);
        n_contacts++;
    }

    if (m_ownManifold && m_manifoldPtr->getNumContacts()) {
        resultOut->refreshContactPoints();
    }
}

cbtScalar cbtCapsuleBoxCollisionAlgorithm::calculateTimeOfImpact(cbtCollisionObject* body0,
                                                                 cbtCollisionObject* body1,
                                                                 const cbtDispatcherInfo& dispatchInfo,
                                                                 cbtManifoldResult* resultOut) {
    // not yet
    return cbtScalar(1.);
}

void cbtCapsuleBoxCollisionAlgorithm::getAllContactManifolds(cbtManifoldArray& manifoldArray) {
    if (m_manifoldPtr && m_ownManifold) {
        manifoldArray.push_back(m_manifoldPtr);
    }
}

cbtCollisionAlgorithm* cbtCapsuleBoxCollisionAlgorithm::CreateFunc::CreateCollisionAlgorithm(cbtCollisionAlgorithmConstructionInfo& ci,
                                                                                             const cbtCollisionObjectWrapper* body0Wrap,
                                                                                             const cbtCollisionObjectWrapper* body1Wrap) {
    void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(cbtCapsuleBoxCollisionAlgorithm));
    if (!m_swapped) {
        return new (mem) cbtCapsuleBoxCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, false);
    } else {
        return new (mem) cbtCapsuleBoxCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, true);
    }
}

// ================================================================================================

cbtSphereCylinderCollisionAlgorithm::cbtSphereCylinderCollisionAlgorithm(cbtPersistentManifold* mf,
                                                                         const cbtCollisionAlgorithmConstructionInfo& ci,
                                                                         const cbtCollisionObjectWrapper* col0,
                                                                         const cbtCollisionObjectWrapper* col1,
                                                                         bool isSwapped)
    : cbtActivatingCollisionAlgorithm(ci, col0, col1), m_ownManifold(false), m_manifoldPtr(mf), m_isSwapped(isSwapped) {
    const cbtCollisionObjectWrapper* sphereObj = m_isSwapped ? col1 : col0;
    const cbtCollisionObjectWrapper* cylObj = m_isSwapped ? col0 : col1;

    if (!m_manifoldPtr && m_dispatcher->needsCollision(sphereObj->getCollisionObject(), cylObj->getCollisionObject())) {
        m_manifoldPtr = m_dispatcher->getNewManifold(sphereObj->getCollisionObject(), cylObj->getCollisionObject());
        m_ownManifold = true;
    }
}

cbtSphereCylinderCollisionAlgorithm::cbtSphereCylinderCollisionAlgorithm(const cbtCollisionAlgorithmConstructionInfo& ci) : cbtActivatingCollisionAlgorithm(ci) {}

cbtSphereCylinderCollisionAlgorithm ::~cbtSphereCylinderCollisionAlgorithm() {
    if (m_ownManifold) {
        if (m_manifoldPtr)
            m_dispatcher->releaseManifold(m_manifoldPtr);
    }
}

// Sphere-cylinder intersection test.
// The closest point to the sphere center is found on the actual cylinder, i.e., without the collision envelope: a small sphere in contact
// with the cylinder can have its center inside the inflated cylinder, where the closest point can be on a different face.
void cbtSphereCylinderCollisionAlgorithm::processCollision(const cbtCollisionObjectWrapper* body0,
                                                           const cbtCollisionObjectWrapper* body1,
                                                           const cbtDispatcherInfo& dispatchInfo,
                                                           cbtManifoldResult* resultOut) {
    (void)dispatchInfo;
    if (!m_manifoldPtr)
        return;

    const cbtCollisionObjectWrapper* sphereObjWrap = m_isSwapped ? body1 : body0;
    const cbtCollisionObjectWrapper* cylObjWrap = m_isSwapped ? body0 : body1;

    resultOut->setPersistentManifold(m_manifoldPtr);

    const cbtSphereShape* sphere = (cbtSphereShape*)sphereObjWrap->getCollisionShape();
    const cbtCylinderShape* cylinder = (cbtCylinderShape*)cylObjWrap->getCollisionShape();

    // Cylinder dimensions, without the envelope (the sphere radius includes the envelope of the sphere)
    const auto cylModel = static_cast<const ChCollisionModelBullet*>(cylObjWrap->getCollisionObject()->getUserPointer());
    const cbtScalar envelope = cylModel->GetEnvelope();
    const cbtVector3 hdims = cylinder->getHalfExtentsWithMargin();
    const int axis = cylinder->getUpAxis();
    const int radial1 = (axis + 1) % 3;
    const int radial2 = (axis + 2) % 3;
    const cbtScalar radius = hdims[radial1] - envelope;
    const cbtScalar hlen = hdims[axis] - envelope;

    // Express the sphere center in the cylinder frame
    const cbtTransform& cylTransform = cylObjWrap->getWorldTransform();
    const cbtVector3 center = cylTransform.invXform(sphereObjWrap->getWorldTransform().getOrigin());
    const cbtScalar r = std::sqrt(center[radial1] * center[radial1] + center[radial2] * center[radial2]);

    // Signed distances from the sphere center to the lateral surface and to the plane of the closest end face (positive if outside)
    const cbtScalar dist_r = r - radius;
    const cbtScalar dist_h = std::abs(center[axis]) - hlen;

    // Signed distance to the cylinder and radial and axial components of the outward normal
    cbtScalar dist;
    cbtScalar normal_r = 0;
    cbtScalar normal_h = 0;
    if (dist_r > 0 && dist_h > 0) {
        // Closest to an edge
        dist = std::sqrt(dist_r * dist_r + dist_h * dist_h);
        normal_r = dist_r / dist;
        normal_h = dist_h / dist;
    } else if (dist_r > dist_h) {
        // Closest to the lateral surface
        dist = dist_r;
        normal_r = 1;
    } else {
        // Closest to an end face
        dist = dist_h;
        normal_h = 1;
    }

    // Outward normal and closest point on the cylinder (all radial directions are equivalent for a sphere center on the cylinder axis)
    cbtVector3 normal;
    normal[radial1] = r > 0 ? normal_r * center[radial1] / r : normal_r;
    normal[radial2] = r > 0 ? normal_r * center[radial2] / r : cbtScalar(0);
    normal[axis] = center[axis] > 0 ? normal_h : -normal_h;
    const cbtVector3 point = center - dist * normal;

    // Report the contact between the inflated shapes (ignored if the distance is larger than the contact breaking threshold)
    resultOut->addContactPoint(cylTransform.getBasis() * normal, cylTransform(point + envelope * normal), dist - sphere->getRadius() - envelope);
    resultOut->refreshContactPoints();
}

cbtScalar cbtSphereCylinderCollisionAlgorithm::calculateTimeOfImpact(cbtCollisionObject* body0,
                                                                     cbtCollisionObject* body1,
                                                                     const cbtDispatcherInfo& dispatchInfo,
                                                                     cbtManifoldResult* resultOut) {
    // not yet
    return cbtScalar(1.);
}

void cbtSphereCylinderCollisionAlgorithm::getAllContactManifolds(cbtManifoldArray& manifoldArray) {
    if (m_manifoldPtr && m_ownManifold) {
        manifoldArray.push_back(m_manifoldPtr);
    }
}

cbtCollisionAlgorithm* cbtSphereCylinderCollisionAlgorithm::CreateFunc::CreateCollisionAlgorithm(cbtCollisionAlgorithmConstructionInfo& ci,
                                                                                                 const cbtCollisionObjectWrapper* body0Wrap,
                                                                                                 const cbtCollisionObjectWrapper* body1Wrap) {
    void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(cbtSphereCylinderCollisionAlgorithm));
    if (!m_swapped) {
        return new (mem) cbtSphereCylinderCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, false);
    } else {
        return new (mem) cbtSphereCylinderCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, true);
    }
}

// ================================================================================================

cbtArcSegmentCollisionAlgorithm::cbtArcSegmentCollisionAlgorithm(cbtPersistentManifold* mf,
                                                                 const cbtCollisionAlgorithmConstructionInfo& ci,
                                                                 const cbtCollisionObjectWrapper* col0,
                                                                 const cbtCollisionObjectWrapper* col1,
                                                                 bool isSwapped)
    : cbtActivatingCollisionAlgorithm(ci, col0, col1), m_ownManifold(false), m_manifoldPtr(mf), m_isSwapped(isSwapped) {
    const cbtCollisionObjectWrapper* arcObjWrap = m_isSwapped ? col1 : col0;
    const cbtCollisionObjectWrapper* segmentObjWrap = m_isSwapped ? col0 : col1;

    if (!m_manifoldPtr && m_dispatcher->needsCollision(arcObjWrap->getCollisionObject(), segmentObjWrap->getCollisionObject())) {
        m_manifoldPtr = m_dispatcher->getNewManifold(arcObjWrap->getCollisionObject(), segmentObjWrap->getCollisionObject());
        m_ownManifold = true;
    }
}

cbtArcSegmentCollisionAlgorithm::cbtArcSegmentCollisionAlgorithm(const cbtCollisionAlgorithmConstructionInfo& ci) : cbtActivatingCollisionAlgorithm(ci) {}

cbtArcSegmentCollisionAlgorithm ::~cbtArcSegmentCollisionAlgorithm() {
    if (m_ownManifold) {
        if (m_manifoldPtr)
            m_dispatcher->releaseManifold(m_manifoldPtr);
    }
}

void cbtArcSegmentCollisionAlgorithm::processCollision(const cbtCollisionObjectWrapper* body0,
                                                       const cbtCollisionObjectWrapper* body1,
                                                       const cbtDispatcherInfo& dispatchInfo,
                                                       cbtManifoldResult* resultOut) {
    (void)dispatchInfo;
    (void)resultOut;
    if (!m_manifoldPtr)
        return;

    const cbtCollisionObjectWrapper* arcObjWrap = m_isSwapped ? body1 : body0;
    const cbtCollisionObjectWrapper* segmentObjWrap = m_isSwapped ? body0 : body1;

    resultOut->setPersistentManifold(m_manifoldPtr);

    // only 1 contact per pair, avoid persistence
    resultOut->getPersistentManifold()->clearManifold();

    const cbt2DarcShape* arc = (cbt2DarcShape*)arcObjWrap->getCollisionShape();
    const cbt2DsegmentShape* segment = (cbt2DsegmentShape*)segmentObjWrap->getCollisionShape();

    // A concave arc (i.e.with outward volume, counterclockwise abscissa) will never collide with segments
    if (arc->get_counterclock())
        return;

    const cbtTransform& m44Tarc = arcObjWrap->getCollisionObject()->getWorldTransform();
    const cbtTransform& m44Tsegment = segmentObjWrap->getCollisionObject()->getWorldTransform();

    // Shapes on two planes that are not so parallel? no collisions!
    cbtVector3 Zarc = m44Tarc.getBasis().getColumn(2);
    cbtVector3 Zsegment = m44Tsegment.getBasis().getColumn(2);
    if (fabs(Zarc.dot(Zsegment)) < 0.99)  //// TODO  threshold as setting
        return;

    // Shapes on two planes that are too far? no collisions!
    cbtVector3 diff = m44Tsegment.invXform(m44Tarc.getOrigin());
    if (fabs(diff.getZ()) > (arc->get_zthickness() + segment->get_zthickness()))
        return;

    // vectors of body 1 in body 2 csys:
    cbtVector3 local_arc_center = m44Tsegment.invXform(m44Tarc * cbtVector3(arc->get_X(), arc->get_Y(), 0));
    cbtVector3 local_arc_X = m44Tsegment.getBasis().transpose() * (m44Tarc.getBasis() * cbtVector3(1, 0, 0));
    double local_arc_rot = atan2(local_arc_X.getY(), local_arc_X.getX());
    double arc1_angle1 = local_arc_rot + arc->get_angle1();
    double arc1_angle2 = local_arc_rot + arc->get_angle2();

    cbtVector3 local_CS1 = local_arc_center - segment->get_P1();
    cbtVector3 local_seg_S2S1 = (segment->get_P2() - segment->get_P1());
    cbtScalar seg_length = local_seg_S2S1.length();
    if (seg_length < 1e-30)
        return;
    cbtVector3 local_seg_D = local_seg_S2S1 / seg_length;
    cbtScalar param = local_CS1.dot(local_seg_D);

    // contact out of segment extrema?
    if (param < 0)
        return;
    if (param > seg_length)
        return;

    cbtVector3 local_P2 = segment->get_P1() + local_seg_D * param;
    cbtVector3 local_CP2 = local_arc_center - local_P2;
    local_CP2.setZ(0);
    cbtVector3 local_R = local_CP2.normalized() * arc->get_radius();
    cbtVector3 local_P1;
    cbtVector3 local_N2;
    if (local_seg_S2S1.cross(local_CP2).getZ() > 0) {
        local_P1 = local_arc_center - local_R;
        local_N2 = local_CP2.normalized();
    } else {
        local_P1 = local_arc_center + local_R;
        local_N2 = -local_CP2.normalized();
    }

    double alpha = atan2(-local_N2.getY(), -local_N2.getX());

    // Discard points out of min-max angles

    // to always positive angles:
    arc1_angle1 = fmod(arc1_angle1 + 1e-30, CH_2PI);
    if (arc1_angle1 < 0)
        arc1_angle1 += CH_2PI;
    arc1_angle2 = fmod(arc1_angle2 + 1e-30, CH_2PI);
    if (arc1_angle2 < 0)
        arc1_angle2 += CH_2PI;
    alpha = fmod(alpha, CH_2PI);
    if (alpha < 0)
        alpha += CH_2PI;

    arc1_angle1 = fmod(arc1_angle1, CH_2PI);
    arc1_angle2 = fmod(arc1_angle2, CH_2PI);

    alpha = fmod(alpha, CH_2PI);

    bool inangle1 = false;

    if (arc1_angle1 < arc1_angle2) {
        if (alpha >= arc1_angle2 || alpha <= arc1_angle1)
            inangle1 = true;
    } else {
        if (alpha >= arc1_angle2 && alpha <= arc1_angle1)
            inangle1 = true;
    }

    if (!inangle1)
        return;

    // transform in absolute coords:
    // cbtVector3 pos1 = m44Tsegment * local_P1; // not needed
    cbtVector3 pos2 = m44Tsegment * local_P2;
    cbtVector3 normal_on_2 = m44Tsegment.getBasis() * local_N2;
    cbtScalar dist = local_N2.dot(local_P1 - local_P2);

    // too far or too interpenetrate? discard.
    if (fabs(dist) > (arc->getMargin() + segment->getMargin()))
        return;

    /// report a contact. internally this will be kept persistent, and contact reduction is done
    resultOut->addContactPoint(normal_on_2, pos2, dist);

    resultOut->refreshContactPoints();
}

cbtScalar cbtArcSegmentCollisionAlgorithm::calculateTimeOfImpact(cbtCollisionObject* body0,
                                                                 cbtCollisionObject* body1,
                                                                 const cbtDispatcherInfo& dispatchInfo,
                                                                 cbtManifoldResult* resultOut) {
    // not yet
    return cbtScalar(1.);
}

void cbtArcSegmentCollisionAlgorithm::getAllContactManifolds(cbtManifoldArray& manifoldArray) {
    if (m_manifoldPtr && m_ownManifold) {
        manifoldArray.push_back(m_manifoldPtr);
    }
}

cbtCollisionAlgorithm* cbtArcSegmentCollisionAlgorithm::CreateFunc::CreateCollisionAlgorithm(cbtCollisionAlgorithmConstructionInfo& ci,
                                                                                             const cbtCollisionObjectWrapper* body0Wrap,
                                                                                             const cbtCollisionObjectWrapper* body1Wrap) {
    void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(cbtArcSegmentCollisionAlgorithm));
    if (!m_swapped) {
        return new (mem) cbtArcSegmentCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, false);
    } else {
        return new (mem) cbtArcSegmentCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, true);
    }
}

// ================================================================================================

cbtArcArcCollisionAlgorithm::cbtArcArcCollisionAlgorithm(cbtPersistentManifold* mf,
                                                         const cbtCollisionAlgorithmConstructionInfo& ci,
                                                         const cbtCollisionObjectWrapper* col0,
                                                         const cbtCollisionObjectWrapper* col1,
                                                         bool isSwapped)
    : cbtActivatingCollisionAlgorithm(ci, col0, col1), m_ownManifold(false), m_manifoldPtr(mf), m_isSwapped(isSwapped) {
    const cbtCollisionObjectWrapper* arcObj1Wrap = m_isSwapped ? col1 : col0;
    const cbtCollisionObjectWrapper* arcObj2Wrap = m_isSwapped ? col0 : col1;

    if (!m_manifoldPtr && m_dispatcher->needsCollision(arcObj1Wrap->getCollisionObject(), arcObj2Wrap->getCollisionObject())) {
        m_manifoldPtr = m_dispatcher->getNewManifold(arcObj1Wrap->getCollisionObject(), arcObj2Wrap->getCollisionObject());
        m_ownManifold = true;
    }
}

cbtArcArcCollisionAlgorithm::cbtArcArcCollisionAlgorithm(const cbtCollisionAlgorithmConstructionInfo& ci) : cbtActivatingCollisionAlgorithm(ci) {}

cbtArcArcCollisionAlgorithm ::~cbtArcArcCollisionAlgorithm() {
    if (m_ownManifold) {
        if (m_manifoldPtr)
            m_dispatcher->releaseManifold(m_manifoldPtr);
    }
}

void cbtArcArcCollisionAlgorithm::processCollision(const cbtCollisionObjectWrapper* body0,
                                                   const cbtCollisionObjectWrapper* body1,
                                                   const cbtDispatcherInfo& dispatchInfo,
                                                   cbtManifoldResult* resultOut) {
    (void)dispatchInfo;
    (void)resultOut;
    if (!m_manifoldPtr)
        return;

    const cbtCollisionObjectWrapper* arcObj1Wrap = m_isSwapped ? body1 : body0;
    const cbtCollisionObjectWrapper* arcObj2Wrap = m_isSwapped ? body0 : body1;

    resultOut->setPersistentManifold(m_manifoldPtr);

    // only 1 contact per pair, avoid persistence
    resultOut->getPersistentManifold()->clearManifold();

    const cbt2DarcShape* arc1 = (cbt2DarcShape*)arcObj1Wrap->getCollisionShape();
    const cbt2DarcShape* arc2 = (cbt2DarcShape*)arcObj2Wrap->getCollisionShape();

    const cbtTransform& m44Tarc1 = arcObj1Wrap->getCollisionObject()->getWorldTransform();
    const cbtTransform& m44Tarc2 = arcObj2Wrap->getCollisionObject()->getWorldTransform();

    // Shapes on two planes that are not so parallel? no collisions!
    cbtVector3 Zarc1 = m44Tarc1.getBasis().getColumn(2);
    cbtVector3 Zarc2 = m44Tarc2.getBasis().getColumn(2);
    if (fabs(Zarc1.dot(Zarc2)) < 0.99)  //// TODO  threshold as setting
        return;

    // Shapes on two planes that are too far? no collisions!
    cbtVector3 diff = m44Tarc2.invXform(m44Tarc1.getOrigin());
    if (fabs(diff.getZ()) > (arc1->get_zthickness() + arc2->get_zthickness()))
        return;

    // vectors and angles of arc 1 in arc 2 csys:
    cbtVector3 local_arc1_center = m44Tarc2.invXform(m44Tarc1 * cbtVector3(arc1->get_X(), arc1->get_Y(), 0));
    cbtVector3 local_arc1_X = m44Tarc2.getBasis().transpose() * (m44Tarc1.getBasis() * cbtVector3(1, 0, 0));
    double local_arc1_rot = atan2(local_arc1_X.getY(), local_arc1_X.getX());
    double arc1_angle1 = local_arc1_rot + arc1->get_angle1();
    double arc1_angle2 = local_arc1_rot + arc1->get_angle2();

    cbtVector3 local_arc2_center = cbtVector3(arc2->get_X(), arc2->get_Y(), 0);
    double arc2_angle1 = arc2->get_angle1();
    double arc2_angle2 = arc2->get_angle2();

    cbtVector3 local_C1C2 = local_arc1_center - local_arc2_center;
    auto len = local_C1C2.length();
    if (len < 1e-8)
        return;
    cbtVector3 local_D12 = local_C1C2 / len;

    cbtVector3 local_P1;
    cbtVector3 local_P2;
    cbtVector3 local_N2;
    double dist = 0;
    bool paired = false;
    double alpha = atan2(local_C1C2.getY(), local_C1C2.getX());
    double alpha1 = 0, alpha2 = 0;

    // convex-convex
    if (arc1->get_counterclock() == false && arc2->get_counterclock() == false) {
        local_P1 = local_arc1_center - local_D12 * arc1->get_radius();
        local_P2 = local_arc2_center + local_D12 * arc2->get_radius();
        local_N2 = local_D12;
        dist = local_C1C2.length() - arc1->get_radius() - arc2->get_radius();
        alpha1 = alpha + CH_PI;
        alpha2 = alpha;
        paired = true;
    }
    // convex-concave
    if (arc1->get_counterclock() == false && arc2->get_counterclock() == true)
        if (arc1->get_radius() <= arc2->get_radius()) {
            local_P1 = local_arc1_center + local_D12 * arc1->get_radius();
            local_P2 = local_arc2_center + local_D12 * arc2->get_radius();
            local_N2 = -local_D12;
            dist = -local_C1C2.length() - arc1->get_radius() + arc2->get_radius();
            alpha1 = alpha;
            alpha2 = alpha;
            paired = true;
        }
    // concave-convex
    if (arc1->get_counterclock() == true && arc2->get_counterclock() == false)
        if (arc1->get_radius() >= arc2->get_radius()) {
            local_P1 = local_arc1_center - local_D12 * arc1->get_radius();
            local_P2 = local_arc2_center - local_D12 * arc2->get_radius();
            local_N2 = -local_D12;
            dist = -local_C1C2.length() + arc1->get_radius() - arc2->get_radius();
            alpha1 = alpha + CH_PI;
            alpha2 = alpha + CH_PI;
            paired = true;
        }

    if (!paired)
        return;

    // Discard points out of min-max angles

    // to always positive angles:
    arc1_angle1 = fmod(arc1_angle1, CH_2PI);
    if (arc1_angle1 < 0)
        arc1_angle1 += CH_2PI;
    arc1_angle2 = fmod(arc1_angle2, CH_2PI);
    if (arc1_angle2 < 0)
        arc1_angle2 += CH_2PI;
    arc2_angle1 = fmod(arc2_angle1, CH_2PI);
    if (arc2_angle1 < 0)
        arc2_angle1 += CH_2PI;
    arc2_angle2 = fmod(arc2_angle2, CH_2PI);
    if (arc2_angle2 < 0)
        arc2_angle2 += CH_2PI;
    alpha1 = fmod(alpha1, CH_2PI);
    if (alpha1 < 0)
        alpha1 += CH_2PI;
    alpha2 = fmod(alpha2, CH_2PI);
    if (alpha2 < 0)
        alpha2 += CH_2PI;

    arc1_angle1 = fmod(arc1_angle1, CH_2PI);
    arc1_angle2 = fmod(arc1_angle2, CH_2PI);
    arc2_angle1 = fmod(arc2_angle1, CH_2PI);
    arc2_angle2 = fmod(arc2_angle2, CH_2PI);
    alpha1 = fmod(alpha1, CH_2PI);
    alpha2 = fmod(alpha2, CH_2PI);

    bool inangle1 = false;
    bool inangle2 = false;

    if (arc1->get_counterclock() == true) {
        if (arc1_angle1 < arc1_angle2) {
            if (alpha1 >= arc1_angle1 && alpha1 <= arc1_angle2)
                inangle1 = true;
        } else {
            if (alpha1 >= arc1_angle1 || alpha1 <= arc1_angle2)
                inangle1 = true;
        }
    } else {
        if (arc1_angle1 < arc1_angle2) {
            if (alpha1 >= arc1_angle2 || alpha1 <= arc1_angle1)
                inangle1 = true;
        } else {
            if (alpha1 >= arc1_angle2 && alpha1 <= arc1_angle1)
                inangle1 = true;
        }
    }

    if (arc2->get_counterclock() == true) {
        if (arc2_angle1 < arc2_angle2) {
            if (alpha2 >= arc2_angle1 && alpha2 <= arc2_angle2)
                inangle2 = true;
        } else {
            if (alpha2 >= arc2_angle1 || alpha2 <= arc2_angle2)
                inangle2 = true;
        }
    } else {
        if (arc2_angle1 < arc2_angle2) {
            if (alpha2 >= arc2_angle2 || alpha2 <= arc2_angle1)
                inangle2 = true;
        } else {
            if (alpha2 >= arc2_angle2 && alpha2 <= arc2_angle1)
                inangle2 = true;
        }
    }

    if (!(inangle1 && inangle2))
        return;

    // transform in absolute coords:
    cbtVector3 pos2 = m44Tarc2 * local_P2;
    cbtVector3 normal_on_2 = m44Tarc2.getBasis() * local_N2;

    // too far or too interpenetrate? discard.
    if (fabs(dist) > (arc1->getMargin() + arc2->getMargin()))
        return;

    /// report a contact.
    resultOut->addContactPoint(normal_on_2, pos2, (cbtScalar)dist);

    resultOut->refreshContactPoints();
}

cbtScalar cbtArcArcCollisionAlgorithm::calculateTimeOfImpact(cbtCollisionObject* body0,
                                                             cbtCollisionObject* body1,
                                                             const cbtDispatcherInfo& dispatchInfo,
                                                             cbtManifoldResult* resultOut) {
    // not yet
    return cbtScalar(1.);
}

void cbtArcArcCollisionAlgorithm::getAllContactManifolds(cbtManifoldArray& manifoldArray) {
    if (m_manifoldPtr && m_ownManifold) {
        manifoldArray.push_back(m_manifoldPtr);
    }
}

cbtCollisionAlgorithm* cbtArcArcCollisionAlgorithm::CreateFunc::CreateCollisionAlgorithm(cbtCollisionAlgorithmConstructionInfo& ci,
                                                                                         const cbtCollisionObjectWrapper* body0Wrap,
                                                                                         const cbtCollisionObjectWrapper* body1Wrap) {
    void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(cbtArcArcCollisionAlgorithm));
    if (!m_swapped) {
        return new (mem) cbtArcArcCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, false);
    } else {
        return new (mem) cbtArcArcCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, true);
    }
}

// ================================================================================================

cbtChTriangleShapeCollisionAlgorithm::cbtChTriangleShapeCollisionAlgorithm(cbtPersistentManifold* mf,
                                                                           const cbtCollisionAlgorithmConstructionInfo& ci,
                                                                           const cbtCollisionObjectWrapper* col0,
                                                                           const cbtCollisionObjectWrapper* col1,
                                                                           bool isSwapped)
    : cbtActivatingCollisionAlgorithm(ci, col0, col1), m_ownManifold(false), m_manifoldPtr(mf), m_isSwapped(isSwapped) {
    const cbtCollisionObjectWrapper* triObj1Wrap = m_isSwapped ? col1 : col0;
    const cbtCollisionObjectWrapper* triObj2Wrap = m_isSwapped ? col0 : col1;

    if (!m_manifoldPtr && m_dispatcher->needsCollision(triObj1Wrap->getCollisionObject(), triObj2Wrap->getCollisionObject())) {
        m_manifoldPtr = m_dispatcher->getNewManifold(triObj1Wrap->getCollisionObject(), triObj2Wrap->getCollisionObject());
        m_ownManifold = true;
    }
}

cbtChTriangleShapeCollisionAlgorithm::cbtChTriangleShapeCollisionAlgorithm(const cbtCollisionAlgorithmConstructionInfo& ci) : cbtActivatingCollisionAlgorithm(ci) {}

cbtChTriangleShapeCollisionAlgorithm ::~cbtChTriangleShapeCollisionAlgorithm() {
    if (m_ownManifold) {
        if (m_manifoldPtr)
            m_dispatcher->releaseManifold(m_manifoldPtr);
    }
}

void cbtChTriangleShapeCollisionAlgorithm::processCollision(const cbtCollisionObjectWrapper* body0,
                                                            const cbtCollisionObjectWrapper* body1,
                                                            const cbtDispatcherInfo& dispatchInfo,
                                                            cbtManifoldResult* resultOut) {
    (void)dispatchInfo;
    (void)resultOut;
    if (!m_manifoldPtr)
        return;

    const cbtCollisionObjectWrapper* triObj1Wrap = m_isSwapped ? body1 : body0;
    const cbtCollisionObjectWrapper* triObj2Wrap = m_isSwapped ? body0 : body1;

    resultOut->setPersistentManifold(m_manifoldPtr);

    // Avoid persistence of contacts in manifold
    resultOut->getPersistentManifold()->clearManifold();

    auto triA = static_cast<const cbtChTriangleShape*>(triObj1Wrap->getCollisionShape());
    auto triB = static_cast<const cbtChTriangleShape*>(triObj2Wrap->getCollisionShape());
    auto tri_dataA = (ChCollisionModelBullet::ShapeData*)triA->getUserPointer();
    auto tri_dataB = (ChCollisionModelBullet::ShapeData*)triB->getUserPointer();
    const ChCollisionModelBullet* bt_modelA = tri_dataA->bt_model;
    const ChCollisionModelBullet* bt_modelB = tri_dataB->bt_model;

    auto tri_parentA = tri_dataA->ch_shape->GetParentShape();
    auto tri_parentB = tri_dataB->ch_shape->GetParentShape();

    // Discard collisions between connected triangles
    bool check = (tri_parentA == nullptr) ||  // 1st triangle from an FEA surface mesh
                 (tri_parentB == nullptr) ||  // 2nd triangle from an FEA surface mesh
                 (bt_modelA == bt_modelB);    // triangles from same connected trimesh
    if (check) {
        if (triA->get_p1() == triB->get_p1() || triA->get_p1() == triB->get_p2() || triA->get_p1() == triB->get_p3())
            return;
        if (triA->get_p2() == triB->get_p1() || triA->get_p2() == triB->get_p2() || triA->get_p2() == triB->get_p3())
            return;
        if (triA->get_p3() == triB->get_p1() || triA->get_p3() == triB->get_p2() || triA->get_p3() == triB->get_p3())
            return;
    }

    // Interval boundaries for the distances between vertex-face or edge-edge,
    // these intervals are used to reject distances, where the distance here is assumed for the naked triangles, i.e.
    // WITHOUT the shpereswept_r inflating!
    const double max_allowed_dist = bt_modelA->GetEnvelope() + bt_modelB->GetEnvelope() + triA->sphereswept_r() + triB->sphereswept_r();
    const double min_allowed_dist = triA->sphereswept_r() + triB->sphereswept_r() - (bt_modelA->GetSafeMargin() + bt_modelB->GetSafeMargin());
    const double max_edge_dist_earlyout = std::max(max_allowed_dist, std::abs(min_allowed_dist));

    // Offsets for knowing where the contact points are respect to the points on the naked triangles
    //  - add the sphereswept_r values because one might want to work on the "inflated" triangles for robustness
    //  - TRICK!! offset also by outward 'envelope' because during ReportContacts()
    //    contact points are offset inward by envelope, to cope with GJK method.
    const double offset_A = triA->sphereswept_r() + bt_modelA->GetEnvelope();
    const double offset_B = triB->sphereswept_r() + bt_modelB->GetEnvelope();

    const cbtTransform& cbt_transfA = triObj1Wrap->getCollisionObject()->getWorldTransform();
    const cbtTransform& cbt_transfB = triObj2Wrap->getCollisionObject()->getWorldTransform();
    const cbtMatrix3x3& cbt_rotA = cbt_transfA.getBasis();
    const cbtMatrix3x3& cbt_rotB = cbt_transfB.getBasis();
    ChMatrix33<> rotA;
    rotA(0, 0) = cbt_rotA[0][0];
    rotA(0, 1) = cbt_rotA[0][1];
    rotA(0, 2) = cbt_rotA[0][2];
    rotA(1, 0) = cbt_rotA[1][0];
    rotA(1, 1) = cbt_rotA[1][1];
    rotA(1, 2) = cbt_rotA[1][2];
    rotA(2, 0) = cbt_rotA[2][0];
    rotA(2, 1) = cbt_rotA[2][1];
    rotA(2, 2) = cbt_rotA[2][2];
    ChVector3d originA(cbt_transfA.getOrigin().x(), cbt_transfA.getOrigin().y(), cbt_transfA.getOrigin().z());

    ChMatrix33<> rotB;
    rotB(0, 0) = cbt_rotB[0][0];
    rotB(0, 1) = cbt_rotB[0][1];
    rotB(0, 2) = cbt_rotB[0][2];
    rotB(1, 0) = cbt_rotB[1][0];
    rotB(1, 1) = cbt_rotB[1][1];
    rotB(1, 2) = cbt_rotB[1][2];
    rotB(2, 0) = cbt_rotB[2][0];
    rotB(2, 1) = cbt_rotB[2][1];
    rotB(2, 2) = cbt_rotB[2][2];
    ChVector3d originB(cbt_transfB.getOrigin().x(), cbt_transfB.getOrigin().y(), cbt_transfB.getOrigin().z());

    // Transform points to absolute coords, since models might be roto-translated
    ChVector3d pA1 = originA + rotA * (*triA->get_p1());
    ChVector3d pA2 = originA + rotA * (*triA->get_p2());
    ChVector3d pA3 = originA + rotA * (*triA->get_p3());
    ChVector3d pB1 = originB + rotB * (*triB->get_p1());
    ChVector3d pB2 = originB + rotB * (*triB->get_p2());
    ChVector3d pB3 = originB + rotB * (*triB->get_p3());

    // Edges
    ChVector3d eA1 = pA2 - pA1;
    ChVector3d eA2 = pA3 - pA2;
    ChVector3d eA3 = pA1 - pA3;
    ChVector3d eB1 = pB2 - pB1;
    ChVector3d eB2 = pB3 - pB2;
    ChVector3d eB3 = pB1 - pB3;

    // Normals
    ChVector3d nA = Vcross(eA1, eA2).GetNormalized();
    ChVector3d nB = Vcross(eB1, eB2).GetNormalized();

    // Shortcut: if two degenerate 'skinny' triangles with points 2&3 coincident (e.g. used to
    // represent chunks of beams) just do an edge-edge test (as capsule-capsule) and return
    if ((pA2 == pA3) && (pB2 == pB3) && triA->owns_e1() && triB->owns_e1()) {
        ChVector3d cA, cB;
        double u = 0, v = 0;
        if (utils::ClosestLinesPoints(pA1, pA2, pB1, pB2, cA, cB, u, v)) {
            ChVector3d D = cB - cA;
            double dist = D.Length();
            if (dist > min_allowed_dist && dist < max_allowed_dist && u > 0 && u < 1 && v > 0 && v < 1) {
                _add_contact(cA, cB, dist, resultOut, offset_A, offset_B);
                resultOut->refreshContactPoints();
                return;
            }
        }
    }

    // Vertex-face tests
    auto vertex_face_test = [max_allowed_dist, min_allowed_dist, &resultOut, offset_A, offset_B, this]                                                       //
        (bool tri_owns_vertex_i, const ChVector3d& point, const ChVector3d& vt1, const ChVector3d& vt2, const ChVector3d& vt3, bool flip_contact) -> void {  //
        if (tri_owns_vertex_i) {
            double u = 0, v = 0;
            bool in_triangle = false;
            ChVector3d p_projected;
            double dist = utils::PointTrianglePlaneDistance(point, vt1, vt2, vt3, u, v, in_triangle, p_projected);
            if (in_triangle) {
                if (dist > min_allowed_dist && dist < max_allowed_dist) {
                    if (!flip_contact)
                        _add_contact(point, p_projected, dist, resultOut, offset_A, offset_B);
                    else
                        _add_contact(p_projected, point, dist, resultOut, offset_A, offset_B);
                }
            }
        }
    };

    vertex_face_test(triA->owns_v1(), pA1, pB1, pB2, pB3, false);
    vertex_face_test(triA->owns_v2(), pA2, pB1, pB2, pB3, false);
    vertex_face_test(triA->owns_v3(), pA3, pB1, pB2, pB3, false);
    //
    vertex_face_test(triB->owns_v1(), pB1, pA1, pA2, pA3, true);
    vertex_face_test(triB->owns_v2(), pB2, pA1, pA2, pA3, true);
    vertex_face_test(triB->owns_v3(), pB3, pA1, pA2, pA3, true);

    // Edge-edge tests
    double beta_A1 = 0, beta_A2 = 0, beta_A3 = 0, beta_B1 = 0, beta_B2 = 0, beta_B3 = 0;  // defaults for free edge
    ChVector3d tA1, tA2, tA3, tB1, tB2, tB3;

    auto edge_edge_setup = [](ChVector3d& tang, double& beta,                                                                                    //
                              bool tri_owns_edge_i, const chrono::ChVector3d* edge_opposite_point, const ChVector3d& edge_segment,               //
                              const ChVector3d& normal, const ChVector3d& origin, const ChMatrix33d& rotmat, const ChVector3d& point) -> void {  //
        if (tri_owns_edge_i) {
            tang = Vcross(edge_segment, normal).GetNormalized();
            ChVector3d point_to_opposite;
            if (edge_opposite_point)
                point_to_opposite = (origin + rotmat * (*edge_opposite_point)) - point;
            else
                point_to_opposite = -tang;
            beta = std::atan2(Vdot(point_to_opposite, tang), Vdot(point_to_opposite, normal));  // angle between normal and other triangle face
            if (beta < 0)
                beta += CH_2PI;
        }
    };

    edge_edge_setup(tA1, beta_A1, triA->owns_e1(), triA->get_e1(), eA1, nA, originA, rotA, pA1);
    edge_edge_setup(tA2, beta_A2, triA->owns_e2(), triA->get_e2(), eA2, nA, originA, rotA, pA2);
    edge_edge_setup(tA3, beta_A3, triA->owns_e3(), triA->get_e3(), eA3, nA, originA, rotA, pA3);
    //
    edge_edge_setup(tB1, beta_B1, triB->owns_e1(), triB->get_e1(), eB1, nB, originB, rotB, pB1);
    edge_edge_setup(tB2, beta_B2, triB->owns_e2(), triB->get_e2(), eB2, nB, originB, rotB, pB2);
    edge_edge_setup(tB3, beta_B3, triB->owns_e3(), triB->get_e3(), eB3, nB, originB, rotB, pB3);

    const double edge_tol = 1e-3;
    //  +edge_tol to discard flat edges with some tolerance
    const double beta_convex_limit = CH_PI_2 + edge_tol;
    //  +/- edge_tol to inflate arc of acceptance of edge vs edge, to cope with singular cases (e.g. flat cube vs flat cube)
    const double alpha_lo_limit = -edge_tol;
    const double CH_PI_mtol = CH_PI - edge_tol;
    const double CH_PI_2_ptol = CH_PI_2 + edge_tol;

    auto edge_edge_test =
        [max_allowed_dist, min_allowed_dist, beta_convex_limit, max_edge_dist_earlyout, alpha_lo_limit, CH_PI_mtol, CH_PI_2_ptol, &resultOut, offset_A, offset_B, this]  //
        (bool triA_owns_edge_i, bool triB_owns_edge_i, double beta_Ai, double beta_Bi,                                                                                   //
         const ChVector3d& pAi, const ChVector3d& pAj, const ChVector3d& pBi, const ChVector3d& pBj,                                                                     //
         const ChVector3d& tAi, const ChVector3d& nA, const ChVector3d& tBi, const ChVector3d& nB) -> void {                                                             //
        if (triA_owns_edge_i && triB_owns_edge_i) {
            if ((beta_Ai > beta_convex_limit) && (beta_Bi > beta_convex_limit)) {
                ChVector3d cA, cB;
                double u = 0, v = 0;
                if (utils::ClosestLinesPoints(pAi, pAj, pBi, pBj, cA, cB, u, v)) {
                    ChVector3d D = cB - cA;
                    double dist = D.Length();
                    if ((dist < max_edge_dist_earlyout) && (u >= 0) && (u <= 1) && (v >= 0) && (v <= 1)) {
                        double alpha_A = std::atan2(Vdot(D, tAi), Vdot(D, nA));
                        double alpha_B = std::atan2(Vdot(-D, tBi), Vdot(-D, nB));
                        if (alpha_A < alpha_lo_limit)
                            alpha_A += CH_2PI;
                        if (alpha_B < alpha_lo_limit)
                            alpha_B += CH_2PI;
                        if ((alpha_A < beta_Ai - CH_PI_2_ptol) && (alpha_B < beta_Bi - CH_PI_2_ptol)) {
                            if ((dist < max_allowed_dist) && (dist > min_allowed_dist))  // distance interval check - outside
                                _add_contact(cA, cB, dist, resultOut, offset_A, offset_B);
                        } else if ((alpha_A > CH_PI_mtol) && (alpha_A < beta_Ai + CH_PI_2) && (alpha_B > CH_PI_mtol) && (alpha_B < beta_Bi + CH_PI_2_ptol)) {
                            if ((-dist < max_allowed_dist) && (-dist > min_allowed_dist))  // distance interval check - inside
                                _add_contact(cA, cB, -dist, resultOut, offset_A, offset_B);
                        }
                    }
                }
            }
        }
    };

    edge_edge_test(triA->owns_e1(), triB->owns_e1(), beta_A1, beta_B1, pA1, pA2, pB1, pB2, tA1, nA, tB1, nB);  // edge A1 vs edge B1
    edge_edge_test(triA->owns_e1(), triB->owns_e2(), beta_A1, beta_B2, pA1, pA2, pB2, pB3, tA1, nA, tB2, nB);  // edge A1 vs edge B2
    edge_edge_test(triA->owns_e1(), triB->owns_e3(), beta_A1, beta_B3, pA1, pA2, pB3, pB1, tA1, nA, tB3, nB);  // edge A1 vs edge B3
    //
    edge_edge_test(triA->owns_e2(), triB->owns_e1(), beta_A2, beta_B1, pA2, pA3, pB1, pB2, tA2, nA, tB1, nB);  // edge A2 vs edge B1
    edge_edge_test(triA->owns_e2(), triB->owns_e2(), beta_A2, beta_B2, pA2, pA3, pB2, pB3, tA2, nA, tB2, nB);  // edge A2 vs edge B2
    edge_edge_test(triA->owns_e2(), triB->owns_e3(), beta_A2, beta_B3, pA2, pA3, pB3, pB1, tA2, nA, tB3, nB);  // edge A2 vs edge B3
    //
    edge_edge_test(triA->owns_e3(), triB->owns_e1(), beta_A3, beta_B1, pA3, pA1, pB1, pB2, tA3, nA, tB1, nB);  // edge A3 vs edge B1
    edge_edge_test(triA->owns_e3(), triB->owns_e2(), beta_A3, beta_B2, pA3, pA1, pB2, pB3, tA3, nA, tB2, nB);  // edge A3 vs edge B2
    edge_edge_test(triA->owns_e3(), triB->owns_e3(), beta_A3, beta_B3, pA3, pA1, pB3, pB1, tA3, nA, tB3, nB);  // edge A3 vs edge B3

    resultOut->refreshContactPoints();
}

cbtScalar cbtChTriangleShapeCollisionAlgorithm::calculateTimeOfImpact(cbtCollisionObject* body0,
                                                                      cbtCollisionObject* body1,
                                                                      const cbtDispatcherInfo& dispatchInfo,
                                                                      cbtManifoldResult* resultOut) {
    // not yet
    return cbtScalar(1.);
}

void cbtChTriangleShapeCollisionAlgorithm::getAllContactManifolds(cbtManifoldArray& manifoldArray) {
    if (m_manifoldPtr && m_ownManifold) {
        manifoldArray.push_back(m_manifoldPtr);
    }
}

void cbtChTriangleShapeCollisionAlgorithm::_add_contact(const ChVector3d& candid_pA,
                                                        const ChVector3d& candid_pB,
                                                        const double dist,
                                                        cbtManifoldResult* resultOut,
                                                        const double offsetA,
                                                        const double offsetB) {
    // convert to Bullet vectors. Note: in absolute csys.
    cbtVector3 absA((cbtScalar)candid_pA.x(), (cbtScalar)candid_pA.y(), (cbtScalar)candid_pA.z());
    cbtVector3 absB((cbtScalar)candid_pB.x(), (cbtScalar)candid_pB.y(), (cbtScalar)candid_pB.z());
    ChVector3d dabsN_onB((candid_pA - candid_pB).GetNormalized());
    cbtVector3 absN_onB((cbtScalar)dabsN_onB.x(), (cbtScalar)dabsN_onB.y(), (cbtScalar)dabsN_onB.z());
    if (dist < 0)
        absN_onB = -absN_onB;  // flip norm to be coherent with dist sign
    resultOut->addContactPoint(absN_onB, absB + absN_onB * (cbtScalar)offsetB, (cbtScalar)(dist - (offsetA + offsetB)));
}

cbtCollisionAlgorithm* cbtChTriangleShapeCollisionAlgorithm::CreateFunc::CreateCollisionAlgorithm(cbtCollisionAlgorithmConstructionInfo& ci,
                                                                                                  const cbtCollisionObjectWrapper* body0Wrap,
                                                                                                  const cbtCollisionObjectWrapper* body1Wrap) {
    void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(cbtChTriangleShapeCollisionAlgorithm));
    if (!m_swapped) {
        return new (mem) cbtChTriangleShapeCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, false);
    } else {
        return new (mem) cbtChTriangleShapeCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, true);
    }
}

// ================================================================================================

cbtSegmentSegmentCollisionAlgorithm::cbtSegmentSegmentCollisionAlgorithm(cbtPersistentManifold* mf,
                                                                         const cbtCollisionAlgorithmConstructionInfo& ci,
                                                                         const cbtCollisionObjectWrapper* col0,
                                                                         const cbtCollisionObjectWrapper* col1,
                                                                         bool isSwapped)
    : cbtActivatingCollisionAlgorithm(ci, col0, col1), m_ownManifold(false), m_manifoldPtr(mf), m_isSwapped(isSwapped) {
    const cbtCollisionObjectWrapper* triObj1Wrap = m_isSwapped ? col1 : col0;
    const cbtCollisionObjectWrapper* triObj2Wrap = m_isSwapped ? col0 : col1;

    if (!m_manifoldPtr && m_dispatcher->needsCollision(triObj1Wrap->getCollisionObject(), triObj2Wrap->getCollisionObject())) {
        m_manifoldPtr = m_dispatcher->getNewManifold(triObj1Wrap->getCollisionObject(), triObj2Wrap->getCollisionObject());
        m_ownManifold = true;
    }
}

cbtSegmentSegmentCollisionAlgorithm::cbtSegmentSegmentCollisionAlgorithm(const cbtCollisionAlgorithmConstructionInfo& ci) : cbtActivatingCollisionAlgorithm(ci) {}

cbtSegmentSegmentCollisionAlgorithm ::~cbtSegmentSegmentCollisionAlgorithm() {
    if (m_ownManifold) {
        if (m_manifoldPtr)
            m_dispatcher->releaseManifold(m_manifoldPtr);
    }
}

void cbtSegmentSegmentCollisionAlgorithm::processCollision(const cbtCollisionObjectWrapper* body0,
                                                           const cbtCollisionObjectWrapper* body1,
                                                           const cbtDispatcherInfo& dispatchInfo,
                                                           cbtManifoldResult* resultOut) {
    (void)dispatchInfo;
    (void)resultOut;
    if (!m_manifoldPtr)
        return;

    const cbtCollisionObjectWrapper* triObj1Wrap = m_isSwapped ? body1 : body0;
    const cbtCollisionObjectWrapper* triObj2Wrap = m_isSwapped ? body0 : body1;

    resultOut->setPersistentManifold(m_manifoldPtr);

    // Avoid persistence of contacts in manifold
    resultOut->getPersistentManifold()->clearManifold();

    auto segA = static_cast<const cbtSegmentShape*>(triObj1Wrap->getCollisionShape());
    auto segB = static_cast<const cbtSegmentShape*>(triObj2Wrap->getCollisionShape());
    auto seg_dataA = (ChCollisionModelBullet::ShapeData*)segA->getUserPointer();
    auto seg_dataB = (ChCollisionModelBullet::ShapeData*)segB->getUserPointer();
    ChCollisionModelBullet* bt_modelA = seg_dataA->bt_model;
    ChCollisionModelBullet* bt_modelB = seg_dataB->bt_model;

    auto seg_parentA = seg_dataA->ch_shape->GetParentShape();
    auto seg_parentB = seg_dataB->ch_shape->GetParentShape();

    // Discard collisions between connected segments
    bool check = (seg_parentA == nullptr) ||  // 1st segment from an FEA segment set
                 (seg_parentB == nullptr) ||  // 2nd segment from an FEA segment set
                 (bt_modelA == bt_modelB);    // segments from same connected segment set
    if (check) {
        if (segA->get_p1() == segB->get_p1() || segA->get_p1() == segB->get_p2())
            return;
        if (segA->get_p2() == segB->get_p1() || segA->get_p2() == segB->get_p2())
            return;
    }

    //// TODO
    
    return;
}

cbtScalar cbtSegmentSegmentCollisionAlgorithm::calculateTimeOfImpact(cbtCollisionObject* body0,
                                                                     cbtCollisionObject* body1,
                                                                     const cbtDispatcherInfo& dispatchInfo,
                                                                     cbtManifoldResult* resultOut) {
    // not yet
    return cbtScalar(1.);
}

void cbtSegmentSegmentCollisionAlgorithm::getAllContactManifolds(cbtManifoldArray& manifoldArray) {
    if (m_manifoldPtr && m_ownManifold) {
        manifoldArray.push_back(m_manifoldPtr);
    }
}
void cbtSegmentSegmentCollisionAlgorithm::_add_contact(const ChVector3d& candid_pA,
                                                       const ChVector3d& candid_pB,
                                                       const double dist,
                                                       cbtManifoldResult* resultOut,
                                                       const double offsetA,
                                                       const double offsetB) {
    //// TODO
}

cbtCollisionAlgorithm* cbtSegmentSegmentCollisionAlgorithm::CreateFunc::CreateCollisionAlgorithm(cbtCollisionAlgorithmConstructionInfo& ci,
                                                                                                 const cbtCollisionObjectWrapper* body0Wrap,
                                                                                                 const cbtCollisionObjectWrapper* body1Wrap) {
    void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(cbtSegmentSegmentCollisionAlgorithm));
    if (!m_swapped) {
        return new (mem) cbtSegmentSegmentCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, false);
    } else {
        return new (mem) cbtSegmentSegmentCollisionAlgorithm(0, ci, body0Wrap, body1Wrap, true);
    }
}

}  // namespace chrono
