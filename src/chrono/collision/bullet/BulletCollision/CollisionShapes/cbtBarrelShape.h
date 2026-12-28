/*
***CHRONO***
*/

#ifndef BT_BARREL_SHAPE_H
#define BT_BARREL_SHAPE_H

#include "cbtConvexInternalShape.h"
#include "BulletCollision/BroadphaseCollision/cbtBroadphaseProxy.h"  // for the types

/// cbtBarrelShape represents a barrel-like shape (with vertical axis)
/// made by lathing an arc of an ellipse around the vertical Y axis.
/// The center of the ellipse is on Y=0 level, and it is offset by R_offset from
/// the Y axis in radial direction. The two radii of the ellipse are R_vert (for the
/// vertical direction, i.e. the axis parallel to Y) and R_hor (for the axis that
/// is perpendicular to Y). Also, the solid is clamped with two discs on the top and
/// the bottom, at levels Y_low and Y_high.
/// These are the dimensions of the barrel surface. The core shape (without the Bullet margin) is the barrel offset inward
/// by a specified distance (see setInset), so that a margin equal to this distance recovers the barrel surface.
class cbtBarrelShape : public cbtConvexInternalShape {
  private:
    cbtScalar Y_low;
    cbtScalar Y_high;
    cbtScalar R_vert;
    cbtScalar R_hor;
    cbtScalar R_offset;

    cbtScalar m_inset;        ///< inward offset of the core shape
    cbtScalar m_core_Y_low;   ///< level of the bottom disc of the core shape
    cbtScalar m_core_Y_high;  ///< level of the top disc of the core shape
    cbtScalar m_core_R_low;   ///< radius of the bottom disc of the core shape
    cbtScalar m_core_R_high;  ///< radius of the top disc of the core shape

    /// Calculate the radius of the core shape at the specified level.
    cbtScalar calcCoreRadius(cbtScalar Y) const;

  public:
    cbtBarrelShape(cbtScalar sY_low, cbtScalar sY_high, cbtScalar sR_vert, cbtScalar sR_hor, cbtScalar sR_offset);

    /// Set the inward offset of the core shape.
    /// This distance must be smaller than the value returned by getMaxInset.
    void setInset(cbtScalar inset);

    /// Get the upper limit for the inward offset of the core shape.
    /// This is the smallest of the barrel half height, the radii of the end discs, and the radius of curvature of the arc.
    cbtScalar getMaxInset() const;

    /// CollisionShape Interface
    virtual void calculateLocalInertia(cbtScalar mass, cbtVector3& inertia) const;

    /// cbtConvexShape Interface
    virtual cbtVector3 localGetSupportingVertexWithoutMargin(const cbtVector3& vec) const;

    virtual void batchedUnitVectorGetSupportingVertexWithoutMargin(const cbtVector3* vectors, cbtVector3* supportVerticesOut, int numVectors) const;

    // virtual int	getShapeType() const { return BARREL_SHAPE_PROXYTYPE; }

    virtual const char* getName() const { return "BarrelShape"; }

    virtual void getAabb(const cbtTransform& t, cbtVector3& aabbMin, cbtVector3& aabbMax) const;

    cbtScalar getY_low() const { return Y_low; }
    cbtScalar getY_high() const { return Y_high; }
    cbtScalar getR_vert() const { return R_vert; }
    cbtScalar getR_hor() const { return R_hor; }
    cbtScalar getR_offset() const { return R_offset; }
};

#endif
