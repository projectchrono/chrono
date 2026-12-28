/*
***CHRONO***
*/

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "cbtBarrelShape.h"

#include "BulletCollision/CollisionShapes/cbtCollisionMargin.h"
#include "LinearMath/cbtQuaternion.h"

cbtBarrelShape::cbtBarrelShape(cbtScalar sY_low, cbtScalar sY_high, cbtScalar sR_vert, cbtScalar sR_hor, cbtScalar sR_offset) {
    Y_low = sY_low;
    Y_high = sY_high;
    R_vert = sR_vert;
    R_hor = sR_hor;
    R_offset = sR_offset;
    m_shapeType = BARREL_SHAPE_PROXYTYPE;
    setInset(0);
}

void cbtBarrelShape::setInset(cbtScalar inset) {
    m_inset = inset;
    m_core_Y_low = std::max(Y_low, -R_vert) + m_inset;
    m_core_Y_high = std::min(Y_high, R_vert) - m_inset;
    m_core_R_low = calcCoreRadius(m_core_Y_low);
    m_core_R_high = calcCoreRadius(m_core_Y_high);
}

cbtScalar cbtBarrelShape::getMaxInset() const {
    // Range of the ellipse parameter, as sin(t) = Y / R_vert
    double sin_low = std::max(-1.0, (double)Y_low / R_vert);
    double sin_high = std::min(+1.0, (double)Y_high / R_vert);

    double max_inset = R_vert * (sin_high - sin_low) / 2;

    // Radii of the end discs (only where the ellipse is cut)
    if (sin_low > -1)
        max_inset = std::min(max_inset, R_offset + R_hor * std::sqrt(1 - sin_low * sin_low));
    if (sin_high < +1)
        max_inset = std::min(max_inset, R_offset + R_hor * std::sqrt(1 - sin_high * sin_high));

    // Radius of curvature of the ellipse (monotonic in sin^2(t), so the minimum is at one end of the range)
    double sin2_a = sin_low * sin_low;
    double sin2_b = sin_high * sin_high;
    double sin2_min = (sin_low * sin_high < 0) ? 0 : std::min(sin2_a, sin2_b);
    double sin2_max = std::max(sin2_a, sin2_b);
    for (double sin2 : {sin2_min, sin2_max}) {
        double g = (double)R_hor * R_hor * sin2 + (double)R_vert * R_vert * (1 - sin2);
        max_inset = std::min(max_inset, g * std::sqrt(g) / ((double)R_hor * R_vert));
    }

    return (cbtScalar)std::max(max_inset, 0.0);
}

cbtScalar cbtBarrelShape::calcCoreRadius(cbtScalar Y) const {
    // The core profile is the curve parallel to the ellipse, at a distance m_inset.
    // The level of a point on this curve increases with the ellipse parameter; find the parameter by bisection.
    double t_low = -SIMD_HALF_PI;
    double t_high = +SIMD_HALF_PI;
    double radius = 0;
    for (int i = 0; i < 50; i++) {
        double t = (t_low + t_high) / 2;
        double nR = std::cos(t) * R_vert;
        double nY = std::sin(t) * R_hor;
        double len = std::sqrt(nR * nR + nY * nY);
        radius = R_offset + R_hor * std::cos(t) - m_inset * nR / len;
        if (R_vert * std::sin(t) - m_inset * nY / len < Y)
            t_low = t;
        else
            t_high = t;
    }
    return (cbtScalar)radius;
}

cbtVector3 cbtBarrelShape::localGetSupportingVertexWithoutMargin(const cbtVector3& vec0) const {
    // Unit search direction in the plane of the profile (radial and vertical components).
    // For a vertical direction, all radial directions are equivalent.
    cbtScalar pR = std::sqrt(vec0.x() * vec0.x() + vec0.z() * vec0.z());
    cbtScalar dX = pR > 0 ? vec0.x() / pR : cbtScalar(1);
    cbtScalar dZ = pR > 0 ? vec0.z() / pR : cbtScalar(0);
    cbtScalar len = std::sqrt(pR * pR + vec0.y() * vec0.y());
    cbtScalar nR = len > 0 ? pR / len : cbtScalar(1);
    cbtScalar nY = len > 0 ? vec0.y() / len : cbtScalar(0);

    // Support point on the lathed ellipse, offset inward
    cbtScalar eR = R_hor * nR;
    cbtScalar eY = R_vert * nY;
    cbtScalar e = std::sqrt(eR * eR + eY * eY);
    cbtScalar sR = R_offset + R_hor * eR / e - m_inset * nR;
    cbtScalar sY = R_vert * eY / e - m_inset * nY;

    // Support point on the edge of the top or bottom disc
    if (sY > m_core_Y_high) {
        sR = m_core_R_high;
        sY = m_core_Y_high;
    } else if (sY < m_core_Y_low) {
        sR = m_core_R_low;
        sY = m_core_Y_low;
    }

    return cbtVector3(dX * sR, sY, dZ * sR);
}

void cbtBarrelShape::batchedUnitVectorGetSupportingVertexWithoutMargin(const cbtVector3* vectors, cbtVector3* supportVerticesOut, int numVectors) const {
    printf("NOT SUPPORTED!! \n");
}

void cbtBarrelShape::calculateLocalInertia(cbtScalar mass, cbtVector3& inertia) const {
    //// TODO
    // as an approximation, take the inertia of the box that bounds the barrel

    cbtTransform ident;
    ident.setIdentity();

    cbtVector3 halfExtents;

    halfExtents.setValue((R_hor + R_offset), (R_vert), (R_hor + R_offset));

    cbtScalar margin = CONVEX_DISTANCE_MARGIN;

    cbtScalar lx = cbtScalar(2.) * (halfExtents[0] + margin);
    cbtScalar ly = cbtScalar(2.) * (halfExtents[1] + margin);
    cbtScalar lz = cbtScalar(2.) * (halfExtents[2] + margin);
    const cbtScalar x2 = lx * lx;
    const cbtScalar y2 = ly * ly;
    const cbtScalar z2 = lz * lz;
    const cbtScalar scaledmass = mass * cbtScalar(.08333333);

    inertia[0] = scaledmass * (y2 + z2);
    inertia[1] = scaledmass * (x2 + z2);
    inertia[2] = scaledmass * (x2 + y2);
}

void cbtBarrelShape::getAabb(const cbtTransform& t, cbtVector3& aabbMin, cbtVector3& aabbMax) const {
    cbtScalar radius = R_hor + R_offset - m_inset;
    cbtVector3 halfExtents(radius, (m_core_Y_high - m_core_Y_low) / 2, radius);

    cbtMatrix3x3 abs_b = t.getBasis().absolute();
    cbtVector3 center = t(cbtVector3(0, (m_core_Y_high + m_core_Y_low) / 2, 0));
    cbtVector3 extent = cbtVector3(abs_b[0].dot(halfExtents), abs_b[1].dot(halfExtents), abs_b[2].dot(halfExtents));
    extent += cbtVector3(getMargin(), getMargin(), getMargin());

    aabbMin = center - extent;
    aabbMax = center + extent;
}
