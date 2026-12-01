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

#include <cstdio>

#include "chrono/geometry/ChGeometry.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
// CH_FACTORY_REGISTER(ChGeometry)  // NO! Abstract class!


CH_ENUM_MAPPER_BEGIN(ChGeometry_Type_mapper, ChGeometry::Type)
CH_ENUM_VAL(NONE)
CH_ENUM_VAL(SPHERE)
CH_ENUM_VAL(ELLIPSOID)
CH_ENUM_VAL(BOX)
CH_ENUM_VAL(CYLINDER)
CH_ENUM_VAL(TRIANGLE)
CH_ENUM_VAL(CAPSULE)
CH_ENUM_VAL(CONE)
CH_ENUM_VAL(LINE)
CH_ENUM_VAL(LINE_ARC)
CH_ENUM_VAL(LINE_BEZIER)
CH_ENUM_VAL(LINE_CAM)
CH_ENUM_VAL(LINE_PATH)
CH_ENUM_VAL(LINE_POLY)
CH_ENUM_VAL(LINE_SEGMENT)
CH_ENUM_VAL(ROUNDED_BOX)
CH_ENUM_VAL(ROUNDED_CYLINDER)
CH_ENUM_VAL(TRIANGLEMESH)
CH_ENUM_VAL(TRIANGLEMESH_CONNECTED)
CH_ENUM_VAL(TRIANGLEMESH_SOUP)
CH_ENUM_MAPPER_END(ChGeometry_Type_mapper)


ChAABB ChGeometry::GetBoundingBox() const {
    return ChAABB();
}

void ChGeometry::InflateBoundingBox(ChAABB& bbox) const {
    auto this_bbox = GetBoundingBox();
    bbox.min = Vmin(bbox.min, this_bbox.min);
    bbox.max = Vmin(bbox.max, this_bbox.max);
}

double ChGeometry::GetBoundingSphereRadius() const {
    auto bbox = GetBoundingBox();
    return bbox.Size().Length() / 2;
}

void ChGeometry::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChGeometry>();
    Type type = GetType();
    archive_out << CHNVP(ChGeometry_Type_mapper(type), "ChGeometry__Type");  // unnecessary-not data, but useful for debugging
}

void ChGeometry::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChGeometry>();
    Type type = GetType();
    archive_in >> CHNVP(ChGeometry_Type_mapper(type), "ChGeometry__Type");  // unnecessary-not data, but useful for debugging
}

}  // end namespace chrono
