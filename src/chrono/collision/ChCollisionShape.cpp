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

#include <iostream>
#include <mutex>
#include <set>

#include "chrono/collision/ChCollisionShape.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChCollisionShape)

CH_ENUM_MAPPER_BEGIN(ChCollisionShape_Type_enum_mapper, ChCollisionShape::Type)
CH_ENUM_VAL(SPHERE)
CH_ENUM_VAL(ELLIPSOID)
CH_ENUM_VAL(BOX)
CH_ENUM_VAL(CYLINDER)
CH_ENUM_VAL(CONVEXHULL)
CH_ENUM_VAL(TRIANGLEMESH)
CH_ENUM_VAL(BARREL)
CH_ENUM_VAL(POINT)
CH_ENUM_VAL(TRIANGLE)
CH_ENUM_VAL(CAPSULE)
CH_ENUM_VAL(CONE)
CH_ENUM_VAL(ROUNDEDBOX)
CH_ENUM_VAL(ROUNDEDCYL)
CH_ENUM_VAL(TETRAHEDRON)
CH_ENUM_VAL(PATH2D)
CH_ENUM_VAL(SEGMENT2D)
CH_ENUM_VAL(ARC2D)
CH_ENUM_VAL(UNKNOWN_SHAPE)
CH_ENUM_MAPPER_END(ChCollisionShape_Type_enum_mapper);


ChCollisionShape::ChCollisionShape(Type type) : m_type(type) {}

ChCollisionShape::ChCollisionShape(Type type, std::shared_ptr<ChContactMaterial> material) : m_type(type), m_material(material) {}

void ChCollisionShape::SetParentShape(std::shared_ptr<ChCollisionShape> parent) {
    m_parent = parent.get();
}

void ChCollisionShape::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChCollisionShape>();
    // serialize all member data:
    archive_out << CHNVP(m_material);
    archive_out << CHNVP(is_mutable);
    archive_out << CHNVP(ChCollisionShape_Type_enum_mapper(m_type), "ChCollisionShape__Type");
}

void ChCollisionShape::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChCollisionShape>();
    // stream in all member data:
    archive_in >> CHNVP(m_material);
    archive_in >> CHNVP(is_mutable);
    archive_in >> CHNVP(ChCollisionShape_Type_enum_mapper(m_type), "ChCollisionShape__Type");
}

std::string ChCollisionShape::GetTypeAsString(Type type) {
    switch (type) {
        case Type::SPHERE:
            return "SPHERE";
        case Type::ELLIPSOID:
            return "ELLIPSOID";
        case Type::BOX:
            return "BOX";
        case Type::CYLINDER:
            return "CYLINDER";
        case Type::CONVEXHULL:
            return "CONVEXHULL";
        case Type::TRIANGLEMESH:
            return "TRIANGLEMESH";
        case Type::BARREL:
            return "BARREL";
        case Type::POINT:
            return "POINT";
        case Type::SEGMENT:
            return "SEGMENT";
        case Type::TRIANGLE:
            return "TRIANGLE";
        case Type::CONNECTEDTRIANGLE:
            return "CONNECTEDTRIANGLE";
        case Type::CAPSULE:
            return "CAPSULE";
        case Type::CONE:
            return "CONE";
        case Type::ROUNDEDBOX:
            return "ROUNDEDBOX";
        case Type::ROUNDEDCYL:
            return "ROUNDEDCYL";
        case Type::TETRAHEDRON:
            return "TETRAHEDRON";
        case Type::PATH2D:
            return "PATH2D";
        case Type::SEGMENT2D:
            return "SEGMENT2D";
        case Type::ARC2D:
            return "ARC2D";
        default:
            return "UNKNOWN_SHAPE";
    }
}

void ChCollisionShape::ReportUnsupported(Type type, const std::string& backend) {
    // Collision models can be populated from more than one thread, so guard the record of what has been reported.
    static std::mutex mutex;
    static std::set<std::string> reported;

    std::string type_name = GetTypeAsString(type);

    std::lock_guard<std::mutex> lock(mutex);
    if (!reported.insert(backend + "/" + type_name).second)
        return;

    std::cerr << "Warning: the " << backend << " system does not support collision shapes of type " << type_name
              << "; the shape is excluded from the collision model. Further occurrences of this shape type are not reported." << std::endl;
}

}  // namespace chrono
