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
// Unit test for contact distances with the Bullet-based collision system.
//
// A sphere is placed at a known signed distance (gap) from the surface of another
// shape, and the distance, normal, and points of the reported contact are compared
// with the exact values. The tests cover small shapes, shapes that are thin compared
// to the safe margin, barrel shapes, the custom sphere-cylinder algorithm, shapes with
// zero collision envelope and margin, and many orientations of rounded shapes.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChSystemNSC.h"

#include "gtest/gtest.h"

using namespace chrono;

// -----------------------------------------------------------------------------

// Collision envelope and safe margin
struct Tolerances {
    double envelope;
    double margin;
};

const Tolerances default_tol = {0.03, 0.01};
const Tolerances small_tol = {1e-3, 5e-4};
const Tolerances zero_tol = {0, 0};

// Signed distances from the sphere to the shape surface
const std::vector<double> gaps = {-1e-3, -5e-4, 5e-4};

// Contact found by the collision system
struct Contact {
    int num_contacts = 0;
    double distance = 0;
    ChVector3d normal;
    ChVector3d point_shape;   // contact point on the shape
    ChVector3d point_sphere;  // contact point on the sphere
};

class ContactCollector : public ChCollisionSystem::NarrowphaseCallback {
  public:
    virtual bool OnNarrowphase(ChCollisionInfo& cinfo) override {
        contact.num_contacts++;
        contact.distance = cinfo.distance;
        contact.normal = cinfo.vN;
        bool sphere_first = cinfo.shapeA->GetType() == ChCollisionShape::Type::SPHERE;
        contact.point_shape = sphere_first ? cinfo.vpB : cinfo.vpA;
        contact.point_sphere = sphere_first ? cinfo.vpA : cinfo.vpB;
        return true;
    }

    Contact contact;
};

std::shared_ptr<ChContactMaterial> GetMaterial() {
    static auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    return material;
}

// Find the contact between a shape and a sphere at the given position in the shape frame.
// Collision detection is performed the specified number of times, without moving the bodies.
std::vector<Contact> FindContacts(std::shared_ptr<ChCollisionShape> shape,
                                  const ChFramed& shape_frame,
                                  const ChQuaterniond& body_rot,
                                  double sphere_radius,
                                  const ChVector3d& sphere_pos,
                                  const Tolerances& tol,
                                  bool sphere_first,
                                  int num_evaluations) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetFixed(true);
    body->SetRot(body_rot);
    body->AddCollisionShape(shape, shape_frame);

    auto sphere = chrono_types::make_shared<ChBody>();
    sphere->SetPos(body_rot.Rotate(shape_frame.TransformPointLocalToParent(sphere_pos)));
    sphere->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(GetMaterial(), sphere_radius));

    for (auto& b : {body, sphere}) {
        b->GetCollisionModel()->SetEnvelope((float)tol.envelope);
        b->GetCollisionModel()->SetSafeMargin((float)tol.margin);
        b->EnableCollision(true);
    }

    sys.AddBody(sphere_first ? sphere : body);
    sys.AddBody(sphere_first ? body : sphere);

    auto collector = chrono_types::make_shared<ContactCollector>();
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(collector);

    std::vector<Contact> contacts;
    for (int i = 0; i < num_evaluations; i++) {
        collector->contact = Contact();
        sys.ComputeCollisions();
        contacts.push_back(collector->contact);
    }

    return contacts;
}

// Check contacts with a sphere placed at several distances from a point on the surface of a shape.
// The point and the outward surface normal are expressed in the shape frame.
// The default tolerance on the distance allows for the accuracy of the GJK algorithm in single precision.
void CheckContacts(std::shared_ptr<ChCollisionShape> shape,
                   const ChVector3d& point,
                   const ChVector3d& normal,
                   double sphere_radius,
                   const Tolerances& tol,
                   double tol_distance = 1e-4,
                   double tol_normal = 1e-4,
                   double tol_point = 2e-3) {
    // Shape frame relative to the body and body orientation
    const std::vector<std::pair<ChFramed, ChQuaterniond>> configs = {
        {ChFramed(), QUNIT},                     // aligned with the global frame
        {ChFramed(), QuatFromAngleX(-CH_PI_2)},  // shape Z axis along the global Y axis
        {ChFramed(ChVector3d(0.05, -0.1, 0.02), QuatFromAngleAxis(0.7, ChVector3d(1, -2, 0.5).GetNormalized())),
         QuatFromAngleAxis(CH_PI / 5, ChVector3d(1, 2, 3).GetNormalized())}  // shape not centered in the body
    };

    for (double gap : gaps) {
        for (const auto& config : configs) {
            for (bool sphere_first : {false, true}) {
                const auto& shape_frame = config.first;
                const auto& body_rot = config.second;
                auto contact = FindContacts(shape, shape_frame, body_rot, sphere_radius, point + (sphere_radius + gap) * normal, tol, sphere_first, 1)[0];
                ASSERT_EQ(contact.num_contacts, 1) << "gap: " << gap;
                EXPECT_NEAR(contact.distance, gap, tol_distance);
                // The contact normal may point from either object to the other
                ChVector3d normal_abs = body_rot.Rotate(shape_frame.TransformDirectionLocalToParent(normal));
                EXPECT_NEAR(std::abs(Vdot(contact.normal, normal_abs)), 1.0, tol_normal);
                // Contact points
                ChVector3d point_abs = body_rot.Rotate(shape_frame.TransformPointLocalToParent(point));
                EXPECT_LT((contact.point_shape - point_abs).Length(), tol_point);
                EXPECT_LT((contact.point_sphere - (point_abs + gap * normal_abs)).Length(), tol_point);
            }
        }
    }
}

// Create a convex hull shape for a box, rotated by the specified angle about the Y axis of the shape frame.
std::shared_ptr<ChCollisionShape> CreateBoxHull(const ChVector3d& hdims, double angle) {
    std::vector<ChVector3d> points;
    for (int i = 0; i < 8; i++) {
        ChVector3d p((i & 1) ? hdims.x() : -hdims.x(), (i & 2) ? hdims.y() : -hdims.y(), (i & 4) ? hdims.z() : -hdims.z());
        points.push_back(QuatFromAngleY(angle).Rotate(p));
    }
    return chrono_types::make_shared<ChCollisionShapeConvexHull>(GetMaterial(), points);
}

// -----------------------------------------------------------------------------

// Contacts found with the Bullet GJK algorithm, for shapes much smaller than one length unit.
TEST(BulletContacts, small_shapes) {
    const double radius = 0.17;
    const double sphere_radius = 0.027;

    for (double height : {9.9e-3, 10e-3, 10.1e-3, 40e-3}) {
        SCOPED_TRACE("height: " + std::to_string(height));
        auto rcyl = chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(GetMaterial(), radius, height, 1e-3);
        auto hull = CreateBoxHull(ChVector3d(radius, radius, height / 2), 0);
        for (double x : {0.0, 0.05, 0.1}) {
            for (double y : {0.0, 0.03, -0.07}) {
                CheckContacts(rcyl, ChVector3d(x, y, height / 2), VECT_Z, sphere_radius, small_tol);
                CheckContacts(hull, ChVector3d(x, y, height / 2), VECT_Z, sphere_radius, small_tol);
            }
        }
    }
}

// Shapes with a half thickness smaller than the safe margin.
TEST(BulletContacts, thin_shapes) {
    const double hlen = 0.1;
    const double sphere_radius = 0.02;

    for (double hthick : {0.003, 0.005, 0.008}) {
        SCOPED_TRACE("half thickness: " + std::to_string(hthick));
        const ChVector3d hdims(hlen, hlen, hthick);

        std::vector<std::pair<std::string, std::shared_ptr<ChCollisionShape>>> shapes = {
            {"box", chrono_types::make_shared<ChCollisionShapeBox>(GetMaterial(), 2.0 * hdims)},
            {"cylinder", chrono_types::make_shared<ChCollisionShapeCylinder>(GetMaterial(), hlen, 2 * hthick)},
            {"rounded box", chrono_types::make_shared<ChCollisionShapeRoundedBox>(GetMaterial(), 2.0 * hdims, 0.5 * hthick)},
            {"rounded box (full rounding)", chrono_types::make_shared<ChCollisionShapeRoundedBox>(GetMaterial(), 2.0 * hdims, hthick)},
            {"rounded cylinder", chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(GetMaterial(), hlen, 2 * hthick, 0.5 * hthick)},
            {"rounded cylinder (full rounding)", chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(GetMaterial(), hlen, 2 * hthick, hthick)},
            {"convex hull", CreateBoxHull(hdims, 0)}  //
        };

        for (const auto& shape : shapes) {
            SCOPED_TRACE(shape.first);
            for (double x : {0.0, 0.03, 0.06}) {
                for (double y : {0.0, 0.05}) {
                    CheckContacts(shape.second, ChVector3d(x, y, hthick), VECT_Z, sphere_radius, default_tol);
                }
            }
        }

        // Thin convex hull, inclined relative to the axes of the shape frame
        for (double angle : {CH_PI / 12, CH_PI_4}) {
            SCOPED_TRACE("inclined convex hull");
            auto rot = QuatFromAngleY(angle);
            CheckContacts(CreateBoxHull(hdims, angle), rot.Rotate(ChVector3d(0.03, 0.05, hthick)), rot.Rotate(VECT_Z), sphere_radius, default_tol);
        }
    }
}

// Barrel shapes (lathed arc of an ellipse, cut by two discs).
TEST(BulletContacts, barrel) {
    struct Barrel {
        double y_low, y_high;  // levels of the end discs
        double r_vert, r_hor;  // ellipse radii
        double r_offset;       // radial offset
    };
    const std::vector<Barrel> barrels = {
        {-0.05, 0.05, 0.2, 0.2, -0.16},  // roller of a mecanum wheel
        {-0.05, 0.08, 0.1, 0.03, 0.03},  // ellipse, different end levels
        {-0.2, 0.2, 0.1, 0.05, 0.0}      // full ellipsoid (not cut)
    };
    const double sphere_radius = 0.02;

    for (size_t i = 0; i < barrels.size(); i++) {
        SCOPED_TRACE("barrel " + std::to_string(i));
        const auto& b = barrels[i];
        auto shape = chrono_types::make_shared<ChCollisionShapeBarrel>(GetMaterial(), b.y_low, b.y_high, 2 * b.r_vert, 2 * b.r_hor, b.r_offset);
        double y_min = std::max(b.y_low, -b.r_vert);
        double y_max = std::min(b.y_high, +b.r_vert);

        // Bounding box
        auto aabb = shape->GetBoundingBox();
        double r_max = b.r_hor + b.r_offset;
        EXPECT_TRUE(aabb.min.Equals(ChVector3d(-r_max, y_min, -r_max), 1e-12));
        EXPECT_TRUE(aabb.max.Equals(ChVector3d(+r_max, y_max, +r_max), 1e-12));

        for (const auto& tol : {default_tol, small_tol}) {
            // Points on the lateral surface
            for (double s : {-0.6, 0.0, 0.3, 0.7}) {
                double y = s * (s < 0 ? -y_min : y_max);
                double sin_t = y / b.r_vert;
                double cos_t = std::sqrt(1 - sin_t * sin_t);
                ChVector3d normal(cos_t / b.r_hor, sin_t / b.r_vert, 0);
                normal.Normalize();
                auto rot = QuatFromAngleY(0.4);
                CheckContacts(shape, rot.Rotate(ChVector3d(b.r_offset + b.r_hor * cos_t, y, 0)), rot.Rotate(normal), sphere_radius, tol);
            }

            // Centers of the end discs
            CheckContacts(shape, ChVector3d(0, y_max, 0), VECT_Y, sphere_radius, tol);
            CheckContacts(shape, ChVector3d(0, y_min, 0), -VECT_Y, sphere_radius, tol);
        }
    }
}

// Custom sphere-cylinder algorithm (sharp edges).
TEST(BulletContacts, sphere_cylinder) {
    const double radius = 0.17;

    // Include spheres smaller than the envelope and a cylinder thinner than the safe margin
    for (double sphere_radius : {0.005, 0.027, 0.5}) {
        for (double height : {0.01, 0.3}) {
            SCOPED_TRACE("sphere radius: " + std::to_string(sphere_radius) + "  height: " + std::to_string(height));
            auto shape = chrono_types::make_shared<ChCollisionShapeCylinder>(GetMaterial(), radius, height);
            for (const auto& tol : {default_tol, small_tol}) {
                ChVector3d radial(std::cos(2.0), std::sin(2.0), 0);
                // End faces
                for (double r : {0.0, 0.05, 0.169}) {
                    CheckContacts(shape, r * radial + ChVector3d(0, 0, height / 2), VECT_Z, sphere_radius, tol, 1e-6, 1e-6);
                    CheckContacts(shape, r * radial - ChVector3d(0, 0, height / 2), -VECT_Z, sphere_radius, tol, 1e-6, 1e-6);
                }
                // Lateral surface
                for (double s : {-0.95, 0.0, 0.4})
                    CheckContacts(shape, radius * radial + ChVector3d(0, 0, s * height / 2), radial, sphere_radius, tol, 1e-6, 1e-6);
                // Edges
                for (double alpha : {0.3, 1.2}) {
                    ChVector3d normal = std::cos(alpha) * radial - std::sin(alpha) * VECT_Z;
                    CheckContacts(shape, radius * radial - ChVector3d(0, 0, height / 2), normal, sphere_radius, tol, 1e-6, 1e-5);
                }
            }
        }
    }
}

// Zero collision envelope and margin: a single contact must be found every time, for as long as the bodies do not move.
TEST(BulletContacts, zero_margin) {
    const double hlen = 0.1;
    const double hthick = 0.03;
    const double sphere_radius = 0.02;
    const double gap = -5e-4;
    const ChVector3d hdims(hlen, hlen, hthick);

    std::vector<std::pair<std::string, std::shared_ptr<ChCollisionShape>>> shapes = {
        {"box", chrono_types::make_shared<ChCollisionShapeBox>(GetMaterial(), 2.0 * hdims)},
        {"cylinder", chrono_types::make_shared<ChCollisionShapeCylinder>(GetMaterial(), hlen, 2 * hthick)},
        {"rounded cylinder", chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(GetMaterial(), hlen, 2 * hthick, 0.01)},
        {"convex hull", CreateBoxHull(hdims, 0)}  //
    };

    for (const auto& shape : shapes) {
        SCOPED_TRACE(shape.first);
        for (double x : {0.01, 0.03, 0.06}) {
            for (double angle : {0.0, 0.5, 2.0}) {
                for (bool sphere_first : {false, true}) {
                    auto body_rot = QuatFromAngleAxis(angle, ChVector3d(1, 2, 3).GetNormalized());
                    ChVector3d sphere_pos(x, 0.02, hthick + sphere_radius + gap);
                    auto contacts = FindContacts(shape.second, ChFramed(), body_rot, sphere_radius, sphere_pos, zero_tol, sphere_first, 5);
                    for (const auto& contact : contacts) {
                        ASSERT_EQ(contact.num_contacts, 1);
                        EXPECT_NEAR(contact.distance, gap, 1e-4);
                    }
                }
            }
        }
    }
}

// Rounded shapes in many orientations. The support points of the closest feature (a face or an edge) are almost coplanar or
// collinear, so roundoff errors in the GJK algorithm depend on the orientation.
TEST(BulletContacts, orientations) {
    const double sphere_radius = 0.1;
    const double gap = 0.02;
    const Tolerances tol = {0.05, 0.001};

    // Points on the shape surface (centers of a box face, a box edge, and a line on the cylinder) and surface normals
    const double srad = 0.2;
    const ChVector3d hdims(0.5, 0.3, 0.7);
    const ChVector3d n_edge = ChVector3d(1, 1, 0).GetNormalized();
    auto rbox = chrono_types::make_shared<ChCollisionShapeRoundedBox>(GetMaterial(), 2.0 * hdims, srad);
    auto rcyl = chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(GetMaterial(), 0.8, 1.5, 0.25);
    struct Case {
        std::string name;
        std::shared_ptr<ChCollisionShape> shape;
        ChVector3d point;
        ChVector3d normal;
    };
    const std::vector<Case> cases = {
        {"box face", rbox, ChVector3d(hdims.x(), 0, 0), VECT_X},
        {"box edge", rbox, ChVector3d(hdims.x() - srad, hdims.y() - srad, 0) + srad * n_edge, n_edge},
        {"cylinder side", rcyl, ChVector3d(0.8, 0, 0), VECT_X}  //
    };

    const int num_orientations = 1000;
    for (const auto& c : cases) {
        SCOPED_TRACE(c.name);
        for (int i = 0; i < num_orientations; i++) {
            auto rot = QuatFromAngleZ(0.37 * i) * QuatFromAngleX(0.59 * i) * QuatFromAngleY(0.83 * i);
            auto contact = FindContacts(c.shape, ChFramed(), rot, sphere_radius, c.point + (sphere_radius + gap) * c.normal, tol, i % 2 == 0, 1)[0];
            ChVector3d normal = rot.Rotate(c.normal);
            ASSERT_EQ(contact.num_contacts, 1) << "orientation " << i;
            ASSERT_NEAR(contact.distance, gap, 1e-3) << "orientation " << i;
            // The closest points on a face or an edge are unique, since the other shape is a sphere
            ASSERT_LT((contact.point_sphere - rot.Rotate(c.point) - gap * normal).Length(), 1e-2) << "orientation " << i;
            ASSERT_LT((contact.point_shape - rot.Rotate(c.point)).Length(), 1e-2) << "orientation " << i;
        }
    }
}
