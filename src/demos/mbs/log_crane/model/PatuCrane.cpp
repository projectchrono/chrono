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
// Model of the PATU 655 log crane (see PatuCrane.h).
//
// =============================================================================

#include <cmath>

#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/utils/ChConstants.h"

#include "model/PatuCrane.h"

using namespace chrono;

namespace {

// Point at offset (0, y, z) from the given point, in a frame rotated by the given angle about X
ChVector3d Offset(const ChVector3d& point, double angle, double y, double z) {
    return point + QuatFromAngleX(angle).Rotate(ChVector3d(0, y, z));
}

// Intersection of two circles in the YZ plane, with centers P1 and P2 and radii r1 and r2.
// Of the two intersections, return the one on the side of P2 - P1 turned by +90 degrees about X: the assembly of the
// crane's four-bar mechanism.
ChVector3d CircleIntersection(const ChVector3d& P1, double r1, const ChVector3d& P2, double r2) {
    ChVector3d u = P2 - P1;
    double dist = u.Length();
    u /= dist;
    ChVector3d n(0, -u.z(), u.y());
    double a = (r1 * r1 - r2 * r2 + dist * dist) / (2 * dist);
    double h = std::sqrt(r1 * r1 - a * a);
    return P1 + a * u + h * n;
}

// Add a cylinder between two points (absolute frame) to the visual model of a body
void AddCylinder(std::shared_ptr<ChBody> body, const ChVector3d& p1, const ChVector3d& p2, double radius, const ChColor& color) {
    ChVector3d q1 = body->TransformPointParentToLocal(p1);
    ChVector3d q2 = body->TransformPointParentToLocal(p2);
    ChVector3d axis = q2 - q1;
    auto cylinder = chrono_types::make_shared<ChVisualShapeCylinder>(radius, axis.Length());
    cylinder->SetColor(color);
    body->AddVisualShape(cylinder, ChFrame<>(0.5 * (q1 + q2), QuatFromVec2Vec(VECT_Z, axis.GetNormalized())));
}

// Add a sphere at a point (absolute frame) to the visual model of a body
void AddSphere(std::shared_ptr<ChBody> body, const ChVector3d& p, double radius, const ChColor& color) {
    auto sphere = chrono_types::make_shared<ChVisualShapeSphere>(radius);
    sphere->SetColor(color);
    body->AddVisualShape(sphere, ChFrame<>(body->TransformPointParentToLocal(p), QUNIT));
}

// Add a mesh of the crane (an OBJ file in data/models/patu_crane, with its materials) to the visual model of an object
void AddMesh(std::shared_ptr<ChObj> obj, const std::string& name, const ChFrame<>& frame) {
    auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(GetChronoDataFile("models/patu_crane/" + name + ".obj"), true, true);
    auto shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    shape->SetMesh(mesh);
    shape->SetName(name);
    obj->AddVisualShape(shape, frame);
}

}  // namespace

// -----------------------------------------------------------------------------

PatuCrane::PatuCrane(ChSystem& sys, double phi32, double phi63, VisualizationType vis_type) : m_sys(sys), m_vis_type(vis_type) {
    // Joint, center of mass, and actuator end point locations, with the pillar in its initial orientation. The frame
    // of each body is rotated about X by its absolute angle.
    ChVector3d J0(0, 0, 0);
    ChVector3d G2 = Offset(J0, 0, -0.0174, 0.577291);
    ChVector3d J1 = Offset(J0, 0, -0.09, 1.4261);
    ChVector3d A = Offset(J0, 0, 0.17, 0.386113249);

    double angle3 = phi32;
    ChVector3d G3 = Offset(J1, angle3, 1.229248, 0.055596);
    ChVector3d J2 = Offset(J1, angle3, 2.880080943, 0.021592554);
    ChVector3d J5 = Offset(J1, angle3, 2.69, -0.006592554);
    ChVector3d B = Offset(J1, angle3, 0.3025, -0.105);
    ChVector3d C = Offset(J1, angle3, 1.263, 0.206702194);

    double angle6 = phi32 + phi63;
    ChVector3d J3 = Offset(J2, angle6, -0.09, 0.24);
    ChVector3d G6 = Offset(J2, angle6, 0.659828, 0.248021);
    ChVector3d G7 = Offset(G6, angle6, 0.12, 0);

    // Close the four-bar loop: J4 is at distance 0.44 from J5 (link 4) and 0.48 from J3 (link 5)
    ChVector3d J4 = CircleIntersection(J5, 0.44, J3, 0.48);
    double angle4 = std::atan2(J4.z() - J5.z(), J4.y() - J5.y());
    double angle5 = std::atan2(J3.z() - J4.z(), J3.y() - J4.y());
    ChVector3d G4 = Offset(J5, angle4, 0.22, 0);
    ChVector3d G5 = Offset(J4, angle5, 0.24, 0);

    // Bodies, with the masses and inertias of Table 2 in the paper
    auto create_body = [&sys](const std::string& name, double mass, const ChVector3d& inertia, const ChVector3d& pos, double angle) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetName(name);
        body->SetMass(mass);
        body->SetInertiaXX(inertia);
        body->SetPos(pos);
        body->SetRot(QuatFromAngleX(angle));
        sys.AddBody(body);
        return body;
    };

    m_ground = chrono_types::make_shared<ChBody>();
    m_ground->SetName("ground");
    m_ground->SetFixed(true);
    sys.AddBody(m_ground);

    m_pillar = create_body("pillar", 61.39, ChVector3d(13, 12.83, 0.41), G2, 0);
    m_lift_boom = create_body("lift boom", 140.14, ChVector3d(123.05, 1.41, 123.21), G3, angle3);
    m_link4 = create_body("link 4", 10, ChVector3d(0.26, 0.01, 0.25), G4, angle4);
    m_link5 = create_body("link 5", 10, ChVector3d(0.26, 0.01, 0.25), G5, angle5);
    m_tilt_boom = create_body("tilt boom", 113.76, ChVector3d(78.10, 1.39, 74.92), G6, angle6);
    m_extension = create_body("extension arm", 110.01, ChVector3d(68.30, 1.38, 68.30), G7, angle6);

    // Revolute joints: J0 about the vertical axis; J1, J2, J3, and J5 about X
    ChQuaterniond rot_x = QuatFromAngleY(CH_PI_2);  // joint frame with its Z axis along X
    auto add_revolute = [&sys](std::shared_ptr<ChBody> body1, std::shared_ptr<ChBody> body2, const ChVector3d& pos, const ChQuaterniond& rot) {
        auto joint = chrono_types::make_shared<ChLinkRevolute>();
        joint->Initialize(body1, body2, ChFrame<>(pos, rot));
        sys.AddLink(joint);
    };
    add_revolute(m_ground, m_pillar, J0, QUNIT);
    add_revolute(m_pillar, m_lift_boom, J1, rot_x);
    add_revolute(m_lift_boom, m_tilt_boom, J2, rot_x);
    add_revolute(m_link5, m_tilt_boom, J3, rot_x);
    add_revolute(m_lift_boom, m_link4, J5, rot_x);

    // Joint J4 between the two links: a point-on-line constraint along X. With a revolute joint there, the constraints
    // of the four-bar loop would be redundant in 3D; the revolute joints J3 and J5 already keep both links in the plane.
    auto joint4 = chrono_types::make_shared<ChLinkLockPointLine>();
    joint4->Initialize(m_link4, m_link5, ChFrame<>(J4, QUNIT));
    sys.AddLink(joint4);

    // Joint J6: the extension arm is welded to the tilt boom
    auto joint6 = chrono_types::make_shared<ChLinkLockLock>();
    joint6->Initialize(m_tilt_boom, m_extension, ChFrame<>(G6, QUNIT));
    sys.AddLink(joint6);

    // Actuator end points, in the frames of their bodies
    m_loc_A = m_pillar->TransformPointParentToLocal(A);
    m_loc_B = m_lift_boom->TransformPointParentToLocal(B);
    m_loc_C = m_lift_boom->TransformPointParentToLocal(C);
    m_loc_J4 = m_link4->TransformPointParentToLocal(J4);

    // Visualization with meshes of the actual crane. The mesh of each body is given in a frame at one of its joints,
    // with the axes of the body frame (the links of the four-bar mechanism have their Y axis along the link).
    if (m_vis_type == VisualizationType::MESH) {
        AddMesh(m_pillar, "pillar", ChFrame<>(m_pillar->TransformPointParentToLocal(J0), QUNIT));
        AddMesh(m_lift_boom, "lift_boom", ChFrame<>(m_lift_boom->TransformPointParentToLocal(J1), QUNIT));
        AddMesh(m_link4, "bracket1", ChFrame<>(m_link4->TransformPointParentToLocal(J5), QUNIT));
        AddMesh(m_link5, "bracket2", ChFrame<>(m_link5->TransformPointParentToLocal(J4), QUNIT));
        AddMesh(m_tilt_boom, "tilt_boom", ChFrame<>(m_tilt_boom->TransformPointParentToLocal(J2), QUNIT));
        return;
    }

    // Visualization with simple shapes, not the geometry of the actual crane
    ChColor color_boom(0.85f, 0.55f, 0.15f);
    ChColor color_frame(0.5f, 0.5f, 0.55f);
    ChColor color_joint(0.7f, 0.3f, 0.3f);
    AddCylinder(m_pillar, J0, J1, 0.08, color_frame);
    AddCylinder(m_lift_boom, J1, J2, 0.06, color_boom);
    AddCylinder(m_link4, J5, J4, 0.02, color_frame);
    AddCylinder(m_link5, J4, J3, 0.02, color_frame);
    AddCylinder(m_tilt_boom, J2, Offset(J2, angle6, 0, 0.248021), 0.04, color_boom);
    AddCylinder(m_tilt_boom, Offset(J2, angle6, 0, 0.248021), Offset(J2, angle6, 1.6, 0.248021), 0.055, color_boom);
    AddCylinder(m_extension, Offset(G7, angle6, -1.35, 0), Offset(G7, angle6, 1.35, 0), 0.04, color_frame);
    AddSphere(m_ground, J0, 0.1, color_joint);
    AddSphere(m_pillar, J1, 0.06, color_joint);
    AddSphere(m_lift_boom, J2, 0.05, color_joint);
    AddSphere(m_lift_boom, J5, 0.04, color_joint);
    AddSphere(m_link4, J4, 0.04, color_joint);
    AddSphere(m_tilt_boom, J3, 0.04, color_joint);
    AddSphere(m_pillar, A, 0.04, color_joint);
    AddSphere(m_lift_boom, B, 0.04, color_joint);
    AddSphere(m_lift_boom, C, 0.04, color_joint);
}

std::array<double, 2> PatuCrane::CalcStaticActuatorForces() {
    // Hold the actuator end points at their current distances
    auto lift = chrono_types::make_shared<ChLinkDistance>();
    lift->Initialize(m_pillar, m_lift_boom, true, m_loc_A, m_loc_B);
    auto tilt = chrono_types::make_shared<ChLinkDistance>();
    tilt->Initialize(m_lift_boom, m_link4, true, m_loc_C, m_loc_J4);
    m_sys.AddLink(lift);
    m_sys.AddLink(tilt);

    // Reactions at rest
    m_sys.DoAssembly(AssemblyAnalysis::Level::FULL);

    // The reaction on the second body, along the X axis of the second link frame, points from the second end point to
    // the first; an actuator extending with a positive force pushes the second body the opposite way.
    std::array<double, 2> forces = {-lift->GetReaction2().force.x(), -tilt->GetReaction2().force.x()};

    m_sys.RemoveLink(lift);
    m_sys.RemoveLink(tilt);

    return forces;
}

void PatuCrane::ConnectActuators(std::shared_ptr<ChLinearActuator> lift, std::shared_ptr<ChLinearActuator> tilt) {
    lift->Connect(m_pillar, m_lift_boom, true, m_loc_A, m_loc_B);
    tilt->Connect(m_lift_boom, m_link4, true, m_loc_C, m_loc_J4);
    m_sys.Add(lift);
    m_sys.Add(tilt);

    if (m_vis_type == VisualizationType::MESH) {
        // Cylinders and rods on the visual carriers of the actuators. The mesh of each part extends along X from its pin,
        // so a part at end point 2 is turned to point back toward end point 1. The lift cylinder hangs from the lift boom
        // (end point 2), with its rod at the pillar (end point 1); the tilt cylinder is on the lift boom (end point 1),
        // with its rod at link 4 (end point 2).
        ChFrame<> turned(VNULL, QuatFromAngleZ(CH_PI));
        AddMesh(lift->GetVisualCarrier1(), "lift_rod", ChFrame<>());
        AddMesh(lift->GetVisualCarrier2(), "lift_cylinder", turned);
        AddMesh(tilt->GetVisualCarrier1(), "tilt_cylinder", ChFrame<>());
        AddMesh(tilt->GetVisualCarrier2(), "tilt_rod", turned);
        lift->GetVisualCarrier1()->SetName("lift rod");
        lift->GetVisualCarrier2()->SetName("lift cylinder");
        tilt->GetVisualCarrier1()->SetName("tilt cylinder");
        tilt->GetVisualCarrier2()->SetName("tilt rod");
    } else {
        // Segments between the actuator end points
        lift->AddVisualShape(chrono_types::make_shared<ChVisualShapeSegment>());
        tilt->AddVisualShape(chrono_types::make_shared<ChVisualShapeSegment>());
    }
}

double PatuCrane::GetLiftBoomAngle() const {
    ChQuaterniond q = m_pillar->GetRot().GetConjugate() * m_lift_boom->GetRot();
    return std::remainder(2 * std::atan2(q.e1(), q.e0()), CH_2PI);
}

double PatuCrane::GetTiltBoomAngle() const {
    ChQuaterniond q = m_lift_boom->GetRot().GetConjugate() * m_tilt_boom->GetRot();
    double angle = std::fmod(2 * std::atan2(q.e1(), q.e0()), CH_2PI);
    return angle < 0 ? angle + CH_2PI : angle;
}

double PatuCrane::GetPillarAngle() const {
    ChQuaterniond q = m_pillar->GetRot();
    return std::remainder(2 * std::atan2(q.e3(), q.e0()), CH_2PI);
}
