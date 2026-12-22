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
// Authors: Dan Negrut
// =============================================================================
//
// Unit tests for the frame indifference of the 9-node hexahedral element
// ChElementHexaANCF_3813_9, with the Green-Lagrange and the Hencky strain
// formulations.
//
// The reference configuration of the element is a rectangular box, and the
// element material is isotropic. Rotating the element and its deformation
// together must therefore rotate its generalized internal force and its
// Jacobians, whatever the orientation of the element in the global frame. So
// must a rigid rotation superposed on the deformation alone.
//
// The tests below check, for both strain formulations:
// - that the generalized internal force and the stiffness and damping matrices
//   of one element rotate with the element and its deformation, at a large
//   deformation, with damping, in several orientations of the element;
// - that they rotate under a rigid rotation superposed on the deformation;
// - that the two strain formulations give the same generalized internal force
//   at a small deformation, in several orientations of the element;
// - that the geometric part of the stiffness matrix is consistent with the
//   generalized internal force under an infinitesimal rigid rotation;
// - that the nodal forces of the element under a uniaxial stretch match the
//   closed-form solution, in several orientations of the element;
// and, for the Green-Lagrange formulation, that the stiffness matrix matches
// central finite differences of the generalized internal force in several
// orientations of the element. A last test checks that the element warns about
// a reference configuration that is not a rectangular box with the dimensions
// given in SetDimensions.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"

#include "chrono/fea/ChElementHexaANCF_3813_9.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAcurv.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

using StrainFormulation = ChElementHexaANCF_3813_9::StrainFormulation;

// =============================================================================
// Common utilities
// =============================================================================

// Element dimensions (m)
static const double len_x = 0.3;
static const double len_y = 0.2;
static const double len_z = 0.1;

// Material: Young's modulus (Pa), Poisson's ratio, density (kg/m^3)
static const double young = 200e9;
static const double poisson = 0.3;
static const double density = 7800;

// Nodal coordinates of the element: the positions of the 8 corner nodes, followed by the curvature vectors r_xx, r_yy
// and r_zz of the central node.
using Coords = std::vector<ChVector3d>;
static const int NUM_VECTORS = 11;

// Orientations of the element relative to the global frame. With the identity, the edges of the element are along the
// global axes.
struct Orientation {
    std::string name;
    ChMatrix33<> R;
};

static std::vector<Orientation> GetOrientations() {
    return {
        {"aligned with the global frame", ChMatrix33<>(QUNIT)},
        {"rotated 30 deg about global Z", ChMatrix33<>(QuatFromAngleZ(30 * CH_DEG_TO_RAD))},
        {"rotated 90 deg about global X", ChMatrix33<>(QuatFromAngleX(90 * CH_DEG_TO_RAD))},
        {"rotated 45 deg about global Y", ChMatrix33<>(QuatFromAngleY(45 * CH_DEG_TO_RAD))},
        {"rotated 37 deg about (0.3,-0.5,0.8)",
         ChMatrix33<>(QuatFromAngleAxis(37 * CH_DEG_TO_RAD, ChVector3d(0.3, -0.5, 0.8).GetNormalized()))},
    };
}

static std::string FormulationName(StrainFormulation strain) {
    return strain == StrainFormulation::GreenLagrange ? "Green-Lagrange" : "Hencky";
}

// Deterministic sequence of numbers between -1 and 1, used to perturb nodal coordinates.
class Sequence {
  public:
    double Next() {
        m_state = (1103515245u * m_state + 12345u) & 0x7fffffffu;
        return 2.0 * m_state / 0x7fffffffu - 1.0;
    }
    ChVector3d NextVector() {
        double x = Next();
        double y = Next();
        double z = Next();
        return ChVector3d(x, y, z);
    }

  private:
    unsigned int m_state = 2026;
};

static Coords Rotate(const ChMatrix33<>& R, const Coords& q) {
    Coords q_rot;
    for (const auto& v : q)
        q_rot.push_back(R * v);
    return q_rot;
}

// Block diagonal matrix that multiplies each nodal vector of a coordinate vector or of a generalized force by A.
static ChMatrixDynamic<> BlockDiagonal(const ChMatrix33<>& A) {
    ChMatrixDynamic<> B(3 * NUM_VECTORS, 3 * NUM_VECTORS);
    B.setZero();
    for (int i = 0; i < NUM_VECTORS; i++)
        B.block<3, 3>(3 * i, 3 * i) = A;
    return B;
}

// Nodal coordinates of the reference configuration: a rectangular box centered at the origin, with its edges along the
// global axes, and zero curvature vectors.
static Coords ReferenceCoords() {
    Coords q;
    for (double z : {-0.5 * len_z, 0.5 * len_z}) {
        q.push_back({-0.5 * len_x, -0.5 * len_y, z});
        q.push_back({0.5 * len_x, -0.5 * len_y, z});
        q.push_back({0.5 * len_x, 0.5 * len_y, z});
        q.push_back({-0.5 * len_x, 0.5 * len_y, z});
    }
    for (int i = 0; i < 3; i++)
        q.push_back(VNULL);
    return q;
}

// Deformed state: the reference configuration with each nodal vector perturbed by a fraction amplitude of its length
// scale (the element length for the positions, its inverse for the curvature vectors), and nodal velocities of the
// order of 1 m/s.
static void DeformedState(double amplitude, Coords& q, Coords& q_dt) {
    Sequence seq;
    q = ReferenceCoords();
    q_dt.clear();
    for (int i = 0; i < NUM_VECTORS; i++) {
        double scale = i < 8 ? len_x : 1 / len_x;
        q[i] += amplitude * scale * seq.NextVector();
        q_dt.push_back(scale / len_x * seq.NextVector());
    }
}

// One element in its own system. The state of the nodes when the element is created defines the reference
// configuration; SetState then sets the current configuration and the nodal velocities.
class SingleElement {
  public:
    SingleElement(const Coords& q_ref,
                  StrainFormulation strain,
                  double alpha,
                  const ChVector3d& dimensions = ChVector3d(len_x, len_y, len_z)) {
        m_sys.SetGravitationalAcceleration(VNULL);
        auto mesh = chrono_types::make_shared<ChMesh>();
        mesh->SetAutomaticGravity(false);
        m_sys.Add(mesh);

        for (int i = 0; i < 8; i++) {
            m_nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(q_ref[i]));
            mesh->AddNode(m_nodes.back());
        }
        m_central = chrono_types::make_shared<ChNodeFEAcurv>(q_ref[8], q_ref[9], q_ref[10]);
        mesh->AddNode(m_central);

        m_element = chrono_types::make_shared<ChElementHexaANCF_3813_9>();
        m_element->SetNodes(m_nodes[0], m_nodes[1], m_nodes[2], m_nodes[3], m_nodes[4], m_nodes[5], m_nodes[6],
                            m_nodes[7], m_central);
        m_element->SetDimensions(dimensions);
        m_element->SetMaterial(chrono_types::make_shared<ChContinuumElastic>(young, poisson, density));
        m_element->SetAlphaDamp(alpha);
        m_element->SetStrainFormulation(strain);
        m_element->SetPlasticity(false);
        mesh->AddElement(m_element);

        m_sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);
    }

    void SetState(const Coords& q, const Coords& q_dt) {
        for (int i = 0; i < 8; i++) {
            m_nodes[i]->SetPos(q[i]);
            m_nodes[i]->SetPosDt(q_dt[i]);
        }
        m_central->SetCurvatureXX(q[8]);
        m_central->SetCurvatureYY(q[9]);
        m_central->SetCurvatureZZ(q[10]);
        m_central->SetCurvatureXX_dt(q_dt[8]);
        m_central->SetCurvatureYY_dt(q_dt[9]);
        m_central->SetCurvatureZZ_dt(q_dt[10]);
    }

    // The element evaluates its generalized internal force and Jacobians through the ChElementBase interface
    std::shared_ptr<ChElementBase> GetElement() const { return m_element; }

  private:
    ChSystemSMC m_sys;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> m_nodes;
    std::shared_ptr<ChNodeFEAcurv> m_central;
    std::shared_ptr<ChElementHexaANCF_3813_9> m_element;
};

// =============================================================================
// Generalized internal force and its Jacobians for a single element
// =============================================================================

struct ElementResponse {
    ChVectorDynamic<> Fi;  // generalized internal force
    ChMatrixDynamic<> K;   // stiffness matrix: minus the Jacobian of Fi with respect to the nodal coordinates
    ChMatrixDynamic<> D;   // damping matrix: minus the Jacobian of Fi with respect to their time derivatives
};

static ElementResponse EvaluateElement(SingleElement& single, const Coords& q, const Coords& q_dt) {
    single.SetState(q, q_dt);
    int n = 3 * NUM_VECTORS;
    ElementResponse response;
    response.Fi.resize(n);
    response.K.resize(n, n);
    response.D.resize(n, n);
    single.GetElement()->ComputeInternalForces(response.Fi);
    single.GetElement()->ComputeKRMmatricesGlobal(response.K, 1, 0, 0);
    single.GetElement()->ComputeKRMmatricesGlobal(response.D, 0, 1, 0);
    return response;
}

static bool IsFinite(const ElementResponse& response) {
    return response.Fi.allFinite() && response.K.allFinite() && response.D.allFinite();
}

// Largest difference between the response of an element and the rotated response of another, relative to the largest
// entry of the latter.
struct Errors {
    double Fi;
    double K;
    double D;
};

static Errors RotationErrors(const ElementResponse& rotated, const ElementResponse& reference, const ChMatrix33<>& R) {
    ChMatrixDynamic<> B = BlockDiagonal(R);
    Errors e;
    e.Fi = (rotated.Fi - B * reference.Fi).lpNorm<Eigen::Infinity>() / reference.Fi.lpNorm<Eigen::Infinity>();
    e.K = (rotated.K - B * reference.K * B.transpose()).lpNorm<Eigen::Infinity>() /
          reference.K.lpNorm<Eigen::Infinity>();
    e.D = (rotated.D - B * reference.D * B.transpose()).lpNorm<Eigen::Infinity>() /
          reference.D.lpNorm<Eigen::Infinity>();
    return e;
}

// Relative tolerance on the rotation errors
static const double tol_rotation = 1e-10;

// Fraction of the element length used to perturb the nodal positions for a large deformation
static const double large_deformation = 0.05;

// Structural damping coefficient (s)
static const double alpha = 0.01;

// =============================================================================
// Tests
// =============================================================================

// Rotate the element and its deformation together.
static void CheckFrameIndifference(StrainFormulation strain) {
    Coords q, q_dt;
    DeformedState(large_deformation, q, q_dt);
    SingleElement aligned(ReferenceCoords(), strain, alpha);
    ElementResponse reference = EvaluateElement(aligned, q, q_dt);
    ASSERT_TRUE(IsFinite(reference));

    for (const auto& orientation : GetOrientations()) {
        ChMatrix33<> R = orientation.R;
        SingleElement rotated(Rotate(R, ReferenceCoords()), strain, alpha);
        ElementResponse response = EvaluateElement(rotated, Rotate(R, q), Rotate(R, q_dt));
        ASSERT_TRUE(IsFinite(response));
        Errors e = RotationErrors(response, reference, R);
        std::string label = FormulationName(strain) + ", element " + orientation.name;
        EXPECT_LT(e.Fi, tol_rotation) << label << ": generalized internal force";
        EXPECT_LT(e.K, tol_rotation) << label << ": stiffness matrix";
        EXPECT_LT(e.D, tol_rotation) << label << ": damping matrix";
    }
}

TEST(ANCFhexa_3813_9_Orientation, FrameIndifference_GreenLagrange) {
    CheckFrameIndifference(StrainFormulation::GreenLagrange);
}

TEST(ANCFhexa_3813_9_Orientation, FrameIndifference_Hencky) {
    CheckFrameIndifference(StrainFormulation::Hencky);
}

// Rotate the deformed configuration and the nodal velocities of an element, keeping its reference configuration.
static void CheckSuperposedRotation(StrainFormulation strain) {
    Coords q, q_dt;
    DeformedState(large_deformation, q, q_dt);
    SingleElement single(ReferenceCoords(), strain, alpha);
    ElementResponse reference = EvaluateElement(single, q, q_dt);
    ASSERT_TRUE(IsFinite(reference));

    for (const auto& orientation : GetOrientations()) {
        ChMatrix33<> R = orientation.R;
        ElementResponse response = EvaluateElement(single, Rotate(R, q), Rotate(R, q_dt));
        ASSERT_TRUE(IsFinite(response));
        Errors e = RotationErrors(response, reference, R);
        std::string label = FormulationName(strain) + ", deformation " + orientation.name;
        EXPECT_LT(e.Fi, tol_rotation) << label << ": generalized internal force";
        EXPECT_LT(e.K, tol_rotation) << label << ": stiffness matrix";
        EXPECT_LT(e.D, tol_rotation) << label << ": damping matrix";
    }
}

TEST(ANCFhexa_3813_9_Orientation, SuperposedRotation_GreenLagrange) {
    CheckSuperposedRotation(StrainFormulation::GreenLagrange);
}

TEST(ANCFhexa_3813_9_Orientation, SuperposedRotation_Hencky) {
    CheckSuperposedRotation(StrainFormulation::Hencky);
}

// At a small deformation, the Green-Lagrange and Hencky strains agree to first order, and so do the generalized
// internal forces of the two formulations (no damping).
TEST(ANCFhexa_3813_9_Orientation, SmallDeformation) {
    Coords q, q_dt;
    DeformedState(1e-6, q, q_dt);
    Coords zero(NUM_VECTORS, VNULL);

    for (const auto& orientation : GetOrientations()) {
        ChMatrix33<> R = orientation.R;
        SingleElement green_lagrange(Rotate(R, ReferenceCoords()), StrainFormulation::GreenLagrange, 0);
        SingleElement hencky(Rotate(R, ReferenceCoords()), StrainFormulation::Hencky, 0);
        ElementResponse gl = EvaluateElement(green_lagrange, Rotate(R, q), zero);
        ElementResponse h = EvaluateElement(hencky, Rotate(R, q), zero);
        ASSERT_TRUE(IsFinite(gl));
        ASSERT_TRUE(IsFinite(h));
        double error = (h.Fi - gl.Fi).lpNorm<Eigen::Infinity>() / gl.Fi.lpNorm<Eigen::Infinity>();
        EXPECT_LT(error, 1e-4) << "element " << orientation.name;
    }
}

// Uniaxial stretch of the element along its first box axis, with the deformation gradient diag(s, 1, 1) in the box
// axes (no damping). The nodal forces on the face at the end of the first box axis add up to the first Piola-Kirchhoff
// stress P_11 times the area of that face in the reference configuration, with P_11 = s (lambda + 2 mu) (s^2 - 1) / 2
// for the Green-Lagrange formulation (second Piola-Kirchhoff stress from the Green-Lagrange strain) and
// P_11 = (lambda + 2 mu) ln(s) / s for the Hencky formulation (Kirchhoff stress from the logarithmic strain).
static void CheckUniaxialStretch(StrainFormulation strain) {
    double s = 1.1;                                                         // stretch
    double lambda = young * poisson / ((1 + poisson) * (1 - 2 * poisson));  // Pa
    double mu = young / (2 * (1 + poisson));                                // Pa
    // First Piola-Kirchhoff stress P_11 (Pa) and the axial force on the face (N)
    double P11 = (strain == StrainFormulation::GreenLagrange) ? s * (lambda + 2 * mu) * (s * s - 1) / 2
                                                                : (lambda + 2 * mu) * std::log(s) / s;
    double expected = P11 * len_y * len_z;

    Coords q = ReferenceCoords();
    for (int i = 0; i < 8; i++)
        q[i].x() *= s;
    Coords zero(NUM_VECTORS, VNULL);

    for (const auto& orientation : GetOrientations()) {
        ChMatrix33<> R = orientation.R;
        SingleElement single(Rotate(R, ReferenceCoords()), strain, 0);
        ElementResponse response = EvaluateElement(single, Rotate(R, q), zero);
        ASSERT_TRUE(IsFinite(response));

        // Sum of the forces that the element applies to the nodes of the face at the end of the first box axis. The
        // stretched element pulls these nodes back, against the first box axis.
        ChVector3d face_force = VNULL;
        for (int i : {1, 2, 5, 6})
            face_force += ChVector3d(response.Fi.segment(3 * i, 3));
        double axial_force = -face_force.Dot(R * ChVector3d(1, 0, 0));
        EXPECT_NEAR(axial_force / expected, 1, 1e-10) << FormulationName(strain) << ", element " << orientation.name;
    }
}

TEST(ANCFhexa_3813_9_Orientation, UniaxialStretch_GreenLagrange) {
    CheckUniaxialStretch(StrainFormulation::GreenLagrange);
}

TEST(ANCFhexa_3813_9_Orientation, UniaxialStretch_Hencky) {
    CheckUniaxialStretch(StrainFormulation::Hencky);
}

// The stiffness matrix of the Green-Lagrange formulation matches central finite differences of the generalized
// internal force (no damping).
TEST(ANCFhexa_3813_9_Orientation, StiffnessMatrix_GreenLagrange) {
    Coords q, q_dt;
    DeformedState(large_deformation, q, q_dt);
    Coords zero(NUM_VECTORS, VNULL);

    for (const auto& orientation : GetOrientations()) {
        ChMatrix33<> R = orientation.R;
        SingleElement single(Rotate(R, ReferenceCoords()), StrainFormulation::GreenLagrange, 0);
        Coords q_rot = Rotate(R, q);
        ElementResponse response = EvaluateElement(single, q_rot, zero);
        ASSERT_TRUE(IsFinite(response));

        ChMatrixDynamic<> K_fd(3 * NUM_VECTORS, 3 * NUM_VECTORS);
        for (int i = 0; i < NUM_VECTORS; i++) {
            double step = 1e-7 * (i < 8 ? len_x : 1 / len_x);
            for (int j = 0; j < 3; j++) {
                Coords q_plus = q_rot;
                Coords q_minus = q_rot;
                q_plus[i][j] += step;
                q_minus[i][j] -= step;
                ChVectorDynamic<> Fi_plus = EvaluateElement(single, q_plus, zero).Fi;
                ChVectorDynamic<> Fi_minus = EvaluateElement(single, q_minus, zero).Fi;
                K_fd.col(3 * i + j) = -(Fi_plus - Fi_minus) / (2 * step);
            }
        }
        double error = (response.K - K_fd).lpNorm<Eigen::Infinity>() / K_fd.lpNorm<Eigen::Infinity>();
        EXPECT_LT(error, 1e-6) << "element " << orientation.name;
    }
}

// Geometric part of the stiffness matrix. An infinitesimal rigid rotation of the deformed element, with W the block
// diagonal matrix of the skew-symmetric matrix of the rotation for every nodal vector (the positions and the curvature
// vectors), changes the nodal coordinates q by W q, leaves the strains unchanged, and changes the generalized internal
// force F by W F. The stiffness matrix K, the negative of the Jacobian of F, must therefore satisfy K W q = -W F. Only
// the geometric part of K contributes to K W q, so this checks that part alone, for both strain formulations (no
// damping, zero nodal velocities).
static void CheckGeometricStiffness(StrainFormulation strain) {
    Coords q, q_dt;
    DeformedState(large_deformation, q, q_dt);
    Coords zero(NUM_VECTORS, VNULL);

    for (const auto& orientation : GetOrientations()) {
        ChMatrix33<> R = orientation.R;
        SingleElement single(Rotate(R, ReferenceCoords()), strain, 0);
        Coords q_rot = Rotate(R, q);
        ElementResponse response = EvaluateElement(single, q_rot, zero);
        ASSERT_TRUE(IsFinite(response));

        ChVectorDynamic<> q_vec(3 * NUM_VECTORS);
        for (int i = 0; i < NUM_VECTORS; i++)
            q_vec.segment(3 * i, 3) = q_rot[i].eigen();

        for (const auto& axis : {ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1)}) {
            ChMatrixDynamic<> W = BlockDiagonal(ChStarMatrix33<>(axis));
            ChVectorDynamic<> expected = -W * response.Fi;
            ChVectorDynamic<> K_W_q = response.K * (W * q_vec);
            double error = (K_W_q - expected).lpNorm<Eigen::Infinity>() / expected.lpNorm<Eigen::Infinity>();
            EXPECT_LT(error, 1e-8) << FormulationName(strain) << ", element " << orientation.name
                                   << ", rotation about the global axis (" << axis << ")";
        }
    }
}

TEST(ANCFhexa_3813_9_Orientation, GeometricStiffness_GreenLagrange) {
    CheckGeometricStiffness(StrainFormulation::GreenLagrange);
}

TEST(ANCFhexa_3813_9_Orientation, GeometricStiffness_Hencky) {
    CheckGeometricStiffness(StrainFormulation::Hencky);
}

// Redirect std::cerr to a string for the lifetime of the object.
class CerrCapture {
  public:
    CerrCapture() : m_buffer(std::cerr.rdbuf(m_stream.rdbuf())) {}
    ~CerrCapture() { std::cerr.rdbuf(m_buffer); }
    std::string str() const { return m_stream.str(); }

  private:
    std::ostringstream m_stream;
    std::streambuf* m_buffer;
};

// Whether creating an element with the reference configuration q_ref and the given dimensions prints a warning.
static bool SetupWarns(const Coords& q_ref, const ChVector3d& dimensions = ChVector3d(len_x, len_y, len_z)) {
    CerrCapture capture;
    SingleElement single(q_ref, StrainFormulation::GreenLagrange, 0, dimensions);
    return capture.str().find("ChElementHexaANCF_3813_9") != std::string::npos;
}

// The element warns about a reference configuration that is not a rectangular box with the dimensions given in
// SetDimensions, and only then.
TEST(ANCFhexa_3813_9_Orientation, SetupWarning) {
    for (const auto& orientation : GetOrientations())
        EXPECT_FALSE(SetupWarns(Rotate(orientation.R, ReferenceCoords()))) << "box " << orientation.name;

    Coords sheared = ReferenceCoords();
    Coords stretched = ReferenceCoords();
    Coords mirrored = ReferenceCoords();
    for (int i = 0; i < 8; i++) {
        sheared[i].x() += 0.5 * sheared[i].z();
        stretched[i].x() *= 1.1;
        mirrored[i].x() *= -1;
    }
    EXPECT_TRUE(SetupWarns(sheared)) << "box sheared into a parallelepiped";
    EXPECT_TRUE(SetupWarns(stretched)) << "box longer than given in SetDimensions";
    // The gradient of the reference position vector with respect to the box coordinates is orthogonal, but with a
    // negative determinant
    EXPECT_TRUE(SetupWarns(mirrored)) << "mirrored box";

    Coords corner_moved = ReferenceCoords();
    corner_moved[6] += ChVector3d(0.01, -0.005, 0.008);
    EXPECT_TRUE(SetupWarns(corner_moved)) << "box with one corner moved";

    Coords curved = ReferenceCoords();
    curved[8] = ChVector3d(0, 0, 1);  // curvature vector r_xx (1/m)
    EXPECT_TRUE(SetupWarns(curved)) << "box with a nonzero curvature vector at the central node";

    // With two negative dimensions, the gradient of the reference position vector with respect to the box coordinates
    // of this box is a rotation (by 180 deg about global Z), but the dimensions are not edge lengths
    EXPECT_TRUE(SetupWarns(ReferenceCoords(), ChVector3d(-len_x, -len_y, len_z))) << "negative dimensions";
}
