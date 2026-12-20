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
// Unit tests for the invariance under rigid translation of the generalized
// internal force of the ANCF elements ChElementShellANCF_3443,
// ChElementShellANCF_3833 and ChElementHexaANCF_3843, for both methods of
// evaluating the generalized internal force ("ContInt" and "PreInt").
//
// The generalized internal force and its Jacobians do not depend on where the
// element is located in the global frame. The tests below check, for each
// element and each method:
// - an element in its reference configuration, translated 10 m away from the
//   origin of the global frame, has a zero generalized internal force, up to
//   round-off;
// - an element at a small deformation and at rest, translated 10 m away from
//   the origin, has the generalized internal force, stiffness matrix and
//   damping matrix of the same element at the origin;
// - the same holds for an element at a small deformation with nodal
//   velocities, translated 1 km away from the origin.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"

#include "chrono/fea/ChElementHexaANCF_3843.h"
#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChMesh.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// Nodal coordinates of a set of nodes. Each node has NUM_VECTORS consecutive entries: the position of the node,
// followed by the other nodal vectors.
using Coords = std::vector<ChVector3d>;

// Element dimensions (m)
static const double len_x = 0.4;
static const double len_y = 0.3;
static const double len_z = 0.1;  // shell thickness, or height of the hexahedral element

// Isotropic material: density (kg/m^3), Young's modulus (Pa), Poisson's ratio
static const double density = 7800;
static const double young = 200e9;
static const double poisson = 0.3;

// =============================================================================
// Element-specific details
// =============================================================================

template <typename ElementType>
struct Element;

// Four-node shell element. Each node has the position and the position vector gradients along x, y and z.
template <>
struct Element<ChElementShellANCF_3443> {
    using NodeType = ChNodeFEAxyzDDD;
    static const int NUM_NODES = 4;
    static const int NUM_VECTORS = 4;

    static std::string Name() { return "ANCF_3443"; }

    // Flat element in the global X-Y plane, with a corner at the origin
    static Coords ReferenceCoords() {
        Coords q;
        for (auto p : {ChVector3d(0, 0, 0), ChVector3d(len_x, 0, 0), ChVector3d(len_x, len_y, 0),
                       ChVector3d(0, len_y, 0)}) {
            q.insert(q.end(), {p, VECT_X, VECT_Y, VECT_Z});
        }
        return q;
    }

    // Length scale of each nodal vector, used to size the perturbations
    static std::vector<double> Scales() { return {len_x, 1.0, 1.0, 1.0}; }

    // Product of the Young's modulus and a cross-section area of the element (N)
    static double ForceScale() { return young * len_y * len_z; }

    static std::shared_ptr<ChElementShellANCF_3443> Create(const std::vector<std::shared_ptr<NodeType>>& n) {
        auto element = chrono_types::make_shared<ChElementShellANCF_3443>();
        element->SetNodes(n[0], n[1], n[2], n[3]);
        element->SetDimensions(len_x, len_y);
        element->AddLayer(len_z, 0, chrono_types::make_shared<ChMaterialShellANCF>(density, young, poisson));
        return element;
    }

    static void SetCoords(NodeType& node, const ChVector3d* q) {
        node.SetPos(q[0]);
        node.SetSlope1(q[1]);
        node.SetSlope2(q[2]);
        node.SetSlope3(q[3]);
    }

    static void SetCoordsDt(NodeType& node, const ChVector3d* q_dt) {
        node.SetPosDt(q_dt[0]);
        node.SetSlope1Dt(q_dt[1]);
        node.SetSlope2Dt(q_dt[2]);
        node.SetSlope3Dt(q_dt[3]);
    }
};

// Eight-node shell element. Each node has the position, the position vector gradient along z, and its derivative
// along z. Nodes 4 to 7 are at the middle of the sides.
template <>
struct Element<ChElementShellANCF_3833> {
    using NodeType = ChNodeFEAxyzDD;
    static const int NUM_NODES = 8;
    static const int NUM_VECTORS = 3;

    static std::string Name() { return "ANCF_3833"; }

    static Coords ReferenceCoords() {
        Coords q;
        for (auto p : {ChVector3d(0, 0, 0), ChVector3d(len_x, 0, 0), ChVector3d(len_x, len_y, 0),
                       ChVector3d(0, len_y, 0), ChVector3d(len_x / 2, 0, 0), ChVector3d(len_x, len_y / 2, 0),
                       ChVector3d(len_x / 2, len_y, 0), ChVector3d(0, len_y / 2, 0)}) {
            q.insert(q.end(), {p, VECT_Z, VNULL});
        }
        return q;
    }

    static std::vector<double> Scales() { return {len_x, 1.0, 1.0 / len_x}; }

    static double ForceScale() { return young * len_y * len_z; }

    static std::shared_ptr<ChElementShellANCF_3833> Create(const std::vector<std::shared_ptr<NodeType>>& n) {
        auto element = chrono_types::make_shared<ChElementShellANCF_3833>();
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
        element->SetDimensions(len_x, len_y);
        element->AddLayer(len_z, 0, chrono_types::make_shared<ChMaterialShellANCF>(density, young, poisson));
        return element;
    }

    static void SetCoords(NodeType& node, const ChVector3d* q) {
        node.SetPos(q[0]);
        node.SetSlope1(q[1]);
        node.SetSlope2(q[2]);
    }

    static void SetCoordsDt(NodeType& node, const ChVector3d* q_dt) {
        node.SetPosDt(q_dt[0]);
        node.SetSlope1Dt(q_dt[1]);
        node.SetSlope2Dt(q_dt[2]);
    }
};

// Eight-node hexahedral element. Each node has the position and the position vector gradients along x, y and z.
template <>
struct Element<ChElementHexaANCF_3843> {
    using NodeType = ChNodeFEAxyzDDD;
    static const int NUM_NODES = 8;
    static const int NUM_VECTORS = 4;

    static std::string Name() { return "ANCF_3843"; }

    // Box with its edges along the global axes, with a corner at the origin
    static Coords ReferenceCoords() {
        Coords q;
        for (double z : {0.0, len_z}) {
            for (auto p : {ChVector3d(0, 0, z), ChVector3d(len_x, 0, z), ChVector3d(len_x, len_y, z),
                           ChVector3d(0, len_y, z)}) {
                q.insert(q.end(), {p, VECT_X, VECT_Y, VECT_Z});
            }
        }
        return q;
    }

    static std::vector<double> Scales() { return {len_x, 1.0, 1.0, 1.0}; }

    static double ForceScale() { return young * len_y * len_z; }

    static std::shared_ptr<ChElementHexaANCF_3843> Create(const std::vector<std::shared_ptr<NodeType>>& n) {
        auto element = chrono_types::make_shared<ChElementHexaANCF_3843>();
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
        element->SetDimensions(len_x, len_y, len_z);
        element->SetMaterial(chrono_types::make_shared<ChMaterialHexaANCF>(density, young, poisson));
        return element;
    }

    static void SetCoords(NodeType& node, const ChVector3d* q) {
        node.SetPos(q[0]);
        node.SetSlope1(q[1]);
        node.SetSlope2(q[2]);
        node.SetSlope3(q[3]);
    }

    static void SetCoordsDt(NodeType& node, const ChVector3d* q_dt) {
        node.SetPosDt(q_dt[0]);
        node.SetSlope1Dt(q_dt[1]);
        node.SetSlope2Dt(q_dt[2]);
        node.SetSlope3Dt(q_dt[3]);
    }
};

// =============================================================================
// Common utilities
// =============================================================================

// Translations of the element away from the origin of the global frame (m): 10 m and 1 km
static const ChVector3d translation_near(6, -8, 0);
static const ChVector3d translation_far(600, -800, 0);

// Structural damping coefficient (s)
static const double alpha = 0.01;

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

// Translate the positions of the nodes (the first nodal vector of each node).
template <typename ElementType>
Coords Translate(const Coords& q, const ChVector3d& t) {
    Coords q_new = q;
    for (size_t i = 0; i < q.size(); i += Element<ElementType>::NUM_VECTORS)
        q_new[i] += t;
    return q_new;
}

struct ElementResponse {
    ChVectorDynamic<> Fi;  // generalized internal force
    ChMatrixDynamic<> K;   // stiffness matrix: minus the Jacobian of Fi with respect to the nodal coordinates
    ChMatrixDynamic<> D;   // damping matrix: minus the Jacobian of Fi with respect to their time derivatives
};

// Create an element in its own system, with the reference configuration q_ref, then evaluate its generalized internal
// force and its Jacobians in the state (q, q_dt).
template <typename ElementType>
ElementResponse EvaluateElement(const Coords& q_ref,
                                const Coords& q,
                                const Coords& q_dt,
                                typename ElementType::IntFrcMethod method) {
    using E = Element<ElementType>;

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);

    std::vector<std::shared_ptr<typename E::NodeType>> nodes;
    for (int i = 0; i < E::NUM_NODES; i++) {
        auto node = chrono_types::make_shared<typename E::NodeType>();
        E::SetCoords(*node, &q_ref[i * E::NUM_VECTORS]);
        mesh->AddNode(node);
        nodes.push_back(node);
    }
    auto element = E::Create(nodes);
    element->SetAlphaDamp(alpha);
    element->SetIntFrcCalcMethod(method);
    mesh->AddElement(element);
    sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);

    for (int i = 0; i < E::NUM_NODES; i++) {
        E::SetCoords(*nodes[i], &q[i * E::NUM_VECTORS]);
        E::SetCoordsDt(*nodes[i], &q_dt[i * E::NUM_VECTORS]);
    }

    // The Jacobian of the "PreInt" method reuses quantities cached by the evaluation of the generalized internal force
    int n = 3 * E::NUM_NODES * E::NUM_VECTORS;
    ElementResponse response;
    response.Fi.resize(n);
    response.K.resize(n, n);
    response.D.resize(n, n);
    element->ComputeInternalForces(response.Fi);
    element->ComputeKRMmatricesGlobal(response.K, 1, 0, 0);
    element->ComputeKRMmatricesGlobal(response.D, 0, 1, 0);
    return response;
}

template <typename ElementType>
std::string MethodName(typename ElementType::IntFrcMethod method) {
    return method == ElementType::IntFrcMethod::ContInt ? "ContInt" : "PreInt";
}

// Largest entry of a - b, relative to the largest entry of b.
template <typename MatrixType>
double RelativeDifference(const MatrixType& a, const MatrixType& b) {
    return (a - b).template lpNorm<Eigen::Infinity>() / b.template lpNorm<Eigen::Infinity>();
}

// =============================================================================
// Tests
// =============================================================================

// The undeformed element translated 10 m away from the origin has a zero generalized internal force, up to round-off.
// The entries of the generalized internal force conjugate to the nodal positions are forces (N). Each other entry is
// multiplied by the size of its nodal vector and divided by the element length, which also makes it a force.
template <typename ElementType>
void CheckUndeformed() {
    using E = Element<ElementType>;
    Coords q_ref = Translate<ElementType>(E::ReferenceCoords(), translation_near);
    Coords zero(q_ref.size(), VNULL);
    std::vector<double> scales = E::Scales();
    for (auto method : {ElementType::IntFrcMethod::ContInt, ElementType::IntFrcMethod::PreInt}) {
        ElementResponse response = EvaluateElement<ElementType>(q_ref, q_ref, zero, method);
        ASSERT_TRUE(response.Fi.allFinite());
        double max_force = 0;
        for (int i = 0; i < response.Fi.size(); i++)
            max_force = std::max(max_force, std::abs(response.Fi(i)) * scales[(i / 3) % E::NUM_VECTORS] / len_x);
        EXPECT_LT(max_force, 1e-12 * E::ForceScale()) << E::Name() << ", " << MethodName<ElementType>(method);
    }
}

// Translating an element at a small deformation away from the origin does not change its generalized internal force
// and its Jacobians. If moving is false, the element is at rest, so that the generalized internal force is not
// dominated by the damping force.
template <typename ElementType>
void CheckDeformed(const ChVector3d& translation, bool moving, double tol_force, double tol_jacobian) {
    using E = Element<ElementType>;
    Sequence seq;
    Coords q_ref = E::ReferenceCoords();
    Coords q = q_ref;
    Coords q_dt(q.size(), VNULL);
    std::vector<double> scales = E::Scales();
    for (size_t i = 0; i < q.size(); i++)
        q[i] += 1e-6 * scales[i % E::NUM_VECTORS] * seq.NextVector();
    if (moving) {
        for (size_t i = 0; i < q.size(); i++)
            q_dt[i] = 0.1 * scales[i % E::NUM_VECTORS] * seq.NextVector();
    }

    for (auto method : {ElementType::IntFrcMethod::ContInt, ElementType::IntFrcMethod::PreInt}) {
        ElementResponse at_origin = EvaluateElement<ElementType>(q_ref, q, q_dt, method);
        ElementResponse translated = EvaluateElement<ElementType>(Translate<ElementType>(q_ref, translation),
                                                                  Translate<ElementType>(q, translation), q_dt, method);
        ASSERT_TRUE(at_origin.Fi.allFinite() && at_origin.K.allFinite() && at_origin.D.allFinite());
        ASSERT_TRUE(translated.Fi.allFinite() && translated.K.allFinite() && translated.D.allFinite());
        std::string label = E::Name() + ", " + MethodName<ElementType>(method);
        EXPECT_LT(RelativeDifference(translated.Fi, at_origin.Fi), tol_force)
            << label << ": generalized internal force";
        EXPECT_LT(RelativeDifference(translated.K, at_origin.K), tol_jacobian) << label << ": stiffness matrix";
        EXPECT_LT(RelativeDifference(translated.D, at_origin.D), tol_jacobian) << label << ": damping matrix";
    }
}

// Relative tolerances for the tests below. With the nodal positions measured from the first node of the element, the
// relative changes are below 1e-8 for the generalized internal force and below 1e-11 for the stiffness and damping
// matrices. With absolute nodal positions, the "PreInt" generalized internal force of the element at rest changes by
// more than 1e-5 under the 10 m translation, and the "PreInt" stiffness and damping matrices of the moving element
// change by more than 1e-8 under the 1 km translation.
static const double force_tol = 1e-6;
static const double jacobian_tol = 1e-10;

TEST(ANCF_Translation, Undeformed_3443) {
    CheckUndeformed<ChElementShellANCF_3443>();
}

TEST(ANCF_Translation, Undeformed_3833) {
    CheckUndeformed<ChElementShellANCF_3833>();
}

TEST(ANCF_Translation, Undeformed_3843) {
    CheckUndeformed<ChElementHexaANCF_3843>();
}

TEST(ANCF_Translation, Deformed_3443) {
    CheckDeformed<ChElementShellANCF_3443>(translation_near, false, force_tol, jacobian_tol);
}

TEST(ANCF_Translation, Deformed_3833) {
    CheckDeformed<ChElementShellANCF_3833>(translation_near, false, force_tol, jacobian_tol);
}

TEST(ANCF_Translation, Deformed_3843) {
    CheckDeformed<ChElementHexaANCF_3843>(translation_near, false, force_tol, jacobian_tol);
}

TEST(ANCF_Translation, DeformedMoving_3443) {
    CheckDeformed<ChElementShellANCF_3443>(translation_far, true, force_tol, jacobian_tol);
}

TEST(ANCF_Translation, DeformedMoving_3833) {
    CheckDeformed<ChElementShellANCF_3833>(translation_far, true, force_tol, jacobian_tol);
}

TEST(ANCF_Translation, DeformedMoving_3843) {
    CheckDeformed<ChElementHexaANCF_3843>(translation_far, true, force_tol, jacobian_tol);
}
