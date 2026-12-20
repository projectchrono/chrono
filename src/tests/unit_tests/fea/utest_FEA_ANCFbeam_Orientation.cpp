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
// Unit tests for the frame indifference of the ANCF beam elements 3243 and
// 3333, and for the invariance of their internal forces under a translation.
//
// Rotating a beam, its supports, and its loads together is a rigid rotation of
// the whole problem. The response of the beam, expressed in axes attached to
// the beam, must not depend on that rotation. Both elements use the Enhanced
// Continuum Mechanics method, which splits the elasticity matrix in two parts
// that are not isotropic by themselves. The split is meaningful only if the
// strain components are taken along the axes of the beam cross section in the
// reference configuration, and not along the axes of the global frame.
//
// The tests below check, for both elements and for both methods of evaluating
// the generalized internal force ("ContInt" and "PreInt"):
// - the generalized internal force and its Jacobians for one element with a
//   straight or a curved reference configuration, at a large deformation;
// - the Jacobians against finite differences of the generalized internal force;
// - the linear static response of a straight cantilever;
// - the linear static response of a cantilever shaped as a quarter of a circle;
// - the strain and stress reported by an element whose cross section is
//   twisted along the element;
// - the generalized internal force and its Jacobians for one element
//   translated far from the origin of the global frame.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/solver/ChDirectSolverLS.h"

#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChLoadsBeam.h"
#include "chrono/fea/ChMesh.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// =============================================================================
// Element-specific details
// =============================================================================

// Nodal coordinates of a set of nodes. Each node has NUM_VECTORS consecutive entries: the position of the node,
// followed by the position vector gradients of the node.
using Coords = std::vector<ChVector3d>;

template <typename ElementType>
struct Beam;

// Two-node element. Each node has the position and the position vector gradients along the beam axis (r_x) and along
// the two directions of the cross section (r_y and r_z).
template <>
struct Beam<ChElementBeamANCF_3243> {
    using NodeType = ChNodeFEAxyzDDD;
    static const int NUM_NODES = 2;
    static const int NUM_VECTORS = 4;
    static const int ID_RY = 2;  // index of the gradient r_y in the list of vectors of a node

    static std::string Name() { return "ANCF_3243"; }

    // Normalized element coordinate (-1 to 1) of each node, in the order in which the element stores its nodes.
    static std::vector<double> NodeXi() { return {-1.0, 1.0}; }

    // Weights of the nodal gradients r_y in the gradient r_y on the beam axis at the normalized coordinate xi (linear
    // interpolation).
    static std::vector<double> SectionWeights(double xi) { return {0.5 * (1 - xi), 0.5 * (1 + xi)}; }

    static std::shared_ptr<NodeType> MakeNode(const ChVector3d& r, const ChFrame<>& frame) {
        return chrono_types::make_shared<NodeType>(r, frame.GetRotMat().GetAxisX(), frame.GetRotMat().GetAxisY(),
                                                   frame.GetRotMat().GetAxisZ());
    }

    static void SetNodes(std::shared_ptr<ChElementBeamANCF_3243> element,
                         const std::vector<std::shared_ptr<NodeType>>& nodes) {
        element->SetNodes(nodes[0], nodes[1]);
    }

    static Coords GetCoords(const NodeType& node) {
        return {node.GetPos(), node.GetSlope1(), node.GetSlope2(), node.GetSlope3()};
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

// Three-node element. Each node has the position and the position vector gradients along the two directions of the
// cross section (r_y and r_z). The third node of the element is the one in the middle.
template <>
struct Beam<ChElementBeamANCF_3333> {
    using NodeType = ChNodeFEAxyzDD;
    static const int NUM_NODES = 3;
    static const int NUM_VECTORS = 3;
    static const int ID_RY = 1;  // index of the gradient r_y in the list of vectors of a node

    static std::string Name() { return "ANCF_3333"; }

    // Normalized element coordinate (-1 to 1) of each node, in the order in which the element stores its nodes.
    static std::vector<double> NodeXi() { return {-1.0, 1.0, 0.0}; }

    // Weights of the nodal gradients r_y in the gradient r_y on the beam axis at the normalized coordinate xi
    // (quadratic interpolation).
    static std::vector<double> SectionWeights(double xi) {
        return {0.5 * xi * (xi - 1), 0.5 * xi * (xi + 1), 1 - xi * xi};
    }

    static std::shared_ptr<NodeType> MakeNode(const ChVector3d& r, const ChFrame<>& frame) {
        return chrono_types::make_shared<NodeType>(r, frame.GetRotMat().GetAxisY(), frame.GetRotMat().GetAxisZ());
    }

    static void SetNodes(std::shared_ptr<ChElementBeamANCF_3333> element,
                         const std::vector<std::shared_ptr<NodeType>>& nodes) {
        element->SetNodes(nodes[0], nodes[1], nodes[2]);
    }

    static Coords GetCoords(const NodeType& node) { return {node.GetPos(), node.GetSlope1(), node.GetSlope2()}; }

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

// =============================================================================
// Common utilities
// =============================================================================

// Orientations of the axes attached to the beam, relative to the global frame. With the identity, the beam axis is
// along the global X axis and the two directions of the cross section are along the global Y and Z axes.
struct Orientation {
    std::string name;
    ChMatrix33<> R;
};

static std::vector<Orientation> GetOrientations() {
    return {
        {"aligned with the global frame", ChMatrix33<>(QUNIT)},
        {"rotated 30 deg about global Z", ChMatrix33<>(QuatFromAngleZ(30 * CH_DEG_TO_RAD))},
        {"rotated 45 deg about global Z", ChMatrix33<>(QuatFromAngleZ(45 * CH_DEG_TO_RAD))},
        {"rotated 45 deg about global Y", ChMatrix33<>(QuatFromAngleY(45 * CH_DEG_TO_RAD))},
        {"rotated 45 deg about global X", ChMatrix33<>(QuatFromAngleX(45 * CH_DEG_TO_RAD))},
        {"beam axis along (1,1,1)",
         ChMatrix33<>(QuatFromAngleAxis(std::acos(1 / std::sqrt(3.0)), ChVector3d(0, -1, 1).GetNormalized()))},
        {"rotated 37 deg about (0.3,-0.5,0.8)",
         ChMatrix33<>(QuatFromAngleAxis(37 * CH_DEG_TO_RAD, ChVector3d(0.3, -0.5, 0.8).GetNormalized()))},
    };
}

static std::shared_ptr<ChMaterialBeamANCF> IsotropicMaterial(double k1 = 1, double k2 = 1) {
    double rho = 7800;  // kg/m^3
    double E = 200e9;   // Pa
    double nu = 0.3;
    return chrono_types::make_shared<ChMaterialBeamANCF>(rho, E, nu, k1, k2);
}

// Orthotropic material. Direction x is the beam axis; directions y and z are the two directions of the cross section.
// The two shear correction factors of the material have the same value, so that the elasticity matrix below does not
// depend on which shear strain each factor scales; the two shear moduli G_xy and G_xz differ.
static const ChVector3d ortho_E(140e9, 10e9, 8e9);  // Pa, E_x, E_y, E_z
static const ChVector3d ortho_nu(0.3, 0.25, 0.4);   // nu_xy, nu_xz, nu_yz
static const ChVector3d ortho_G(5e9, 4e9, 3e9);     // Pa, G_xy, G_xz, G_yz
static const double ortho_k = 0.85;                 // shear correction factor, for the shear along y and along z

static std::shared_ptr<ChMaterialBeamANCF> OrthotropicMaterial() {
    double rho = 1600;  // kg/m^3
    return chrono_types::make_shared<ChMaterialBeamANCF>(rho, ortho_E, ortho_nu, ortho_G, ortho_k, ortho_k);
}

// Elasticity matrix of the orthotropic material in the local beam frame, for strains ordered as
// (E_xx, E_yy, E_zz, 2 E_yz, 2 E_xz, 2 E_xy). The block of the normal strains is the inverse of the compliance matrix.
static ChMatrixNM<double, 6, 6> OrthotropicElasticityMatrix() {
    ChMatrix33<> compliance;
    compliance(0, 0) = 1 / ortho_E.x();
    compliance(1, 1) = 1 / ortho_E.y();
    compliance(2, 2) = 1 / ortho_E.z();
    compliance(0, 1) = compliance(1, 0) = -ortho_nu.x() / ortho_E.x();
    compliance(0, 2) = compliance(2, 0) = -ortho_nu.y() / ortho_E.x();
    compliance(1, 2) = compliance(2, 1) = -ortho_nu.z() / ortho_E.y();

    ChMatrixNM<double, 6, 6> D;
    D.setZero();
    D.block<3, 3>(0, 0) = compliance.inverse();
    D(3, 3) = ortho_G.z();
    D(4, 4) = ortho_G.y() * ortho_k;
    D(5, 5) = ortho_G.x() * ortho_k;
    return D;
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

// =============================================================================
// Generalized internal force and Jacobians of a single element
// =============================================================================

// Generalized internal force and its Jacobians for a single element, evaluated at given nodal coordinates and nodal
// coordinate time derivatives.
struct ElementResponse {
    ChVectorDynamic<> Fi;  // generalized internal force
    ChMatrixDynamic<> K;   // Jacobian with respect to the nodal coordinates
    ChMatrixDynamic<> D;   // Jacobian with respect to the time derivatives of the nodal coordinates
};

static bool IsFinite(const ElementResponse& response) {
    return response.Fi.allFinite() && response.K.allFinite() && response.D.allFinite();
}

template <typename ElementType>
ElementResponse EvaluateElement(const Coords& q_ref,  // nodal coordinates in the reference configuration
                                const Coords& q,      // current nodal coordinates
                                const Coords& q_dt,   // current time derivatives of the nodal coordinates
                                std::shared_ptr<ChMaterialBeamANCF> material,
                                double alpha,  // damping coefficient
                                typename ElementType::IntFrcMethod method,
                                double length,
                                double thickness_y,
                                double thickness_z) {
    using B = Beam<ElementType>;

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);

    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);

    // The state of the nodes at the time the element is initialized defines the reference configuration
    std::vector<std::shared_ptr<typename B::NodeType>> nodes;
    for (int i = 0; i < B::NUM_NODES; i++) {
        auto node = chrono_types::make_shared<typename B::NodeType>();
        B::SetCoords(*node, &q_ref[i * B::NUM_VECTORS]);
        mesh->AddNode(node);
        nodes.push_back(node);
    }

    auto element = chrono_types::make_shared<ElementType>();
    B::SetNodes(element, nodes);
    element->SetDimensions(length, thickness_y, thickness_z);
    element->SetMaterial(material);
    element->SetAlphaDamp(alpha);
    element->SetIntFrcCalcMethod(method);
    mesh->AddElement(element);

    sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);

    for (int i = 0; i < B::NUM_NODES; i++) {
        B::SetCoords(*nodes[i], &q[i * B::NUM_VECTORS]);
        B::SetCoordsDt(*nodes[i], &q_dt[i * B::NUM_VECTORS]);
    }

    // The Jacobian of the "PreInt" method reuses quantities cached by the evaluation of the generalized internal force
    int n = 3 * B::NUM_NODES * B::NUM_VECTORS;
    ElementResponse response;
    response.Fi.resize(n);
    response.K.resize(n, n);
    response.D.resize(n, n);
    element->ComputeInternalForces(response.Fi);
    element->ComputeKRMmatricesGlobal(response.K, 1, 0, 0);
    element->ComputeKRMmatricesGlobal(response.D, 0, 1, 0);

    return response;
}

// Nodal coordinates of one element in the reference configuration, expressed in the axes attached to the beam.
// If 'curved' is false, the element is straight, of the given length, with unit and orthogonal position vector
// gradients. Otherwise, all nodal coordinates are perturbed, which results in a curved and twisted element with a
// cross section that is distorted and changes along the element.
template <typename ElementType>
Coords ReferenceCoords(bool curved, double length) {
    using B = Beam<ElementType>;

    Sequence sequence;
    Coords q;
    for (double xi : B::NodeXi()) {
        Coords q_node = B::GetCoords(*B::MakeNode(ChVector3d(0.5 * length * xi, 0, 0), ChFrame<>()));
        if (curved) {
            q_node[0] += 0.1 * length * sequence.NextVector();
            for (int i = 1; i < B::NUM_VECTORS; i++)
                q_node[i] += 0.15 * sequence.NextVector();
        }
        q.insert(q.end(), q_node.begin(), q_node.end());
    }
    return q;
}

static Coords Rotate(const ChMatrix33<>& R, const Coords& q) {
    Coords q_rot;
    for (const auto& v : q)
        q_rot.push_back(R * v);
    return q_rot;
}

// Check that rotating the reference configuration, the current configuration, and the nodal velocities of an element
// by the same rotation R rotates the generalized internal force and its Jacobians by R.
template <typename ElementType>
void CheckElementFrameIndifference(bool curved,
                                   std::shared_ptr<ChMaterialBeamANCF> material,
                                   typename ElementType::IntFrcMethod method,
                                   double tolerance) {
    using B = Beam<ElementType>;

    double length = 0.5;        // m
    double thickness_y = 0.05;  // m
    double thickness_z = 0.08;  // m
    double alpha = 0.01;        // s

    // Large deformation, with velocities of the order of 1 m/s
    Coords q_ref = ReferenceCoords<ElementType>(curved, length);
    Coords q = q_ref;
    Coords q_dt = q_ref;
    Sequence sequence;
    for (int i = 0; i < B::NUM_NODES; i++) {
        for (int j = 0; j < B::NUM_VECTORS; j++) {
            double scale = (j == 0) ? length : 1.0;
            q[i * B::NUM_VECTORS + j] += 0.05 * scale * sequence.NextVector();
            q_dt[i * B::NUM_VECTORS + j] = 2.0 * scale * sequence.NextVector();
        }
    }

    const ElementResponse base =
        EvaluateElement<ElementType>(q_ref, q, q_dt, material, alpha, method, length, thickness_y, thickness_z);
    ASSERT_TRUE(IsFinite(base));
    ASSERT_GT(base.Fi.lpNorm<Eigen::Infinity>(), 0);

    int num_vectors = B::NUM_NODES * B::NUM_VECTORS;
    for (const auto& orientation : GetOrientations()) {
        SCOPED_TRACE(orientation.name);
        const ChMatrix33<>& R = orientation.R;

        const ElementResponse rotated = EvaluateElement<ElementType>(Rotate(R, q_ref), Rotate(R, q), Rotate(R, q_dt),
                                                                     material, alpha, method, length, thickness_y,
                                                                     thickness_z);
        ASSERT_TRUE(IsFinite(rotated));

        double err_Fi = 0;
        double err_K = 0;
        double err_D = 0;
        for (int i = 0; i < num_vectors; i++) {
            ChVectorN<double, 3> Fi_expected = R * base.Fi.segment(3 * i, 3);
            err_Fi = std::max(err_Fi, (rotated.Fi.segment(3 * i, 3) - Fi_expected).lpNorm<Eigen::Infinity>());
            for (int j = 0; j < num_vectors; j++) {
                ChMatrix33<> K_expected = R * base.K.block(3 * i, 3 * j, 3, 3) * R.transpose();
                ChMatrix33<> D_expected = R * base.D.block(3 * i, 3 * j, 3, 3) * R.transpose();
                err_K = std::max(err_K, (rotated.K.block(3 * i, 3 * j, 3, 3) - K_expected).lpNorm<Eigen::Infinity>());
                err_D = std::max(err_D, (rotated.D.block(3 * i, 3 * j, 3, 3) - D_expected).lpNorm<Eigen::Infinity>());
            }
        }

        // Errors relative to the largest entry of the generalized internal force and of each Jacobian
        EXPECT_LT(err_Fi / base.Fi.lpNorm<Eigen::Infinity>(), tolerance);
        EXPECT_LT(err_K / base.K.lpNorm<Eigen::Infinity>(), tolerance);
        EXPECT_LT(err_D / base.D.lpNorm<Eigen::Infinity>(), tolerance);
    }
}

template <typename ElementType>
void CheckElementFrameIndifference(typename ElementType::IntFrcMethod method, double tolerance) {
    {
        SCOPED_TRACE(Beam<ElementType>::Name() + ", straight reference configuration, isotropic material");
        CheckElementFrameIndifference<ElementType>(false, IsotropicMaterial(), method, tolerance);
    }
    {
        SCOPED_TRACE(Beam<ElementType>::Name() + ", straight reference configuration, orthotropic material");
        CheckElementFrameIndifference<ElementType>(false, OrthotropicMaterial(), method, tolerance);
    }
    {
        SCOPED_TRACE(Beam<ElementType>::Name() + ", curved reference configuration, isotropic material");
        CheckElementFrameIndifference<ElementType>(true, IsotropicMaterial(0.85, 0.9), method, tolerance);
    }
    {
        SCOPED_TRACE(Beam<ElementType>::Name() + ", curved reference configuration, orthotropic material");
        CheckElementFrameIndifference<ElementType>(true, OrthotropicMaterial(), method, tolerance);
    }
}

TEST(ANCFbeam_Orientation, ElementFrameIndifference_3243_ContInt) {
    CheckElementFrameIndifference<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::ContInt, 1e-10);
}

TEST(ANCFbeam_Orientation, ElementFrameIndifference_3243_PreInt) {
    CheckElementFrameIndifference<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::PreInt, 1e-10);
}

TEST(ANCFbeam_Orientation, ElementFrameIndifference_3333_ContInt) {
    CheckElementFrameIndifference<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::ContInt, 1e-10);
}

TEST(ANCFbeam_Orientation, ElementFrameIndifference_3333_PreInt) {
    CheckElementFrameIndifference<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::PreInt, 1e-10);
}

// Check the Jacobians of the generalized internal force of one element against central differences of the generalized
// internal force: K = -dFi/dq with respect to the nodal coordinates and D = -dFi/dq_dt with respect to their time
// derivatives. The element has a curved reference configuration, an orthotropic material, a generic orientation, and a
// large deformation. The Jacobians are checked along two directions: one that changes all nodal coordinates, and one
// that changes only the position of the first node.
template <typename ElementType>
void CheckJacobians(typename ElementType::IntFrcMethod method, double tolerance) {
    using B = Beam<ElementType>;
    SCOPED_TRACE(B::Name());

    double length = 0.5;        // m
    double thickness_y = 0.05;  // m
    double thickness_z = 0.08;  // m
    double alpha = 0.01;        // s
    auto material = OrthotropicMaterial();
    ChMatrix33<> R = GetOrientations().back().R;

    int num_vectors = B::NUM_NODES * B::NUM_VECTORS;
    Coords q_ref = Rotate(R, ReferenceCoords<ElementType>(true, length));
    Coords q = q_ref;
    Coords q_dt = q_ref;
    Sequence sequence;
    for (int i = 0; i < num_vectors; i++) {
        double scale = (i % B::NUM_VECTORS == 0) ? length : 1.0;
        q[i] += 0.05 * scale * sequence.NextVector();
        q_dt[i] = 2.0 * scale * sequence.NextVector();
    }

    const ElementResponse base =
        EvaluateElement<ElementType>(q_ref, q, q_dt, material, alpha, method, length, thickness_y, thickness_z);
    ASSERT_TRUE(IsFinite(base));

    // Directions of change of the nodal coordinates (and of their time derivatives)
    std::vector<Coords> directions(2, Coords(num_vectors, VNULL));
    for (int i = 0; i < num_vectors; i++) {
        double scale = (i % B::NUM_VECTORS == 0) ? length : 1.0;
        directions[0][i] = scale * sequence.NextVector();
    }
    directions[1][0] = length * sequence.NextVector();

    auto combine = [](const Coords& a, double s, const Coords& b) {
        Coords c = a;
        for (size_t i = 0; i < c.size(); i++)
            c[i] += s * b[i];
        return c;
    };
    auto evaluate_Fi = [&](const Coords& q_eval, const Coords& q_dt_eval) {
        return EvaluateElement<ElementType>(q_ref, q_eval, q_dt_eval, material, alpha, method, length, thickness_y,
                                            thickness_z)
            .Fi;
    };

    double h = 1e-6;     // step of the central differences along a direction of change of the nodal coordinates
    double h_dt = 1e-3;  // step of the central differences along a direction of change of their time derivatives
    for (size_t k = 0; k < directions.size(); k++) {
        SCOPED_TRACE(k == 0 ? "change of all nodal coordinates" : "change of the position of the first node");
        const Coords& dir = directions[k];
        ChVectorDynamic<> dir_vector(3 * num_vectors);
        for (int i = 0; i < num_vectors; i++)
            dir_vector.segment(3 * i, 3) = dir[i].eigen();

        ChVectorDynamic<> K_dir = base.K * dir_vector;
        ChVectorDynamic<> K_dir_fd =
            -(evaluate_Fi(combine(q, h, dir), q_dt) - evaluate_Fi(combine(q, -h, dir), q_dt)) / (2 * h);
        EXPECT_LT((K_dir - K_dir_fd).lpNorm<Eigen::Infinity>() / K_dir.lpNorm<Eigen::Infinity>(), tolerance);

        ChVectorDynamic<> D_dir = base.D * dir_vector;
        ChVectorDynamic<> D_dir_fd =
            -(evaluate_Fi(q, combine(q_dt, h_dt, dir)) - evaluate_Fi(q, combine(q_dt, -h_dt, dir))) / (2 * h_dt);
        EXPECT_LT((D_dir - D_dir_fd).lpNorm<Eigen::Infinity>() / D_dir.lpNorm<Eigen::Infinity>(), tolerance);
    }
}

TEST(ANCFbeam_Orientation, Jacobians_3243_ContInt) {
    CheckJacobians<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::ContInt, 1e-6);
}

TEST(ANCFbeam_Orientation, Jacobians_3243_PreInt) {
    CheckJacobians<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::PreInt, 1e-6);
}

TEST(ANCFbeam_Orientation, Jacobians_3333_ContInt) {
    CheckJacobians<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::ContInt, 1e-6);
}

TEST(ANCFbeam_Orientation, Jacobians_3333_PreInt) {
    CheckJacobians<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::PreInt, 1e-6);
}

// =============================================================================
// Cantilever beams
// =============================================================================

// Cantilever beam with a centerline that is either straight or a circular arc. The beam is described in axes attached
// to the beam (the "beam frame"), which are then rotated by R relative to the global frame.
// - Straight beam: the centerline goes from the origin along the X axis of the beam frame.
// - Circular arc: the centerline starts at the origin along the X axis of the beam frame and bends towards the Y axis
//   of the beam frame, in the X-Y plane of the beam frame.
// In both cases the first direction of the cross section is in the X-Y plane of the beam frame and the second
// direction of the cross section is along the Z axis of the beam frame.
template <typename ElementType>
class Cantilever {
  public:
    using B = Beam<ElementType>;
    using NodeType = typename B::NodeType;

    Cantilever(const ChMatrix33<>& R,
               std::shared_ptr<ChMaterialBeamANCF> material,
               typename ElementType::IntFrcMethod method,
               int num_elements,
               double length,      // length of the centerline
               double thickness,   // side of the square cross section
               double arc_angle);  // angle subtended by the centerline (0: straight beam)

    // Apply a force (expressed in the beam frame) at the node at the tip.
    void SetTipForce(const ChVector3d& force) { m_tip_node->SetForce(m_R * force); }

    // Apply a torque (expressed in the beam frame) at the tip.
    void SetTipTorque(const ChVector3d& torque);

    void DoStaticLinear() { m_sys.DoStaticLinear(); }

    // Displacement of the node at the tip, expressed in the beam frame.
    ChVector3d GetTipDisplacement() const { return m_R.transpose() * (m_tip_node->GetPos() - m_tip_pos); }

    // Change of the position vector gradient r_y of the node at the tip, expressed in the beam frame.
    ChVector3d GetTipSectionChange() const {
        return m_R.transpose() * (B::GetCoords(*m_tip_node)[B::ID_RY] - m_tip_ry);
    }

  private:
    ChSystemSMC m_sys;
    ChMatrix33<> m_R;
    std::shared_ptr<NodeType> m_tip_node;
    std::shared_ptr<ElementType> m_tip_element;
    ChVector3d m_tip_pos;
    ChVector3d m_tip_ry;
};

template <typename ElementType>
Cantilever<ElementType>::Cantilever(const ChMatrix33<>& R,
                                    std::shared_ptr<ChMaterialBeamANCF> material,
                                    typename ElementType::IntFrcMethod method,
                                    int num_elements,
                                    double length,
                                    double thickness,
                                    double arc_angle)
    : m_R(R) {
    m_sys.SetGravitationalAcceleration(VNULL);
    m_sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());

    auto mesh = chrono_types::make_shared<ChMesh>();
    m_sys.Add(mesh);

    // Create a node at normalized position s (0 to 1) along the centerline
    auto make_node = [&](double s) {
        ChVector3d r(s * length, 0, 0);
        double angle = s * arc_angle;
        if (arc_angle != 0) {
            double radius = length / arc_angle;
            r = ChVector3d(radius * std::sin(angle), radius * (1 - std::cos(angle)), 0);
        }
        ChMatrix33<> A = R * ChMatrix33<>(QuatFromAngleZ(angle));
        ChFrame<> frame(R * r, A);
        auto node = B::MakeNode(frame.GetPos(), frame);
        mesh->AddNode(node);
        return node;
    };

    auto xi = B::NodeXi();
    auto first_node = make_node(0);
    first_node->SetFixed(true);
    m_tip_node = first_node;
    for (int ie = 0; ie < num_elements; ie++) {
        // The first node of an element is the last node of the previous element
        std::vector<std::shared_ptr<NodeType>> nodes = {m_tip_node};
        for (int i = 1; i < B::NUM_NODES; i++)
            nodes.push_back(make_node((ie + 0.5 * (xi[i] + 1)) / num_elements));

        m_tip_element = chrono_types::make_shared<ElementType>();
        B::SetNodes(m_tip_element, nodes);
        m_tip_element->SetDimensions(length / num_elements, thickness, thickness);
        m_tip_element->SetMaterial(material);
        m_tip_element->SetAlphaDamp(0);
        m_tip_element->SetIntFrcCalcMethod(method);
        mesh->AddElement(m_tip_element);

        m_tip_node = nodes[1];
    }

    m_tip_pos = m_tip_node->GetPos();
    m_tip_ry = B::GetCoords(*m_tip_node)[B::ID_RY];
}

template <typename ElementType>
void Cantilever<ElementType>::SetTipTorque(const ChVector3d& torque) {
    auto load_container = chrono_types::make_shared<ChLoadContainer>();
    m_sys.Add(load_container);

    auto load = chrono_types::make_shared<ChLoadBeamWrench>(m_tip_element);
    load->GetLoader()->SetApplication(1.0);
    load->GetLoader()->SetForce(VNULL);
    load->GetLoader()->SetTorque(m_R * torque);
    load_container->Add(load);
}

// -----------------------------------------------------------------------------
// Straight cantilever, linear static response
// -----------------------------------------------------------------------------

// Response of a straight cantilever to four separate tip loads, from a linear static analysis. All quantities are
// expressed in the beam frame.
struct StraightCantileverResponse {
    double axial;         // displacement along the beam axis under an axial force, relative to F L / (E A)
    double bend_y;        // deflection along Y under a force along Y, relative to F L^3 / (3 E I) + F L / (G A)
    double bend_z;        // deflection along Z under a force along Z, relative to F L^3 / (3 E I) + F L / (G A)
    double twist;         // twist angle under an axial torque, relative to T L / (G Ip)
    double bend_y_twist;  // twist angle under a force along Y, relative to the tip slope F L^2 / (2 E I)
    double bend_z_twist;  // twist angle under a force along Z, relative to the tip slope F L^2 / (2 E I)
};

template <typename ElementType>
StraightCantileverResponse EvaluateStraightCantilever(const ChMatrix33<>& R,
                                                      typename ElementType::IntFrcMethod method) {
    int num_elements = 8;
    double L = 0.1;     // m
    double h = 0.0025;  // m
    double E = 200e9;   // Pa
    double nu = 0.3;
    double G = E / (2 * (1 + nu));
    double A = h * h;
    double I = std::pow(h, 4) / 12;
    double Ip = std::pow(h, 4) / 6;  // cross sections remain plane, so the torsion constant is the polar moment

    // The static analysis is linear, so the response is proportional to the load. The loads are large enough that the
    // round-off error in the generalized internal force of the "PreInt" method, which is not exactly zero in the
    // reference configuration, is negligible relative to them.
    double F = 100;  // N
    double T = 0.1;  // Nm

    auto solve = [&](const ChVector3d& force, const ChVector3d& torque, ChVector3d& displacement, double& angle) {
        Cantilever<ElementType> beam(R, IsotropicMaterial(), method, num_elements, L, h, 0);
        beam.SetTipForce(force);
        if (torque.Length2() > 0)
            beam.SetTipTorque(torque);
        beam.DoStaticLinear();
        displacement = beam.GetTipDisplacement();
        angle = beam.GetTipSectionChange().z();  // small rotation of r_y about the beam axis
    };

    double bend_ref = F * std::pow(L, 3) / (3 * E * I) + F * L / (G * A);
    double slope_ref = F * L * L / (2 * E * I);

    StraightCantileverResponse response;
    ChVector3d displacement;
    double angle;

    solve(ChVector3d(F, 0, 0), VNULL, displacement, angle);
    response.axial = displacement.x() / (F * L / (E * A));

    solve(ChVector3d(0, F, 0), VNULL, displacement, angle);
    response.bend_y = displacement.y() / bend_ref;
    response.bend_y_twist = angle / slope_ref;

    solve(ChVector3d(0, 0, F), VNULL, displacement, angle);
    response.bend_z = displacement.z() / bend_ref;
    response.bend_z_twist = angle / slope_ref;

    solve(VNULL, ChVector3d(T, 0, 0), displacement, angle);
    response.twist = angle / (T * L / (G * Ip));

    return response;
}

template <typename ElementType>
void CheckStraightCantilever(typename ElementType::IntFrcMethod method, double tolerance) {
    SCOPED_TRACE(Beam<ElementType>::Name());

    // With 8 elements, the beam aligned with the global frame is within 2.5% of beam theory
    auto base = EvaluateStraightCantilever<ElementType>(ChMatrix33<>(QUNIT), method);
    EXPECT_NEAR(base.axial, 1, 0.025);
    EXPECT_NEAR(base.bend_y, 1, 0.005);
    EXPECT_NEAR(base.bend_z, 1, 0.005);
    EXPECT_NEAR(base.twist, 1, 0.005);
    EXPECT_NEAR(base.bend_y_twist, 0, tolerance);
    EXPECT_NEAR(base.bend_z_twist, 0, tolerance);

    // The response must be the same in any other orientation
    for (const auto& orientation : GetOrientations()) {
        SCOPED_TRACE(orientation.name);
        auto rotated = EvaluateStraightCantilever<ElementType>(orientation.R, method);
        EXPECT_NEAR(rotated.axial, base.axial, tolerance);
        EXPECT_NEAR(rotated.bend_y, base.bend_y, tolerance);
        EXPECT_NEAR(rotated.bend_z, base.bend_z, tolerance);
        EXPECT_NEAR(rotated.twist, base.twist, tolerance);
        EXPECT_NEAR(rotated.bend_y_twist, 0, tolerance);
        EXPECT_NEAR(rotated.bend_z_twist, 0, tolerance);
    }
}

TEST(ANCFbeam_Orientation, StraightCantilever_3243_ContInt) {
    CheckStraightCantilever<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::ContInt, 1e-5);
}

TEST(ANCFbeam_Orientation, StraightCantilever_3243_PreInt) {
    CheckStraightCantilever<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::PreInt, 1e-5);
}

TEST(ANCFbeam_Orientation, StraightCantilever_3333_ContInt) {
    CheckStraightCantilever<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::ContInt, 1e-5);
}

TEST(ANCFbeam_Orientation, StraightCantilever_3333_PreInt) {
    CheckStraightCantilever<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::PreInt, 1e-5);
}

// -----------------------------------------------------------------------------
// Cantilever shaped as a quarter of a circle, linear static response
// -----------------------------------------------------------------------------

// Tip displacement of a cantilever whose centerline is a quarter of a circle, for two separate tip forces, from a
// linear static analysis. Along such a beam every element has a different orientation relative to the global frame.
// All quantities are expressed in the beam frame, in which the beam is clamped at the origin, starts along X, and
// ends along Y. The displacements are relative to the values given by the theory of thin curved beams (Castigliano's
// theorem, including the axial and shear deformation).
struct CurvedCantileverResponse {
    double in_plane;      // displacement along X under a force along X (bending in the plane of the circle)
    double out_of_plane;  // displacement along Z under a force along Z (bending out of the plane, and torsion)
};

template <typename ElementType>
CurvedCantileverResponse EvaluateCurvedCantilever(const ChMatrix33<>& R,
                                                  typename ElementType::IntFrcMethod method) {
    int num_elements = 16;
    double radius = 0.1;  // m
    double h = 0.0025;    // m
    double E = 200e9;     // Pa
    double nu = 0.3;
    double G = E / (2 * (1 + nu));
    double A = h * h;
    double I = std::pow(h, 4) / 12;
    double Ip = std::pow(h, 4) / 6;  // cross sections remain plane, so the torsion constant is the polar moment
    double F = 100;                  // N (see the comment on the loads of the straight cantilever)

    auto solve = [&](const ChVector3d& force) {
        Cantilever<ElementType> beam(R, IsotropicMaterial(), method, num_elements, radius * CH_PI_2, h, CH_PI_2);
        beam.SetTipForce(force);
        beam.DoStaticLinear();
        return beam.GetTipDisplacement();
    };

    double in_plane_ref =
        F * std::pow(radius, 3) * CH_PI_4 / (E * I) + F * radius * CH_PI_4 * (1 / (E * A) + 1 / (G * A));
    double out_of_plane_ref = F * std::pow(radius, 3) * (CH_PI_4 / (E * I) + (3 * CH_PI_4 - 2) / (G * Ip)) +
                              F * radius * CH_PI_2 / (G * A);

    CurvedCantileverResponse response;
    response.in_plane = solve(ChVector3d(F, 0, 0)).x() / in_plane_ref;
    response.out_of_plane = solve(ChVector3d(0, 0, F)).z() / out_of_plane_ref;

    return response;
}

template <typename ElementType>
void CheckCurvedCantilever(typename ElementType::IntFrcMethod method, double tolerance) {
    SCOPED_TRACE(Beam<ElementType>::Name());

    // With 16 elements, the beam in the global X-Y plane is within 2% of the theory of thin curved beams. Each element
    // of this beam has a different orientation in the global X-Y plane.
    auto base = EvaluateCurvedCantilever<ElementType>(ChMatrix33<>(QUNIT), method);
    EXPECT_NEAR(base.in_plane, 1, 0.02);
    EXPECT_NEAR(base.out_of_plane, 1, 0.02);

    // The response must be the same in any other orientation
    for (const auto& orientation : GetOrientations()) {
        SCOPED_TRACE(orientation.name);
        auto rotated = EvaluateCurvedCantilever<ElementType>(orientation.R, method);
        EXPECT_NEAR(rotated.in_plane, base.in_plane, tolerance);
        EXPECT_NEAR(rotated.out_of_plane, base.out_of_plane, tolerance);
    }
}

TEST(ANCFbeam_Orientation, CurvedCantilever_3243_ContInt) {
    CheckCurvedCantilever<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::ContInt, 1e-5);
}

TEST(ANCFbeam_Orientation, CurvedCantilever_3243_PreInt) {
    CheckCurvedCantilever<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::PreInt, 1e-5);
}

TEST(ANCFbeam_Orientation, CurvedCantilever_3333_ContInt) {
    CheckCurvedCantilever<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::ContInt, 1e-5);
}

TEST(ANCFbeam_Orientation, CurvedCantilever_3333_PreInt) {
    CheckCurvedCantilever<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::PreInt, 1e-5);
}

// =============================================================================
// Strain and stress reported by the element
// =============================================================================

// Check the strain and stress reported by one element with an orthotropic material, for a homogeneous deformation with
// a known deformation gradient and a known rate of deformation, against values calculated here from the elasticity
// matrix of the material. In the reference configuration, the element has a straight axis and a cross section that is
// twisted along the element and not perpendicular to the axis. The local beam frame, in which the material is defined,
// therefore changes along the element. The element is tested in several orientations.
template <typename ElementType>
void CheckStrainStress() {
    using B = Beam<ElementType>;
    SCOPED_TRACE(B::Name());

    double length = 0.5;        // m
    double thickness_y = 0.05;  // m
    double thickness_z = 0.08;  // m
    double alpha = 0.01;        // s

    auto material = OrthotropicMaterial();
    ChMatrixNM<double, 6, 6> D = OrthotropicElasticityMatrix();

    // Reference configuration, in the axes attached to the beam. The axis of the element is along X. At each node, the
    // gradient r_y is rotated about X by an angle that varies from -5 deg to 45 deg along the element, and both
    // gradients r_y and r_z have a component along X.
    Coords q_ref;
    for (double xi : B::NodeXi()) {
        double angle = (20 + 25 * xi) * CH_DEG_TO_RAD;
        Coords q_node = B::GetCoords(*B::MakeNode(ChVector3d(0.5 * length * xi, 0, 0), ChFrame<>()));
        q_node[B::ID_RY] = ChVector3d(0.15 - 0.1 * xi, std::cos(angle), std::sin(angle));
        q_node[B::ID_RY + 1] = 1.1 * ChVector3d(0.05 * xi - 0.1, -std::sin(angle), std::cos(angle));
        q_ref.insert(q_ref.end(), q_node.begin(), q_node.end());
    }

    // Local beam frame of the cross section at the normalized coordinate xi, in the axes attached to the beam: the
    // first axis is along the beam axis, the second axis is along the part of the gradient r_y on the beam axis that is
    // perpendicular to the beam axis.
    auto local_frame = [&](double xi) {
        std::vector<double> weights = B::SectionWeights(xi);
        ChVector3d r_y = VNULL;
        for (int i = 0; i < B::NUM_NODES; i++)
            r_y += weights[i] * q_ref[i * B::NUM_VECTORS + B::ID_RY];
        ChVector3d x = VECT_X;
        ChVector3d y = (r_y - r_y.Dot(x) * x).GetNormalized();
        ChVector3d z = x.Cross(y);
        ChMatrix33<> A;
        A.col(0) = x.eigen();
        A.col(1) = y.eigen();
        A.col(2) = z.eigen();
        return A;
    };

    // Homogeneous deformation, in the axes attached to the beam: deformation gradient, its time derivative, the
    // Green-Lagrange strain, and the time derivative of the Green-Lagrange strain
    ChMatrix33<> F;
    F << 1.03, 0.02, -0.01,  //
        0.015, 0.97, 0.025,  //
        -0.02, 0.01, 1.04;
    ChMatrix33<> F_dt;  // 1/s
    F_dt << 0.5, -0.3, 0.2,  //
        0.1, 0.4, -0.6,      //
        -0.2, 0.3, 0.7;
    ChMatrix33<> strain = 0.5 * (F.transpose() * F - ChMatrix33<>::Identity());
    ChMatrix33<> strain_dt = 0.5 * (F_dt.transpose() * F + F.transpose() * F_dt);

    auto to_voigt = [](const ChMatrix33<>& T) {
        ChVectorN<double, 6> v;
        v << T(0, 0), T(1, 1), T(2, 2), 2 * T(1, 2), 2 * T(0, 2), 2 * T(0, 1);
        return v;
    };

    // 2nd Piola-Kirchhoff stress of the linear Kelvin-Voigt material at the normalized coordinate xi, in the axes
    // attached to the beam. The material law is applied to the strain components in the local beam frame.
    auto stress_at = [&](double xi) {
        ChMatrix33<> A = local_frame(xi);
        ChVectorN<double, 6> s =
            D * (to_voigt(A.transpose() * strain * A) + alpha * to_voigt(A.transpose() * strain_dt * A));
        ChMatrix33<> stress_local;
        stress_local << s(0), s(5), s(4),  //
            s(5), s(1), s(3),              //
            s(4), s(3), s(2);
        return ChMatrix33<>(A * stress_local * A.transpose());
    };

    auto von_mises_at = [&](double xi) {
        ChMatrix33<> cauchy = F * stress_at(xi) * F.transpose() / F.determinant();
        return std::sqrt(0.5 * (std::pow(cauchy(0, 0) - cauchy(1, 1), 2) + std::pow(cauchy(1, 1) - cauchy(2, 2), 2) +
                                std::pow(cauchy(2, 2) - cauchy(0, 0), 2)) +
                         3 * (std::pow(cauchy(1, 2), 2) + std::pow(cauchy(2, 0), 2) + std::pow(cauchy(0, 1), 2)));
    };

    // Current nodal coordinates and their time derivatives
    Coords q;
    Coords q_dt;
    for (const auto& v : q_ref) {
        q.push_back(F * v);
        q_dt.push_back(F_dt * v);
    }

    // Points of the element (normalized coordinates xi, eta, zeta) at which the strain and stress are checked: on the
    // beam axis and away from it, at the nodes and between them
    std::vector<ChVector3d> points = {{-1.0, 0.6, -0.4}, {-0.55, -0.8, 0.7}, {0.0, 0.0, 0.0},
                                      {0.0, 0.9, 0.5},   {0.35, -0.5, -0.9}, {1.0, 0.7, 0.8}};

    for (const auto& orientation : GetOrientations()) {
        SCOPED_TRACE(orientation.name);
        const ChMatrix33<>& R = orientation.R;

        ChSystemSMC sys;
        auto mesh = chrono_types::make_shared<ChMesh>();
        sys.Add(mesh);

        std::vector<std::shared_ptr<typename B::NodeType>> nodes;
        Coords q_ref_rotated = Rotate(R, q_ref);
        for (int i = 0; i < B::NUM_NODES; i++) {
            auto node = chrono_types::make_shared<typename B::NodeType>();
            B::SetCoords(*node, &q_ref_rotated[i * B::NUM_VECTORS]);
            mesh->AddNode(node);
            nodes.push_back(node);
        }

        auto element = chrono_types::make_shared<ElementType>();
        B::SetNodes(element, nodes);
        element->SetDimensions(length, thickness_y, thickness_z);
        element->SetMaterial(material);
        element->SetAlphaDamp(alpha);
        mesh->AddElement(element);

        sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);

        Coords q_rotated = Rotate(R, q);
        Coords q_dt_rotated = Rotate(R, q_dt);
        for (int i = 0; i < B::NUM_NODES; i++) {
            B::SetCoords(*nodes[i], &q_rotated[i * B::NUM_VECTORS]);
            B::SetCoordsDt(*nodes[i], &q_dt_rotated[i * B::NUM_VECTORS]);
        }

        // The element reports the two tensors with components along the axes of the global frame
        ChMatrix33<> strain_expected = R * strain * R.transpose();

        for (const auto& p : points) {
            SCOPED_TRACE("xi = " + std::to_string(p.x()) + ", eta = " + std::to_string(p.y()) +
                         ", zeta = " + std::to_string(p.z()));
            ChMatrix33<> stress = stress_at(p.x());
            ChMatrix33<> stress_expected = R * stress * R.transpose();
            ChMatrix33<> strain_element = element->GetGreenLagrangeStrain(p.x(), p.y(), p.z());
            ChMatrix33<> stress_element = element->GetPK2Stress(p.x(), p.y(), p.z());
            EXPECT_LT((strain_element - strain_expected).lpNorm<Eigen::Infinity>() / strain.lpNorm<Eigen::Infinity>(),
                      1e-10);
            EXPECT_LT((stress_element - stress_expected).lpNorm<Eigen::Infinity>() / stress.lpNorm<Eigen::Infinity>(),
                      1e-10);
            EXPECT_NEAR(element->GetVonMissesStress(p.x(), p.y(), p.z()) / von_mises_at(p.x()), 1, 1e-10);
        }
    }
}

TEST(ANCFbeam_Orientation, StrainStress_3243) {
    CheckStrainStress<ChElementBeamANCF_3243>();
}

TEST(ANCFbeam_Orientation, StrainStress_3333) {
    CheckStrainStress<ChElementBeamANCF_3333>();
}

// =============================================================================
// Translation of an element far from the origin
// =============================================================================

// Check that translating the reference configuration and the current configuration of an element by the same vector
// does not change its generalized internal force and its Jacobians. The element has the dimensions of one element of
// the straight cantilever above, a small deformation (strains of the order of 1e-6), and is translated by 10 m. In
// exact arithmetic the result is independent of the translation; the check bounds the round-off error. The "PreInt"
// method forms products of nodal coordinates, which would be of the order of the square of the distance between the
// element and the origin of the global frame if they were formed from absolute nodal positions. The Jacobians are also
// checked on the element at rest 1 km from the origin.
template <typename ElementType>
void CheckElementTranslation(typename ElementType::IntFrcMethod method, double tolerance) {
    using B = Beam<ElementType>;
    SCOPED_TRACE(B::Name());

    double length = 0.0125;            // m
    double thickness = 0.0025;         // m
    double alpha = 0.01;               // s
    ChVector3d translation(6, -8, 0);  // m

    Coords q_ref = ReferenceCoords<ElementType>(false, length);
    Coords q = q_ref;
    Coords q_dt = q_ref;
    Sequence sequence;
    for (int i = 0; i < B::NUM_NODES; i++) {
        for (int j = 0; j < B::NUM_VECTORS; j++) {
            double scale = (j == 0) ? length : 1.0;
            q[i * B::NUM_VECTORS + j] += 1e-6 * scale * sequence.NextVector();
            q_dt[i * B::NUM_VECTORS + j] = 1e-3 * scale * sequence.NextVector();
        }
    }

    const ElementResponse base = EvaluateElement<ElementType>(q_ref, q, q_dt, IsotropicMaterial(), alpha, method,
                                                              length, thickness, thickness);

    Coords q_ref_translated = q_ref;
    Coords q_translated = q;
    for (int i = 0; i < B::NUM_NODES; i++) {
        q_ref_translated[i * B::NUM_VECTORS] += translation;
        q_translated[i * B::NUM_VECTORS] += translation;
    }
    const ElementResponse translated = EvaluateElement<ElementType>(q_ref_translated, q_translated, q_dt,
                                                                    IsotropicMaterial(), alpha, method, length,
                                                                    thickness, thickness);

    // Errors relative to the largest entry of the generalized internal force and of each Jacobian
    EXPECT_LT((translated.Fi - base.Fi).lpNorm<Eigen::Infinity>() / base.Fi.lpNorm<Eigen::Infinity>(), tolerance);
    EXPECT_LT((translated.K - base.K).lpNorm<Eigen::Infinity>() / base.K.lpNorm<Eigen::Infinity>(), tolerance);
    EXPECT_LT((translated.D - base.D).lpNorm<Eigen::Infinity>() / base.D.lpNorm<Eigen::Infinity>(), tolerance);

    // The translated element, undeformed and at rest, must have no internal forces at its nodes. Bound the nodal forces
    // (the entries of the generalized internal force for the nodal positions) by the axial force that a strain of 1e-11
    // would produce in the cross section.
    const ElementResponse undeformed =
        EvaluateElement<ElementType>(q_ref_translated, q_ref_translated, Coords(q_dt.size(), VNULL),
                                     IsotropicMaterial(), alpha, method, length, thickness, thickness);
    double axial_stiffness = 200e9 * thickness * thickness;  // N, E A of the isotropic material
    for (int i = 0; i < B::NUM_NODES; i++) {
        int position_index = 3 * i * B::NUM_VECTORS;  // index of the first coordinate of the position of node i
        EXPECT_LT(undeformed.Fi.segment(position_index, 3).lpNorm<Eigen::Infinity>(), 1e-11 * axial_stiffness);
    }

    // In the Jacobians, products of absolute nodal positions would cause a round-off error below the tolerance above at
    // 10 m from the origin. Compare the Jacobians of the element at rest 1 km from the origin with those of the same
    // element at rest at the origin. The tolerance lies between the round-off error with positions measured from the
    // first node (of the order of 1e-11 of the largest entry) and with absolute positions (of the order of 1e-6).
    Coords q_ref_far = q_ref;
    for (int i = 0; i < B::NUM_NODES; i++)
        q_ref_far[i * B::NUM_VECTORS] += 100.0 * translation;
    const ElementResponse at_rest = EvaluateElement<ElementType>(q_ref, q_ref, Coords(q_dt.size(), VNULL),
                                                                 IsotropicMaterial(), alpha, method, length, thickness,
                                                                 thickness);
    const ElementResponse at_rest_far = EvaluateElement<ElementType>(q_ref_far, q_ref_far, Coords(q_dt.size(), VNULL),
                                                                     IsotropicMaterial(), alpha, method, length,
                                                                     thickness, thickness);
    EXPECT_LT((at_rest_far.K - at_rest.K).lpNorm<Eigen::Infinity>() / at_rest.K.lpNorm<Eigen::Infinity>(), 1e-9);
    EXPECT_LT((at_rest_far.D - at_rest.D).lpNorm<Eigen::Infinity>() / at_rest.D.lpNorm<Eigen::Infinity>(), 1e-9);
}

TEST(ANCFbeam_Orientation, ElementTranslation_3243_ContInt) {
    CheckElementTranslation<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::ContInt, 1e-6);
}

TEST(ANCFbeam_Orientation, ElementTranslation_3243_PreInt) {
    CheckElementTranslation<ChElementBeamANCF_3243>(ChElementBeamANCF_3243::IntFrcMethod::PreInt, 1e-6);
}

TEST(ANCFbeam_Orientation, ElementTranslation_3333_ContInt) {
    CheckElementTranslation<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::ContInt, 1e-6);
}

TEST(ANCFbeam_Orientation, ElementTranslation_3333_PreInt) {
    CheckElementTranslation<ChElementBeamANCF_3333>(ChElementBeamANCF_3333::IntFrcMethod::PreInt, 1e-6);
}
