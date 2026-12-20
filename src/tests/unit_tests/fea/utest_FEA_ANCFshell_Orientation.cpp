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
// Unit tests for the frame indifference of the ANCF shell elements 3443 and
// 3833 with orthotropic layers.
//
// The material of each layer is defined in the local shell frame of the
// reference configuration (first axis along the xi direction of the
// midsurface, third axis normal to the midsurface), rotated about the normal by
// the fiber angle of the layer. Rotating a shell element and its deformation
// together must therefore rotate its generalized internal force and its
// Jacobians, whatever the orientation of the element in the global frame.
//
// The tests below check, for both elements:
// - for both methods of evaluating the generalized internal force ("ContInt"
//   and "PreInt"), with and without damping, that the generalized internal
//   force and the stiffness matrix of one element, and with damping its damping
//   matrix, rotate with the element, at a large deformation. The element has a
//   curved and distorted reference configuration, two orthotropic layers and a
//   midsurface offset;
// - that the two methods give the same generalized internal force and matrices
//   for that element;
// - that the strain, the stress in each layer and the von Mises stress reported
//   by a curved element with two orthotropic layers and a midsurface offset,
//   under a homogeneous deformation, match values calculated here from the
//   material constants, the fiber angles and the local shell frame, in several
//   orientations of the element. These functions do not depend on the method of
//   evaluating the generalized internal force.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"

#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChMesh.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// =============================================================================
// Element-specific details
// =============================================================================

// Nodal coordinates of a set of nodes. Each node has NUM_VECTORS consecutive entries: the position of the node,
// followed by the other nodal vectors.
using Coords = std::vector<ChVector3d>;

template <typename ElementType>
struct Shell;

// Four-node element. Each node has the position and the position vector gradients along x, y and z (r_x, r_y, r_z).
template <>
struct Shell<ChElementShellANCF_3443> {
    using NodeType = ChNodeFEAxyzDDD;
    static const int NUM_NODES = 4;
    static const int NUM_VECTORS = 4;

    static std::string Name() { return "ANCF_3443"; }

    // Normalized element coordinates (xi, eta) of each node, in the order in which the element stores its nodes.
    static std::vector<ChVector2d> NodeXiEta() { return {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}; }

    // Nodal vectors of a node at (x, y) on the cylindrical surface z = kappa x^2 / 2: position, r_x, r_y, r_z. The
    // position vector gradient r_z is the linear field (-kappa x, 0, 1), which the element interpolates exactly.
    static Coords CurvedNode(double x, double y, double kappa) {
        return {{x, y, 0.5 * kappa * x * x}, {1, 0, kappa * x}, {0, 1, 0}, {-kappa * x, 0, 1}};
    }

    // Length scale of each nodal vector, used to size the perturbations (a: element size).
    static std::vector<double> Scales(double a) { return {a, 1.0, 1.0, 1.0}; }

    static void SetNodes(std::shared_ptr<ChElementShellANCF_3443> element,
                         const std::vector<std::shared_ptr<NodeType>>& n) {
        element->SetNodes(n[0], n[1], n[2], n[3]);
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

// Eight-node element. Each node has the position, the position vector gradient along z (r_z), and its derivative
// along z (r_zz). Nodes 4 to 7 are at the middle of the sides AB, BC, CD and DA.
template <>
struct Shell<ChElementShellANCF_3833> {
    using NodeType = ChNodeFEAxyzDD;
    static const int NUM_NODES = 8;
    static const int NUM_VECTORS = 3;

    static std::string Name() { return "ANCF_3833"; }

    static std::vector<ChVector2d> NodeXiEta() {
        return {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {0, -1}, {1, 0}, {0, 1}, {-1, 0}};
    }

    static Coords CurvedNode(double x, double y, double kappa) {
        return {{x, y, 0.5 * kappa * x * x}, {-kappa * x, 0, 1}, VNULL};
    }

    static std::vector<double> Scales(double a) { return {a, 1.0, 1.0 / a}; }

    static void SetNodes(std::shared_ptr<ChElementShellANCF_3833> element,
                         const std::vector<std::shared_ptr<NodeType>>& n) {
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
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

// =============================================================================
// Common utilities
// =============================================================================

// Orientations of the element relative to the global frame. With the identity, the element lies along the global X-Y
// plane with its xi direction along global X.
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
        {"rotated 45 deg about global X", ChMatrix33<>(QuatFromAngleX(45 * CH_DEG_TO_RAD))},
        {"normal along (1,1,1)",
         ChMatrix33<>(QuatFromAngleAxis(std::acos(1 / std::sqrt(3.0)), ChVector3d(-1, 1, 0).GetNormalized()))},
        {"rotated 37 deg about (0.3,-0.5,0.8)",
         ChMatrix33<>(QuatFromAngleAxis(37 * CH_DEG_TO_RAD, ChVector3d(0.3, -0.5, 0.8).GetNormalized()))},
    };
}

// Two orthotropic materials. Directions 1 and 2 are in the plane of the layer (direction 1 is the fiber direction)
// and direction 3 is normal to the layer.
struct OrthotropicConstants {
    double rho;     // kg/m^3
    ChVector3d E;   // Pa, E_1, E_2, E_3
    ChVector3d nu;  // nu_12, nu_13, nu_23
    ChVector3d G;   // Pa, G_12, G_13, G_23
};
static const OrthotropicConstants ortho_A = {1600, {140e9, 10e9, 8e9}, {0.3, 0.25, 0.4}, {5e9, 4e9, 3e9}};
static const OrthotropicConstants ortho_B = {1200, {40e9, 15e9, 6e9}, {0.2, 0.35, 0.3}, {7e9, 2e9, 2.5e9}};

static std::shared_ptr<ChMaterialShellANCF> MakeMaterial(const OrthotropicConstants& c) {
    return chrono_types::make_shared<ChMaterialShellANCF>(c.rho, c.E, c.nu, c.G);
}

// Elasticity matrix of an orthotropic material in its own axes (1, 2, 3), for strains ordered as
// (E_11, E_22, E_33, 2 E_23, 2 E_13, 2 E_12). The block of the normal strains is the inverse of the compliance matrix.
static ChMatrixNM<double, 6, 6> ElasticityMatrix(const OrthotropicConstants& c) {
    ChMatrix33<> compliance;
    compliance(0, 0) = 1 / c.E.x();
    compliance(1, 1) = 1 / c.E.y();
    compliance(2, 2) = 1 / c.E.z();
    compliance(0, 1) = compliance(1, 0) = -c.nu.x() / c.E.x();
    compliance(0, 2) = compliance(2, 0) = -c.nu.y() / c.E.x();
    compliance(1, 2) = compliance(2, 1) = -c.nu.z() / c.E.y();

    ChMatrixNM<double, 6, 6> D;
    D.setZero();
    D.block<3, 3>(0, 0) = compliance.inverse();
    D(3, 3) = c.G.z();
    D(4, 4) = c.G.y();
    D(5, 5) = c.G.x();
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

static Coords Rotate(const ChMatrix33<>& R, const Coords& q) {
    Coords q_rot;
    for (const auto& v : q)
        q_rot.push_back(R * v);
    return q_rot;
}

// Layers of an element: thickness (m), fiber angle (rad), material constants.
struct Layer {
    double thickness;
    double angle;
    OrthotropicConstants material;
};

// Element dimensions (m)
static const double len_x = 0.4;
static const double len_y = 0.3;

// Nodal coordinates of an element on the cylindrical surface z = kappa x^2 / 2 (kappa in 1/m; flat for kappa = 0),
// centered at the origin.
template <typename ElementType>
Coords ReferenceCoords(double kappa) {
    using S = Shell<ElementType>;
    Coords q;
    for (const auto& n : S::NodeXiEta()) {
        Coords q_node = S::CurvedNode(0.5 * len_x * n.x(), 0.5 * len_y * n.y(), kappa);
        q.insert(q.end(), q_node.begin(), q_node.end());
    }
    return q;
}

// One element in its own system. The state of the nodes when the element is created defines the reference
// configuration; SetState then sets the current configuration and the nodal velocities.
template <typename ElementType>
class SingleElement {
  public:
    using S = Shell<ElementType>;

    SingleElement(const Coords& q_ref,
                  const std::vector<Layer>& layers,
                  double offset,
                  double alpha,
                  typename ElementType::IntFrcMethod method) {
        m_sys.SetGravitationalAcceleration(VNULL);
        auto mesh = chrono_types::make_shared<ChMesh>();
        m_sys.Add(mesh);

        // The state of the nodes at the time the element is initialized defines the reference configuration
        for (int i = 0; i < S::NUM_NODES; i++) {
            auto node = chrono_types::make_shared<typename S::NodeType>();
            S::SetCoords(*node, &q_ref[i * S::NUM_VECTORS]);
            mesh->AddNode(node);
            m_nodes.push_back(node);
        }

        m_element = chrono_types::make_shared<ElementType>();
        S::SetNodes(m_element, m_nodes);
        m_element->SetDimensions(len_x, len_y);
        for (const auto& layer : layers)
            m_element->AddLayer(layer.thickness, layer.angle, MakeMaterial(layer.material));
        m_element->SetMidsurfaceOffset(offset);
        m_element->SetAlphaDamp(alpha);
        m_element->SetIntFrcCalcMethod(method);
        mesh->AddElement(m_element);

        m_sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);
    }

    void SetState(const Coords& q, const Coords& q_dt) {
        for (int i = 0; i < S::NUM_NODES; i++) {
            S::SetCoords(*m_nodes[i], &q[i * S::NUM_VECTORS]);
            S::SetCoordsDt(*m_nodes[i], &q_dt[i * S::NUM_VECTORS]);
        }
    }

    std::shared_ptr<ElementType> GetElement() const { return m_element; }

  private:
    ChSystemSMC m_sys;
    std::vector<std::shared_ptr<typename S::NodeType>> m_nodes;
    std::shared_ptr<ElementType> m_element;
};

// =============================================================================
// Generalized internal force and its Jacobians for a single element
// =============================================================================

struct ElementResponse {
    ChVectorDynamic<> Fi;  // generalized internal force
    ChMatrixDynamic<> K;   // stiffness matrix: minus the Jacobian of Fi with respect to the nodal coordinates
    ChMatrixDynamic<> D;   // damping matrix: minus the Jacobian of Fi with respect to their time derivatives
};

template <typename ElementType>
ElementResponse EvaluateElement(const Coords& q_ref,
                                const Coords& q,
                                const Coords& q_dt,
                                const std::vector<Layer>& layers,
                                double offset,
                                double alpha,
                                typename ElementType::IntFrcMethod method) {
    SingleElement<ElementType> single(q_ref, layers, offset, alpha, method);
    single.SetState(q, q_dt);

    // The Jacobian of the "PreInt" method reuses quantities cached by the evaluation of the generalized internal force
    int n = 3 * Shell<ElementType>::NUM_NODES * Shell<ElementType>::NUM_VECTORS;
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

// Element with a curved and distorted reference configuration, two orthotropic layers of different thicknesses with
// different fiber angles, and a midsurface offset, at a large deformation, with nodal velocities of the order of 1 m/s.
template <typename ElementType>
struct GeneralElement {
    using S = Shell<ElementType>;

    std::vector<Layer> layers = {{0.01, 30 * CH_DEG_TO_RAD, ortho_A}, {0.015, -45 * CH_DEG_TO_RAD, ortho_B}};
    double offset = 0.003;  // m
    Coords q_ref;
    Coords q;
    Coords q_dt;

    GeneralElement() {
        std::vector<double> scales = S::Scales(len_x);
        Sequence sequence;
        q_ref = ReferenceCoords<ElementType>(0);
        for (size_t i = 0; i < q_ref.size(); i++)
            q_ref[i] += 0.1 * scales[i % S::NUM_VECTORS] * sequence.NextVector();
        q = q_ref;
        q_dt = q_ref;
        for (size_t i = 0; i < q.size(); i++) {
            q[i] += 0.05 * scales[i % S::NUM_VECTORS] * sequence.NextVector();
            q_dt[i] = 2.0 * scales[i % S::NUM_VECTORS] * sequence.NextVector();
        }
    }
};

// Check that rotating the reference configuration, the current configuration, and the nodal velocities of an element
// by the same rotation R rotates the generalized internal force and the stiffness matrix by R, with and without
// damping, and the damping matrix by R, with damping.
template <typename ElementType>
void CheckElementFrameIndifference(typename ElementType::IntFrcMethod method, double tolerance) {
    using S = Shell<ElementType>;
    SCOPED_TRACE(S::Name());

    GeneralElement<ElementType> e;
    int num_vectors = S::NUM_NODES * S::NUM_VECTORS;

    for (double alpha : {0.01, 0.0}) {
        SCOPED_TRACE("damping coefficient " + std::to_string(alpha) + " s");

        const ElementResponse base =
            EvaluateElement<ElementType>(e.q_ref, e.q, e.q_dt, e.layers, e.offset, alpha, method);
        ASSERT_TRUE(IsFinite(base));
        ASSERT_GT(base.Fi.lpNorm<Eigen::Infinity>(), 0);

        for (const auto& orientation : GetOrientations()) {
            SCOPED_TRACE(orientation.name);
            const ChMatrix33<>& R = orientation.R;

            const ElementResponse rotated = EvaluateElement<ElementType>(Rotate(R, e.q_ref), Rotate(R, e.q),
                                                                         Rotate(R, e.q_dt), e.layers, e.offset, alpha,
                                                                         method);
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
                    err_K = std::max(err_K,
                                     (rotated.K.block(3 * i, 3 * j, 3, 3) - K_expected).lpNorm<Eigen::Infinity>());
                    err_D = std::max(err_D,
                                     (rotated.D.block(3 * i, 3 * j, 3, 3) - D_expected).lpNorm<Eigen::Infinity>());
                }
            }

            // Errors relative to the largest entry of the generalized internal force and of each matrix
            EXPECT_LT(err_Fi / base.Fi.lpNorm<Eigen::Infinity>(), tolerance);
            EXPECT_LT(err_K / base.K.lpNorm<Eigen::Infinity>(), tolerance);
            if (alpha > 0)
                EXPECT_LT(err_D / base.D.lpNorm<Eigen::Infinity>(), tolerance);
        }
    }
}

TEST(ANCFshell_Orientation, ElementFrameIndifference_3443_ContInt) {
    CheckElementFrameIndifference<ChElementShellANCF_3443>(ChElementShellANCF_3443::IntFrcMethod::ContInt, 1e-10);
}

TEST(ANCFshell_Orientation, ElementFrameIndifference_3443_PreInt) {
    CheckElementFrameIndifference<ChElementShellANCF_3443>(ChElementShellANCF_3443::IntFrcMethod::PreInt, 1e-10);
}

TEST(ANCFshell_Orientation, ElementFrameIndifference_3833_ContInt) {
    CheckElementFrameIndifference<ChElementShellANCF_3833>(ChElementShellANCF_3833::IntFrcMethod::ContInt, 1e-10);
}

TEST(ANCFshell_Orientation, ElementFrameIndifference_3833_PreInt) {
    CheckElementFrameIndifference<ChElementShellANCF_3833>(ChElementShellANCF_3833::IntFrcMethod::PreInt, 1e-10);
}

// Check that the two methods of evaluating the generalized internal force give the same generalized internal force and
// the same stiffness matrix, with and without damping, and the same damping matrix, with damping, for the element of
// the frame indifference test in a generic orientation.
template <typename ElementType>
void CheckMethodsAgree(double tolerance) {
    using S = Shell<ElementType>;
    SCOPED_TRACE(S::Name());

    GeneralElement<ElementType> e;
    ChMatrix33<> R = GetOrientations().back().R;

    for (double alpha : {0.01, 0.0}) {
        SCOPED_TRACE("damping coefficient " + std::to_string(alpha) + " s");

        const ElementResponse cont = EvaluateElement<ElementType>(Rotate(R, e.q_ref), Rotate(R, e.q), Rotate(R, e.q_dt),
                                                                  e.layers, e.offset, alpha,
                                                                  ElementType::IntFrcMethod::ContInt);
        const ElementResponse pre = EvaluateElement<ElementType>(Rotate(R, e.q_ref), Rotate(R, e.q), Rotate(R, e.q_dt),
                                                                 e.layers, e.offset, alpha,
                                                                 ElementType::IntFrcMethod::PreInt);
        ASSERT_TRUE(IsFinite(cont));
        ASSERT_TRUE(IsFinite(pre));

        EXPECT_LT((pre.Fi - cont.Fi).lpNorm<Eigen::Infinity>() / cont.Fi.lpNorm<Eigen::Infinity>(), tolerance);
        EXPECT_LT((pre.K - cont.K).lpNorm<Eigen::Infinity>() / cont.K.lpNorm<Eigen::Infinity>(), tolerance);
        if (alpha > 0)
            EXPECT_LT((pre.D - cont.D).lpNorm<Eigen::Infinity>() / cont.D.lpNorm<Eigen::Infinity>(), tolerance);
    }
}

TEST(ANCFshell_Orientation, MethodsAgree_3443) {
    CheckMethodsAgree<ChElementShellANCF_3443>(1e-10);
}

TEST(ANCFshell_Orientation, MethodsAgree_3833) {
    CheckMethodsAgree<ChElementShellANCF_3833>(1e-10);
}

// =============================================================================
// Strain and stress reported by the element
// =============================================================================

// Check the Green-Lagrange strain, the 2nd Piola-Kirchhoff stress in each layer and the von Mises stress reported by an
// element on the cylindrical surface z = kappa x^2 / 2, with two orthotropic layers and a midsurface offset, for a
// homogeneous deformation with a known deformation gradient and rate of deformation, against values calculated here.
// The element is tested in several orientations.
//
// The material of each layer is defined in the local shell frame at the point (xi, eta) of the midsurface, the surface
// at the distance "offset" from the surface of the nodes along the position vector gradient r_z = (-kappa x, 0, 1).
// On this midsurface, the position is (x - offset kappa x, y, kappa x^2 / 2 + offset), so the axes of the local shell
// frame are the unit vectors along (1 - offset kappa, 0, kappa x), along Y, and along (-kappa x, 0, 1 - offset kappa).
// The fiber direction of each layer is at its fiber angle from the first axis, measured about the third axis
// (counterclockwise when seen from the side the normal points to).
template <typename ElementType>
void CheckStrainStress(double angle_0, double angle_1) {
    using S = Shell<ElementType>;
    SCOPED_TRACE(S::Name());

    std::vector<Layer> layers = {{0.01, angle_0, ortho_A}, {0.015, angle_1, ortho_B}};
    double offset = 0.004;  // m
    double kappa = 1.5;     // 1/m
    double alpha = 0.01;    // s

    // Homogeneous deformation of the element in the orientation aligned with the global frame: deformation gradient,
    // its time derivative, the Green-Lagrange strain, and its time derivative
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

    // 2nd Piola-Kirchhoff stress in layer k at the normalized coordinates (xi, eta) of the element in the orientation
    // aligned with the global frame
    auto expected_stress = [&](int k, double xi, double eta) {
        double x = 0.5 * len_x * xi;
        ChMatrix33<> A_0;  // axes of the local shell frame
        A_0.col(0) = ChVector3d(1 - offset * kappa, 0, kappa * x).GetNormalized().eigen();
        A_0.col(1) = VECT_Y.eigen();
        A_0.col(2) = ChVector3d(-kappa * x, 0, 1 - offset * kappa).GetNormalized().eigen();
        ChMatrix33<> Q(QuatFromAngleZ(layers[k].angle));  // axes of the material, in the local shell frame
        ChMatrix33<> T = A_0 * Q;                         // axes of the material, in the global frame
        ChVectorN<double, 6> strain_material = to_voigt(T.transpose() * strain * T);
        ChVectorN<double, 6> strain_dt_material = to_voigt(T.transpose() * strain_dt * T);
        ChVectorN<double, 6> s = ElasticityMatrix(layers[k].material) * (strain_material + alpha * strain_dt_material);
        ChMatrix33<> stress_material;
        stress_material << s(0), s(5), s(4),  //
            s(5), s(1), s(3),                 //
            s(4), s(3), s(2);
        return ChMatrix33<>(T * stress_material * T.transpose());
    };

    auto von_mises = [](const ChMatrix33<>& sigma) {
        return std::sqrt(0.5 * ((sigma(0, 0) - sigma(1, 1)) * (sigma(0, 0) - sigma(1, 1)) +
                                (sigma(1, 1) - sigma(2, 2)) * (sigma(1, 1) - sigma(2, 2)) +
                                (sigma(2, 2) - sigma(0, 0)) * (sigma(2, 2) - sigma(0, 0))) +
                         3 * (sigma(1, 2) * sigma(1, 2) + sigma(0, 2) * sigma(0, 2) + sigma(0, 1) * sigma(0, 1)));
    };

    // Applying the deformation gradient to all nodal vectors gives the same deformation gradient everywhere
    Coords q_ref = ReferenceCoords<ElementType>(kappa);
    Coords q;
    Coords q_dt;
    for (const auto& v : q_ref) {
        q.push_back(F * v);
        q_dt.push_back(F_dt * v);
    }

    std::vector<ChVector3d> points = {{-0.6, 0.3, -0.5}, {0.2, -0.7, 0.9}, {0.8, 0.8, 0.0}};  // (xi, eta, zeta)

    for (const auto& orientation : GetOrientations()) {
        SCOPED_TRACE(orientation.name);
        const ChMatrix33<>& R = orientation.R;

        SingleElement<ElementType> single(Rotate(R, q_ref), layers, offset, alpha, ElementType::IntFrcMethod::ContInt);
        single.SetState(Rotate(R, q), Rotate(R, q_dt));
        auto element = single.GetElement();

        // The element reports the strain and the stress with components along the axes of the global frame
        for (const auto& p : points) {
            ChMatrix33<> strain_element = element->GetGreenLagrangeStrain(p.x(), p.y(), p.z());
            ChMatrix33<> strain_expected = R * strain * R.transpose();
            EXPECT_LT((strain_element - strain_expected).lpNorm<Eigen::Infinity>() / strain.lpNorm<Eigen::Infinity>(),
                      1e-10);

            for (int k = 0; k < 2; k++) {
                ChMatrix33<> stress = expected_stress(k, p.x(), p.y());
                ChMatrix33<> stress_element = element->GetPK2Stress(k, p.x(), p.y(), p.z());
                ChMatrix33<> stress_expected = R * stress * R.transpose();
                EXPECT_LT(
                    (stress_element - stress_expected).lpNorm<Eigen::Infinity>() / stress.lpNorm<Eigen::Infinity>(),
                    1e-10);

                // The von Mises stress is that of the Cauchy stress
                double von_mises_expected = von_mises(F * stress * F.transpose() / F.determinant());
                double von_mises_element = element->GetVonMissesStress(k, p.x(), p.y(), p.z());
                EXPECT_LT(std::abs(von_mises_element - von_mises_expected) / von_mises_expected, 1e-10);
            }
        }
    }
}

TEST(ANCFshell_Orientation, StrainStress_3443_LayersAt0And90) {
    CheckStrainStress<ChElementShellANCF_3443>(0, 90 * CH_DEG_TO_RAD);
}

TEST(ANCFshell_Orientation, StrainStress_3833_LayersAt0And90) {
    CheckStrainStress<ChElementShellANCF_3833>(0, 90 * CH_DEG_TO_RAD);
}

TEST(ANCFshell_Orientation, StrainStress_3443_LayersAt30AndMinus45) {
    CheckStrainStress<ChElementShellANCF_3443>(30 * CH_DEG_TO_RAD, -45 * CH_DEG_TO_RAD);
}

TEST(ANCFshell_Orientation, StrainStress_3833_LayersAt30AndMinus45) {
    CheckStrainStress<ChElementShellANCF_3833>(30 * CH_DEG_TO_RAD, -45 * CH_DEG_TO_RAD);
}
