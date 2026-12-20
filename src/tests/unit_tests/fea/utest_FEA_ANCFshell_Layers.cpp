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
// Unit tests for the through-thickness position of the layers of the ANCF shell
// elements 3443 and 3833.
//
// Splitting a layer into several layers of the same material must not change
// the element. The tests below compare, for both elements, an element with one
// layer to the same element with three layers of different thicknesses and the
// same total thickness, both with a midsurface offset:
// - the stress reported by each layer of the three-layer element, at its bottom,
//   middle and top, matches the stress reported by the one-layer element at the
//   same point, in a deformed configuration with bending;
// - the mass matrix and, for both methods of evaluating the generalized internal
//   force ("ContInt" and "PreInt"), the stiffness matrix of the undeformed
//   element are the same. For the 3833 element, the stiffness matrix is compared
//   for the coordinates that its quadrature through the thickness of each layer
//   integrates exactly: the positions and the position vector gradients along z.
// A third test checks the mass and the weight of the one-layer and three-layer
// elements against their exact values, for a reference configuration in which
// the volume ratio varies through the thickness.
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

// Nodal coordinates of a set of nodes. Each node has NUM_VECTORS consecutive entries: the position of the node,
// followed by the other nodal vectors.
using Coords = std::vector<ChVector3d>;

// =============================================================================
// Element-specific details
// =============================================================================

template <typename ElementType>
struct Shell;

// Four-node element. Each node has the position and the position vector gradients along x, y and z.
template <>
struct Shell<ChElementShellANCF_3443> {
    using NodeType = ChNodeFEAxyzDDD;
    static const int NUM_NODES = 4;
    static const int NUM_VECTORS = 4;

    static std::string Name() { return "ANCF_3443"; }

    // Normalized element coordinates (xi, eta) of each node, in the order in which the element stores its nodes.
    static std::vector<ChVector2d> NodeXiEta() { return {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}; }

    // Nodal vectors of a node at (x, y) of a flat element along the global X-Y plane, after the element is stretched by
    // the factor s along X and bent onto the cylindrical surface z = kappa x^2 / 2.
    static Coords BentNode(double x, double y, double s, double kappa) {
        return {{s * x, y, 0.5 * kappa * x * x}, {s, 0, kappa * x}, {0, 1, 0}, {-kappa * x, 0, 1}};
    }

    // Nodal vectors of a node at (x, y) of the configuration r = ((1 + kappa z) x, y, z), in which the volume ratio,
    // 1 + kappa z, varies through the thickness.
    static Coords FannedNode(double x, double y, double kappa) {
        return {{x, y, 0}, {1, 0, 0}, {0, 1, 0}, {kappa * x, 0, 1}};
    }

    // Coordinates integrated exactly by the quadrature through the thickness in the undeformed element
    static bool IsExact(int) { return true; }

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
};

// Eight-node element. Each node has the position, the position vector gradient along z, and its derivative along z.
// Nodes 4 to 7 are at the middle of the sides.
template <>
struct Shell<ChElementShellANCF_3833> {
    using NodeType = ChNodeFEAxyzDD;
    static const int NUM_NODES = 8;
    static const int NUM_VECTORS = 3;

    static std::string Name() { return "ANCF_3833"; }

    static std::vector<ChVector2d> NodeXiEta() {
        return {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {0, -1}, {1, 0}, {0, 1}, {-1, 0}};
    }

    static Coords BentNode(double x, double y, double s, double kappa) {
        return {{s * x, y, 0.5 * kappa * x * x}, {-kappa * x, 0, 1}, VNULL};
    }

    static Coords FannedNode(double x, double y, double kappa) { return {{x, y, 0}, {kappa * x, 0, 1}, VNULL}; }

    // The shape functions of the derivative of the position vector gradient along z are quadratic in z. The stiffness
    // matrix entries between two of these coordinates have an integrand of degree four in z in the undeformed flat
    // element, which two quadrature points per layer do not integrate exactly.
    static bool IsExact(int vector) { return vector < 2; }

    static void SetNodes(std::shared_ptr<ChElementShellANCF_3833> element,
                         const std::vector<std::shared_ptr<NodeType>>& n) {
        element->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
    }

    static void SetCoords(NodeType& node, const ChVector3d* q) {
        node.SetPos(q[0]);
        node.SetSlope1(q[1]);
        node.SetSlope2(q[2]);
    }
};

// =============================================================================
// Common utilities
// =============================================================================

// Element dimensions (m)
static const double len_x = 0.4;
static const double len_y = 0.3;

// Total thickness of the layers (m) and midsurface offset (m)
static const double thickness = 0.02;
static const double offset = 0.003;

// Thicknesses of the layers of the three-layer element, as fractions of the total thickness
static const std::vector<double> fractions = {0.2, 0.5, 0.3};

// Isotropic material: density (kg/m^3), Young's modulus (Pa), Poisson's ratio
static const double density = 7800;
static std::shared_ptr<ChMaterialShellANCF> Material() {
    return chrono_types::make_shared<ChMaterialShellANCF>(density, 200e9, 0.3);
}

// Nodal coordinates of the element stretched by the factor s along X and bent onto the surface z = kappa x^2 / 2
// (flat element for s = 1, kappa = 0), centered at the origin.
template <typename ElementType>
Coords BentCoords(double s, double kappa) {
    using S = Shell<ElementType>;
    Coords q;
    for (const auto& n : S::NodeXiEta()) {
        Coords q_node = S::BentNode(0.5 * len_x * n.x(), 0.5 * len_y * n.y(), s, kappa);
        q.insert(q.end(), q_node.begin(), q_node.end());
    }
    return q;
}

// Nodal coordinates of the element in the configuration r = ((1 + kappa z) x, y, z), centered at the origin.
template <typename ElementType>
Coords FannedCoords(double kappa) {
    using S = Shell<ElementType>;
    Coords q;
    for (const auto& n : S::NodeXiEta()) {
        Coords q_node = S::FannedNode(0.5 * len_x * n.x(), 0.5 * len_y * n.y(), kappa);
        q.insert(q.end(), q_node.begin(), q_node.end());
    }
    return q;
}

// One element in its own system, with the reference configuration q_ref (flat by default), the specified layer
// thicknesses (m) and the midsurface offset.
template <typename ElementType>
class SingleElement {
  public:
    using S = Shell<ElementType>;

    SingleElement(const std::vector<double>& layers,
                  typename ElementType::IntFrcMethod method,
                  const Coords& q_ref = BentCoords<ElementType>(1, 0)) {
        m_sys.SetGravitationalAcceleration(VNULL);
        auto mesh = chrono_types::make_shared<ChMesh>();
        m_sys.Add(mesh);

        for (int i = 0; i < S::NUM_NODES; i++) {
            auto node = chrono_types::make_shared<typename S::NodeType>();
            S::SetCoords(*node, &q_ref[i * S::NUM_VECTORS]);
            mesh->AddNode(node);
            m_nodes.push_back(node);
        }

        m_element = chrono_types::make_shared<ElementType>();
        S::SetNodes(m_element, m_nodes);
        m_element->SetDimensions(len_x, len_y);
        for (double t : layers)
            m_element->AddLayer(t, 0, Material());
        m_element->SetMidsurfaceOffset(offset);
        m_element->SetAlphaDamp(0);
        m_element->SetIntFrcCalcMethod(method);
        mesh->AddElement(m_element);

        m_sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);
    }

    void SetCoords(const Coords& q) {
        for (int i = 0; i < S::NUM_NODES; i++)
            S::SetCoords(*m_nodes[i], &q[i * S::NUM_VECTORS]);
    }

    ChMatrixDynamic<> Matrix(double Kfactor, double Mfactor) {
        int n = 3 * S::NUM_NODES * S::NUM_VECTORS;
        ChVectorDynamic<> Fi(n);
        ChMatrixDynamic<> H(n, n);
        // The Jacobian of the "PreInt" method reuses quantities cached by the evaluation of the generalized internal
        // force
        m_element->ComputeInternalForces(Fi);
        m_element->ComputeKRMmatricesGlobal(H, Kfactor, 0, Mfactor);
        return H;
    }

    std::shared_ptr<ElementType> GetElement() const { return m_element; }

  private:
    ChSystemSMC m_sys;
    std::vector<std::shared_ptr<typename S::NodeType>> m_nodes;
    std::shared_ptr<ElementType> m_element;
};

static std::vector<double> ThreeLayers() {
    std::vector<double> layers;
    for (double f : fractions)
        layers.push_back(f * thickness);
    return layers;
}

// =============================================================================
// Tests
// =============================================================================

// Stress of each layer of the three-layer element at its bottom, middle and top, against the stress of the one-layer
// element at the same point, in a deformed configuration with bending.
template <typename ElementType>
void CheckStress() {
    using S = Shell<ElementType>;
    auto method = ElementType::IntFrcMethod::ContInt;
    SingleElement<ElementType> one(std::vector<double>{thickness}, method);
    SingleElement<ElementType> three(ThreeLayers(), method);
    Coords q = BentCoords<ElementType>(1.02, 2.0);
    one.SetCoords(q);
    three.SetCoords(q);

    double xi = 0.3;
    double eta = -0.4;
    double bottom = 0;  // position of the bottom of the current layer above the bottom of the element (m)
    for (size_t k = 0; k < fractions.size(); k++) {
        double t = fractions[k] * thickness;
        for (double layer_zeta : {-1.0, 0.0, 1.0}) {
            // Normalized coordinate of the same point across the thickness of the one-layer element
            double zeta = 2 * (bottom + 0.5 * t * (1 + layer_zeta)) / thickness - 1;
            ChMatrix33<> S1 = one.GetElement()->GetPK2Stress(0, xi, eta, zeta);
            ChMatrix33<> S3 = three.GetElement()->GetPK2Stress((double)k, xi, eta, layer_zeta);
            ASSERT_TRUE(S1.allFinite() && S3.allFinite());
            double error = (S3 - S1).lpNorm<Eigen::Infinity>() / S1.lpNorm<Eigen::Infinity>();
            EXPECT_LT(error, 1e-10) << S::Name() << ": layer " << k << ", layer_zeta " << layer_zeta
                                    << ": second Piola-Kirchhoff stress";
            double vm1 = one.GetElement()->GetVonMissesStress(0, xi, eta, zeta);
            double vm3 = three.GetElement()->GetVonMissesStress((double)k, xi, eta, layer_zeta);
            EXPECT_LT(std::abs(vm3 - vm1) / vm1, 1e-10)
                << S::Name() << ": layer " << k << ", layer_zeta " << layer_zeta << ": von Mises stress";
        }
        bottom += t;
    }
}

TEST(ANCFshell_Layers, Stress_3443) {
    CheckStress<ChElementShellANCF_3443>();
}

TEST(ANCFshell_Layers, Stress_3833) {
    CheckStress<ChElementShellANCF_3833>();
}

// Mass matrix and stiffness matrix of the undeformed three-layer element against those of the one-layer element.
template <typename ElementType>
void CheckMatrices() {
    using S = Shell<ElementType>;
    for (auto method : {ElementType::IntFrcMethod::ContInt, ElementType::IntFrcMethod::PreInt}) {
        std::string label = S::Name() + (method == ElementType::IntFrcMethod::ContInt ? ", ContInt" : ", PreInt");
        SingleElement<ElementType> one(std::vector<double>{thickness}, method);
        SingleElement<ElementType> three(ThreeLayers(), method);

        ChMatrixDynamic<> M1 = one.Matrix(0, 1);
        ChMatrixDynamic<> M3 = three.Matrix(0, 1);
        ASSERT_TRUE(M1.allFinite() && M3.allFinite());
        EXPECT_LT((M3 - M1).lpNorm<Eigen::Infinity>() / M1.lpNorm<Eigen::Infinity>(), 1e-10)
            << label << ": mass matrix";

        ChMatrixDynamic<> K1 = one.Matrix(1, 0);
        ChMatrixDynamic<> K3 = three.Matrix(1, 0);
        ASSERT_TRUE(K1.allFinite() && K3.allFinite());
        double max_diff = 0;
        double max_K1 = 0;
        int n = 3 * S::NUM_NODES * S::NUM_VECTORS;
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (!S::IsExact((i / 3) % S::NUM_VECTORS) && !S::IsExact((j / 3) % S::NUM_VECTORS))
                    continue;
                max_diff = std::max(max_diff, std::abs(K3(i, j) - K1(i, j)));
                max_K1 = std::max(max_K1, std::abs(K1(i, j)));
            }
        }
        EXPECT_LT(max_diff / max_K1, 1e-10) << label << ": stiffness matrix";
    }
}

TEST(ANCFshell_Layers, Matrices_3443) {
    CheckMatrices<ChElementShellANCF_3443>();
}

TEST(ANCFshell_Layers, Matrices_3833) {
    CheckMatrices<ChElementShellANCF_3833>();
}

// Mass and weight of the one-layer and three-layer elements with the reference configuration
// r = ((1 + kappa z) x, y, z). The volume ratio, 1 + kappa z, varies through the thickness, and the layers span the
// thickness centered at z = offset, so the mass of the element is density * len_x * len_y * thickness *
// (1 + kappa * offset).
template <typename ElementType>
void CheckMass() {
    using S = Shell<ElementType>;
    double kappa = 5;  // 1/m
    double mass = density * len_x * len_y * thickness * (1 + kappa * offset);
    ChVector3d G_acc(0, 0, -9.81);

    // Unit velocity of a rigid translation along X: 1 in the X components of the nodal positions
    int n = 3 * S::NUM_NODES * S::NUM_VECTORS;
    ChVectorDynamic<> u = ChVectorDynamic<>::Zero(n);
    for (int i = 0; i < S::NUM_NODES; i++)
        u(3 * S::NUM_VECTORS * i) = 1;

    for (const auto& layers : {std::vector<double>{thickness}, ThreeLayers()}) {
        std::string label = S::Name() + ", " + std::to_string(layers.size()) + " layer(s)";
        auto method = ElementType::IntFrcMethod::ContInt;
        SingleElement<ElementType> element(layers, method, FannedCoords<ElementType>(kappa));

        ChMatrixDynamic<> M = element.Matrix(0, 1);
        ASSERT_TRUE(M.allFinite());
        EXPECT_LT(std::abs(u.dot(M * u) / mass - 1), 1e-10) << label << ": mass";

        // The sum of the Z components of the generalized gravity force over the nodal positions is the weight
        ChVectorDynamic<> Fg(n);
        element.GetElement()->ComputeGravityForces(Fg, G_acc);
        ASSERT_TRUE(Fg.allFinite());
        double weight = 0;
        for (int i = 0; i < S::NUM_NODES; i++)
            weight += Fg(3 * S::NUM_VECTORS * i + 2);
        EXPECT_LT(std::abs(weight / (mass * G_acc.z()) - 1), 1e-10) << label << ": weight";
    }
}

TEST(ANCFshell_Layers, Mass_3443) {
    CheckMass<ChElementShellANCF_3443>();
}

TEST(ANCFshell_Layers, Mass_3833) {
    CheckMass<ChElementShellANCF_3833>();
}
