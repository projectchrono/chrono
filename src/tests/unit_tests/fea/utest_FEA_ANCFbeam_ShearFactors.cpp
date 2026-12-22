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
// Unit tests for the shear correction factors of ChMaterialBeamANCF in the ANCF
// beam elements 3243 and 3333.
//
// The factor Ks_y scales the shear stiffness for shear along the local y axis
// of the beam (shear strain 2 E_xy, shear modulus G_xy), and the factor Ks_z
// the shear stiffness for shear along the local z axis (shear strain 2 E_xz,
// shear modulus G_xz). One straight element along the global X axis, with the
// directions of its cross section along the global Y and Z axes, is subjected
// to the homogeneous simple shear r = X + gamma Y e_x. The deformation gradient
// is F = I + gamma e_x e_y^T, the only shear strain is 2 E_xy = gamma, and the
// second Piola-Kirchhoff shear stress is S_xy = Ks_y G_xy gamma. The position
// shape function of an end node depends on the axial coordinate only, so the
// generalized internal force on the position of the node at x = L is -A P e_x,
// with A the area of the cross section and P = F S the first Piola-Kirchhoff
// stress. Its y component is -A S_xy, exactly, since the second row of F is
// e_y^T. The same holds for the simple shear r = X + gamma Z e_x, with z, Ks_z
// and G_xz in place of y, Ks_y and G_xy.
//
// The tests check this stress, reported by GetPK2Stress, and this generalized
// internal force, for both elements and for both methods of evaluating the
// generalized internal force ("ContInt" and "PreInt"), with Ks_y different from
// Ks_z and G_xy different from G_xz.
//
// =============================================================================

#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"

#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChMesh.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

static const double length = 0.5;    // m, length of the element
static const double width_y = 0.04;  // m, dimension of the cross section along the local y axis
static const double width_z = 0.02;  // m, dimension of the cross section along the local z axis

static const double G_xy = 5e9;  // Pa
static const double G_xz = 4e9;  // Pa
static const double Ks_y = 0.6;  // shear correction factor for shear along the local y axis
static const double Ks_z = 0.9;  // shear correction factor for shear along the local z axis

static const double shear = 1e-3;  // amount of simple shear, gamma

static std::shared_ptr<ChMaterialBeamANCF> OrthotropicMaterial() {
    double rho = 1600;               // kg/m^3
    ChVector3d E(140e9, 10e9, 8e9);  // Pa, E_x, E_y, E_z
    ChVector3d nu(0.3, 0.25, 0.4);   // nu_xy, nu_xz, nu_yz
    ChVector3d G(G_xy, G_xz, 3e9);   // Pa, G_xy, G_xz, G_yz
    return chrono_types::make_shared<ChMaterialBeamANCF>(rho, E, nu, G, Ks_y, Ks_z);
}

// Response of one element to a homogeneous simple shear
struct ShearResponse {
    ChMatrix33d S;            // second Piola-Kirchhoff stress at the center of the element
    ChVector3d force_start;   // generalized internal force on the position of the node at x = 0
    ChVector3d force_end;     // generalized internal force on the position of the node at x = length
    ChVector3d force_middle;  // same, for the node at x = length / 2 (zero vector for the 2-node element)
};

// Element-specific details: create the nodes in the straight reference configuration, apply the simple shear, and
// extract the generalized internal force on the node positions.
template <typename ElementType>
struct Beam;

// Two-node element. Each node has the position and the position vector gradients r_x, r_y and r_z.
template <>
struct Beam<ChElementBeamANCF_3243> {
    using NodeType = ChNodeFEAxyzDDD;
    static const int NUM_COORDS = 24;

    static std::vector<std::shared_ptr<NodeType>> MakeNodes() {
        return {chrono_types::make_shared<NodeType>(ChVector3d(0, 0, 0), VECT_X, VECT_Y, VECT_Z),
                chrono_types::make_shared<NodeType>(ChVector3d(length, 0, 0), VECT_X, VECT_Y, VECT_Z)};
    }

    static void SetNodes(std::shared_ptr<ChElementBeamANCF_3243> element,
                         const std::vector<std::shared_ptr<NodeType>>& nodes) {
        element->SetNodes(nodes[0], nodes[1]);
    }

    // The nodes are on the beam axis, so their positions do not change; the gradients are the columns of F
    static void ApplyShear(NodeType& node, const ChVector3d& r_y, const ChVector3d& r_z) {
        node.SetSlope2(r_y);
        node.SetSlope3(r_z);
    }

    static void ExtractForces(const ChVectorDynamic<>& Fi, ShearResponse& response) {
        response.force_start = ChVector3d(Fi(0), Fi(1), Fi(2));
        response.force_end = ChVector3d(Fi(12), Fi(13), Fi(14));
        response.force_middle = VNULL;
    }
};

// Three-node element. Each node has the position and the position vector gradients r_y and r_z. The third node of the
// element is the one in the middle.
template <>
struct Beam<ChElementBeamANCF_3333> {
    using NodeType = ChNodeFEAxyzDD;
    static const int NUM_COORDS = 27;

    static std::vector<std::shared_ptr<NodeType>> MakeNodes() {
        return {chrono_types::make_shared<NodeType>(ChVector3d(0, 0, 0), VECT_Y, VECT_Z),
                chrono_types::make_shared<NodeType>(ChVector3d(length, 0, 0), VECT_Y, VECT_Z),
                chrono_types::make_shared<NodeType>(ChVector3d(length / 2, 0, 0), VECT_Y, VECT_Z)};
    }

    static void SetNodes(std::shared_ptr<ChElementBeamANCF_3333> element,
                         const std::vector<std::shared_ptr<NodeType>>& nodes) {
        element->SetNodes(nodes[0], nodes[1], nodes[2]);
    }

    static void ApplyShear(NodeType& node, const ChVector3d& r_y, const ChVector3d& r_z) {
        node.SetSlope1(r_y);
        node.SetSlope2(r_z);
    }

    static void ExtractForces(const ChVectorDynamic<>& Fi, ShearResponse& response) {
        response.force_start = ChVector3d(Fi(0), Fi(1), Fi(2));
        response.force_end = ChVector3d(Fi(9), Fi(10), Fi(11));
        response.force_middle = ChVector3d(Fi(18), Fi(19), Fi(20));
    }
};

// Simple shear r = X + shear (X . dir) e_x of one element, with dir = e_y or e_z.
template <typename ElementType>
ShearResponse EvaluateShear(const ChVector3d& dir, typename ElementType::IntFrcMethod method) {
    using B = Beam<ElementType>;

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);

    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);

    // The state of the nodes at the time the element is initialized defines the reference configuration
    auto nodes = B::MakeNodes();
    for (auto& node : nodes)
        mesh->AddNode(node);

    auto element = chrono_types::make_shared<ElementType>();
    B::SetNodes(element, nodes);
    element->SetDimensions(length, width_y, width_z);
    element->SetMaterial(OrthotropicMaterial());
    element->SetAlphaDamp(0);
    element->SetIntFrcCalcMethod(method);
    mesh->AddElement(element);

    sys.Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);

    // Columns of the deformation gradient F = I + shear e_x dir^T
    ChVector3d r_y = VECT_Y + shear * dir.y() * VECT_X;
    ChVector3d r_z = VECT_Z + shear * dir.z() * VECT_X;
    for (auto& node : nodes)
        B::ApplyShear(*node, r_y, r_z);

    ShearResponse response;
    response.S = element->GetPK2Stress(0, 0, 0);

    ChVectorDynamic<> Fi(B::NUM_COORDS);
    element->ComputeInternalForces(Fi);
    B::ExtractForces(Fi, response);

    return response;
}

template <typename ElementType>
void CheckShearFactors(const std::string& name) {
    double area = width_y * width_z;

    for (auto method : {ElementType::IntFrcMethod::ContInt, ElementType::IntFrcMethod::PreInt}) {
        std::string label = name + (method == ElementType::IntFrcMethod::ContInt ? ", ContInt" : ", PreInt");

        // Shear along the local y axis
        ShearResponse y = EvaluateShear<ElementType>(VECT_Y, method);
        double S_xy = Ks_y * G_xy * shear;
        double tol_y = 1e-9 * S_xy;
        EXPECT_NEAR(y.S(0, 1), S_xy, tol_y) << label << ", shear along y: stress S_xy";
        EXPECT_NEAR(y.S(0, 2), 0, tol_y) << label << ", shear along y: stress S_xz";
        EXPECT_NEAR(y.force_end.y(), -area * S_xy, area * tol_y) << label << ", shear along y: force at x = L";
        EXPECT_NEAR(y.force_start.y(), area * S_xy, area * tol_y) << label << ", shear along y: force at x = 0";
        EXPECT_NEAR(y.force_middle.y(), 0, area * tol_y) << label << ", shear along y: force at x = L/2";

        // Shear along the local z axis
        ShearResponse z = EvaluateShear<ElementType>(VECT_Z, method);
        double S_xz = Ks_z * G_xz * shear;
        double tol_z = 1e-9 * S_xz;
        EXPECT_NEAR(z.S(0, 2), S_xz, tol_z) << label << ", shear along z: stress S_xz";
        EXPECT_NEAR(z.S(0, 1), 0, tol_z) << label << ", shear along z: stress S_xy";
        EXPECT_NEAR(z.force_end.z(), -area * S_xz, area * tol_z) << label << ", shear along z: force at x = L";
        EXPECT_NEAR(z.force_start.z(), area * S_xz, area * tol_z) << label << ", shear along z: force at x = 0";
        EXPECT_NEAR(z.force_middle.z(), 0, area * tol_z) << label << ", shear along z: force at x = L/2";
    }
}

TEST(ANCFbeam_ShearFactors, ANCF_3243) {
    CheckShearFactors<ChElementBeamANCF_3243>("ANCF_3243");
}

TEST(ANCFbeam_ShearFactors, ANCF_3333) {
    CheckShearFactors<ChElementBeamANCF_3333>("ANCF_3333");
}
