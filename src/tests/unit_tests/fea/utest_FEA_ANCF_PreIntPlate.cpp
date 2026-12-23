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
// Unit test for the "PreInt" method of evaluating the generalized internal force
// of the ANCF elements ChElementShellANCF_3443, ChElementShellANCF_3833 and
// ChElementHexaANCF_3843.
//
// The "PreInt" and "ContInt" methods evaluate the same generalized internal
// force, so they must give the same static deflection. The test uses a thin
// plate, clamped at one side and loaded by its own weight, because a thin plate
// turns small errors in the internal force into large displacement errors: its
// bending stiffness is small compared to its membrane stiffness.
//
// =============================================================================

#include <cmath>
#include <memory>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChStaticAnalysis.h"

#include "chrono/fea/ChElementHexaANCF_3843.h"
#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChMesh.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// Square plate (m), clamped at x = 0
static const double length = 0.5;
static const double thickness = 1e-3;

// Orthotropic material (SI units), with the fibers along x
static const double density = 7800;
static const ChVector3d E(177e9, 10.8e9, 10.8e9);
static const ChVector3d nu(0, 0, 0);
static const ChVector3d G(7.6e9, 7.6e9, 8.504e9);

using NodeDDD = ChNodeFEAxyzDDD;
using NodeDD = ChNodeFEAxyzDD;

// Add a node at the given position of the undeformed plate, clamped if it is at x = 0.
static std::shared_ptr<NodeDDD> AddNodeDDD(ChMesh& mesh, double x, double y, double z) {
    auto node = chrono_types::make_shared<NodeDDD>(ChVector3d(x, y, z), VECT_X, VECT_Y, VECT_Z);
    node->SetFixed(x == 0);
    mesh.AddNode(node);
    return node;
}

static std::shared_ptr<NodeDD> AddNodeDD(ChMesh& mesh, double x, double y) {
    auto node = chrono_types::make_shared<NodeDD>(ChVector3d(x, y, 0), VECT_Z, VNULL);
    node->SetFixed(x == 0);
    mesh.AddNode(node);
    return node;
}

// Create a plate with nx elements along x and ny elements along y. Return its corner node at x = y = length.
template <typename ElementType>
std::shared_ptr<ChNodeFEAxyz> CreatePlate(ChMesh& mesh, int nx, int ny, typename ElementType::IntFrcMethod method);

template <>
std::shared_ptr<ChNodeFEAxyz> CreatePlate<ChElementShellANCF_3443>(ChMesh& mesh,
                                                                   int nx,
                                                                   int ny,
                                                                   ChElementShellANCF_3443::IntFrcMethod method) {
    auto material = chrono_types::make_shared<ChMaterialShellANCF>(density, E, nu, G);
    double dx = length / nx;
    double dy = length / ny;
    std::vector<std::shared_ptr<NodeDDD>> n;
    for (int i = 0; i <= nx; i++) {
        for (int j = 0; j <= ny; j++)
            n.push_back(AddNodeDDD(mesh, i * dx, j * dy, 0));
    }
    auto id = [ny](int i, int j) { return i * (ny + 1) + j; };
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < ny; j++) {
            auto element = chrono_types::make_shared<ChElementShellANCF_3443>();
            element->SetNodes(n[id(i, j)], n[id(i + 1, j)], n[id(i + 1, j + 1)], n[id(i, j + 1)]);
            element->SetDimensions(dx, dy);
            element->AddLayer(thickness, 0, material);
            element->SetIntFrcCalcMethod(method);
            mesh.AddElement(element);
        }
    }
    return n.back();
}

template <>
std::shared_ptr<ChNodeFEAxyz> CreatePlate<ChElementShellANCF_3833>(ChMesh& mesh,
                                                                   int nx,
                                                                   int ny,
                                                                   ChElementShellANCF_3833::IntFrcMethod method) {
    auto material = chrono_types::make_shared<ChMaterialShellANCF>(density, E, nu, G);
    double dx = length / nx;
    double dy = length / ny;
    // Grid with half the element size. The points at the center of the elements have no node.
    std::vector<std::shared_ptr<NodeDD>> n;
    for (int i = 0; i <= 2 * nx; i++) {
        for (int j = 0; j <= 2 * ny; j++)
            n.push_back(i % 2 && j % 2 ? nullptr : AddNodeDD(mesh, i * dx / 2, j * dy / 2));
    }
    auto id = [ny](int i, int j) { return i * (2 * ny + 1) + j; };
    for (int i = 0; i < 2 * nx; i += 2) {
        for (int j = 0; j < 2 * ny; j += 2) {
            auto element = chrono_types::make_shared<ChElementShellANCF_3833>();
            element->SetNodes(n[id(i, j)], n[id(i + 2, j)], n[id(i + 2, j + 2)], n[id(i, j + 2)],  //
                              n[id(i + 1, j)], n[id(i + 2, j + 1)], n[id(i + 1, j + 2)], n[id(i, j + 1)]);
            element->SetDimensions(dx, dy);
            element->AddLayer(thickness, 0, material);
            element->SetIntFrcCalcMethod(method);
            mesh.AddElement(element);
        }
    }
    return n.back();
}

template <>
std::shared_ptr<ChNodeFEAxyz> CreatePlate<ChElementHexaANCF_3843>(ChMesh& mesh,
                                                                  int nx,
                                                                  int ny,
                                                                  ChElementHexaANCF_3843::IntFrcMethod method) {
    auto material = chrono_types::make_shared<ChMaterialHexaANCF>(density, E, nu, G);
    double dx = length / nx;
    double dy = length / ny;
    std::vector<std::shared_ptr<NodeDDD>> n;
    for (int i = 0; i <= nx; i++) {
        for (int j = 0; j <= ny; j++) {
            for (int k = 0; k <= 1; k++)
                n.push_back(AddNodeDDD(mesh, i * dx, j * dy, k * thickness));
        }
    }
    auto id = [ny](int i, int j, int k) { return 2 * (i * (ny + 1) + j) + k; };
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < ny; j++) {
            auto element = chrono_types::make_shared<ChElementHexaANCF_3843>();
            element->SetNodes(n[id(i, j, 0)], n[id(i + 1, j, 0)], n[id(i + 1, j + 1, 0)], n[id(i, j + 1, 0)],
                              n[id(i, j, 1)], n[id(i + 1, j, 1)], n[id(i + 1, j + 1, 1)], n[id(i, j + 1, 1)]);
            element->SetDimensions(dx, dy, thickness);
            element->SetMaterial(material);
            element->SetIntFrcCalcMethod(method);
            mesh.AddElement(element);
        }
    }
    return n.back();
}

// Vertical displacement of the corner of the plate under its own weight.
template <typename ElementType>
double Deflection(int nx, int ny, typename ElementType::IntFrcMethod method) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    solver->UseSparsityPatternLearner(true);
    solver->LockSparsityPattern(true);
    sys.SetSolver(solver);
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    auto corner = CreatePlate<ElementType>(*mesh, nx, ny, method);
    double z0 = corner->GetPos().z();

    // A zero tolerance is never reached, so both methods do the same number of Newton iterations. This number is large
    // enough for the correction of the last iteration to be negligible.
    ChStaticNonLinearAnalysis analysis;
    analysis.SetMaxIterations(10);
    analysis.SetResidualTolerance(0);
    sys.DoStaticAnalysis(analysis);
    return corner->GetPos().z() - z0;
}

// Compare the deflections given by the two methods. If the contribution of the reference configuration is subtracted
// after the pre-integrated matrix has multiplied the products of the nodal coordinates, the relative differences are
// about 3e-5 (3443), 4e-4 (3833) and 5e-3 (3843). With the subtraction before that multiplication, they are below 1e-7.
template <typename ElementType>
void CheckDeflection(int nx, int ny) {
    double cont_int = Deflection<ElementType>(nx, ny, ElementType::IntFrcMethod::ContInt);
    double pre_int = Deflection<ElementType>(nx, ny, ElementType::IntFrcMethod::PreInt);
    ASSERT_LT(cont_int, -0.03);
    EXPECT_NEAR(pre_int / cont_int, 1.0, 1e-6);
}

TEST(ANCF_PreIntPlate, Shell_3443) {
    CheckDeflection<ChElementShellANCF_3443>(32, 1);
}

TEST(ANCF_PreIntPlate, Shell_3833) {
    CheckDeflection<ChElementShellANCF_3833>(32, 1);
}

TEST(ANCF_PreIntPlate, Hexa_3843) {
    CheckDeflection<ChElementHexaANCF_3843>(8, 4);
}
