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
// Check the stiffness and mass matrices that a finite element loads for the solver.
// In some elements, the stiffness matrix uses quantities from the calculation of
// the internal forces. It must match the current state of the nodes, also if these
// forces were not calculated before, as in a modal analysis right after the setup.
//
// =============================================================================

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChElementHexaANCF_3813.h"
#include "chrono/fea/ChElementHexaANCF_3813_9.h"
#include "chrono/fea/ChElementHexaANCF_3843.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementSpring.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// ---- Single elements ----

// The elements have the size 1 (and the thickness 0.1) and the same elastic properties.
const double young = 1e7;
const double poisson = 0.3;
const double density = 1000;
const double thickness = 0.1;

// Corners of the unit cube; the first four are those of the unit square.
const std::vector<ChVector3d> corners = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};

template <typename Node>
std::shared_ptr<ChMesh> CreateMesh(const std::vector<std::shared_ptr<Node>>& nodes, std::shared_ptr<ChElementBase> element) {
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    for (const auto& node : nodes)
        mesh->AddNode(node);
    mesh->AddElement(element);
    return mesh;
}

std::shared_ptr<ChMesh> ShellReissner4() {
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    for (int i = 0; i < 4; i++)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(corners[i])));
    auto elasticity = chrono_types::make_shared<ChElasticityReissnerIsothropic>(young, poisson, 1.0, 0.01);
    auto material = chrono_types::make_shared<ChMaterialShellReissner>(elasticity);
    material->SetDensity(density);
    auto element = chrono_types::make_shared<ChElementShellReissner4>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    element->AddLayer(thickness, 0, material);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> ShellANCF_3423() {
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
    for (int i = 0; i < 4; i++)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(corners[i], VECT_Z));
    auto element = chrono_types::make_shared<ChElementShellANCF_3423>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    element->SetDimensions(1, 1);
    element->AddLayer(thickness, 0, chrono_types::make_shared<ChMaterialShellANCF>(density, young, poisson));
    element->SetAlphaDamp(0);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> HexaANCF_3813() {
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (const auto& corner : corners)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(corner));
    auto element = chrono_types::make_shared<ChElementHexaANCF_3813>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]);
    element->SetInertFlexVec(ChVectorN<double, 3>::Ones());
    element->SetMaterial(chrono_types::make_shared<ChContinuumElastic>(young, poisson, density));
    element->SetElemNum(0);
    element->SetMooneyRivlin(false);
    element->SetStockAlpha(0, 0, 0, 0, 0, 0, 0, 0, 0);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> HexaANCF_3813_9(ChElementHexaANCF_3813_9::StrainFormulation strain) {
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (const auto& corner : corners)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(corner));
    auto center = chrono_types::make_shared<ChNodeFEAcurv>(VNULL, VNULL, VNULL);
    auto element = chrono_types::make_shared<ChElementHexaANCF_3813_9>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7], center);
    element->SetDimensions(ChVector3d(1, 1, 1));
    element->SetMaterial(chrono_types::make_shared<ChContinuumElastic>(young, poisson, density));
    element->SetAlphaDamp(0);
    element->SetStrainFormulation(strain);
    element->SetPlasticity(false);
    auto mesh = CreateMesh(nodes, element);
    mesh->AddNode(center);
    return mesh;
}

// Elements with nodes that have one or more position gradients, here with the pre-integrated calculation of the forces
template <typename Element>
void SetPreIntegration(Element& element) {
    element.SetAlphaDamp(0);
    element.SetIntFrcCalcMethod(Element::IntFrcMethod::PreInt);
}

std::shared_ptr<ChNodeFEAxyzDDD> NodeDDD(const ChVector3d& pos) {
    return chrono_types::make_shared<ChNodeFEAxyzDDD>(pos, VECT_X, VECT_Y, VECT_Z);
}

std::shared_ptr<ChMesh> BeamANCF_3243() {
    std::vector<std::shared_ptr<ChNodeFEAxyzDDD>> nodes = {NodeDDD(corners[0]), NodeDDD(corners[1])};
    auto element = chrono_types::make_shared<ChElementBeamANCF_3243>();
    element->SetNodes(nodes[0], nodes[1]);
    element->SetDimensions(1, thickness, thickness);
    element->SetMaterial(chrono_types::make_shared<ChMaterialBeamANCF>(density, young, poisson, 5.0 / 6, 5.0 / 6));
    SetPreIntegration(*element);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> BeamANCF_3333() {
    std::vector<std::shared_ptr<ChNodeFEAxyzDD>> nodes;
    for (const auto& pos : {corners[0], corners[1], ChVector3d(0.5, 0, 0)})
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzDD>(pos, VECT_Y, VECT_Z));
    auto element = chrono_types::make_shared<ChElementBeamANCF_3333>();
    element->SetNodes(nodes[0], nodes[1], nodes[2]);
    element->SetDimensions(1, thickness, thickness);
    element->SetMaterial(chrono_types::make_shared<ChMaterialBeamANCF>(density, young, poisson, 5.0 / 6, 5.0 / 6));
    SetPreIntegration(*element);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> ShellANCF_3443() {
    std::vector<std::shared_ptr<ChNodeFEAxyzDDD>> nodes = {NodeDDD(corners[0]), NodeDDD(corners[1]), NodeDDD(corners[2]), NodeDDD(corners[3])};
    auto element = chrono_types::make_shared<ChElementShellANCF_3443>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    element->SetDimensions(1, 1);
    element->AddLayer(thickness, 0, chrono_types::make_shared<ChMaterialShellANCF>(density, young, poisson));
    SetPreIntegration(*element);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> ShellANCF_3833() {
    std::vector<std::shared_ptr<ChNodeFEAxyzDD>> nodes;
    for (const auto& pos : {corners[0], corners[1], corners[2], corners[3], ChVector3d(0.5, 0, 0), ChVector3d(1, 0.5, 0), ChVector3d(0.5, 1, 0), ChVector3d(0, 0.5, 0)})
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzDD>(pos, VECT_Z, VNULL));
    auto element = chrono_types::make_shared<ChElementShellANCF_3833>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]);
    element->SetDimensions(1, 1);
    element->AddLayer(thickness, 0, chrono_types::make_shared<ChMaterialShellANCF>(density, young, poisson));
    SetPreIntegration(*element);
    return CreateMesh(nodes, element);
}

std::shared_ptr<ChMesh> HexaANCF_3843() {
    std::vector<std::shared_ptr<ChNodeFEAxyzDDD>> nodes;
    for (const auto& corner : corners)
        nodes.push_back(NodeDDD(corner));
    auto element = chrono_types::make_shared<ChElementHexaANCF_3843>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]);
    element->SetDimensions(1, 1, 1);
    element->SetMaterial(chrono_types::make_shared<ChMaterialHexaANCF>(density, young, poisson));
    SetPreIntegration(*element);
    return CreateMesh(nodes, element);
}

// ---- Stiffness matrix of an element ----

struct ElementType {
    std::string name;
    std::function<std::shared_ptr<ChMesh>()> create_mesh;  // mesh with one element
};

void PrintTo(const ElementType& type, std::ostream* stream) {
    *stream << type.name;
}

class StiffnessMatrix : public ::testing::TestWithParam<ElementType> {};

TEST_P(StiffnessMatrix, matches_the_current_state) {
    // Load the stiffness matrix right after the setup, and again after the nodes were moved, in both cases without a previous
    // calculation of the internal forces. It must be the same as after that calculation, and the derivative of the forces.
    // The mass matrix loaded right after the setup must not depend on that calculation either.
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto mesh = GetParam().create_mesh();
    sys.Add(mesh);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    auto element = std::dynamic_pointer_cast<ChElementGeneric>(mesh->GetElement(0));
    const int n = element->GetNumCoordsPosLevel();
    ChState x(sys.GetNumCoordsPosLevel(), &sys);
    ChState x_new(sys.GetNumCoordsPosLevel(), &sys);
    ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys);
    ChStateDelta dx(sys.GetNumCoordsVelLevel(), &sys);
    double time;
    sys.StateGather(x, v, time);
    ASSERT_EQ(v.size(), n);

    for (bool moved : {false, true}) {
        SCOPED_TRACE(moved ? "nodes moved" : "right after the setup");
        if (moved) {
            for (int i = 0; i < n; i++)
                dx(i) = 0.02 * std::sin(1 + 10.0 * i);
            sys.StateIncrementX(x_new, x, dx);
            x = x_new;
            sys.StateScatter(x, v, time, UpdateFlags::UPDATE_ALL);
        }
        ChMatrixDynamic<> M;
        if (!moved) {
            mesh->LoadKRMMatrices(0, 0, 2);
            M = element->Kstiffness().GetMatrix();
        }
        mesh->LoadKRMMatrices(1, 0, 0);
        const ChMatrixDynamic<> K = element->Kstiffness().GetMatrix();

        ChVectorDynamic<> F(n);
        element->ComputeInternalForces(F);
        ChMatrixDynamic<> K_forces(n, n);
        element->ComputeKRMmatricesGlobal(K_forces, 1, 0, 0);
        if (!moved) {
            ChMatrixDynamic<> M_forces(n, n);
            element->ComputeKRMmatricesGlobal(M_forces, 0, 0, 2);
            EXPECT_LT((M - M_forces).norm(), 1e-12 * M_forces.norm());
        }

        ChMatrixDynamic<> K_differences(n, n);
        const double step = 1e-6;
        for (int j = 0; j < n; j++) {
            ChVectorDynamic<> F_side[2] = {ChVectorDynamic<>(n), ChVectorDynamic<>(n)};
            for (int side = 0; side < 2; side++) {
                dx.setZero(n, &sys);
                dx(j) = side == 0 ? -step : step;
                sys.StateIncrementX(x_new, x, dx);
                sys.StateScatter(x_new, v, time, UpdateFlags::UPDATE_ALL);
                element->ComputeInternalForces(F_side[side]);
            }
            K_differences.col(j) = (F_side[0] - F_side[1]) / (2 * step);
        }
        sys.StateScatter(x, v, time, UpdateFlags::UPDATE_ALL);

        const double difference = (K - K_forces).norm() / K_forces.norm();
        const double error = (K_forces - K_differences).norm() / K_differences.norm();
        std::cout << GetParam().name << (moved ? ", nodes moved: " : ", after setup: ") << "difference without and with previous forces " << difference << ", error of the matrix "
                  << error << std::endl;
        EXPECT_LT(difference, 1e-9);
        EXPECT_LT(error, 0.03);  // the matrices of some elements are approximate
    }
}

INSTANTIATE_TEST_SUITE_P(Elements,
                         StiffnessMatrix,
                         ::testing::Values(ElementType{"ShellReissner4", ShellReissner4},
                                           ElementType{"ShellANCF_3423", ShellANCF_3423},
                                           ElementType{"HexaANCF_3813", HexaANCF_3813},
                                           ElementType{"HexaANCF_3813_9_GreenLagrange",
                                                       []() { return HexaANCF_3813_9(ChElementHexaANCF_3813_9::StrainFormulation::GreenLagrange); }},
                                           ElementType{"HexaANCF_3813_9_Hencky", []() { return HexaANCF_3813_9(ChElementHexaANCF_3813_9::StrainFormulation::Hencky); }},
                                           ElementType{"BeamANCF_3243", BeamANCF_3243},
                                           ElementType{"BeamANCF_3333", BeamANCF_3333},
                                           ElementType{"ShellANCF_3443", ShellANCF_3443},
                                           ElementType{"ShellANCF_3833", ShellANCF_3833},
                                           ElementType{"HexaANCF_3843", HexaANCF_3843}),
                         [](const ::testing::TestParamInfo<ElementType>& info) { return info.param.name; });

// Spring that counts the calculations of its internal forces
class CountingSpring : public ChElementSpring {
  public:
    virtual void ComputeInternalForces(ChVectorDynamic<>& Fi) override {
        num_calculations++;
        ChElementSpring::ComputeInternalForces(Fi);
    }
    int num_calculations = 0;
};

TEST(StiffnessMatrix, internal_forces_calculated_once) {
    // An implicit integrator loads the internal forces, then the matrices for the same state. These forces must not be
    // calculated again for the matrices, unless the element was updated in between, and never for the mass matrix alone.
    ChSystemNSC sys;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes = {chrono_types::make_shared<ChNodeFEAxyz>(corners[0]), chrono_types::make_shared<ChNodeFEAxyz>(corners[1])};
    auto spring = chrono_types::make_shared<CountingSpring>();
    spring->SetNodes(nodes[0], nodes[1]);
    auto mesh = CreateMesh(nodes, spring);
    sys.Add(mesh);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
    R.setZero();
    sys.LoadResidual_F(R, 1.0);
    EXPECT_EQ(spring->num_calculations, 1);
    sys.LoadKRMMatrices(1, 0, 0);
    EXPECT_EQ(spring->num_calculations, 1);
    sys.Update(UpdateFlags::UPDATE_ALL);
    sys.LoadKRMMatrices(0, 0, 1);
    EXPECT_EQ(spring->num_calculations, 1);
    sys.LoadKRMMatrices(1, 0, 0);
    sys.LoadKRMMatrices(0, 1, 0);
    EXPECT_EQ(spring->num_calculations, 2);
}

// ---- Modal analysis right after the setup ----

// First natural frequency of a steel plate (1 x 0.4 x 0.01) of 20 x 8 shell elements, clamped at one short side. The functions
// create a node at a given position and an element of given nodes and lengths.
template <typename Node>
double ClampedPlateFrequency(std::function<std::shared_ptr<Node>(const ChVector3d&)> create_node,
                             std::function<std::shared_ptr<ChElementBase>(const std::vector<std::shared_ptr<Node>>&, double, double)> create_element) {
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);
    const int nx = 20;
    const int ny = 8;
    const double dx = 1.0 / nx;
    const double dy = 0.4 / ny;
    std::vector<std::shared_ptr<Node>> nodes;
    for (int j = 0; j <= ny; j++) {
        for (int i = 0; i <= nx; i++) {
            nodes.push_back(create_node(ChVector3d(i * dx, j * dy, 0)));
            nodes.back()->SetFixed(i == 0);
            mesh->AddNode(nodes.back());
        }
    }
    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            const int a = i + (nx + 1) * j;
            mesh->AddElement(create_element({nodes[a], nodes[a + 1], nodes[a + nx + 2], nodes[a + nx + 1]}, dx, dy));
        }
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> modal_solver(1);
    ChMatrixDynamic<double> eigvects;
    ChVectorDynamic<double> eigvals;
    ChVectorDynamic<double> freq;
    modal_solver.Solve(sys.GetAssembly(), eigvects, eigvals, freq);
    return freq(0);
}

TEST(ModalAnalysis, clamped_plate_right_after_setup) {
    // The first bending frequency of the plate is between that of a beam, which bends freely across its width, and that of a
    // wide plate, which cannot.
    const double E_steel = 2e11;
    const double rho_steel = 7800;
    const double h = 0.01;
    const double freq_beam = std::pow(1.875104, 2) / CH_2PI * std::sqrt(E_steel * h * h / (12 * rho_steel));
    const double freq_wide = freq_beam / std::sqrt(1 - poisson * poisson);

    auto elasticity = chrono_types::make_shared<ChElasticityReissnerIsothropic>(E_steel, poisson, 1.0, 0.01);
    auto material_reissner = chrono_types::make_shared<ChMaterialShellReissner>(elasticity);
    material_reissner->SetDensity(rho_steel);
    auto node_reissner = [](const ChVector3d& pos) { return chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(pos)); };
    auto element_reissner = [&](const std::vector<std::shared_ptr<ChNodeFEAxyzrot>>& nodes, double, double) {
        auto element = chrono_types::make_shared<ChElementShellReissner4>();
        element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        element->AddLayer(h, 0, material_reissner);
        return element;
    };
    const double freq_reissner = ClampedPlateFrequency<ChNodeFEAxyzrot>(node_reissner, element_reissner);

    auto material_ancf = chrono_types::make_shared<ChMaterialShellANCF>(rho_steel, E_steel, poisson);
    auto node_ancf = [](const ChVector3d& pos) { return chrono_types::make_shared<ChNodeFEAxyzD>(pos, VECT_Z); };
    auto element_ancf = [&](const std::vector<std::shared_ptr<ChNodeFEAxyzD>>& nodes, double length_x, double length_y) {
        auto element = chrono_types::make_shared<ChElementShellANCF_3423>();
        element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        element->SetDimensions(length_x, length_y);
        element->AddLayer(h, 0, material_ancf);
        return element;
    };
    const double freq_ancf = ClampedPlateFrequency<ChNodeFEAxyzD>(node_ancf, element_ancf);

    std::cout << "first frequency of the clamped plate: Reissner shells " << freq_reissner << ", ANCF shells " << freq_ancf << ", beam " << freq_beam << ", wide plate "
              << freq_wide << std::endl;
    EXPECT_GT(freq_reissner, freq_beam);
    EXPECT_LT(freq_reissner, freq_wide);
    EXPECT_GT(freq_ancf, freq_beam);
    EXPECT_LT(freq_ancf, freq_wide);
}
