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
//
// Charge relaxation tests for ChElementTetraCorot_4_P with the consistent rate matrix of
// ChContinuumPoisson3D (material ChContinuumConductiveDielectric), i.e. the electro-quasistatic equation
//    - div(e grad dV/dt) - div(s grad V) = 0
//
// Slab of cross section A = 1 between two electrodes at x = 0 (V = V0) and x = d1 + d2 (V = 0), meshed with
// 6 tetrahedra per hexahedral cell, insulated side faces:
//
// - Two layers (Maxwell-Wagner capacitor). Layer i has thickness d_i, permittivity e_i and conductivity s_i, with
//   C_i = e_i/d_i, G_i = s_i/d_i. The potential is linear in each layer, and the interface potential Vm obeys
//      (C1 + C2) dVm/dt + (G1 + G2) Vm = G1 V0
//   so that it relaxes from the capacitive divider Vm(0) = V0 C1/(C1+C2) to the resistive divider
//   Vm(inf) = V0 G1/(G1+G2) with tau = (C1+C2)/(G1+G2). The free surface charge at the interface,
//   q = e2 E2 - e1 E1, grows from 0 to q(inf) = e2 Vm(inf)/d2 - e1 (V0 - Vm(inf))/d1.
//   The piecewise linear solution is in the finite element space, so backward Euler gives exactly
//   Vm_n - Vm(inf) = (Vm(0) - Vm(inf)) (1 + h/tau)^-n.
// - One layer, both electrodes grounded. The rate matrix is tau = e/s times the stiffness matrix, so any initial
//   field decays at every node as (1 + h/tau)^-n with backward Euler.
// - Zero conductivity and zero rate term (ChContinuumElectrostatics): the transient solution is the Laplace
//   solution, whatever the initial field.
//
// =============================================================================

#include <cmath>
#include <vector>

#include "chrono/fea/ChContinuumElectrostatics.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

// Slab of hexahedral cells along x (one cell in y and z, unit cross section), each split in 6 tetrahedra.
// Layer k spans thicknesses[k] with cells[k] cells and has material materials[k].
struct Slab {
    std::shared_ptr<ChMesh> mesh;
    std::vector<std::shared_ptr<ChNodeFEAxyzP>> nodes;                          // 4 nodes per x station
    std::vector<double> x;                                                      // x coordinate of each station
    std::vector<std::vector<std::shared_ptr<ChElementTetraCorot_4_P>>> layers;  // elements of each layer

    Slab(ChSystem& sys, const std::vector<double>& thicknesses, const std::vector<int>& cells, const std::vector<std::shared_ptr<ChContinuumPoisson3D>>& materials) {
        mesh = chrono_types::make_shared<ChMesh>();
        mesh->SetAutomaticGravity(false);
        sys.Add(mesh);

        x.push_back(0);
        for (size_t k = 0; k < thicknesses.size(); k++)
            for (int i = 0; i < cells[k]; i++)
                x.push_back(x.back() + thicknesses[k] / cells[k]);

        for (double xs : x) {
            for (int c = 0; c < 4; c++) {
                auto node = chrono_types::make_shared<ChNodeFEAxyzP>(ChVector3d(xs, c & 1, (c >> 1) & 1));
                mesh->AddNode(node);
                nodes.push_back(node);
            }
        }

        // Kuhn subdivision of the cell: 6 tetrahedra along the diagonal from vertex 0 to vertex 7, vertex bits (x,y,z)
        const int paths[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
        int station = 0;
        for (size_t k = 0; k < thicknesses.size(); k++) {
            layers.emplace_back();
            for (int i = 0; i < cells[k]; i++, station++) {
                auto vertex = [&](int bits) {
                    int s = station + (bits & 1);
                    return nodes[4 * s + ((bits >> 1) & 3)];
                };
                for (const auto& path : paths) {
                    int b1 = 1 << path[0];
                    int b2 = b1 | (1 << path[1]);
                    auto element = chrono_types::make_shared<ChElementTetraCorot_4_P>();
                    element->SetNodes(vertex(0), vertex(b1), vertex(b2), vertex(7));
                    element->SetMaterial(materials[k]);
                    mesh->AddElement(element);
                    layers.back().push_back(element);
                }
            }
        }
    }

    // Fix all nodes of the first (or last) station at the potential V.
    void SetElectrode(bool last, double V) {
        size_t s = last ? x.size() - 1 : 0;
        for (int c = 0; c < 4; c++) {
            nodes[4 * s + c]->SetFieldVal(V);
            nodes[4 * s + c]->SetFixed(true);
        }
    }

    // Average x component of the potential gradient over the elements of a layer.
    double GradientX(size_t layer) const {
        double g = 0;
        for (const auto& element : layers[layer])
            g += element->GetPgradient()(0);
        return g / layers[layer].size();
    }
};

static void SetupSystem(ChSystemSMC& sys, ChTimestepper::Type type) {
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(type);
    if (auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper())) {
        integrator->SetMaxIters(20);
        integrator->SetAbsTolerances(1e-12);
        integrator->SetStepControl(false);
    }
}

// Two-layer data: e1 = 2, s1 = 1, d1 = 1 and e2 = 1, s2 = 4, d2 = 0.25, so that s1/e1 != s2/e2.
// C1 = 2, C2 = 4, G1 = 1, G2 = 16: tau = 6/17, Vm(0) = V0/3, Vm(inf) = V0/17.
static const double V0 = 1.0;
static const double e1 = 2.0, s1 = 1.0, d1 = 1.0;
static const double e2 = 1.0, s2 = 4.0, d2 = 0.25;

static std::vector<std::shared_ptr<ChContinuumPoisson3D>> TwoLayerMaterials() {
    auto mat1 = chrono_types::make_shared<ChContinuumConductiveDielectric>();
    mat1->SetPermittivity(e1);
    mat1->SetConductivity(s1);
    auto mat2 = chrono_types::make_shared<ChContinuumConductiveDielectric>();
    mat2->SetPermittivity(e2);
    mat2->SetConductivity(s2);
    return {mat1, mat2};
}

// Piecewise linear potential with interface potential Vm.
static double TwoLayerPotential(double x, double Vm) {
    return (x <= d1) ? V0 + (Vm - V0) * x / d1 : Vm * (d1 + d2 - x) / d2;
}

static void MaxwellWagner(ChTimestepper::Type type, double tol) {
    double C1 = e1 / d1, C2 = e2 / d2, G1 = s1 / d1, G2 = s2 / d2;
    double tau = (C1 + C2) / (G1 + G2);
    double Vm0 = V0 * C1 / (C1 + C2);
    double Vm_inf = V0 * G1 / (G1 + G2);
    double q_inf = e2 * Vm_inf / d2 - e1 * (V0 - Vm_inf) / d1;
    ASSERT_NEAR(tau, 6.0 / 17.0, 1e-15);

    ChSystemSMC sys;
    SetupSystem(sys, type);
    Slab slab(sys, {d1, d2}, {4, 2}, TwoLayerMaterials());

    // Start from the electrostatic (capacitive divider) solution: no free charge at the interface.
    for (size_t s = 0; s < slab.x.size(); s++)
        for (int c = 0; c < 4; c++)
            slab.nodes[4 * s + c]->SetFieldVal(TwoLayerPotential(slab.x[s], Vm0));
    slab.SetElectrode(false, V0);
    slab.SetElectrode(true, 0.0);

    double h = 2e-3;
    int num_steps = 250;
    for (int n = 1; n <= num_steps; n++) {
        sys.DoStepDynamics(h);
        if (n % 50 != 0)
            continue;

        double decay = std::pow(1.0 + h / tau, -n);
        double Vm = Vm_inf + (Vm0 - Vm_inf) * decay;
        for (size_t s = 0; s < slab.x.size(); s++)
            for (int c = 0; c < 4; c++)
                ASSERT_NEAR(slab.nodes[4 * s + c]->GetFieldVal(), TwoLayerPotential(slab.x[s], Vm), tol) << "step " << n << " station " << s;

        // Free surface charge at the interface, from the element fields E = -grad V
        double q = -e2 * slab.GradientX(1) + e1 * slab.GradientX(0);
        EXPECT_NEAR(q, q_inf * (1.0 - decay), tol) << "step " << n;

        // Backward Euler approximates the exponential relaxation to O(h)
        double Vm_exact = Vm_inf + (Vm0 - Vm_inf) * std::exp(-n * h / tau);
        EXPECT_NEAR(slab.nodes[4 * 4]->GetFieldVal(), Vm_exact, 1e-2 * (Vm0 - Vm_inf));
    }
}

TEST(ChContinuumConductiveDielectric, maxwell_wagner_euler_implicit) {
    MaxwellWagner(ChTimestepper::Type::EULER_IMPLICIT, 1e-9);
}

TEST(ChContinuumConductiveDielectric, maxwell_wagner_static) {
    // The static solution is the steady conduction field (resistive divider), whatever the permittivities.
    double G1 = s1 / d1, G2 = s2 / d2;
    double Vm_inf = V0 * G1 / (G1 + G2);

    ChSystemSMC sys;
    SetupSystem(sys, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    Slab slab(sys, {d1, d2}, {4, 2}, TwoLayerMaterials());
    slab.SetElectrode(false, V0);
    slab.SetElectrode(true, 0.0);

    sys.DoStaticLinear();

    for (size_t s = 0; s < slab.x.size(); s++)
        for (int c = 0; c < 4; c++)
            EXPECT_NEAR(slab.nodes[4 * s + c]->GetFieldVal(), TwoLayerPotential(slab.x[s], Vm_inf), 1e-12);
}

TEST(ChContinuumConductiveDielectric, single_material_relaxation) {
    double eps = 3.0, sigma = 2.0;
    auto material = chrono_types::make_shared<ChContinuumConductiveDielectric>();
    material->SetPermittivity(eps);
    material->SetConductivity(sigma);
    double tau = material->GetRelaxationTime();
    ASSERT_DOUBLE_EQ(tau, 1.5);

    ChSystemSMC sys;
    SetupSystem(sys, ChTimestepper::Type::EULER_IMPLICIT);
    Slab slab(sys, {1.0}, {4}, {material});

    // Arbitrary initial field (free charge everywhere), grounded electrodes
    std::vector<double> V_init(slab.nodes.size());
    for (size_t i = 0; i < slab.nodes.size(); i++) {
        auto pos = slab.nodes[i]->GetPos();
        V_init[i] = std::sin(CH_PI * pos.x()) * (1.0 + 0.5 * pos.y() - 0.3 * pos.z()) + 0.2 * pos.y() * pos.z();
        slab.nodes[i]->SetFieldVal(V_init[i]);
    }
    slab.SetElectrode(false, 0.0);
    slab.SetElectrode(true, 0.0);

    double h = 0.01;
    int num_steps = 100;
    for (int n = 0; n < num_steps; n++)
        sys.DoStepDynamics(h);

    double decay = std::pow(1.0 + h / tau, -num_steps);
    for (size_t i = 4; i < slab.nodes.size() - 4; i++)
        EXPECT_NEAR(slab.nodes[i]->GetFieldVal(), V_init[i] * decay, 1e-10) << "node " << i;
}

TEST(ChContinuumElectrostatics, transient_is_laplace) {
    // Without conductivity and rate term the potential has no memory: one step gives the Laplace solution.
    auto material = chrono_types::make_shared<ChContinuumElectrostatics>();
    material->SetPermittivity(2.0);

    ChSystemSMC sys;
    SetupSystem(sys, ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    Slab slab(sys, {1.0}, {4}, {material});
    for (size_t i = 0; i < slab.nodes.size(); i++)
        slab.nodes[i]->SetFieldVal(0.7 * std::cos(3.0 * slab.nodes[i]->GetPos().x()));
    slab.SetElectrode(false, V0);
    slab.SetElectrode(true, 0.0);

    sys.DoStepDynamics(1e-3);

    for (size_t s = 0; s < slab.x.size(); s++)
        for (int c = 0; c < 4; c++)
            EXPECT_NEAR(slab.nodes[4 * s + c]->GetFieldVal(), V0 * (1.0 - slab.x[s]), 1e-9);
}
