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
// Contributors: Dan Negrut
// =============================================================================
//
// Geometric stiffening by substructuring. A clamped steel column is built from 1, 2, 4 and 8 floating-frame bodies
// joined at duplicated cut nodes, and its buckling load is compared with Euler's.
//
// Inside one linear body, bending produces no quadratic shortening, so a compressive load does work on the bending
// only through the rotation of the body's mean-axis frame. An ideal one-body model of a uniform slender cantilever
// therefore buckles about 22% above Euler's load. Each body of a split column misses only its own internal bending
// shortening, which shrinks with the square of its length: the relative rotations of the frames recover the rest, and
// the error falls like 1/N^2, as for corotational elements (asymptotically pi^2 / (48 N^2)).
//
// The buckling load is estimated with nonlinear statics: under a small lateral tip force, the lateral tip stiffness
// k(P) = force / deflection falls toward zero as the axial load P approaches the critical load. A least-squares cubic
// through k(P) for P = 0 to 0.8 P_E is extrapolated to zero. (The iteration matrix of a reduced body is a modified
// Newton matrix, not the full prestressed tangent, so its eigenvalues do not give the buckling load directly.)
// All quantities are in SI units, angles in radians.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/ChVersion.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChStaticAnalysis.h"
#include "chrono/fea/ChFfrfBody.h"
#ifdef CHRONO_PARDISO_MKL
    #include "chrono_pardisomkl/ChSolverPardisoMKL.h"
#endif

using namespace chrono;
using namespace chrono::fea;

// Steel column, 1 m long, 10 mm by 20 mm, buckling about the weak axis in the x-y plane.
const double column_length = 1.0;
const double bending_rigidity = 350.0;  // E I about the weak axis (N m^2)
const double euler_load = CH_PI * CH_PI * bending_rigidity / (4.0 * column_length * column_length);
const int num_elements = 32;

// -----------------------------------------------------------------------------

// Create the nodes and elements of the column between node indices 'first' and 'last' in their own mesh.
std::shared_ptr<ChMesh> MakeStretch(int first, int last, std::vector<std::shared_ptr<ChNodeFEAxyzrot>>& nodes) {
    auto section = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
    section->SetAxialRigidity(4.2e7);
    section->SetBendingRigidityY(1400.0);
    section->SetBendingRigidityZ(bending_rigidity);
    section->SetTorsionRigidityX(370.0);
    section->SetMassPerUnitLength(1.57);
    section->SetInertiasPerUnitLength(5.2e-5, 1.3e-5, 0.0);
    section->SetArtificialJyyJzzFactor(0.0);

    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    for (int i = first; i <= last; ++i) {
        auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(i * column_length / num_elements, 0, 0)));
        node->SetMass(0);
        node->GetInertia().setZero();
        mesh->AddNode(node);
        if (i > first) {
            auto element = chrono_types::make_shared<ChElementBeamEuler>();
            element->SetNodes(nodes.back(), node);
            element->SetSection(section);
            mesh->AddElement(element);
        }
        nodes.push_back(node);
    }
    return mesh;
}

// -----------------------------------------------------------------------------

// Lateral tip stiffness of the column built from 'num_bodies' reduced bodies, at axial loads P = 0, 0.1, ..., 0.8 P_E.
// ChSystem::DoStaticAnalysis reports success whether or not the Newton iteration converged, so check the equilibrium
// directly: generalized forces balanced by the constraint reactions, and the constraints satisfied.
bool InEquilibrium(ChSystem& sys) {
    ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(sys.GetNumCoordsVelLevel());
    ChVectorDynamic<> reactions(sys.GetNumConstraints());
    ChVectorDynamic<> violation = ChVectorDynamic<>::Zero(sys.GetNumConstraints());
    sys.LoadResidual_F(residual, 1.0);
    const double scale = std::max(1.0, residual.lpNorm<Eigen::Infinity>());
    sys.StateGatherReactions(reactions);
    sys.LoadResidual_CqL(residual, reactions, 1.0);
    sys.LoadConstraint_C(violation, 1.0, 0.0);
    return residual.allFinite() && violation.allFinite() && residual.lpNorm<Eigen::Infinity>() <= 1e-6 * scale && violation.lpNorm<Eigen::Infinity>() <= 1e-9;
}

std::vector<double> TipStiffness(int num_bodies) {
    if (num_bodies < 1 || num_elements % num_bodies != 0)
        throw std::invalid_argument("The number of bodies must divide the number of elements");

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
#ifdef CHRONO_PARDISO_MKL
    auto solver = chrono_types::make_shared<ChSolverPardisoMKL>();
#else
    // SparseLU, not SparseQR: with four or more linked bodies, SparseQR leaves a constraint violation of about 1e-8 m
    // in these static solves and a repeated solve still moves the tip, so the convergence check below rejects them.
    // SparseLU meets the check and reproduces the Pardiso results.
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
#endif
    solver->SetMatrixSymmetryType(ChDirectSolverLS::MatrixSymmetryType::GENERAL);
    sys.SetSolver(solver);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    std::shared_ptr<ChNodeFEAxyzrot> root;
    std::shared_ptr<ChNodeFEAxyzrot> tip;
    int per_body = num_elements / num_bodies;
    for (int b = 0; b < num_bodies; ++b) {
        // Reduce this piece on its own. Both end nodes are boundary nodes with rotations, so the cuts transmit bending
        // moments; 4 fixed-interface modes; no gravity shapes (no gravity here). The source mesh is only read.
        ChSystemNSC source;
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
        auto mesh = MakeStretch(b * per_body, (b + 1) * per_body, nodes);
        source.Add(mesh);
        source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        source.Setup();
        auto piece = ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(), nodes.back()}, 4, false);

        // Each piece has its own floating frame and owns its boundary nodes, which carry no mass: the reduced body
        // holds the FE mass. Place every piece (undeformed, at rest) before the cut links read the node poses.
        auto body = chrono_types::make_shared<ChFfrfBody>(piece.model);
        sys.Add(body);
        body->Initialize(ChFrame<>(piece.reference_center));
        const auto& boundary = body->GetBoundaryNodesXYZrot();

        // Neighboring pieces are joined by fixed links at their coincident end nodes.
        if (b == 0) {
            root = boundary.front();
        } else {
            auto cut = chrono_types::make_shared<ChLinkMateFix>();
            cut->Initialize(tip, boundary.front(), ChFrame<>(tip->GetPos()));
            sys.AddLink(cut);
        }
        tip = boundary.back();
    }
    auto clamp = chrono_types::make_shared<ChLinkMateFix>();
    clamp->Initialize(root, ground, ChFrame<>(root->GetPos()));
    sys.AddLink(clamp);

    // Ramp the axial load; each nonlinear static solve starts from the previous equilibrium. A second solve from the
    // result must not move it: this confirms that the first one converged.
    const double lateral = 1e-4 * euler_load;
    std::vector<double> stiffness;
    for (int i = 0; i <= 8; ++i) {
        tip->SetForce(ChVector3d(-0.1 * i * euler_load, lateral, 0));
        ChStaticNonLinearAnalysis analysis;
        analysis.SetMaxIterations(200);
        analysis.SetCorrectionTolerance(1e-12, 1e-15);
        sys.DoStaticAnalysis(analysis);
        double deflection = tip->GetPos().y();
        sys.DoStaticAnalysis(analysis);
        if (!InEquilibrium(sys) || !(deflection > 0) || std::abs(tip->GetPos().y() - deflection) > 1e-10 * deflection)
            throw std::runtime_error("Static solve did not converge: " + std::to_string(num_bodies) + " bodies, P/P_E = " + std::to_string(0.1 * i));
        stiffness.push_back(lateral / deflection);
    }
    return stiffness;
}

// -----------------------------------------------------------------------------

// Estimated P_cr / P_E: the zero of a least-squares cubic through k(P) on P / P_E = 0, 0.1, ..., 0.8.
double CriticalLoadRatio(const std::vector<double>& stiffness) {
    int n = (int)stiffness.size();
    ChMatrixDynamic<> basis(n, 4);
    ChVectorDynamic<> normalized(n);
    for (int i = 0; i < n; ++i) {
        double p = 0.1 * i;
        basis.row(i) << 1.0, p, p * p, p * p * p;
        normalized(i) = stiffness[i] / stiffness[0];
    }
    ChVectorDynamic<> c = basis.colPivHouseholderQr().solve(normalized);

    // Newton iteration from the straight-line estimate; the root must be finite and beyond the sampled loads.
    double p = -c(0) / c(1);
    for (int k = 0; k < 50; ++k) {
        double step = (c(0) + p * (c(1) + p * (c(2) + p * c(3)))) / (c(1) + p * (2 * c(2) + 3 * p * c(3)));
        p -= step;
        if (std::abs(step) < 1e-14)
            break;
    }
    if (!std::isfinite(p) || p < 0.8)
        throw std::runtime_error("No critical load found beyond the sampled range");
    return p;
}

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;
    try {
        std::cout << "Clamped steel column, L = 1 m, EI = " << bending_rigidity << " N m^2, " << num_elements << " Euler beam elements; Euler's load P_E = " << std::setprecision(7)
                  << euler_load << " N\n\n";
        std::cout << " bodies   estimated P_cr / P_E   error    1 + pi^2/(48 N^2)\n";
        for (int num_bodies : {1, 2, 4, 8}) {
            double ratio = CriticalLoadRatio(TipStiffness(num_bodies));
            std::cout << std::setw(7) << num_bodies << std::fixed << std::setprecision(5) << std::setw(18) << ratio << std::setprecision(2) << std::setw(13) << 100 * (ratio - 1)
                      << " %" << std::setprecision(5) << std::setw(14) << 1 + CH_PI * CH_PI / (48.0 * num_bodies * num_bodies) << '\n';
        }
        std::cout << "\nOne body: about 22% above Euler's load (1.2189 P_E is the ideal one-body result for a uniform slender\n"
                     "column). N bodies: the error falls like 1/N^2; the asymptotic law is not accurate for N = 1.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
