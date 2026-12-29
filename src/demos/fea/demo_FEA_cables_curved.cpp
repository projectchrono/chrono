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
// ANCF cable elements with initial curvature: an open ring spins freely, without
// gravity, about the axis through its center of mass and normal to its plane.
//
// The cable is free of elastic forces in its initial, curved shape. The rotation
// opens the ring, which vibrates until the structural damping brings it to a steady
// rotation with a constant shape. The cable is colored by its bending moment.
//
// =============================================================================

#include <cmath>
#include <iostream>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChMesh.h"

#include "FEAvisualization.h"

using namespace chrono;
using namespace chrono::fea;

// Select run-time visualization
ChVisualSystem::Type vis_type = ChVisualSystem::Type::VSG;

// Integration step size
double step = 1e-3;

// Ring geometry
double radius = 0.5;                      // radius of the ring
double half_angle = 140 * CH_DEG_TO_RAD;  // half of the angle subtended by the ring
int num_elements = 14;                    // number of cable elements

// Initial angular velocity
double omega = 4;

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    // Create a Chrono system without gravity
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);

    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);

    // Create the cable section
    auto section = chrono_types::make_shared<ChBeamSectionCableANCF>();
    section->SetDiameter(0.02);
    section->SetYoungModulus(1e8);
    section->SetDensity(1000);
    section->SetRayleighDamping(0.04);

    // Create the nodes along the ring, in the XZ plane. The slope vectors are unit vectors tangent to the ring.
    // The initial velocities are those of a rigid rotation about the center of mass.
    ChVector3d center_of_mass(radius * std::sin(half_angle) / half_angle, 0, 0);
    ChVector3d ang_vel(0, omega, 0);

    std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
    for (int i = 0; i <= num_elements; i++) {
        double angle = half_angle * (2.0 * i / num_elements - 1);
        ChVector3d pos(radius * std::cos(angle), 0, radius * std::sin(angle));
        ChVector3d slope(-std::sin(angle), 0, std::cos(angle));

        auto node = chrono_types::make_shared<ChNodeFEAxyzD>(pos, slope);
        node->SetPosDt(Vcross(ang_vel, pos - center_of_mass));
        node->SetSlope1Dt(Vcross(ang_vel, slope));
        mesh->AddNode(node);
        nodes.push_back(node);
    }

    // Create the elements. Each element is curved in its initial configuration.
    for (int i = 0; i < num_elements; i++) {
        auto element = chrono_types::make_shared<ChElementCableANCF>();
        element->SetNodes(nodes[i], nodes[i + 1]);
        element->SetSection(section);
        mesh->AddElement(element);
    }

    // Color the cable by its bending moment about the Y axis (normal to the plane of the ring)
    ChColormap::Type colormap_type = ChColormap::Type::JET;
    ChVector2d colormap_range(0, 0.8);

    auto vis_cable = chrono_types::make_shared<ChVisualShapeFEA>();
    vis_cable->SetFEMdataType(ChVisualShapeFEA::DataType::ELEM_BEAM_MY);
    vis_cable->SetColormap(colormap_type);
    vis_cable->SetColormapRange(colormap_range);
    vis_cable->SetSmoothFaces(true);
    mesh->AddVisualShapeFEA(vis_cable);

    // Create the run-time visualization system
    auto vis = CreateVisualizationSystem(vis_type, CameraVerticalDir::Z, sys, "Curved ANCF cable",  //
                                         ChVector3d(0.4, -2.2, 0.6), ChVector3d(0, 0, 0),           //
                                         true, "My", colormap_range, colormap_type);

    // Set solver and integrator. HHT preserves the angular momentum of the cable much better than an implicit Euler integrator.
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    solver->UseSparsityPatternLearner(true);
    solver->LockSparsityPattern(true);
    sys.SetSolver(solver);

    sys.SetTimestepperType(ChTimestepper::Type::HHT);
    auto integrator = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    integrator->SetAlpha(-0.1);
    integrator->SetMaxIters(20);
    integrator->SetAbsTolerances(1e-5);

    // Simulation loop
    double report_time = 0;
    while (vis->Run()) {
        if (sys.GetChTime() > report_time - 0.5 * step) {
            double gap = (nodes.back()->GetPos() - nodes.front()->GetPos()).Length();
            std::cout << "Time: " << sys.GetChTime() << "   distance between the ends of the cable: " << gap << std::endl;
            report_time += 0.5;
        }

        vis->BeginScene();
        vis->Render();
        vis->EndScene();

        sys.DoStepDynamics(step);
    }

    return 0;
}
