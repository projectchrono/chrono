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
// Demo of the SCARA industrial robot model and its analytical kinematics.
//
// The tool of the robot follows a closed path, using the inverse kinematics to
// calculate the setpoints of the four motors. The path (yellow) bends the elbow,
// raises and lowers the screw, and rotates the tool in both directions. The red
// sphere is the current target of the tool.
//
// =============================================================================

#include <array>
#include <cmath>

#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/core/ChRealtimeStep.h"
#include "chrono/physics/ChSystemNSC.h"

#include "chrono_models/robot/industrial/IndustrialKinematicsSCARA.h"
#include "chrono_models/robot/industrial/IndustrialRobotSCARA.h"

#include "chrono_vsg/ChVisualSystemVSG.h"

using namespace chrono;

// -----------------------------------------------------------------------------

// Robot arm lengths: base height (H), biceps (L1), forearm (L2), screw (D), end-effector (L3)
const std::array<double, 5> lengths = {0.40, 0.35, 0.28, 0.25, 0.10};

// Time to travel once along the tool path
const double cycle_time = 8;

// Tool position and orientation at the given time, relative to the robot base (Z axis up)
ChCoordsysd ToolPath(double time) {
    double s = CH_2PI * time / cycle_time;
    double height = lengths[0] - lengths[3];
    ChVector3d pos(0.50 + 0.12 * std::cos(s), 0.28 * std::sin(s), height + 0.09 * std::sin(2 * s));
    return ChCoordsysd(pos, QuatFromAngleZ(-1.2 * std::sin(s)));
}

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    // Create the system (Y axis up)
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);

    // Create the robot, with a different color for each of its bodies
    industrial::IndustrialRobotSCARA robot(&sys, lengths);
    robot.Add3dShapes(0.05);

    const std::array<ChColor, 5> colors = {ChColor(0.30f, 0.30f, 0.33f),   // base
                                           ChColor(0.90f, 0.45f, 0.10f),   // biceps
                                           ChColor(0.95f, 0.65f, 0.15f),   // forearm
                                           ChColor(0.75f, 0.75f, 0.80f),   // screw
                                           ChColor(0.10f, 0.45f, 0.80f)};  // end-effector
    auto bodies = robot.GetBodies();
    for (size_t i = 0; i < bodies.size(); i++) {
        for (const auto& shape : bodies[i]->GetVisualModel()->GetShapeInstances())
            shape.shape->SetColor(colors[i]);
    }

    // Create the analytical kinematics from the initial coordinates of the robot markers
    auto markers = robot.GetMarkers();
    std::array<ChCoordsysd, 5> joint_coords;
    for (size_t i = 0; i < joint_coords.size(); i++)
        joint_coords[i] = markers[i]->GetAbsCoordsys();
    industrial::IndustrialKinematicsSCARA kinematics(joint_coords, lengths);

    // Absolute coordinates of the tool target
    auto base_coords = joint_coords[0];
    auto target = [&base_coords](double time) { return base_coords * ToolPath(time); };

    // Move the robot to the start of the tool path
    robot.SetSetpoints(kinematics.GetIK(target(0)), 0);
    sys.DoAssembly(AssemblyAnalysis::Level::POSITION);

    // Create the run-time visualization system
    auto vis = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
    vis->AttachSystem(&sys);
    vis->SetWindowSize(1280, 800);
    vis->SetWindowTitle("SCARA Industrial Robot");
    vis->SetCameraVertical(CameraVerticalDir::Y);
    vis->AddCamera(ChVector3d(1.25, 0.85, 1.15), ChVector3d(0.25, 0.22, 0));
    vis->SetLightIntensity(1.0f);
    vis->SetLightDirection(1.2, 1.0);
    vis->AddGrid(0.1, 0.1, 20, 20, ChCoordsysd(VNULL, QuatFromAngleX(CH_PI_2)), ChColor(0.35f, 0.35f, 0.45f));

    // Show the tool path and the current target
    auto path_shape = chrono_types::make_shared<ChVisualShapeSphere>(0.004);
    path_shape->SetColor(ChColor(0.9f, 0.85f, 0.1f));
    const int num_path_points = 120;
    for (int i = 0; i < num_path_points; i++)
        vis->AddVisualModel(path_shape, ChFramed(target(i * cycle_time / num_path_points)));

    auto target_shape = chrono_types::make_shared<ChVisualShapeSphere>(0.012);
    target_shape->SetColor(ChColor(0.9f, 0.1f, 0.1f));
    int target_id = vis->AddVisualModel(target_shape, ChFramed(target(0)));

    vis->Initialize();

    // Simulation loop
    double step_size = 5e-3;
    ChRealtimeStepTimer realtime_timer;

    while (vis->Run()) {
        double time = sys.GetChTime();

        vis->UpdateVisualModel(target_id, ChFramed(target(time)));
        vis->BeginScene();
        vis->Render();
        vis->EndScene();

        // Set the motor setpoints for the tool target at the end of the step
        robot.SetSetpoints(kinematics.GetIK(target(time + step_size)), time + step_size);

        sys.DoStepDynamics(step_size);
        realtime_timer.Spin(step_size);
    }

    return 0;
}
