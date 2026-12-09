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
// Demo of the PATU 655 log crane driven by two electromechanical actuators, with
// the work cycle of Agundez et al. (2026), Sect. 5.2: the lift actuator retracts
// and extends again, and so does the tilt actuator. The output file holds the
// quantities of Figs. 5-9 of the paper. The crane and its actuators are drawn
// with meshes of the actual crane (with --primitives, with simple shapes, and
// the actuators as segments).
//
// =============================================================================

#include <algorithm>
#include <cmath>

#include "chrono/ChConfig.h"

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChElectromechanicalActuator.h"
#include "chrono/functions/ChFunctionConstJerk.h"
#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/utils/ChConstants.h"

#include "chrono/solver/ChDirectSolverLS.h"

#include "chrono/input_output/ChWriterCSV.h"

#include "chrono/assets/ChVisualSystem.h"
#ifdef CHRONO_IRRLICHT
    #include "chrono_irrlicht/ChVisualSystemIrrlicht.h"
using namespace chrono::irrlicht;
#endif
#ifdef CHRONO_VSG
    #include "chrono_vsg/ChVisualSystemVSG.h"
using namespace chrono::vsg3d;
#endif

#include "chrono_thirdparty/cxxopts/ChCLI.h"

#include "model/PatuCrane.h"

using namespace chrono;

// -----------------------------------------------------------------------------

ChVisualSystem::Type vis_type = ChVisualSystem::Type::VSG;

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    double step_size = 5e-4;
    double t_end = 20;
    double output_fps = 500;  // every 2 ms, as the MATLAB results of the paper
    double render_fps = 60;

    ChCLI cli(argv[0], "PATU log crane driven by electromechanical actuators");
    cli.AddOption<double>("Simulation", "step_size", "Integration step size", std::to_string(step_size));
    cli.AddOption<double>("Simulation", "t_end", "Simulation length", std::to_string(t_end));
    cli.AddOption<bool>("Visualization", "no_vis", "Disable run-time visualization");
    cli.AddOption<bool>("Visualization", "primitives", "Draw the crane with simple shapes and the actuators as segments");
    if (!cli.Parse(argc, argv)) {
        cli.Help();
        return 1;
    }
    step_size = cli.GetAsType<double>("step_size");
    t_end = cli.GetAsType<double>("t_end");
    bool render = !cli.GetAsType<bool>("no_vis");
    auto crane_vis = cli.GetAsType<bool>("primitives") ? PatuCrane::VisualizationType::PRIMITIVES : PatuCrane::VisualizationType::MESH;

    // Create (if needed) output directory
    std::string out_dir = GetChronoOutputPath() + "DEMO_ELECTROMECHANICAL_LOG_CRANE";
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return 1;
    }

    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));

    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    sys.SetSolver(solver);
    solver->UseSparsityPatternLearner(true);
    solver->LockSparsityPattern(true);
    solver->SetVerbose(false);

    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto integrator = std::static_pointer_cast<chrono::ChTimestepperEulerImplicit>(sys.GetTimestepper());
    integrator->SetMaxIters(50);
    integrator->SetAbsTolerances(1e-4, 1e2);

    // Crane in the initial configuration of the paper: lift boom at 60 degrees to the pillar, tilt boom at 280 degrees
    // to the lift boom
    PatuCrane crane(sys, 60 * CH_DEG_TO_RAD, 280 * CH_DEG_TO_RAD, crane_vis);

    // Actuators, with the parameters of the paper (the defaults of ChElectromechanicalActuator)
    auto lift = chrono_types::make_shared<ChElectromechanicalActuator>();
    auto tilt = chrono_types::make_shared<ChElectromechanicalActuator>();

    // Static actuator forces, for the initial states of the actuators. At equilibrium, the integral state of the speed
    // controller equals the motor torque, K_t * F.
    auto F0 = crane.CalcStaticActuatorForces();
    double ratio = lift->GetTransmissionRatio();
    std::cout << "Static actuator forces: lift " << F0[0] << ", tilt " << F0[1] << std::endl;
    std::cout << "Speed controller states (Eq. 51 of the paper: 9.345 and -2.370): " << ratio * F0[0] << ", " << ratio * F0[1] << std::endl;
    lift->SetInitialLoad(F0[0]);
    tilt->SetInitialLoad(F0[1]);

    // Speed references (Sect. 5.2 and Appendix B of the paper, with the parameters of its MATLAB model). In each stage,
    // the motor turns by 375 rad with a double-S profile limited to 1600 rpm, 280 rad/s^2, and 2250 rad/s^3. The lift
    // actuator retracts from t = 1 s and extends from t = 11 s; the tilt actuator retracts from t = 6 s and extends
    // from t = 16 s. The actuator input is the speed reference divided by its maximum.
    double max_speed = lift->Controller().GetMaxSpeed();
    ChFunctionConstJerk stage(0, 375, max_speed, 280, 2250);
    auto speed_profile = [stage, max_speed](double t_retract, double t_extend) {
        return chrono_types::make_shared<ChFunctionLambda>([=](double t) { return (stage.GetDer(t - t_extend) - stage.GetDer(t - t_retract)) / max_speed; });
    };
    lift->SetInputFunction(speed_profile(1, 11));
    tilt->SetInputFunction(speed_profile(6, 16));

    crane.ConnectActuators(lift, tilt);

    // Create the run-time visualization system
#ifndef CHRONO_IRRLICHT
    if (vis_type == ChVisualSystem::Type::IRRLICHT)
        vis_type = ChVisualSystem::Type::VSG;
#endif
#ifndef CHRONO_VSG
    if (vis_type == ChVisualSystem::Type::VSG)
        vis_type = ChVisualSystem::Type::IRRLICHT;
#endif

    std::shared_ptr<ChVisualSystem> vis;
    if (render) {
        switch (vis_type) {
            case ChVisualSystem::Type::IRRLICHT: {
#ifdef CHRONO_IRRLICHT
                auto vis_irr = chrono_types::make_shared<ChVisualSystemIrrlicht>();
                vis_irr->SetWindowSize(1024, 768);
                vis_irr->SetWindowTitle("Log crane with electromechanical actuators");
                vis_irr->SetBackgroundColor(ChColor(0.37f, 0.50f, 0.60f));
                vis_irr->SetCameraVertical(CameraVerticalDir::Z);
                vis_irr->Initialize();
                vis_irr->AddCamera(ChVector3d(7, 1.5, 2.5), ChVector3d(0, 1.2, 2.2));
                vis_irr->AddLogo();
                vis_irr->AddTypicalLights();
                vis_irr->AttachSystem(&sys);

                vis = vis_irr;
#endif
                break;
            }
            default:
            case ChVisualSystem::Type::VSG: {
#ifdef CHRONO_VSG
                auto vis_vsg = chrono_types::make_shared<ChVisualSystemVSG>();
                vis_vsg->AttachSystem(&sys);
                vis_vsg->SetWindowTitle("Log crane with electromechanical actuators");
                vis_vsg->SetBackgroundColor(ChColor(0.37f, 0.50f, 0.60f));
                vis_vsg->SetCameraVertical(CameraVerticalDir::Z);
                vis_vsg->AddCamera(ChVector3d(7, 1.5, 2.5), ChVector3d(0, 1.2, 2.2));
                vis_vsg->SetWindowSize(1280, 800);
                vis_vsg->SetWindowPosition(100, 100);
                vis_vsg->SetCameraAngleDeg(40.0);
                vis_vsg->SetLightIntensity(1.0f);
                vis_vsg->SetLightDirection(CH_PI / 6, CH_PI_4);  // from the side of the camera (+X), above
                vis_vsg->EnableShadows();
                vis_vsg->Initialize();

                vis = vis_vsg;
#endif
                break;
            }
        }
    }

    // Output: time, speed references and speeds of the two motors, boom angles, pillar angle, actuator lengths,
    // motor currents and torques, mechanical powers, and forces on the load
    ChWriterCSV csv(" ");
    auto write_output = [&](double time) {
        auto current_lift = lift->GetMotorCurrents();
        auto current_tilt = tilt->GetMotorCurrents();
        csv << time << lift->GetMotorSpeedReference(time) << lift->GetMotorSpeed();
        csv << tilt->GetMotorSpeedReference(time) << tilt->GetMotorSpeed();
        csv << crane.GetLiftBoomAngle() << crane.GetTiltBoomAngle() << crane.GetPillarAngle();
        csv << lift->GetActuatorLength() << tilt->GetActuatorLength();
        csv << current_lift.x() << current_lift.y() << current_tilt.x() << current_tilt.y();
        csv << lift->GetMotorTorque() << tilt->GetMotorTorque();
        csv << lift->GetMechanicalPower() << tilt->GetMechanicalPower();
        csv << lift->GetLoadForce() << tilt->GetLoadForce() << std::endl;
    };
    write_output(0);

    // Simulation loop
    double t = 0;
    int num_steps = 0;
    int output_frame = 1;
    int render_frame = 0;
    double max_power_lift = 0;
    double max_power_tilt = 0;

    ChTimer timer;
    timer.start();
    while (t < t_end - step_size / 2) {
        if (render && t >= render_frame / render_fps) {
            if (!vis->Run())
                break;
            vis->BeginScene();
            vis->Render();
            vis->EndScene();
            render_frame++;
        }

        sys.DoStepDynamics(step_size);
        t += step_size;
        num_steps++;

        max_power_lift = std::max(max_power_lift, lift->GetMechanicalPower());
        max_power_tilt = std::max(max_power_tilt, tilt->GetMechanicalPower());

        if (t >= output_frame / output_fps - step_size / 2) {
            write_output(t);
            output_frame++;
        }
    }
    timer.stop();

    std::cout << "Simulated time: " << t << "  RTF: " << timer() / t << std::endl;
    std::cout << "Newton iterations per step: " << double(integrator->GetNumIterations()) / num_steps << std::endl;
    std::cout << "Final boom angles (initial: 60 and 280 degrees): " << crane.GetLiftBoomAngle() * CH_RAD_TO_DEG << ", " << crane.GetTiltBoomAngle() * CH_RAD_TO_DEG << std::endl;
    std::cout << "Peak mechanical powers: lift " << max_power_lift << ", tilt " << max_power_tilt << std::endl;

    std::string out_file = out_dir + "/log_crane.out";
    csv.WriteToFile(out_file);

    return 0;
}
