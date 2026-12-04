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
// Application for running a Chrono simulation specified through YAML files.
//
// =============================================================================

////#include <float.h>
////unsigned int fp_control_state = _controlfp(_EM_INEXACT, _MCW_EM);

#include <filesystem>

#include "chrono/ChConfig.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/core/ChRealtimeStep.h"
#include "chrono/physics/ChSystem.h"

#include "chrono_parsers/yaml/ChParserMbsYAML.h"

#ifdef CHRONO_VEHICLE
    #include "chrono_parsers/yaml/ChParserVehicleYAML.h"
    #include "chrono_parsers/yaml/ChParserWheelRigYAML.h"
    #include "chrono_parsers/yaml/ChParserTireStaticRigYAML.h"
    #include "chrono_vehicle/driver/ChInteractiveDriver.h"
    #include "chrono_vehicle/ChVehicleVisualSystem.h"
#endif

#ifdef CHRONO_FSI
    #include "chrono_parsers/yaml/ChParserFsiYAML.h"
#endif

#ifdef CHRONO_VSG
    #include "chrono_vsg/ChVisualSystemVSG.h"
    #ifdef CHRONO_VEHICLE
        #include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicleVisualSystemVSG.h"
        #include "chrono_vehicle/tracked_vehicle/ChTrackedVehicleVisualSystemVSG.h"
    #endif
#endif

#include "chrono_thirdparty/cxxopts/ChCLI.h"

using namespace chrono;
using namespace chrono::parsers;

using std::cout;
using std::cerr;
using std::endl;

// -----------------------------------------------------------------------------

bool ParseArgs(int argc, char** argv, std::string& yaml_filename, std::string& out_dir, bool& disable_verbose, bool& disable_output, bool& disable_vis);
bool RunMBS(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis);
bool RunVEHICLE(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis);
bool RunFSI(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis);
bool RunWHEEL_RIG(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis);
bool RunTIRE_STATIC_RIG(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis);

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << endl;

    // Process command line arguments
    bool disable_verbose = false;
    bool disable_output = false;
    bool disable_vis = false;
    std::string yaml_filename = "";
    std::string out_dir = GetChronoOutputPath() + "YAML_CHRONO/";
    if (!ParseArgs(argc, argv, yaml_filename, out_dir, disable_verbose, disable_output, disable_vis))
        return 1;

    cout << endl;
    cout << "YAML specification file: " << yaml_filename << endl;
    cout << "Verbose?          " << (disable_verbose ? "no" : "yes") << endl;
    cout << "Visualization?    " << (disable_vis ? "no" : "yes") << endl;
    cout << "Output?           " << (disable_output ? "no" : "yes") << endl;
    if (!disable_output)
        cout << "Output directory: " << out_dir << endl;

    // Peek in file, read type, and call appropriate function for processing the YAML file
    auto type = ChParserYAML::ReadYamlFileType(yaml_filename);
    switch (type) {
        case ChParserYAML::YamlFileType::MBS:
            RunMBS(yaml_filename, out_dir, disable_verbose, disable_output, disable_vis);
            break;
        case ChParserYAML::YamlFileType::VEHICLE:
#ifdef CHRONO_VEHICLE
            RunVEHICLE(yaml_filename, out_dir, disable_verbose, disable_output, disable_vis);
#else
            cerr << "The Chrono::Vehicle module is not available. Cannot process a vehicle YAML specification." << endl;
#endif
            break;
        case ChParserYAML::YamlFileType::FSI:
#ifdef CHRONO_FSI
            RunFSI(yaml_filename, out_dir, disable_verbose, disable_output, disable_vis);
#else
            cerr << "The Chrono::FSI module is not available. Cannot process an FSI YAML specification." << endl;
#endif
            break;
        case ChParserYAML::YamlFileType::WHEEL_RIG:
#ifdef CHRONO_VEHICLE
            RunWHEEL_RIG(yaml_filename, out_dir, disable_verbose, disable_output, disable_vis);
#else
            cerr << "The Chrono::Vehicle module is not available. Cannot process a wheel test rig YAML specification." << endl;
#endif
            break;
        case ChParserYAML::YamlFileType::TIRE_STATIC_RIG:
#ifdef CHRONO_VEHICLE
            RunTIRE_STATIC_RIG(yaml_filename, out_dir, disable_verbose, disable_output, disable_vis);
#else
            cerr << "The Chrono::Vehicle module is not available. Cannot process a static tire test rig YAML specification." << endl;
#endif
            break;

        default:
            cerr << "\nError: Unsupported YAML file type.\n" << endl;
    }

    return 0;
}

// -----------------------------------------------------------------------------

bool ParseArgs(int argc, char** argv, std::string& yaml_filename, std::string& out_dir, bool& disable_verbose, bool& disable_output, bool& disable_vis) {
    ChCLI cli(argv[0], "");
    cli.AddOption<std::string>("", "s,sim_file", "Simulation specification file (YAML format)");
    cli.AddOption<std::string>("", "o,out_dir", "Output directory", out_dir);
    cli.AddOption<bool>("", "quiet", "Disable terminal output");
    cli.AddOption<bool>("", "no_output", "Disable output");
    cli.AddOption<bool>("", "no_visualization", "Disable run-time visualization");

    if (!cli.Parse(argc, argv, true))
        return false;

    try {
        yaml_filename = cli.Get("sim_file").as<std::string>();
    } catch (std::domain_error&) {
        cerr << "\nError: Missing YAML specification file." << endl;
        cli.Help();
        return false;
    }

    disable_verbose = cli.GetAsType<bool>("quiet");
    disable_output = cli.GetAsType<bool>("no_output");
    disable_vis = cli.GetAsType<bool>("no_visualization");

    out_dir = cli.Get("out_dir").as<std::string>();

    return true;
}

// -----------------------------------------------------------------------------

bool RunMBS(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis) {
    // Create YAML parser object, load the YAML file, then create a Chrono system and populate it
    parsers::ChParserMbsYAML parser(yaml_filename, !disable_verbose);
    auto sys = parser.CreateSystem();
    parser.Populate(*sys, ChFramed());

    // Print hierarchy of modeling components in ChSystem
    ////std::cout << "Number of model instances: " << parser.GetNumInstances() << std::endl;
    ////sys->ShowHierarchy(std::cout);

    // Extract information from parsed YAML files
    const std::string& model_name = parser.GetName();
    double time_end = parser.GetEndtime();
    double time_step = parser.GetTimestep();

    bool output = parser.OutputEnabled() && !disable_output;
    bool render = parser.VisualizationEnabled() && !disable_vis;

    CameraVerticalDir camera_vertical = parser.GetCameraVerticalDir();
    const ChVector3d& camera_location = parser.GetCameraLocation();
    const ChVector3d& camera_target = parser.GetCameraTarget();
    bool enable_shadows = parser.EnableShadows();

    // Create the run-time visualization system
    std::shared_ptr<ChVisualSystem> vis;
#ifdef CHRONO_VSG
    if (render) {
        auto vis_vsg = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
        vis_vsg->AttachSystem(sys.get());
        vis_vsg->SetWindowTitle("YAML model - " + model_name);
        vis_vsg->AddCamera(camera_location, camera_target);
        vis_vsg->SetWindowSize(1280, 800);
        vis_vsg->SetWindowPosition(100, 100);
        vis_vsg->SetCameraVertical(camera_vertical);
        vis_vsg->SetCameraAngleDeg(40.0);
        vis_vsg->SetLightIntensity(1.0f);
        vis_vsg->SetLightDirection(-CH_PI_4, CH_PI_4);
        vis_vsg->EnableShadows(enable_shadows);
        vis_vsg->ToggleAbsFrameVisibility();
        vis_vsg->SetAbsFrameScale(2.0);
        vis_vsg->Initialize();

        vis = vis_vsg;
    }
#else
    render = false;
#endif

    // Create output directory (if generating output or saving run-time visualization images)
    bool save_images = render && parser.WriteImages();
    if (output || save_images) {
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        out_dir = out_dir + "/" + model_name;
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        parser.SetOutputDir(out_dir);
    }

    // Simulation loop
    double time = 0;

    while (true) {
        if (time_end > 0 && time > time_end)
            break;

        if (render) {
            if (!parser.Render(*vis, time))
                break;
        }

        if (output)
            parser.Output(time);

        // Advance multibody system dynamics
        parser.DoStepDynamics();

        time += time_step;
    }

    return true;
}

bool RunVEHICLE(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis) {
#ifdef CHRONO_VEHICLE
    // Create the YAML parser object
    parsers::ChParserVehicleYAML parser(yaml_filename, !disable_verbose);

    // Create Chrono system and vehicle model
    auto sys = parser.CreateSystem();
    parser.CreateVehicle(*sys);

    // Extract information from parsed YAML files
    auto vehicle = parser.GetVehicle();
    auto vehicle_type = parser.GetVehicleType();
    auto terrain = parser.GetTerrain();

    const std::string& model_name = parser.GetName();
    double time_end = parser.GetEndtime();
    double time_step = parser.GetTimestep();
    bool real_time = parser.EnforceRealtime();

    bool output = parser.OutputEnabled() && !disable_output;
    bool render = parser.VisualizationEnabled() && !disable_vis;

    const ChVector3d& chassis_point = parser.GetChassisPoint();
    double chase_distance = parser.GetChaseDistance();
    double chase_height = parser.GetChaseHeight();
    bool enable_shadows = parser.EnableShadows();

    // Create an interactive VSG driver system
    auto driver = chrono_types::make_shared<vehicle::ChInteractiveDriver>(*vehicle);
    driver->SetSteeringDelta(0.02);
    driver->SetThrottleDelta(0.02);
    driver->SetBrakingDelta(0.06);
    driver->Initialize();

    // Create the vehicle run-time visualization interface and the interactive driver
    std::shared_ptr<vehicle::ChVehicleVisualSystem> vis;
    #ifdef CHRONO_VSG
    if (render) {
        std::shared_ptr<vehicle::ChVehicleVisualSystemVSG> vis_vsg;
        if (vehicle_type == parsers::ChParserVehicleYAML::VehicleType::WHEELED)
            vis_vsg = chrono_types::make_shared<vehicle::ChWheeledVehicleVisualSystemVSG>();
        else
            vis_vsg = chrono_types::make_shared<vehicle::ChTrackedVehicleVisualSystemVSG>();
        vis_vsg->SetWindowTitle("Vehicle YAML demo - " + model_name);
        vis_vsg->AttachVehicle(vehicle.get());
        vis_vsg->AttachDriver(driver.get());
        vis_vsg->SetCameraVertical(CameraVerticalDir::Z);
        vis_vsg->SetChaseCamera(chassis_point, chase_distance, chase_height);
        vis_vsg->SetWindowSize(1280, 800);
        vis_vsg->SetWindowPosition(100, 100);
        vis_vsg->EnableSkyTexture(SkyMode::BOX);
        vis_vsg->SetCameraAngleDeg(40);
        vis_vsg->SetLightIntensity(1.0f);
        vis_vsg->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
        vis_vsg->EnableShadows(enable_shadows);
        vis_vsg->Initialize();

        vis = vis_vsg;
    }
    #else
    render = false;
    #endif

    // Create output directory (if generating output or saving run-time visualization images)
    bool save_images = render && parser.WriteImages();
    if (output || save_images) {
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        out_dir = out_dir + "/" + model_name;
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        parser.SetOutputDir(out_dir);

        if (output) {
            double out_step = 1.0 / parser.GetOutputFPS();
            vehicle->SetOutput(parser.GetOutputFormat(), parser.GetOutputMode(), out_dir, model_name, out_step);
        }
    }

    // Simulation loop
    vehicle->EnableRealtime(real_time);

    double time = 0;

    while (true) {
        if (time_end > 0 && time > time_end)
            break;

        if (render && !parser.Render(*vis, time))
            break;

        // Get driver inputs
        vehicle::DriverInputs driver_inputs = driver->GetInputs();

        // Update modules (process inputs from other modules)
        driver->Synchronize(time);
        if (terrain) {
            vehicle->Synchronize(time, driver_inputs, *terrain);
            terrain->Synchronize(time);
        } else {
            vehicle->Synchronize(time, driver_inputs);
        }
        if (vis)
            vis->Synchronize(time, driver_inputs);

        // Advance simulation for one timestep for all modules
        driver->Advance(time_step);
        vehicle->Advance(time_step);
        sys->DoStepDynamics(time_step);
        if (terrain)
            terrain->Advance(time_step);
        if (vis)
            vis->Advance(time_step);

        time += time_step;
    }
#endif

    return true;
}

// -----------------------------------------------------------------------------

bool RunFSI(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis) {
#ifdef CHRONO_FSI
    // Create the FSI YAML parser object
    parsers::ChParserFsiYAML parser(yaml_filename, !disable_verbose);

    // Create the FSI system and the underlying multibody and fluid systems
    parser.CreateFsiSystem();
    auto sysFSI = parser.GetFsiSystem();
    auto sysCFD = parser.GetFluidSystem();
    auto sysMBS = parser.GetMultibodySystem();
    ////auto sysCFD_type = parser.GetFluidSystemType();

    // Extract information from parsed YAML files
    const std::string& model_name = parser.GetName();
    double time_end = parser.GetEndtime();
    double time_step = parser.GetTimestep();

    bool output = parser.OutputEnabled() && !disable_output;
    bool render = parser.VisualizationEnabled() && !disable_vis;

    CameraVerticalDir camera_vertical = parser.GetCameraVerticalDir();
    const ChVector3d& camera_location = parser.GetCameraLocation();
    const ChVector3d& camera_target = parser.GetCameraTarget();

    // Create the run-time visualization system
    std::shared_ptr<ChVisualSystem> vis;
    #if defined(CHRONO_VSG)
    if (render) {
        auto visVSG = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
        visVSG->AttachSystem(sysMBS.get());
        visVSG->SetWindowTitle("YAML FSI model - " + model_name);
        visVSG->AddCamera(camera_location, camera_target);
        visVSG->SetWindowSize(1280, 800);
        visVSG->SetWindowPosition(100, 100);
        visVSG->SetBackgroundColor(ChColor(0.04f, 0.11f, 0.18f));
        visVSG->SetCameraVertical(camera_vertical);
        visVSG->SetCameraAngleDeg(40.0);
        visVSG->SetLightIntensity(1.0f);
        visVSG->SetLightDirection(-CH_PI_4, CH_PI_4);
        visVSG->EnableShadows(false);
        visVSG->SetAbsFrameScale(2.0);

        auto plugin = parser.GetCfdParser().GetVisualizationPlugin();
        if (plugin)
            visVSG->AttachPlugin(plugin);

        visVSG->Initialize();
        vis = visVSG;
    }
    #else
    render = false;
    #endif

    // Create output directory (if generating output or saving run-time visualization images)
    bool save_images = render && parser.WriteImages();
    if (output || save_images) {
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        out_dir = out_dir + "/" + model_name;
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return 1;
        }
        parser.SetOutputDir(out_dir);
    }

    // Simulation loop
    double time = 0;

    while (true) {
        if (time_end > 0 && time > time_end)
            break;

        if (render && !parser.Render(*vis, time))
            break;

        if (output)
            parser.Output(time);

        sysFSI->DoStepDynamics(time_step);
        time += time_step;
    }
#endif

    return 0;
}

// -----------------------------------------------------------------------------

bool RunWHEEL_RIG(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis) {
#ifdef CHRONO_VEHICLE
    // Create the YAML parser object
    parsers::ChParserWheelRigYAML parser(yaml_filename, !disable_verbose);

    // Create Chrono system and the wheel test rig.
    // Note that a rig model with a custom wheel assembly requires an application that registers a factory for it.
    auto sys = parser.CreateSystem();
    std::shared_ptr<vehicle::ChWheelTestRig> rig;
    try {
        rig = parser.CreateRig(*sys);
    } catch (const std::exception& e) {
        cerr << "Error: cannot create the wheel test rig (" << e.what() << ")." << endl;
        if (parser.IsCustomAssembly())
            cerr << "The rig model uses a custom wheel assembly, which run_chrono cannot create." << endl;
        return false;
    }

    double time_end = parser.GetEndtime();
    double step = parser.GetRigStep();
    bool real_time = parser.EnforceRealtime();
    bool render = parser.VisualizationEnabled() && !disable_vis;

    bool output = parser.OutputEnabled() && !disable_output;

    const ChVector3d& camera_offset = parser.GetCameraOffset();
    const ChVector3d& camera_target_offset = parser.GetCameraTargetOffset();

    // Create the run-time visualization (camera follows the wheel hub)
    #ifdef CHRONO_VSG
    std::shared_ptr<vsg3d::ChVisualSystemVSG> vis;
    if (render) {
        vis = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
        if (auto plugin = parser.GetVisualizationPlugin())
            vis->AttachPlugin(plugin);
        vis->AttachSystem(sys.get());
        vis->SetWindowTitle("Wheel test rig YAML - " + parser.GetName());
        vis->SetWindowSize(1280, 800);
        vis->SetWindowPosition(100, 100);
        vis->SetCameraVertical(CameraVerticalDir::Z);
        auto loc = rig->GetWheelPos();
        vis->AddCamera(loc + camera_offset, loc + camera_target_offset);
        vis->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
        vis->EnableShadows(parser.EnableShadows());
        vis->Initialize();
    }
    #else
    render = false;
    #endif

    // Create output directory, named after the simulation specification file (if generating output or saving run-time
    // visualization images)
    bool save_images = render && parser.WriteImages();
    if (output || save_images) {
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        out_dir = out_dir + "/" + std::filesystem::path(yaml_filename).stem().string();
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        parser.SetOutputDir(out_dir);
    }

    // Simulation loop
    ChRealtimeStepTimer rt_timer;
    double time = 0;

    while (time_end < 0 || time < time_end) {
    #ifdef CHRONO_VSG
        if (render) {
            auto loc = rig->GetWheelPos();
            vis->UpdateCamera(loc + camera_offset, loc + camera_target_offset);
            if (!parser.Render(*vis, time))
                break;
        }
    #endif

        rig->Advance(step);
        time = sys->GetChTime();

        if (output)
            parser.Output(time);

        if (parser.StopAtPatchEnd() && rig->PatchEndReached()) {
            cout << "\n  time : " << time << " - end of terrain patch reached" << endl;
            break;
        }

        if (real_time)
            rt_timer.Spin(step);
    }

    // Generate plots (if requested)
    if (output)
        parser.GeneratePlots();
#endif

    return true;
}

// -----------------------------------------------------------------------------

bool RunTIRE_STATIC_RIG(const std::string& yaml_filename, std::string& out_dir, bool disable_verbose, bool disable_output, bool& disable_vis) {
#ifdef CHRONO_VEHICLE
    // Create the YAML parser object
    parsers::ChParserTireStaticRigYAML parser(yaml_filename, !disable_verbose);

    // Create Chrono system and the static tire test rig
    auto sys = parser.CreateSystem();
    std::shared_ptr<vehicle::ChTireStaticTestRig> rig;
    try {
        rig = parser.CreateRig(*sys);
    } catch (const std::exception& e) {
        cerr << "Error: cannot create the static tire test rig (" << e.what() << ")." << endl;
        return false;
    }

    double time_end = parser.GetEndtime();
    double step = parser.GetTimestep();
    bool real_time = parser.EnforceRealtime();
    bool render = parser.VisualizationEnabled() && !disable_vis;

    bool output = parser.OutputEnabled() && !disable_output;

    // Create output directory (named after the simulation specification file)
    if (output) {
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        out_dir = out_dir + "/" + std::filesystem::path(yaml_filename).stem().string();
        if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
            std::cout << "Error creating directory " << out_dir << std::endl;
            return false;
        }
        parser.SetOutputDir(out_dir);
    }

    const ChVector3d& camera_offset = parser.GetCameraOffset();
    const ChVector3d& camera_target_offset = parser.GetCameraTargetOffset();

    // Create the run-time visualization (camera follows the wheel)
    #ifdef CHRONO_VSG
    std::shared_ptr<vsg3d::ChVisualSystemVSG> vis;
    if (render) {
        vis = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
        vis->AttachSystem(sys.get());
        vis->SetWindowTitle("Static tire test rig YAML - " + parser.GetName());
        vis->SetWindowSize(1280, 800);
        vis->SetWindowPosition(100, 100);
        vis->SetCameraVertical(CameraVerticalDir::Z);
        auto loc = rig->GetWheelPos();
        vis->AddCamera(loc + camera_offset, loc + camera_target_offset);
        vis->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
        vis->EnableShadows(parser.EnableShadows());
        vis->Initialize();
    }
    #else
    render = false;
    #endif

    // Simulation loop (until the end time or the end of the test)
    ChRealtimeStepTimer rt_timer;
    double time = 0;

    while (time_end < 0 || time < time_end) {
    #ifdef CHRONO_VSG
        if (render) {
            auto loc = rig->GetWheelPos();
            vis->UpdateCamera(loc + camera_offset, loc + camera_target_offset);
            if (!parser.Render(*vis, time))
                break;
        }
    #endif

        if (!rig->Advance(step)) {
            cout << "\n  time : " << time << " - test completed" << endl;
            break;
        }
        time = sys->GetChTime();

        if (output)
            parser.Output(time);

        if (real_time)
            rt_timer.Spin(step);
    }

    // Generate plots (if requested)
    if (output)
        parser.GeneratePlots();
#endif

    return true;
}
