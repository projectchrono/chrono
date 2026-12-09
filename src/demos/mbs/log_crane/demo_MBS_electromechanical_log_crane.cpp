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
// the actuators as segments). With --blender (if Chrono::Postprocess is
// enabled), the demo also exports the simulation for rendering in Blender, in a
// lab scene with a camera orbiting the crane.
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
#ifdef CHRONO_POSTPROCESS
    #include "chrono_postprocess/ChBlender.h"
#endif

#include "chrono_thirdparty/cxxopts/ChCLI.h"

#include "model/PatuCrane.h"

using namespace chrono;

// -----------------------------------------------------------------------------

ChVisualSystem::Type vis_type = ChVisualSystem::Type::VSG;

// -----------------------------------------------------------------------------

#ifdef CHRONO_POSTPROCESS
// Blender scene, appended to the exported assets script (after a line defining num_frames): a lab hall with a floor of
// polished granite tiles and ceiling lights, and a camera orbiting the crane once over the simulation.
const std::string blender_scene = R"(
import bpy

scene = bpy.context.scene
scene.render.fps = 30
scene.frame_start = 0
scene.frame_end = num_frames

# Remove the objects of an earlier import
for name in ["granite_floor", "lab_hall", "camera_target", "camera_pivot", "orbit_camera"] + ["lab_light_%d" % i for i in range(1, 10)]:
    if name in bpy.data.objects:
        bpy.data.objects.remove(bpy.data.objects[name], do_unlink=True)


def socket(sockets, name):
    # The enabled socket with the given name (a Mix node has one socket of each name per data type)
    return next(s for s in sockets if s.name == name and s.enabled)


# Granite: gray, dark and light grains with a fine texture, in polished tiles of 0.6 m with dark joints
mat = bpy.data.materials.new("granite")
mat.use_nodes = True
nodes = mat.node_tree.nodes
links = mat.node_tree.links
bsdf = nodes["Principled BSDF"]
coords = nodes.new("ShaderNodeTexCoord")

grains = nodes.new("ShaderNodeTexVoronoi")
grains.inputs["Scale"].default_value = 60.0
links.new(coords.outputs["Object"], grains.inputs["Vector"])
grain_value = nodes.new("ShaderNodeRGBToBW")
links.new(grains.outputs["Color"], grain_value.inputs["Color"])
palette = nodes.new("ShaderNodeValToRGB")
palette.color_ramp.interpolation = "CONSTANT"
elements = palette.color_ramp.elements
elements[0].position, elements[0].color = 0.0, (0.16, 0.16, 0.165, 1)
elements[1].position, elements[1].color = 0.45, (0.075, 0.075, 0.08, 1)
elements.new(0.75).color = (0.012, 0.012, 0.014, 1)
elements.new(0.9).color = (0.38, 0.37, 0.355, 1)
links.new(grain_value.outputs["Val"], palette.inputs["Fac"])

speckle = nodes.new("ShaderNodeTexNoise")
speckle.inputs["Scale"].default_value = 150.0
links.new(coords.outputs["Object"], speckle.inputs["Vector"])
speckled = nodes.new("ShaderNodeMix")
speckled.data_type = "RGBA"
speckled.blend_type = "MULTIPLY"
socket(speckled.inputs, "Factor").default_value = 0.15
links.new(palette.outputs["Color"], socket(speckled.inputs, "A"))
links.new(speckle.outputs["Color"], socket(speckled.inputs, "B"))

tiles = nodes.new("ShaderNodeTexBrick")
tiles.offset = 0.0
tiles.squash = 1.0
tiles.inputs["Scale"].default_value = 1.0
tiles.inputs["Brick Width"].default_value = 0.6
tiles.inputs["Row Height"].default_value = 0.6
tiles.inputs["Mortar Size"].default_value = 0.004
tiles.inputs["Color1"].default_value = (0.85, 0.85, 0.85, 1)
tiles.inputs["Color2"].default_value = (1.0, 1.0, 1.0, 1)
tiles.inputs["Mortar"].default_value = (0.03, 0.03, 0.03, 1)
links.new(coords.outputs["Object"], tiles.inputs["Vector"])
tiled = nodes.new("ShaderNodeMix")
tiled.data_type = "RGBA"
tiled.blend_type = "MULTIPLY"
socket(tiled.inputs, "Factor").default_value = 1.0
links.new(socket(speckled.outputs, "Result"), socket(tiled.inputs, "A"))
links.new(tiles.outputs["Color"], socket(tiled.inputs, "B"))
links.new(socket(tiled.outputs, "Result"), bsdf.inputs["Base Color"])

roughness = nodes.new("ShaderNodeMath")
roughness.operation = "MULTIPLY_ADD"
links.new(tiles.outputs["Fac"], roughness.inputs[0])
roughness.inputs[1].default_value = 0.5
roughness.inputs[2].default_value = 0.12
links.new(roughness.outputs["Value"], bsdf.inputs["Roughness"])

joints = nodes.new("ShaderNodeBump")
joints.invert = True
joints.inputs["Strength"].default_value = 0.4
joints.inputs["Distance"].default_value = 0.002
links.new(tiles.outputs["Fac"], joints.inputs["Height"])
links.new(joints.outputs["Normal"], bsdf.inputs["Normal"])

# Lab hall of 24 x 24 m, 7 m high, centered on the crane: granite floor, light gray walls with a darker lower band, and
# rows of ceiling lights
x0, x1, y0, y1, height = -12.0, 12.0, -10.6, 13.4, 7.0
mesh = bpy.data.meshes.new("granite_floor")
mesh.from_pydata([(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)], [], [(0, 1, 2, 3)])
mesh.materials.append(mat)
floor = bpy.data.objects.new("granite_floor", mesh)
scene.collection.objects.link(floor)

wall = bpy.data.materials.new("lab_wall")
wall.use_nodes = True
wall_nodes = wall.node_tree.nodes
wall_links = wall.node_tree.links
wall_coords = wall_nodes.new("ShaderNodeTexCoord")
wall_xyz = wall_nodes.new("ShaderNodeSeparateXYZ")
wall_links.new(wall_coords.outputs["Object"], wall_xyz.inputs["Vector"])
band = wall_nodes.new("ShaderNodeMath")
band.operation = "LESS_THAN"
band.inputs[1].default_value = 1.2
wall_links.new(wall_xyz.outputs["Z"], band.inputs[0])
wall_color = wall_nodes.new("ShaderNodeMix")
wall_color.data_type = "RGBA"
socket(wall_color.inputs, "A").default_value = (0.42, 0.43, 0.42, 1)
socket(wall_color.inputs, "B").default_value = (0.08, 0.10, 0.10, 1)
wall_links.new(band.outputs["Value"], socket(wall_color.inputs, "Factor"))
wall_bsdf = wall_nodes["Principled BSDF"]
wall_links.new(socket(wall_color.outputs, "Result"), wall_bsdf.inputs["Base Color"])
wall_bsdf.inputs["Roughness"].default_value = 0.85
corners = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0), (x0, y0, height), (x1, y0, height), (x1, y1, height),
           (x0, y1, height)]
mesh = bpy.data.meshes.new("lab_hall")
mesh.from_pydata(corners, [], [(0, 4, 5, 1), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0), (4, 7, 6, 5)])
mesh.materials.append(wall)
hall = bpy.data.objects.new("lab_hall", mesh)
scene.collection.objects.link(hall)

for i, (x, y) in enumerate([(x, y) for x in (-4.5, 0.0, 4.5) for y in (-2.5, 1.4, 5.3)]):
    light = bpy.data.lights.new("lab_light_%d" % (i + 1), type="AREA")
    light.shape = "RECTANGLE"
    light.size = 0.8
    light.size_y = 3.0
    light.energy = 250.0
    lamp = bpy.data.objects.new("lab_light_%d" % (i + 1), light)
    lamp.location = (x, y, height - 0.1)
    scene.collection.objects.link(lamp)

# Camera orbiting the crane once over the simulation, starting from the side (+X)
target = bpy.data.objects.new("camera_target", None)
target.location = (0.0, 1.4, 1.6)
scene.collection.objects.link(target)
pivot = bpy.data.objects.new("camera_pivot", None)
pivot.location = (0.0, 1.4, 0.0)
scene.collection.objects.link(pivot)
lens = bpy.data.cameras.new("orbit_camera")
lens.lens = 28.0
camera = bpy.data.objects.new("orbit_camera", lens)
camera.parent = pivot
camera.location = (6.5, 0.0, 2.2)
scene.collection.objects.link(camera)
track = camera.constraints.new("TRACK_TO")
track.target = target
track.track_axis = "TRACK_NEGATIVE_Z"
track.up_axis = "UP_Y"
orbit = pivot.driver_add("rotation_euler", 2).driver
orbit.expression = "2 * pi * frame / %d" % max(num_frames, 1)
scene.camera = camera
)";
#endif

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
#ifdef CHRONO_POSTPROCESS
    cli.AddOption<bool>("Output", "blender", "Export the simulation for rendering in Blender");
#endif
    if (!cli.Parse(argc, argv)) {
        cli.Help();
        return 1;
    }
    step_size = cli.GetAsType<double>("step_size");
    t_end = cli.GetAsType<double>("t_end");
    bool render = !cli.GetAsType<bool>("no_vis");
    auto crane_vis = cli.GetAsType<bool>("primitives") ? PatuCrane::VisualizationType::PRIMITIVES : PatuCrane::VisualizationType::MESH;
#ifdef CHRONO_POSTPROCESS
    bool blender_output = cli.GetAsType<bool>("blender");
    double blender_fps = 30;
#endif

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

#ifdef CHRONO_POSTPROCESS
    // Blender postprocessing: one state file per frame, for the Chrono import add-on, with the lab scene and the
    // orbiting camera of blender_scene
    std::unique_ptr<postprocess::ChBlender> blender;
    if (blender_output) {
        blender = chrono_types::make_unique<postprocess::ChBlender>(&sys);
        blender->SetBasePath(out_dir + "/BLENDER");
        blender->SetBlenderUp_is_ChronoZ();
        blender->SetPictureSize(1920, 1080);
        int num_frames = (int)std::round(t_end * blender_fps);
        blender->SetCustomBlenderCommandsScript("num_frames = " + std::to_string(num_frames) + "\n" + blender_scene);
        blender->AddAll();
        blender->ExportScript();
        blender->ExportData();
    }
    int blender_frame = 1;
#endif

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

#ifdef CHRONO_POSTPROCESS
        if (blender && t >= blender_frame / blender_fps - step_size / 2) {
            blender->ExportData();
            blender_frame++;
        }
#endif
    }
    timer.stop();

    std::cout << "Simulated time: " << t << "  RTF: " << timer() / t << std::endl;
    std::cout << "Newton iterations per step: " << double(integrator->GetNumIterations()) / num_steps << std::endl;
    std::cout << "Final boom angles (initial: 60 and 280 degrees): " << crane.GetLiftBoomAngle() * CH_RAD_TO_DEG << ", " << crane.GetTiltBoomAngle() * CH_RAD_TO_DEG << std::endl;
    std::cout << "Peak mechanical powers: lift " << max_power_lift << ", tilt " << max_power_tilt << std::endl;

    std::string out_file = out_dir + "/log_crane.out";
    csv.WriteToFile(out_file);

#ifdef CHRONO_POSTPROCESS
    if (blender)
        std::cout << "Blender files: " << out_dir << "/BLENDER (import exported.assets.py with the Chrono import add-on)" << std::endl;
#endif

    return 0;
}
