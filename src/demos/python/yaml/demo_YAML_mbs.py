# =============================================================================
# PROJECT CHRONO - http:#projectchrono.org
#
# Copyright (c) 2025 projectchrono.org
# All right reserved.
#
# Use of this source code is governed by a BSD-style license that can be found
# in the LICENSE file at the top level of the distribution and at
# http:#projectchrono.org/license-chrono.txt.
#
# =============================================================================
# Authors: Radu Serban
# =============================================================================
#
# Demo for using the Chrono YAML parser in python
#
# =============================================================================

import argparse
import os
import pychrono as chrono
import pychrono.parsers as parsers
import pychrono.vsg3d as vsg

# -----------------------------------------------------------------------------

# Create a second instance of the model
second_instance = False

# -----------------------------------------------------------------------------

def main(yaml_filename):
    print("YAML specification file: " + yaml_filename)

    # Create the YAML parser object, load the YAML file, then create a Chrono system and populate it
    parser = parsers.ChParserMbsYAML(yaml_filename, True)
    sys = parser.CreateSystem()
    if second_instance:
        parser.Populate(sys, chrono.ChFramed(chrono.ChVector3d(0, -1, 0), chrono.QUNIT), "m1_")
        parser.Populate(sys, chrono.ChFramed(chrono.ChVector3d(0, +1, 0), chrono.QUNIT), "m2_")
    else:
        parser.Populate(sys)

    # Extract information from the parsed YAML files
    model_name = parser.GetName()
    time_end = parser.GetEndtime()
    time_step = parser.GetTimestep()

    output = parser.OutputEnabled()
    render = parser.VisualizationEnabled()

    camera_vertical = parser.GetCameraVerticalDir()
    camera_location = parser.GetCameraLocation()
    camera_target = parser.GetCameraTarget()
    enable_shadows = parser.EnableShadows()

    # Create the run-time visualization system
    vis = None
    if render:
        vis = vsg.ChVisualSystemVSG()
        vis.AttachSystem(sys)
        vis.SetWindowTitle("YAML model - " + model_name)
        vis.AddCamera(camera_location, camera_target)
        vis.SetWindowSize(1280, 800)
        vis.SetWindowPosition(100, 100)
        vis.SetCameraVertical(camera_vertical)
        vis.SetCameraAngleDeg(40.0)
        vis.SetLightIntensity(1.0)
        vis.SetLightDirection(-chrono.CH_PI_4, chrono.CH_PI_4)
        vis.EnableShadows(enable_shadows)
        vis.ToggleAbsFrameVisibility()
        vis.SetAbsFrameScale(2.0)
        vis.Initialize()

    # Create output directory (if generating output or saving run-time visualization images)
    save_images = render and parser.WriteImages()
    if output or save_images:
        out_dir = os.path.join(chrono.GetChronoOutputPath() + "YAML_MBS", model_name)
        os.makedirs(out_dir, exist_ok=True)
        parser.SetOutputDir(out_dir)

    # Simulation loop
    time = 0
    while True:
        if time_end > 0 and time > time_end:
            break

        if render and not parser.Render(vis, time):
            break

        if output:
            parser.Output(time)

        # Advance multibody system dynamics
        parser.DoStepDynamics()

        time += time_step

# =============================================================================

# Set output root directory
chrono.SetChronoOutputPath("../DEMO_OUTPUT/")

# Get the YAML simulation specification file from the command line (default: slider-crank model)
cli = argparse.ArgumentParser(description="Simulate an MBS model specified through YAML files")
cli.add_argument("-s", "--simulation_file", default=chrono.GetChronoDataFile("yaml/mbs/mbs.yaml"),
                 help="MBS simulation specification YAML file")
args = cli.parse_args()

main(args.simulation_file)
