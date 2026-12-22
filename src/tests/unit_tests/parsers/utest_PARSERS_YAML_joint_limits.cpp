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
// Authors: Patrick Roncagliolo
// =============================================================================
//
// Test the motion limits of joints specified in a YAML MBS model.
//
// =============================================================================

#include <cmath>
#include <string>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_parsers/yaml/ChParserMbsYAML.h"

using namespace chrono;
using namespace chrono::parsers;

// Body with unit mass and, by default, COM at (0.5, 0, 0), connected to ground through a joint at the origin.
// The angles are in degrees, unless specified otherwise.
std::string Model(const std::string& type,
                  const std::string& axis,
                  const std::string& options,
                  const std::string& body1 = "part",
                  const std::string& body2 = "ground",
                  bool degrees = true,
                  const std::string& com = "[0.5, 0, 0]") {
    return "model:\n"
           "  angle_degrees: " +
           std::string(degrees ? "true" : "false") +
           "\n"
           "  bodies:\n"
           "    - {name: ground, location: [0, 0, 0], fixed: true}\n"
           "    - {name: part, location: [0, 0, 0], mass: 1, com: {location: " +
           com +
           "}, inertia: {moments: [0.1, 0.1, 0.1]}}\n"
           "  joints:\n"
           "    - {name: joint, type: " +
           type + ", body1: " + body1 + ", body2: " + body2 + ", location: [0, 0, 0], axis: " + axis + options + "}\n";
}

// Simulate the model until the part is at rest at a joint limit and return the final frame of the part.
ChFramed Simulate(const std::string& model, const ChVector3d& gravity) {
    ChParserMbsYAML parser;
    parser.LoadModelData(YAML::Load(model));

    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(gravity);
    parser.Populate(sys);
    while (sys.GetChTime() < 3)
        sys.DoStepDynamics(1e-3);

    return parser.FindBodyByName("part")->GetFrameRefToAbs();
}

double SliderPosition(const std::string& model, double gravity) {
    return Simulate(model, ChVector3d(0, 0, gravity)).GetPos().z();
}

// With the revolute axis along +Y and the COM along +X, gravity in the negative Z direction increases the angle.
double HingeAngle(const std::string& model, double gravity) {
    return Simulate(model, ChVector3d(0, 0, gravity)).GetRot().GetRotVec().y() * CH_RAD_TO_DEG;
}

const std::string axis_X = "[1, 0, 0]";
const std::string axis_Y = "[0, 1, 0]";
const std::string axis_Z = "[0, 0, 1]";

TEST(ChParserMbsYAML, prismatic_limits) {
    auto model = Model("PRISMATIC", axis_Z, ", limits: {min: -0.1, max: 0.3}");
    EXPECT_NEAR(SliderPosition(model, -9.81), -0.1, 1e-3);
    EXPECT_NEAR(SliderPosition(model, +9.81), 0.3, 1e-3);
}

TEST(ChParserMbsYAML, revolute_limits) {
    auto model = Model("REVOLUTE", axis_Y, ", limits: {min: -20, max: 50}");
    EXPECT_NEAR(HingeAngle(model, -9.81), 50, 0.1);
    EXPECT_NEAR(HingeAngle(model, +9.81), -20, 0.1);
}

TEST(ChParserMbsYAML, revolute_limits_radians) {
    auto model = Model("REVOLUTE", axis_Y, ", limits: {min: -0.2, max: 0.5}", "part", "ground", false);
    EXPECT_NEAR(HingeAngle(model, -9.81), 0.5 * CH_RAD_TO_DEG, 0.1);
    EXPECT_NEAR(HingeAngle(model, +9.81), -0.2 * CH_RAD_TO_DEG, 0.1);
}

// The limits apply to the motion of body1 relative to body2
TEST(ChParserMbsYAML, body_order) {
    EXPECT_NEAR(SliderPosition(Model("PRISMATIC", axis_Z, ", limits: {min: -0.1, max: 0.3}", "ground", "part"), -9.81), -0.3, 1e-3);
    EXPECT_NEAR(HingeAngle(Model("REVOLUTE", axis_Y, ", limits: {min: -20, max: 50}", "ground", "part"), -9.81), 20, 0.1);
}

// At rest, the spring of the cushion balances gravity
TEST(ChParserMbsYAML, cushion) {
    auto slider =
        Model("PRISMATIC", axis_Z, ", limits: {min: {value: -0.1, cushion: 0.05, stiffness: 1000, damping: 50}, max: {value: 0.3, cushion: 0.05, stiffness: 1000, damping: 50}}");
    EXPECT_NEAR(SliderPosition(slider, -9.81), -0.05 - 9.81 / 1000, 1e-4);
    EXPECT_NEAR(SliderPosition(slider, +9.81), 0.25 + 9.81 / 1000, 1e-4);

    // The cushion angle is in degrees, the stiffness is per radian
    double stiffness = 500;
    auto hinge = Model("REVOLUTE", axis_Y, ", limits: {min: -20, max: {value: 50, cushion: 10, stiffness: 500, damping: 20}}");
    double angle = HingeAngle(hinge, -9.81);
    EXPECT_GT(angle, 40);
    EXPECT_LT(angle, 50);
    EXPECT_NEAR(stiffness * (angle - 40) * CH_DEG_TO_RAD, 9.81 * 0.5 * std::cos(angle * CH_DEG_TO_RAD), 1e-2);
}

// Without a limit at one end, the motion in that direction is free
TEST(ChParserMbsYAML, one_sided_limits) {
    auto model = Model("PRISMATIC", axis_Z, ", limits: {max: 0.3}");
    EXPECT_NEAR(SliderPosition(model, +9.81), 0.3, 1e-3);
    EXPECT_NEAR(SliderPosition(model, -9.81), -0.5 * 9.81 * 9, 0.1);

    EXPECT_NEAR(SliderPosition(Model("PRISMATIC", axis_Z, ", limits: {min: 0}"), -9.81), 0, 1e-3);
}

// Gravity along -Z moves the part along the joint axis, gravity along +Y or -Y turns it about the axis
TEST(ChParserMbsYAML, cylindrical_limits) {
    auto model = Model("CYLINDRICAL", axis_Z, ", limits: {translation: {min: -0.2, max: 0.4}, rotation: {min: -30, max: 40}}");

    auto frame = Simulate(model, ChVector3d(0, 5, -9.81));
    EXPECT_NEAR(frame.GetPos().z(), -0.2, 1e-3);
    EXPECT_NEAR(frame.GetRot().GetRotVec().z() * CH_RAD_TO_DEG, 40, 0.1);

    frame = Simulate(model, ChVector3d(0, -5, 9.81));
    EXPECT_NEAR(frame.GetPos().z(), 0.4, 1e-3);
    EXPECT_NEAR(frame.GetRot().GetRotVec().z() * CH_RAD_TO_DEG, -30, 0.1);
}

// The COM is at the joint location, so that the part does not rotate
TEST(ChParserMbsYAML, point_line_limits) {
    auto model = Model("POINT_LINE", axis_X, ", limits: {min: -0.1, max: 0.25}", "part", "ground", true, "[0, 0, 0]");
    EXPECT_NEAR(Simulate(model, ChVector3d(9.81, 0, 0)).GetPos().x(), 0.25, 1e-3);
    EXPECT_NEAR(Simulate(model, ChVector3d(-9.81, 0, 0)).GetPos().x(), -0.1, 1e-3);
}

TEST(ChParserMbsYAML, point_plane_limits) {
    auto model = Model("POINT_PLANE", axis_Z, ", limits: {x: {min: -0.1, max: 0.2}, y: {min: -0.3, max: 0.4}}", "part", "ground", true, "[0, 0, 0]");

    auto pos = Simulate(model, ChVector3d(9.81, -9.81, -9.81)).GetPos();
    EXPECT_NEAR(pos.x(), 0.2, 1e-3);
    EXPECT_NEAR(pos.y(), -0.3, 1e-3);
    EXPECT_NEAR(pos.z(), 0, 1e-3);

    pos = Simulate(model, ChVector3d(-9.81, 9.81, -9.81)).GetPos();
    EXPECT_NEAR(pos.x(), -0.1, 1e-3);
    EXPECT_NEAR(pos.y(), 0.4, 1e-3);
}

// The part falls from the horizontal until the compliant cone limit balances gravity
TEST(ChParserMbsYAML, spherical_limits) {
    auto cone_angle = [](const std::string& model) { return std::acos(Simulate(model, ChVector3d(0, 0, -9.81)).GetRotMat().GetAxisX().x()) * CH_RAD_TO_DEG; };
    auto gravity_torque = [](double angle) { return 9.81 * 0.5 * std::cos(angle * CH_DEG_TO_RAD); };

    // Equilibrium in the compliant zone
    double angle = cone_angle(Model("SPHERICAL", axis_X, ", limits: {max: {value: 40, cushion: 10, stiffness: 100, damping: 20}}"));
    EXPECT_GT(angle, 30);
    EXPECT_LT(angle, 40);
    EXPECT_NEAR(100 * (angle - 30) * CH_DEG_TO_RAD, gravity_torque(angle), 1e-2);

    // The torque keeps increasing past the limit value
    angle = cone_angle(Model("SPHERICAL", axis_X, ", limits: {max: {value: 40, cushion: 10, stiffness: 10, damping: 2}}"));
    EXPECT_GT(angle, 40);
    EXPECT_NEAR(10 * (angle - 30) * CH_DEG_TO_RAD, gravity_torque(angle), 1e-2);
}

TEST(ChParserMbsYAML, no_limits) {
    EXPECT_NEAR(SliderPosition(Model("PRISMATIC", axis_Z, ""), -9.81), -0.5 * 9.81 * 9, 0.1);
}

TEST(ChParserMbsYAML, invalid_limits) {
    auto load = [](const std::string& type, const std::string& options) {
        ChParserMbsYAML parser;
        parser.LoadModelData(YAML::Load(Model(type, axis_Z, options)));
    };

    EXPECT_NO_THROW(load("REVOLUTE", ", limits: {min: -180, max: 180}"));

    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: 0.3, max: -0.1}"));
    EXPECT_ANY_THROW(load("REVOLUTE", ", limits: {min: -190, max: 20}"));
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: -1, max: {value: 1, cushion: 2.5, stiffness: 10}}"));
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: -1, max: {value: 1, stiffness: 10}}"));
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: -1, max: {value: 1, cushion: 0, stiffness: 10}}"));
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: -1, max: {value: 1, cushion: 0.1, stiffness: -10}}"));
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: -1, max: {value: 1, cushion: 0.1, stiffness: 10, damping: -1}}"));

    // The range must include the initial configuration
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: 0.1, max: 1}"));
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {max: -0.1}"));

    // Properties that do not match the joint type
    EXPECT_ANY_THROW(load("PRISMATIC", ", limits: {min: -1, max: 1, cushion: 0.1, stiffness: 10}"));
    EXPECT_ANY_THROW(load("CYLINDRICAL", ", limits: {min: -1, max: 1}"));
    EXPECT_ANY_THROW(load("POINT_PLANE", ", limits: {z: {min: -1, max: 1}}"));
    EXPECT_ANY_THROW(load("SPHERICAL", ", limits: {min: -10}"));

    // A spherical joint can only have a compliant limit
    EXPECT_ANY_THROW(load("SPHERICAL", ", limits: {max: 40}"));

    // Joints without support for limits
    EXPECT_ANY_THROW(load("LOCK", ", limits: {min: -1, max: 1}"));
    EXPECT_ANY_THROW(load("UNIVERSAL", ", axis1: [1, 0, 0], axis2: [0, 1, 0], limits: {min: -1, max: 1}"));
    EXPECT_ANY_THROW(load("REVOLUTE",
                          ", limits: {min: -1, max: 1}, "
                          "bushing_data: {stiffness_linear: 1, damping_linear: 1, stiffness_rotational: 1, damping_rotational: 1}"));
}
