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
// Run-time display of floating frame of reference bodies with the VSG plugin ChFfrfVisualizationVSG.
// Two reduced bodies slew a quarter turn about the vertical axis, then vibrate: a steel arm of tetrahedra, clamped at
// its root face to a driven hub, and the 8 m boom of Euler beams of demo_FEA_ffrf_boom, driven at its root node.
// The "Flexible bodies" panel selects the quantity shown in colors and sets the deformation scale. At the start, the
// colors show the von Mises stress, which only the tetrahedra have; "Beam bending moment z" colors the boom.
// All quantities are in SI units, angles in radians.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

#include "chrono/ChVersion.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

#include "chrono_vsg/ChVisualSystemVSG.h"
#include "chrono_vsg/plugins/ChFfrfVisualizationVSG.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vsg3d;

// Steel arm along x from the origin, 2 m long, 0.12 m wide and 0.08 m high: 20 x 3 x 2 boxes, each split into six
// tetrahedra around its diagonal. The nodes of the root face are the boundary nodes.
ChFfrfReductionResult ReduceArm() {
    const int nx = 20, ny = 3, nz = 2;
    const double length = 2, width = 0.12, height = 0.08;

    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(2e11);
    material->SetPoissonRatio(0.3);
    material->SetDensity(7800);

    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> root;
    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j <= ny; ++j)
            for (int k = 0; k <= nz; ++k) {
                ChVector3d pos(length * i / nx, width * (double(j) / ny - 0.5), height * (double(k) / nz - 0.5));
                auto node = chrono_types::make_shared<ChNodeFEAxyz>(pos);
                nodes.push_back(node);
                mesh->AddNode(node);
                if (i == 0)
                    root.push_back(node);
            }

    // The six tetrahedra of a box join its corners 0 and 7 along the six paths over its edges
    // (bit 0 of a corner index is the x direction, bits 1 and 2 are y and z)
    const int paths[6][2] = {{1, 3}, {1, 5}, {2, 3}, {2, 6}, {4, 5}, {4, 6}};
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k) {
                std::shared_ptr<ChNodeFEAxyz> corner[8];
                for (int c = 0; c < 8; ++c)
                    corner[c] = nodes[((i + (c & 1)) * (ny + 1) + j + ((c >> 1) & 1)) * (nz + 1) + k + ((c >> 2) & 1)];
                for (const auto& p : paths) {
                    auto n0 = corner[0];
                    auto n1 = corner[p[0]];
                    auto n2 = corner[p[1]];
                    auto n3 = corner[7];
                    // Positive volume
                    if (Vdot(Vcross(n1->GetPos() - n0->GetPos(), n2->GetPos() - n0->GetPos()), n3->GetPos() - n0->GetPos()) < 0)
                        std::swap(n1, n2);
                    auto element = chrono_types::make_shared<ChElementTetraCorot_4>();
                    element->SetNodes(n0, n1, n2, n3);
                    element->SetMaterial(material);
                    mesh->AddElement(element);
                }
            }

    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    return ChFfrfReduction::Build(*mesh, root, 12, false);
}

// The boom of demo_FEA_ffrf_boom (Wu and Haug slewing-beam properties): 8 m long along x, 24 Euler elements, drawn as
// a tube of radius 0.04 m. Its two end nodes are the boundary nodes, with their rotations.
ChFfrfReductionResult ReduceBoom() {
    ChSystemNSC source;
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto section = chrono_types::make_shared<ChBeamSectionRayleighAdvancedGeneric>();
    section->SetAxialRigidity(5.03e6);
    section->SetBendingRigidityY(566);
    section->SetBendingRigidityZ(566);
    section->SetTorsionRigidityX(435.38461538461536);
    section->SetMassPerUnitLength(0.201);
    section->SetInertiasPerUnitLength(2.27e-5, 2.27e-5, 0);
    section->SetArtificialJyyJzzFactor(0);
    section->SetRayleighDamping(0);
    section->SetDrawCircularRadius(0.04);

    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    for (int i = 0; i <= 24; ++i) {
        auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(i / 3.0, 0, 0)));
        node->SetMass(0);
        node->GetInertia().setZero();
        nodes.push_back(node);
        mesh->AddNode(node);
        if (i > 0) {
            auto element = chrono_types::make_shared<ChElementBeamEuler>();
            element->SetNodes(nodes[i - 1], node);
            element->SetSection(section);
            mesh->AddElement(element);
        }
    }

    source.Add(mesh);
    source.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    source.Setup();
    return ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(), nodes.back()}, 8, false);
}

// Slew through the given angle in the given time, with zero rate and acceleration at both ends
class Slew : public ChFunction {
  public:
    Slew(double duration, double angle) : m_duration(duration), m_angle(angle) {}
    virtual Slew* Clone() const override { return new Slew(*this); }
    virtual double GetVal(double t) const override {
        double u = std::clamp(t / m_duration, 0.0, 1.0);
        return m_angle * (u - std::sin(CH_2PI * u) / CH_2PI);
    }
    virtual double GetDer(double t) const override { return t <= 0 || t >= m_duration ? 0 : m_angle / m_duration * (1 - std::cos(CH_2PI * t / m_duration)); }
    virtual double GetDer2(double t) const override { return t <= 0 || t >= m_duration ? 0 : m_angle * CH_2PI / (m_duration * m_duration) * std::sin(CH_2PI * t / m_duration); }

  private:
    double m_duration;
    double m_angle;
};

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    // Reduce the two components, with 2% damping of their elastic modes
    auto arm = ReduceArm();
    auto boom = ReduceBoom();
    ChFfrfReduction::SetModalDamping(arm.model, 0.02);
    ChFfrfReduction::SetModalDamping(boom.model, 0.02);

    // The system, without gravity
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::HHT);
    auto hht = std::static_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetAlpha(-0.1);
    hht->SetStepControl(false);

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    // The arm, clamped at its root face to a hub that slews a quarter turn about the vertical axis in 0.6 s
    auto hub = chrono_types::make_shared<ChBody>();
    hub->SetMass(10);
    hub->SetInertiaXX(ChVector3d(1, 1, 1));
    sys.AddBody(hub);
    auto hub_motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    hub_motor->Initialize(hub, ground, ChFrame<>());
    hub_motor->SetAngleFunction(chrono_types::make_shared<Slew>(0.6, CH_PI_2));
    sys.AddLink(hub_motor);

    auto arm_body = chrono_types::make_shared<ChFfrfBody>(arm.model);
    sys.Add(arm_body);
    arm_body->Initialize(ChFrame<>(arm.reference_center, QUNIT));
    for (const auto& node : arm_body->GetBoundaryNodesXYZ()) {
        auto link = chrono_types::make_shared<ChLinkNodeFrame>();
        link->Initialize(node, hub);
        sys.Add(link);
    }

    // The boom, its root node 2 m from the hub axis and 0.5 m higher, slewing a quarter turn the other way in 3 s
    auto boom_body = chrono_types::make_shared<ChFfrfBody>(boom.model);
    sys.Add(boom_body);
    boom_body->Initialize(ChFrame<>(boom.reference_center + ChVector3d(0, -2, 0.5), QUNIT));
    auto root = boom_body->GetBoundaryNodesXYZrot().front();
    auto boom_motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    boom_motor->Initialize(root, ground, ChFrame<>(root->GetPos()));
    boom_motor->SetAngleFunction(chrono_types::make_shared<Slew>(3.0, -CH_PI_2));
    sys.AddLink(boom_motor);

    // Consistent initial accelerations and reactions
    sys.ComputeCollisions();
    if (sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION) != AssemblyAnalysis::ExitFlag::SUCCESS) {
        std::cerr << "Initial assembly failed" << std::endl;
        return 1;
    }

    // The plugin draws the reduced bodies from the data of their reductions
    auto ffrf_vis = chrono_types::make_shared<ChFfrfVisualizationVSG>();
    ffrf_vis->AddBody(arm_body, arm);
    ffrf_vis->AddBody(boom_body, boom);
    ffrf_vis->SetDataType(ChFfrfVisualizationVSG::DataType::ELEM_STRESS_VONMISES);

    auto vis = chrono_types::make_shared<ChVisualSystemVSG>();
    vis->AttachSystem(&sys);
    vis->AttachPlugin(ffrf_vis);
    vis->SetWindowTitle("Floating frame of reference bodies");
    vis->SetWindowSize(1280, 800);
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->AddCamera(ChVector3d(-7, 5, 7), ChVector3d(2, -4, 0));
    vis->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
    vis->Initialize();

    // Ten steps of 1 ms for each rendered frame
    while (vis->Run()) {
        vis->BeginScene();
        vis->Render();
        vis->EndScene();
        for (int i = 0; i < 10; ++i)
            sys.DoStepDynamics(1e-3);
    }

    return 0;
}
