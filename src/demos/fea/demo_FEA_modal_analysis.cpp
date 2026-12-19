// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================
//
// Show how to do a modal analysis of an assembly (eigenvalues and eigenvectors of
// an assembly, which can also contain constraints) and display its mode shapes.
// Five examples are built side by side, each in its own assembly: a cantilever on
// a fixed base and on a free base, and an L-shaped beam with its root fixed, with
// both ends free, and with both ends fixed. Keys 1 to 5 select the example whose
// modes are displayed.
//
// =============================================================================

#include <cmath>
#include <cstring>
#include <iomanip>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChModalAnalysisDamped.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/assets/ChVisualSystem.h"

#ifdef CHRONO_PARDISO_MKL
    #include "chrono_pardisomkl/ChSolverPardisoMKL.h"
#endif

#ifdef CHRONO_IRRLICHT
    #include "chrono_irrlicht/ChModalVisualSystemIrrlicht.h"
#endif

#ifdef CHRONO_VSG
    #include "chrono_vsg/plugins/ChModalVisualizationVSG.h"
#endif

using namespace chrono;
using namespace chrono::fea;

// -----------------------------------------------------------------------------

// Run-time visualization system (IRRLICHT or VSG)
ChVisualSystem::Type vis_type = ChVisualSystem::Type::VSG;

double beam_Young = 100.e6;
double beam_density = 1000;
double beam_wz = 0.3;
double beam_wy = 0.05;
double beam_L = 6;

int num_modes = 20;
bool USE_GRAVITY = true;

// Distance between the examples, along the Z axis
double spacing = 3;

const int num_examples = 5;
const char* example_names[num_examples] = {"1: fixed cantilever", "2: free-free cantilever", "3: L-beam, root fixed", "4: L-beam, free-free", "5: L-beam, fixed-fixed"};

// Example whose modes are displayed (0-based index)
int current_example = 0;

// -----------------------------------------------------------------------------

std::shared_ptr<ChBeamSectionEulerAdvanced> CreateSection() {
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();

    section->SetDensity(beam_density);
    section->SetYoungModulus(beam_Young);
    section->SetShearModulusFromPoisson(0.31);
    section->SetRayleighDampingBeta(0.00001);
    section->SetRayleighDampingAlpha(0.001);
    section->SetAsRectangularSection(beam_wy, beam_wz);

    return section;
}

void AddVisualization(std::shared_ptr<ChMesh> mesh) {
    auto visualizebeamA = chrono_types::make_shared<ChVisualShapeFEA>();
    visualizebeamA->SetFEMdataType(ChVisualShapeFEA::DataType::ELEM_BEAM_TX);
    visualizebeamA->SetColormapRange(-0.001, 1200);
    visualizebeamA->SetSmoothFaces(true);
    visualizebeamA->SetWireframe(false);
    mesh->AddVisualShapeFEA(visualizebeamA);

    auto visualizebeamC = chrono_types::make_shared<ChVisualShapeFEA>();
    visualizebeamC->SetFEMglyphType(ChVisualShapeFEA::GlyphType::NODE_CSYS);
    visualizebeamC->SetFEMdataType(ChVisualShapeFEA::DataType::NONE);
    visualizebeamC->SetSymbolsThickness(0.2);
    visualizebeamC->SetSymbolsScale(0.1);
    visualizebeamC->SetZbufferHide(false);
    mesh->AddVisualShapeFEA(visualizebeamC);
}

// A cantilever constrained to a body (a large box acting as a base).
void MakeCantilever(std::shared_ptr<ChAssembly> assembly, const ChVector3d& offset, bool base_fixed) {
    // BODY: the base
    auto my_body_A = chrono_types::make_shared<ChBodyEasyBox>(1, 2, 2, 200);
    my_body_A->SetFixed(base_fixed);
    my_body_A->SetPos(offset + ChVector3d(-0.5, 0, 0));
    assembly->Add(my_body_A);

    // Create a FEM mesh, that is a container for groups of elements and their referenced nodes.
    auto mesh = chrono_types::make_shared<ChMesh>();
    assembly->Add(mesh);

    mesh->SetAutomaticGravity(USE_GRAVITY);

    // BEAMS: a sequence of nodes and ChElementBeamEuler elements
    ChBuilderBeamEuler builder;

    builder.BuildBeam(mesh,                               // the mesh where to put the created nodes and elements
                      CreateSection(),                    // the ChBeamSectionEuler to use for the ChElementBeamEuler elements
                      20,                                 // the number of ChElementBeamEuler to create
                      offset + ChVector3d(0, 0, 0),       // the 'A' point in space (beginning of beam)
                      offset + ChVector3d(beam_L, 0, 0),  // the 'B' point in space (end of beam)
                      ChVector3d(0, 1, 0)                 // the 'Y' up direction of the section for the beam
    );

    // CONSTRAINT: connect root of blade to the base.
    auto my_root = chrono_types::make_shared<ChLinkMateGeneric>();
    my_root->Initialize(builder.GetLastBeamNodes().front(), my_body_A, ChFrame<>(offset + ChVector3d(0, 0, 1), QUNIT));
    assembly->Add(my_root);

    AddVisualization(mesh);
}

// An L-shaped beam with a body at each end.
void MakeLbeam(std::shared_ptr<ChAssembly> assembly, const ChVector3d& offset, bool body1fixed, bool body2fixed) {
    // Create a FEM mesh, that is a container for groups of elements and their referenced nodes.
    auto mesh = chrono_types::make_shared<ChMesh>();
    assembly->Add(mesh);

    mesh->SetAutomaticGravity(USE_GRAVITY);

    // BEAMS: two sequences of nodes and ChElementBeamEuler elements, sharing a section
    auto section = CreateSection();
    ChBuilderBeamEuler builder;

    builder.BuildBeam(mesh,                               // the mesh where to put the created nodes and elements
                      section,                            // the ChBeamSectionEuler to use for the ChElementBeamEuler elements
                      6,                                  // the number of ChElementBeamEuler to create
                      offset + ChVector3d(0, 0, 0),       // the 'A' point in space (beginning of beam)
                      offset + ChVector3d(beam_L, 0, 0),  // the 'B' point in space (end of beam)
                      ChVector3d(0, 1, 0)                 // the 'Y' up direction of the section for the beam
    );
    auto start_node = builder.GetLastBeamNodes().front();
    builder.BuildBeam(mesh,                                          // the mesh where to put the created nodes and elements
                      section,                                       // the ChBeamSectionEuler to use for the ChElementBeamEuler elements
                      6,                                             // the number of ChElementBeamEuler to create
                      builder.GetLastBeamNodes().back(),             // the 'A' point in space (beginning of beam)
                      offset + ChVector3d(beam_L, beam_L * 0.5, 0),  // the 'B' point in space (end of beam)
                      ChVector3d(1, 0, 0)                            // the 'Y' up direction of the section for the beam
    );
    auto end_node = builder.GetLastBeamNodes().back();

    // BODY: 1st end
    auto my_body_A = chrono_types::make_shared<ChBodyEasyBox>(0.5, 0.5, 0.5, 200);
    my_body_A->SetFixed(body1fixed);
    my_body_A->SetPos(offset + ChVector3d(-0.25, 0, 0));
    assembly->Add(my_body_A);

    // BODY: 2nd end
    auto my_body_B = chrono_types::make_shared<ChBodyEasyBox>(0.5, 0.5, 0.5, 200);
    my_body_B->SetFixed(body2fixed);
    my_body_B->SetPos(offset + ChVector3d(beam_L, beam_L * 0.5 + 0.25, 0));
    assembly->Add(my_body_B);

    // CONSTRAINT: connect beam end to body
    auto my_root1 = chrono_types::make_shared<ChLinkMateGeneric>();
    my_root1->Initialize(start_node, my_body_A, ChFrame<>(offset + ChVector3d(0, 0, 0), QUNIT));
    assembly->Add(my_root1);

    // CONSTRAINT: connect beam end to body
    auto my_root2 = chrono_types::make_shared<ChLinkMateGeneric>();
    my_root2->Initialize(end_node, my_body_B, ChFrame<>(offset + ChVector3d(beam_L, beam_L * 0.5, 0), QUNIT));
    assembly->Add(my_root2);

    AddVisualization(mesh);
}

// -----------------------------------------------------------------------------

#ifdef CHRONO_IRRLICHT

// Custom event receiver: keys 1 to 5 select the example
class MyEventReceiver : public irr::IEventReceiver {
  public:
    bool OnEvent(const irr::SEvent& event) {
        if (event.EventType == irr::EET_KEY_INPUT_EVENT && !event.KeyInput.PressedDown) {
            if (event.KeyInput.Key >= irr::KEY_KEY_1 && event.KeyInput.Key < irr::KEY_KEY_1 + num_examples) {
                current_example = event.KeyInput.Key - irr::KEY_KEY_1;
                return true;
            }
        }
        return false;
    }
};

// Return the positions of an assembly.
ChState GetPositions(ChAssembly& assembly) {
    assembly.Setup();
    ChState x;
    x.setZero(assembly.GetNumCoordsPosLevel(), nullptr);
    ChStateDelta v;
    v.setZero(assembly.GetNumCoordsVelLevel(), nullptr);
    double time;
    assembly.IntStateGather(0, x, 0, v, time);
    return x;
}

// Set the positions of an assembly, with zero velocities.
void SetPositions(ChAssembly& assembly, const ChState& x) {
    ChStateDelta v;
    v.setZero(assembly.GetNumCoordsVelLevel(), nullptr);
    assembly.IntStateScatter(0, x, 0, v, assembly.GetChTime(), UpdateFlags::UPDATE_ALL);
}

#endif

#ifdef CHRONO_VSG

// Custom event handler: keys 1 to 5 select the example
class MyEventHandlerVSG : public vsg3d::ChEventHandlerVSG {
  public:
    virtual void process(vsg::KeyPressEvent& ev) override {
        if (ev.keyBase >= '1' && ev.keyBase < '1' + num_examples)
            current_example = ev.keyBase - '1';
    }
};

// GUI panel to select the example
class ExamplesGuiVSG : public vsg3d::ChGuiComponentVSG {
  public:
    virtual void render(vsg::CommandBuffer& cb) override {
        // Start out at the bottom right corner of the window (only the initial position is set)
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - GUI_PADDING, viewport->WorkPos.y + viewport->WorkSize.y - GUI_PADDING), ImGuiCond_FirstUseEver,
                                ImVec2(1.0f, 1.0f));
        ImGui::SetNextWindowSize(ImVec2(0.0f, 0.0f));
        ImGui::Begin("Examples");
        for (int i = 0; i < num_examples; i++)
            ImGui::RadioButton(example_names[i], &current_example, i);
        ImGui::End();
    }
};

#endif

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2021 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

#ifndef CHRONO_IRRLICHT
    if (vis_type == ChVisualSystem::Type::IRRLICHT)
        vis_type = ChVisualSystem::Type::VSG;
#endif
#ifndef CHRONO_VSG
    if (vis_type == ChVisualSystem::Type::VSG)
        vis_type = ChVisualSystem::Type::IRRLICHT;
#endif

    // CREATE THE MODEL

    // Create a Chrono physical system
    ChSystemNSC sys;

    // no gravity used here
    sys.SetGravitationalAcceleration(VNULL);

    // Each example in its own assembly
    std::vector<std::shared_ptr<ChAssembly>> assemblies;
    for (int i = 0; i < num_examples; i++) {
        auto assembly = chrono_types::make_shared<ChAssembly>();
        sys.Add(assembly);
        assemblies.push_back(assembly);
    }

    MakeCantilever(assemblies[0], ChVector3d(0, 0, 0 * spacing), true);
    MakeCantilever(assemblies[1], ChVector3d(0, 0, -1 * spacing), false);
    MakeLbeam(assemblies[2], ChVector3d(0, 0, -2 * spacing), true, false);
    MakeLbeam(assemblies[3], ChVector3d(0, 0, -3 * spacing), false, false);
    MakeLbeam(assemblies[4], ChVector3d(0, 0, -4 * spacing), true, true);

    sys.Update(UpdateFlags::UPDATE_ALL);

    // MODAL ANALYSIS (damped modes) of each example

#ifdef CHRONO_PARDISO_MKL
    auto factorization = chrono_types::make_shared<ChSolverComplexPardisoMKL>();
    factorization->GetMklEngine().pardisoParameterArray()[12] = 1;  // custom setting for Pardiso
#else
    auto factorization = chrono_types::make_shared<ChSolverSparseComplexQR>();
#endif

    // The lowest modes of each example, those closest to zero frequency. Two examples are free structures: their lowest modes
    // are the six rigid-body modes, with zero eigenvalues, and the slow decays of these motions due to the mass-proportional
    // damping.
    auto eig_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>(factorization);
    ChModalAnalysisDamped modal_solver(num_modes, 0.0, true, false, eig_solver);

    std::vector<ChMatrixDynamic<std::complex<double>>> eigvects(num_examples);
    std::vector<ChVectorDynamic<std::complex<double>>> eigvals(num_examples);
    std::vector<ChVectorDynamic<>> freq(num_examples);
    std::vector<ChVectorDynamic<>> damping_ratios(num_examples);

    for (int i = 0; i < num_examples; i++) {
        modal_solver.Solve(*assemblies[i], eigvects[i], eigvals[i], freq[i], damping_ratios[i]);

        // Just for logging the frequencies:
        std::cout << "Assembly eigen solutions, example " << example_names[i] << std::endl;
        for (int j = 0; j < freq[i].size(); ++j) {
            std::cout << "Mode " << std::setw(int(std::log10(num_modes) + 1)) << j << " | Freq: " << std::setw(4) << freq[i](j) << " Hz"
                      << " | Damping Ratio:" << damping_ratios[i](j) << " | Eigval: {" << eigvals[i](j).real() << "; " << eigvals[i](j).imag() << "i}" << std::endl;
        }
    }

    // VISUALIZATION

    ChVector3d cam_pos(-4, 8, 8);
    ChVector3d cam_target(3, 1, -2 * spacing);

    std::shared_ptr<ChVisualSystem> vis;

#ifdef CHRONO_IRRLICHT
    MyEventReceiver receiver;
    std::shared_ptr<irrlicht::ChModalVisualSystemIrrlicht<std::complex<double>>> vis_irr;
    std::vector<ChState> initial_positions;
#endif
#ifdef CHRONO_VSG
    std::shared_ptr<vsg3d::ChModalVisualizationVSG> modal_vis_vsg;
#endif

    switch (vis_type) {
        case ChVisualSystem::Type::IRRLICHT: {
#ifdef CHRONO_IRRLICHT
            // Positions about which the modes are animated, to return an example to them when another one is selected
            for (int i = 0; i < num_examples; i++)
                initial_positions.push_back(GetPositions(*assemblies[i]));

            vis_irr = chrono_types::make_shared<irrlicht::ChModalVisualSystemIrrlicht<std::complex<double>>>();
            vis_irr->AttachSystem(&sys);
            vis_irr->Initialize();
            vis_irr->AddLogo();
            vis_irr->AddSkyBox();
            vis_irr->AddCamera(cam_pos, cam_target);
            vis_irr->AddTypicalLights();
            vis_irr->AddUserEventReceiver(&receiver);
            std::wstring text = L"Press 1 to 5 to select the example:";
            for (int i = 0; i < num_examples; i++)
                text += L"\n" + std::wstring(example_names[i], example_names[i] + std::strlen(example_names[i]));
            vis_irr->GetGUIEnvironment()->addStaticText(text.c_str(), irr::core::rect<irr::s32>(400, 80, 850, 200), false, true, 0);
            vis_irr->ShowInfoPanel(true);

            vis = vis_irr;
#endif
            break;
        }
        default:
        case ChVisualSystem::Type::VSG: {
#ifdef CHRONO_VSG
            modal_vis_vsg = chrono_types::make_shared<vsg3d::ChModalVisualizationVSG>();

            auto vis_vsg = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
            vis_vsg->AttachPlugin(modal_vis_vsg);
            vis_vsg->AttachSystem(&sys);
            vis_vsg->SetWindowTitle("Modal analysis");
            vis_vsg->SetWindowSize(1280, 800);
            vis_vsg->SetWindowPosition(100, 100);
            vis_vsg->SetCameraVertical(CameraVerticalDir::Y);
            vis_vsg->AddCamera(cam_pos, cam_target);
            vis_vsg->SetLightIntensity(1.0f);
            vis_vsg->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
            vis_vsg->AddEventHandler(chrono_types::make_shared<MyEventHandlerVSG>());
            vis_vsg->AddGuiComponent(chrono_types::make_shared<ExamplesGuiVSG>());
            vis_vsg->Initialize();

            vis = vis_vsg;
#endif
            break;
        }
    }

    // Display the modes of the selected example
    int displayed_example = -1;

    while (vis->Run()) {
        if (current_example != displayed_example) {
#ifdef CHRONO_IRRLICHT
            if (vis_irr) {
                if (displayed_example >= 0)
                    SetPositions(*assemblies[displayed_example], initial_positions[displayed_example]);
                vis_irr->AttachAssembly(*assemblies[current_example], eigvects[current_example], freq[current_example]);
                vis_irr->UpdateModes(eigvects[current_example], freq[current_example], damping_ratios[current_example]);
            }
#endif
#ifdef CHRONO_VSG
            if (modal_vis_vsg) {
                modal_vis_vsg->AttachAssembly(*assemblies[current_example], eigvects[current_example], freq[current_example]);
                modal_vis_vsg->UpdateModes(eigvects[current_example], freq[current_example], damping_ratios[current_example]);
            }
#endif
            displayed_example = current_example;
        }

        vis->BeginScene();
        vis->Render();
        vis->EndScene();
    }

    return 0;
}
