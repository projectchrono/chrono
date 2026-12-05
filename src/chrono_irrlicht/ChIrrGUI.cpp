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

#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChProfiler.h"
#include "chrono/serialization/ChArchiveASCII.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/serialization/ChObjectExplorer.h"

#include "chrono_irrlicht/ChIrrGUI.h"
#include "chrono_irrlicht/ChVisualSystemIrrlicht.h"

namespace chrono {
namespace irrlicht {

// -----------------------------------------------------------------------------
// Custom Irrlicht event receiver class.
class ChIrrEventReceiver : public irr::IEventReceiver {
  public:
    ChIrrEventReceiver(ChIrrGUI* gui) : m_gui(gui) {}
    ~ChIrrEventReceiver() {}
    bool OnEvent(const irr::SEvent& event);

  private:
    ChIrrGUI* m_gui;
};

bool ChIrrEventReceiver::OnEvent(const irr::SEvent& event) {
    // Check if there are any user-specified event receivers. Give them the first chance to process the event (in the
    // order in which the user-specified event receivers were registered with the application.
    if (m_gui) {
        for (auto recv : m_gui->m_user_receivers) {
            if (recv->OnEvent(event))
                return true;
        }
    }

    // Process keyboard events
    if (event.EventType == irr::EET_KEY_INPUT_EVENT && !event.KeyInput.PressedDown) {
        switch (event.KeyInput.Key) {
            case irr::KEY_KEY_I:
                m_gui->show_infos = !m_gui->show_infos;
                return true;
            case irr::KEY_KEY_O:
                m_gui->show_profiler = !m_gui->show_profiler;
                return true;
            case irr::KEY_KEY_U:
                m_gui->show_explorer = !m_gui->show_explorer;
                return true;
            case irr::KEY_SPACE:
                m_gui->m_vis->SetUtilityFlag(!m_gui->m_vis->GetUtilityFlag());
                return true;
            case irr::KEY_F2:
                if (m_gui->camera_auto_rotate_speed >= 0)
                    m_gui->camera_auto_rotate_speed = -0.02;
                else
                    m_gui->camera_auto_rotate_speed *= 1.5;
                return true;
            case irr::KEY_F3:
                m_gui->camera_auto_rotate_speed = 0;
                return true;
            case irr::KEY_F4:
                if (m_gui->camera_auto_rotate_speed <= 0)
                    m_gui->camera_auto_rotate_speed = 0.02;
                else
                    m_gui->camera_auto_rotate_speed *= 1.5;
                return true;
            case irr::KEY_F6:
                std::cout << "Saving system vector and matrices to sys_xxyy.dat files.\n";
                m_gui->WriteSystemMatrices();
                return true;
            case irr::KEY_F7:
                if (!m_gui->m_system->IsSolverMatrixWriteEnabled()) {
                    std::cout << "Start saving system vector and matrices to *.dat files...\n";
                    m_gui->m_system->EnableSolverMatrixWrite(true);
                } else {
                    std::cout << "Stop saving system vector and matrices to *.dat files.\n";
                    m_gui->m_system->EnableSolverMatrixWrite(false);
                }
                return true;
            case irr::KEY_F8: {
                std::cout << "Saving system in JSON format to dump.json file \n";
                std::ofstream mfileo("dump.json");
                ChArchiveOutJSON archive_out(mfileo);
                archive_out.SetUseVersions(false);
                archive_out << CHNVP(m_gui->m_system, "System");

                std::cout << "Saving system in ASCII format to dump.txt file \n";
                std::ofstream mfileo2("dump.txt");
                ChArchiveOutASCII archive_out2(mfileo2);
                archive_out2.SetUseVersions(false);
                archive_out2 << CHNVP(m_gui->m_system, "System");

                return true;
            }
            case irr::KEY_ESCAPE:
                m_gui->GetDevice()->closeDevice();
                return true;
            default:
                break;
        }
    }

    // Process GUI events
    if (event.EventType == irr::EET_GUI_EVENT) {
        irr::s32 id = event.GUIEvent.Caller->getID();

        switch (event.GUIEvent.EventType) {
            case irr::gui::EGET_EDITBOX_ENTER:
                switch (id) {
                    case 9921: {
                        double val = atof(irr::core::stringc(((irr::gui::IGUIEditBox*)event.GUIEvent.Caller)->getText()).c_str());
                        m_gui->SetSymbolScale(val);
                    } break;
                }
                break;
            default:
                break;
        }
    }

    return false;
}

// -----------------------------------------------------------------------------

class DebugDrawer : public ChCollisionSystem::VisualizationCallback {
  public:
    explicit DebugDrawer(irr::video::IVideoDriver* driver) : m_driver(driver), m_debugMode(0), m_linecolor(255, 255, 0, 0) {}
    ~DebugDrawer() {}

    virtual void DrawLine(const ChVector3d& from, const ChVector3d& to, const ChColor& color) override {
        m_driver->draw3DLine(irr::core::vector3dfCH(from), irr::core::vector3dfCH(to), m_linecolor);
    }

    virtual double GetNormalScale() const override { return 1.0; }

    void SetLineColor(irr::video::SColor& mcolor) { m_linecolor = mcolor; }

  private:
    irr::video::IVideoDriver* m_driver;
    int m_debugMode;
    irr::video::SColor m_linecolor;
};

// -----------------------------------------------------------------------------

ChIrrGUI::ChIrrGUI()
    : m_vis(nullptr),
      m_device(nullptr),
      m_system(nullptr),
      m_receiver(nullptr),
      initialized(false),
      show_explorer(false),
      show_infos(false),
      show_profiler(false),
      symbolscale(1),
      camera_auto_rotate_speed(0) {}

ChIrrGUI::~ChIrrGUI() {
    delete m_receiver;

    // The device is set in Initialize
    if (m_device)
        m_device->drop();
}

void ChIrrGUI::Initialize(ChVisualSystemIrrlicht* vis) {
    m_vis = vis;
    m_device = vis->GetDevice();
    m_device->grab();
    m_system = &vis->GetSystem(0);
    initialized = true;

    // Set the default event receiver
    m_receiver = new ChIrrEventReceiver(this);
    m_device->setEventReceiver(m_receiver);

    // Create the collision visualization callback object
    m_drawer = chrono_types::make_shared<DebugDrawer>(GetVideoDriver());
    if (m_system->GetCollisionSystem())
        m_system->GetCollisionSystem()->RegisterVisualizationCallback(m_drawer);

    // Grab the GUI environment
    auto guienv = m_device->getGUIEnvironment();

    irr::gui::IGUISkin* skin = guienv->getSkin();
    irr::gui::IGUIFont* font = guienv->getFont(GetChronoDataFile("fonts/arial8.xml").c_str());
    if (font)
        skin->setFont(font);
    skin->setColor(irr::gui::EGDC_BUTTON_TEXT, irr::video::SColor(255, 40, 50, 50));
    skin->setColor(irr::gui::EGDC_HIGH_LIGHT, irr::video::SColor(255, 40, 70, 250));
    skin->setColor(irr::gui::EGDC_FOCUSED_EDITABLE, irr::video::SColor(255, 0, 255, 255));
    skin->setColor(irr::gui::EGDC_3D_HIGH_LIGHT, irr::video::SColor(200, 210, 210, 210));

    // Create GUI gadgets
    g_tabbed = guienv->addTabControl(irr::core::rect<irr::s32>(2, 70, 220, 570), 0, true, true);

    // Simulation tab
    auto g_tab_simulation = g_tabbed->addTab(L"Simulation");
    g_textSimulation = guienv->addStaticText(L"", irr::core::rect<irr::s32>(10, 10, 200, 230), true, true, g_tab_simulation);

    g_labelcontacts = guienv->addComboBox(irr::core::rect<irr::s32>(10, 240, 200, 240 + 20), g_tab_simulation, 9901);
    g_labelcontacts->addItem(L"Contact distance");
    g_labelcontacts->addItem(L"Contact force modulus");
    g_labelcontacts->addItem(L"Contact force normal");
    g_labelcontacts->addItem(L"Contact force tangent");
    g_labelcontacts->addItem(L"Contact torque modulus");
    g_labelcontacts->addItem(L"Contact torque spinning");
    g_labelcontacts->addItem(L"Contact torque rolling");
    g_labelcontacts->addItem(L"Do not print contact values");
    g_labelcontacts->setSelected(7);

    g_drawcontacts = guienv->addComboBox(irr::core::rect<irr::s32>(10, 260, 200, 260 + 20), g_tab_simulation, 9901);
    g_drawcontacts->addItem(L"Contact normal dir");
    g_drawcontacts->addItem(L"Contact distance");
    g_drawcontacts->addItem(L"Contact normal force");
    g_drawcontacts->addItem(L"Contact force");
    g_drawcontacts->addItem(L"Do not draw contacts");
    g_drawcontacts->setSelected(4);

    g_labellinks = guienv->addComboBox(irr::core::rect<irr::s32>(10, 280, 200, 280 + 20), g_tab_simulation, 9923);
    g_labellinks->addItem(L"Link reaction force modulus");
    g_labellinks->addItem(L"Link reaction force X");
    g_labellinks->addItem(L"Link reaction force Y");
    g_labellinks->addItem(L"Link reaction force Z");
    g_labellinks->addItem(L"Link reaction torque modulus");
    g_labellinks->addItem(L"Link reaction torque X");
    g_labellinks->addItem(L"Link reaction torque Y");
    g_labellinks->addItem(L"Link reaction torque Z");
    g_labellinks->addItem(L"Do not print link values");
    g_labellinks->setSelected(8);

    g_drawlinks = guienv->addComboBox(irr::core::rect<irr::s32>(10, 300, 200, 300 + 20), g_tab_simulation, 9924);
    g_drawlinks->addItem(L"Link reaction force");
    g_drawlinks->addItem(L"Link reaction torque");
    g_drawlinks->addItem(L"Do not draw link vectors");
    g_drawlinks->setSelected(2);

    const irr::s32 vspacing = 15;
    irr::s32 voff = 330;
    g_plot_aabb = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9914, L"Draw AABB");
    voff += vspacing;
    g_plot_cogs = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9915, L"Draw COMs");
    voff += vspacing;
    g_plot_linkframes = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9920, L"Draw link frames");
    voff += vspacing;
    g_plot_bodylabels = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9927, L"Draw body labels");
    voff += vspacing;
    g_plot_linklabels = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9928, L"Draw link labels");
    voff += vspacing;
    g_plot_collisionshapes = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9902, L"Draw collision shapes");
    voff += vspacing;
    g_plot_abscoord = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9904, L"Draw abs coordsys");
    voff += vspacing;
    g_plot_convergence = guienv->addCheckBox(false, irr::core::rect<irr::s32>(10, voff, 200, voff + vspacing), g_tab_simulation, 9903, L"Plot convergence");

    guienv->addStaticText(L"Symbols scale", irr::core::rect<irr::s32>(130, 330, 200, 330 + 15), false, false, g_tab_simulation);
    g_symbolscale = guienv->addEditBox(L"", irr::core::rect<irr::s32>(170, 345, 200, 345 + 15), true, g_tab_simulation, 9921);
    SetSymbolScale(symbolscale);

    // Help tab
    auto g_tab_help = g_tabbed->addTab(L"Help");

    irr::core::stringw hstr = "Instructions for GUI interface\n\n";
    hstr += "MOUSE\n";
    hstr += " left button: camera rotation\n";
    hstr += " righ button: camera translate\n";
    hstr += " wheel rotation: camera forward\n";
    hstr += " wheel button: drag collision shapes\n";
    hstr += "\nKEYBOARD\n";
    hstr += " 'i' key: show/hide settings\n";
    hstr += " 'o' key: show/hide profiler\n";
    hstr += " 'u' key: show/hide property tree\n";
    hstr += " arrow keys: camera X/Z translate\n";
    hstr += " Pg Up/Dw keys: camera Y translate\n";
    hstr += " 'spacebar': toggle internal utility flag\n";
    hstr += " 'F6' key: single dump sys matrices\n";
    hstr += " 'F7' key: cont. dump sys matrices\n";
    hstr += " 'F8' key: dump sys to .txt/.json\n";
    hstr += " 'F2-F3-F4' key: auto rotate camera\n";
    hstr += " 'ESC' key: quit simulation\n";
    g_textHelp = guienv->addStaticText(hstr.c_str(), irr::core::rect<irr::s32>(10, 10, 200, 380), true, true, g_tab_help);

    g_treeview = guienv->addTreeView(irr::core::rect<irr::s32>(2, 80, 300, GetVideoDriver()->getScreenSize().Height - 4), 0, 9919, true, true, true);
    auto child = g_treeview->getRoot()->addChildBack(L"System", 0);
    child->setExpanded(true);
}

irr::gui::IGUITab* ChIrrGUI::AddTab(const wchar_t* caption) {
    return g_tabbed->addTab(caption);
}

void ChIrrGUI::AddUserEventReceiver(irr::IEventReceiver* receiver) {
    m_user_receivers.push_back(receiver);
}

void ChIrrGUI::SetSymbolScale(double val) {
    symbolscale = std::max(10e-12, val);
    char message[50];
    snprintf(message, sizeof(message), "%g", symbolscale);
    g_symbolscale->setText(irr::core::stringw(message).c_str());
}

// -----------------------------------------------------------------------------

void ChIrrGUI::WriteSystemMatrices() {
    // For safety
    m_system->Setup();
    m_system->Update(m_system->GetChTime(), UpdateFlags::UPDATE_ALL);

    try {
        // Save M mass matrix, K stiffness matrix, R damping matrix, Cq jacobians:
        m_system->WriteSystemMatrices(true, true, true, true, "sys_");

    } catch (const std::exception& myexc) {
        std::cerr << myexc.what() << std::endl;
    }
}

// -----------------------------------------------------------------------------

static void recurse_update_tree_node(ChValue* value, irr::gui::IGUITreeViewNode* mnode) {
    ChObjectExplorer mexplorer2;
    mexplorer2.FetchValues(*value, "*");
    int ni = 0;
    auto subnode = mnode->getFirstChild();
    for (auto j : mexplorer2.GetFetchResults()) {
        if (!j->GetRawPtr())
            continue;
        ++ni;
        if (!subnode) {
            subnode = mnode->addChildBack(L"_to_set_");
            subnode->setExpanded(false);
        }
        // update the subnode visual info:
        irr::core::stringw jstr(j->name());
        if (j->HasArchiveContainerName()) {
            jstr = L"'";
            jstr += j->CallArchiveContainerName().c_str();
            jstr += "'";
        }
        if (j->GetClassRegisteredName() != "") {
            jstr += L",  [";
            jstr += irr::core::stringw(j->GetClassRegisteredName().c_str());
            jstr += L"] ";
        }
        if (j->GetTypeid() == std::type_index(typeid(double))) {
            jstr += " =";
            auto stringval = std::to_string(*static_cast<double*>(j->GetRawPtr()));
            jstr += irr::core::stringw(stringval.c_str());
        }
        if (j->GetTypeid() == std::type_index(typeid(float))) {
            jstr += " =";
            auto stringval = std::to_string(*static_cast<float*>(j->GetRawPtr()));
            jstr += irr::core::stringw(stringval.c_str());
        }
        if (j->GetTypeid() == std::type_index(typeid(int))) {
            jstr += " =";
            auto stringval = std::to_string(*static_cast<int*>(j->GetRawPtr()));
            jstr += irr::core::stringw(stringval.c_str());
        }
        if (j->GetTypeid() == std::type_index(typeid(bool))) {
            jstr += " =";
            auto stringval = std::to_string(*static_cast<bool*>(j->GetRawPtr()));
            jstr += irr::core::stringw(stringval.c_str());
        }
        subnode->setText(jstr.c_str());

        // recursion to update children nodes
        if (subnode->getExpanded())
            recurse_update_tree_node(j, subnode);

        // this to show the "+" symbol for not yet explored nodes
        ChObjectExplorer mexplorer3;
        mexplorer3.FetchValues(*j, "*");
        if (subnode->getChildCount() == 0 && mexplorer3.GetFetchResults().size()) {
            subnode->addChildBack(L"_foo_to_set_");
        }

        // process next sub property and corresponding sub node
        subnode = subnode->getNextSibling();
    }
    auto subnode_to_remove = subnode;
    while (subnode_to_remove) {
        auto othernode = subnode_to_remove->getNextSibling();
        mnode->deleteChild(subnode_to_remove);
        subnode_to_remove = othernode;
    }
}

void ChIrrGUI::Render() {
    CH_PROFILE("Render");

    irr::core::stringw str = "World time:  ";
    str += irr::core::stringw(m_system->GetChTime());
    str += " s";
    str += "\n\nCPU step (total):  ";
    str += static_cast<int>(1000 * m_system->GetTimerStep());
    str += " ms";
    str += "\n  CPU Collision time:  ";
    str += static_cast<int>(1000 * m_system->GetTimerCollision());
    str += " ms";
    str += "\n  CPU Solver time:  ";
    str += static_cast<int>(1000 * m_system->GetTimerLSsolve());
    str += " ms";
    str += "\n  CPU Update time:  ";
    str += static_cast<int>(1000 * m_system->GetTimerUpdate());
    str += " ms";
    str += "\n\nReal Time Factor: ";
    str += m_system->GetRTF();
    str += "\n\nNum. active bodies:  ";
    str += m_system->GetNumBodiesActive();
    str += "\nNum. sleeping bodies:  ";
    str += m_system->GetNumBodiesSleeping();
    str += "\nNum. contacts:  ";
    str += m_system->GetNumContacts();
    str += "\nNum. states:  ";
    str += m_system->GetNumCoordsVelLevel();
    str += "\nNum. constraints:  ";
    str += m_system->GetNumConstraints();
    g_textSimulation->setText(str.c_str());

    int dmode = g_drawcontacts->getSelected();
    tools::DrawAllContactPoints(m_vis, symbolscale, (ContactsDrawMode)dmode);

    int lmode = g_labelcontacts->getSelected();
    tools::DrawAllContactLabels(m_vis, (ContactsLabelMode)lmode);

    int dmodeli = g_drawlinks->getSelected();
    tools::DrawAllLinks(m_vis, symbolscale, (LinkDrawMode)dmodeli);

    int lmodeli = g_labellinks->getSelected();
    tools::DrawAllLinkLabels(m_vis, (LinkLabelMode)lmodeli);

    if (g_plot_aabb->isChecked())
        tools::DrawAllBoundingBoxes(m_vis);

    if (g_plot_cogs->isChecked())
        tools::DrawAllCOMs(m_vis, symbolscale);

    if (g_plot_abscoord->isChecked())
        tools::DrawCoordsys(m_vis, CSYSNORM, symbolscale);

    if (g_plot_linkframes->isChecked())
        tools::DrawAllLinkframes(m_vis, symbolscale);

    if (g_plot_bodylabels->isChecked()) {
        for (const auto& body : m_system->GetBodies())
            tools::DrawLabel3D(m_vis, body->GetName(), body->GetPos());
    }

    if (g_plot_linklabels->isChecked()) {
        for (const auto& link : m_system->GetLinks())
            tools::DrawLabel3D(m_vis, link->GetName(), link->GetFrame1Abs().GetPos());
    }

    if (g_plot_collisionshapes->isChecked())
        DrawCollisionShapes(irr::video::SColor(50, 0, 0, 110));

    if (g_plot_convergence->isChecked())
        tools::DrawSolverViolation(m_vis, 240, 370, 300, 100);

    g_tabbed->setVisible(show_infos);
    g_treeview->setVisible(show_explorer);
    if (show_explorer) {
        chrono::ChValueSpecific<ChSystem> root(*m_system, "system", 0);
        recurse_update_tree_node(&root, g_treeview->getRoot());
    }

    GetGUIEnvironment()->drawAll();
}

void ChIrrGUI::DrawCollisionShapes(irr::video::SColor color) {
    if (!m_drawer || !m_system->GetCollisionSystem())
        return;

    std::static_pointer_cast<DebugDrawer>(m_drawer)->SetLineColor(color);

    GetVideoDriver()->setTransform(irr::video::ETS_WORLD, irr::core::matrix4());
    irr::video::SMaterial mattransp;
    mattransp.ZBuffer = true;
    mattransp.Lighting = false;
    GetVideoDriver()->setMaterial(mattransp);

    m_system->GetCollisionSystem()->Visualize(ChCollisionSystem::VIS_Shapes);
}

void ChIrrGUI::BeginScene() {
    if (camera_auto_rotate_speed) {
        irr::core::vector3df pos = GetActiveCamera()->getPosition();
        irr::core::vector3df target = GetActiveCamera()->getTarget();
        pos.rotateXZBy(camera_auto_rotate_speed, target);
        GetActiveCamera()->setPosition(pos);
        GetActiveCamera()->setTarget(target);
    }
}

void ChIrrGUI::EndScene() {
    if (show_profiler)
        tools::DrawProfiler(m_vis);
}

}  // end namespace irrlicht
}  // end namespace chrono
